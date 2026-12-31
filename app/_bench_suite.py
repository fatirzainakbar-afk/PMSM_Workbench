#!/usr/bin/env python3
"""
PMSM SDK 双口台架标定与分级功能验收工具
===================================================================
面向 SDK V3（要求支持 0x0012 CAPS、0x001C SENSOR_TYPE、0x001E SENSOR_CAP_MASK，
采用头文件 `.h` 单一真值传感契约），固定采用双口模式（Modbus RTU + 调试串口，
双口均兼容 TTL / RS-485 / USB-CDC 掉链重连与实时日志回显）。

安全递进分层与认证门禁 (L0 -> L5):
  L0 static     零发波协议/能力/基线/越界/分支守卫/影子/锁协议/200帧压测 -> GATE_BASE
  L1 passive    零发波人工激励（手盘转子 / NTC 升温 / FREE-BRAKE 阻尼手感）
  L2 nvm        零发波双槽 NVM 持久化（软复位 / 冷断电含双向 SDO 探活 / 二次覆盖 / 还原）
  L3 openloop   低压开环只读硬件认证：O01 LOCK_AXIS 电流极性 -> O02 OPEN_VOLT 接线与转向
                -> O03 OPEN_VOLT 运行态改参与 NVM 门禁 -> O04 VOLTAGE ±Uq 对称核验 -> GATE_HW_CERT（任一异常硬阻断 L4 闭环）
     calib      在线极性核验与传感器标定：O01 -> O02 -> O03 (HALL 三候选择优 / ABZ 翻转 /
                ABS 锁轴微调)，输出可回填 motor_preset_profile_a.h 的 C 宏 -> GATE_HW_CERT
  L4 torque     内环转矩验证：C01 TORQUE ±Iq 双向闭环（依赖 GATE_HW_CERT）-> GATE_TORQUE
     closedloop 全闭环验收（依赖 GATE_HW_CERT）：C01 TORQUE ±Iq -> C02/C03 VELOCITY 正反转
                -> C04 POSITION +90° 阶跃（C01 未过硬阻断 C02~C04）
  L5 fault      外部故障注入、冷却锁定计时与 FAULT_CLR 恢复监听

用法 (通过统一入口 pmsm_cli.py 调用):
  python app/pmsm_cli.py bench
  python app/pmsm_cli.py bench -g commission
  python app/pmsm_cli.py bench -g full
  python app/pmsm_cli.py bench -g drive
  python app/pmsm_cli.py bench -p /dev/cu.usbserial-1110 -d /dev/cu.usbmodemXXXX -g static
  python app/pmsm_cli.py self-test
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
import signal
import sys
import time
from typing import Any, Callable

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _bench_comm as bc  # noqa: E402
import _bench_diag as bd  # noqa: E402
import _modbus_core as mt  # noqa: E402
from _bench_cases_motion import BenchMotionCasesMixin  # noqa: E402
from _bench_cases_static import BenchStaticCasesMixin  # noqa: E402
from _bench_runner import (  # noqa: F401, E402
    ATOMIC_GROUPS,
    BenchRunnerBase,
    BenchUIAdapter,
    CertState,
    PI_GAIN_STEP_RULES,
    PI_MAX_VAL_Q16,
    PRESET_EXPAND,
    make_default_args,
)


class BenchRunner(BenchStaticCasesMixin, BenchMotionCasesMixin, BenchRunnerBase):
    """完整台架标定与 L0~L5 验收执行器（组合静态用例、带电运动/标定用例与基础安全运行框架）。"""

    def run_groups(self, groups: list[str]) -> None:
        static_cases: list[tuple[str, str, Callable[[], tuple[str, str]]]] = [
            ("S01_probe_caps", "版本能力探测与域 0 批量读 / Debug 连通", self._s01_probe_caps),
            ("S02_idle_baseline", "停机健康基线与温度抖动检查", self._s02_idle_baseline),
            ("S03_od_negative", "对象字典权限与越界负向校验", self._s03_od_negative),
            ("S04_reg_branch_step", "调节器激活分支守卫与 MaxStep 检查", self._s04_reg_branch_and_step),
            ("S05_param_rw_quiesc", "参数读写回环与非传感静止驻留回归", self._s05_param_rw_quiescent),
            ("S06_shadow_sync", "Idq/Udq 影子暂存与 SyncToken 契约", self._s06_shadow_sync),
            ("S07_mode_stop_mode", "控制模式仲裁与 FREE/BRAKE 状态位", self._s07_mode_and_stop_mode),
            ("S08_fault_clr_telem", "非故障态 FAULT_CLR 门控与遥测组切换", self._s08_fault_clr_and_telem),
            ("S09_protocol_lock", "Modbus 0xFF00 协议安全锁闭环", self._s09_protocol_lock),
            ("S10_comm_burst", "200 帧读写混合通信稳定性抽测", self._s10_comm_burst),
        ]
        passive_cases: list[tuple[str, str, Callable[[], tuple[str, str]]]] = [
            ("P01_manual_rotor", "手盘转子与位置传感器检查", self._p01_manual_rotor),
            ("P02_ntc_warmup", "NTC 升温单调性检查", self._p02_ntc_warmup),
            ("P03_brake_feel", "FREE/BRAKE 电磁阻尼手感对比", self._p03_brake_feel),
        ]

        for grp in groups:
            if self.ui is not None:
                if self.ui.check_abort() is not None:
                    raise bc.UserQuitError()
                self.ui.on_stage(grp)
            print(f"\n{'=' * 66}")
            print(f"  执行阶段: {grp.upper()}")
            print("=" * 66)
            if grp == "static":
                for cid, title, fn in static_cases:
                    self.run_case(cid, "static", title, fn)
            elif grp == "passive":
                for cid, title, fn in passive_cases:
                    self.run_case(cid, "passive", title, fn)
            elif grp == "nvm":
                self.run_nvm_group()
            elif grp == "openloop":
                self.run_openloop_group()
            elif grp == "calib":
                self.run_calib_group()
            elif grp == "torque":
                self.run_torque_group()
            elif grp == "closedloop":
                self.run_closedloop_group()
            elif grp == "fault":
                self.run_case("F01_ext_fault", "fault", "外部故障注入与冷却复位监听", self._f01_external_fault_monitor)

    def run_pipeline_targets(self, targets: list[str]) -> None:
        """按 Tab 4 自适应流水线的单步/多步目标执行（100% 复用现有用例，零算法重复）。"""
        assert self.snap is not None
        for tgt in targets:
            if self.ui is not None:
                if self.ui.check_abort() is not None:
                    raise bc.UserQuitError()
                self.ui.on_stage(tgt)
            if tgt == "static":
                self.run_groups(["static"])
            elif tgt == "passive_nvm":
                sub = ["passive"]
                if self.sys_ident is None or self.sys_ident.chan_caps == 0 or self.sys_ident.has_sys_nvm:
                    sub.append("nvm")
                self.run_groups(sub)
            elif tgt == "o01_polarity":
                if not self.ensure_base_preflight():
                    self.record_direct("O01_lock_polarity", "calib", "LOCK_AXIS 电流极性核验", "BLOCKED", "前置停机基线未通过")
                    return
                self.ensure_safety_clearance()
                st = self.run_case("O01_lock_polarity", "calib", "LOCK_AXIS 三矢量电流采样极性检查", self._o01_lock_polarity)
                if st in ("FAIL", "ABORT"):
                    return
            elif tgt == "o02_wiring":
                if not self.ensure_base_preflight():
                    self.record_direct("O02_open_volt", "calib", "开环拖转与传感接线核验", "BLOCKED", "前置停机基线未通过")
                    return
                self.ensure_safety_clearance()
                st = self.run_case(
                    "O02_open_volt",
                    "calib",
                    "开环拖转传感接线与转向判别",
                    lambda: self._o02_open_volt_check(allow_reversed=True),
                )
                if st in ("FAIL", "ABORT"):
                    return
            elif tgt == "o03_calib":
                if not self.ensure_base_preflight():
                    self.record_direct("O03_sensor_calib", "calib", "传感器在线标定", "BLOCKED", "前置停机基线未通过")
                    return
                self.ensure_safety_clearance()
                st = self.run_case("O03_sensor_calib", "calib", "传感器极性与相序在线标定", self._o03_sensor_calib)
                if st in ("FAIL", "ABORT"):
                    return
            elif tgt == "o03_o04_sym":
                if not self.ensure_base_preflight():
                    self.record_direct("O04_voltage_sym", "openloop", "有角换相对称认证", "BLOCKED", "前置停机基线未通过")
                    return
                self.ensure_safety_clearance()
                st3 = self.run_case("O03_run_gate", "openloop", "开环运行态写参数与 NVM 门禁", self._o03_run_gate)
                if st3 == "ABORT":
                    return
                st4 = self.run_case("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", self._o04_voltage_verify)
                if st4 in ("FAIL", "ABORT"):
                    return
            elif tgt == "torque":
                self.run_torque_group()
            elif tgt == "closedloop":
                self.run_closedloop_group()
            else:
                self.run_groups([tgt])


# ============================================================
# 分组解析、安全前置补齐与 CLI 入口
# ============================================================
def parse_groups_spec(text: str, *, allow_skip_hw_gate: bool = False) -> tuple[list[str], bool]:
    """解析预设名或逗号分隔分组，并在缺少开环认证前置时自动前置 openloop。"""
    groups: list[str] = []
    for tok in text.split(","):
        g = tok.strip().lower()
        if not g:
            continue
        if g in PRESET_EXPAND:
            for item in PRESET_EXPAND[g]:
                if item not in groups:
                    groups.append(item)
        elif g in ATOMIC_GROUPS:
            if g not in groups:
                groups.append(g)
        else:
            valid = ", ".join(list(PRESET_EXPAND.keys()) + [x for x in ATOMIC_GROUPS if x not in PRESET_EXPAND])
            raise ValueError(f"未知分组/预设 '{g}'，可选: {valid}")
    if not groups:
        raise ValueError("至少需要选择一个测试分组")

    # 若选中了闭环阶段 (torque / closedloop) 但前面既无 openloop 也无 calib，自动前置只读 openloop 认证
    auto_prepended = False
    first_cl_idx = next((i for i, g in enumerate(groups) if g in ("torque", "closedloop")), None)
    if first_cl_idx is not None and not allow_skip_hw_gate:
        has_cert_before = any(g in ("openloop", "calib") for g in groups[:first_cl_idx])
        if not has_cert_before:
            groups.insert(first_cl_idx, "openloop")
            auto_prepended = True
    return groups, auto_prepended


def _select_mode_interactive() -> str:
    presets = {
        "1": "static",
        "2": "dryrun",
        "3": "commission",
        "4": "full",
        "5": "drive",
        "6": "fault",
    }
    print(
        """
  ── 选择测试模式 ──
    [1] static       纯静态协议/基线/压测自检（零发波，~4 s）
    [2] dryrun       全套无发波验收（静态 + 手盘/NTC/刹车 + NVM 持久化）
    [3] commission   新板/新电机极性核验与传感器标定（开环标定 + 双向转矩终验，输出 .h 宏）
    [4] full         完整台架分级验收（静态 → 无发波 → NVM → 开环只读认证 → 内/外环闭环）
    [5] drive        驱动全链路复测（基线 → 开环只读认证 → 双向转矩 → 速度/位置闭环）
    [6] fault        外部故障注入与冷却复位监听
    或直接输入逗号分隔分组（如: nvm,drive 或 calib,closedloop）"""
    )
    while True:
        raw = input("  输入选项 [默认 4]: ").strip() or "4"
        if raw.lower() in ("q", "quit"):
            raise bc.UserQuitError()
        spec = presets.get(raw, raw)
        try:
            parse_groups_spec(spec)
            return spec
        except ValueError as exc:
            print(f"  {exc}")


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py bench",
        description="PMSM SDK 双口台架标定与分级功能验收工具（Modbus + 调试口）",
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument("--self-test", action="store_true", help="运行纯 Python 诊断与霍尔代数离线自检（不连串口）")
    parser.add_argument("-p", "--port", default=None, help="Modbus 串口路径 (TTL / RS-485 / USB-CDC)")
    parser.add_argument("-b", "--baud", type=int, default=mt.DEFAULT_BAUDRATE, help=f"Modbus 波特率 (默认: {mt.DEFAULT_BAUDRATE})")
    parser.add_argument("--mb-gap-ms", type=float, default=0.0, help="Modbus 连续请求最小间隔 ms (默认: 0)")
    parser.add_argument("-d", "--debug-port", default=None, help="调试串口路径 (TTL / RS-485，纯只读日志核对)")
    parser.add_argument("--debug-baud", type=int, default=115200, help="调试串口波特率 (默认: 115200)")
    parser.add_argument(
        "--debug-reset-mode",
        choices=("auto", "persistent", "reenumerate"),
        default="auto",
        help="软复位调试口日志判定模式: auto(默认) / persistent / reenumerate",
    )
    parser.add_argument("--quiet-debug", action="store_true", help="关闭调试串口实时日志回显（默认开启）")
    parser.add_argument("--id", type=int, default=mt.DEFAULT_SLAVE_ID, help=f"Modbus 从机/节点地址 (默认: {mt.DEFAULT_SLAVE_ID})")
    parser.add_argument("-g", "--group", default=None, help="预设或逗号分隔分组: static, dryrun, commission, full, drive, fault 等")
    parser.add_argument("--u-open", type=float, default=0.08, help="LOCK_AXIS / OPEN_VOLT / VOLTAGE 开环电压初值 PU (有相电流时 O01 自动探压，默认: 0.08)")
    parser.add_argument("--i-drag", type=float, default=0.06, help="O01 自适应探压目标电流与 OPEN_CURR (I/F) 强拖电流 PU (默认: 0.06)")
    parser.add_argument(
        "--open-drive",
        choices=("auto", "curr", "volt"),
        default="auto",
        help="开环强拖模式: auto(默认，先静测电流环，通过则用 OPEN_CURR I/F，否则回退 OPEN_VOLT) / curr / volt",
    )
    parser.add_argument("--open-step", type=float, default=None, help="覆盖 OPEN_VOLT / OPEN_CURR 单拍电角增量 (ticks/拍，默认自动选取)")
    parser.add_argument("--iq-test", type=float, default=0.015, help="TORQUE 双向闭环验证电流幅值 PU (默认: 0.015)")
    parser.add_argument("--vel-pu", type=float, default=0.20, help="VELOCITY 速度闭环给定幅值 PU (默认: 0.20)")
    parser.add_argument("--pole-pairs", type=int, default=7, help="预期电机极对数，用于 OPEN_VOLT 电/机比校核 (0=跳过，默认: 7)")
    parser.add_argument("--spd-guard", type=float, default=0.60, help="软件超速急停护栏 PU (默认: 0.60)")
    parser.add_argument("--iq-guard", type=float, default=0.30, help="软件过流急停护栏 PU (默认: 0.30)")
    parser.add_argument(
        "--unsafe-skip-hw-gate",
        action="store_true",
        help="允许跳过 L3 开环极性/换相认证直接进闭环（仍须终端二次输入 y 确认，仅限熟台架调试）",
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None, *, propagate_cancel: bool = False) -> int:
    args = _parse_args(argv)
    if args.self_test:
        return bd.run_offline_self_test()

    mt.SLAVE_ID = args.id

    def _on_term(signum: int, frame: Any) -> None:
        raise KeyboardInterrupt(f"signal {signum}")

    orig_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGTERM, _on_term)

    try:
        for name, val in (
            ("--u-open", args.u_open),
            ("--i-drag", args.i_drag),
            ("--iq-test", args.iq_test),
            ("--vel-pu", abs(args.vel_pu)),
            ("--iq-guard", args.iq_guard),
        ):
            if not (0.0 < val <= 1.0):
                raise ValueError(f"{name} 须位于 (0, 1.0] 范围内")
        if args.spd_guard <= abs(args.vel_pu):
            raise ValueError("--spd-guard 须大于 |--vel-pu|")
        if args.mb_gap_ms < 0.0 or args.pole_pairs < 0:
            raise ValueError("--mb-gap-ms 与 --pole-pairs 不能为负数")

        mb_port = args.port or bc.select_port("选择 Modbus 主控串口 (TTL / RS-485 / USB-CDC，默认单口模式)")
        dbg_port: str | None = args.debug_port
        if dbg_port and mb_port == dbg_port:
            raise ValueError("Modbus 串口与可选调试串口不能相同，请分别指定两路物理串口")
        spec = args.group if args.group else _select_mode_interactive()
        groups, auto_prepended = parse_groups_spec(spec, allow_skip_hw_gate=args.unsafe_skip_hw_gate)
    except bc.UserQuitError:
        signal.signal(signal.SIGTERM, orig_sigterm)
        if propagate_cancel:
            raise
        print("\n  已取消启动。")
        return 0
    except (KeyboardInterrupt, EOFError):
        signal.signal(signal.SIGTERM, orig_sigterm)
        print("\n  已取消启动。")
        return 0
    except ValueError as exc:
        signal.signal(signal.SIGTERM, orig_sigterm)
        print(f"参数错误: {exc}")
        return 2

    mb = bc.ModbusDriver(mb_port, args.baud, args.id, inter_frame_s=args.mb_gap_ms / 1000.0)
    if not mb.connect():
        signal.signal(signal.SIGTERM, orig_sigterm)
        print(f"无法打开 Modbus 串口: {mb_port}")
        return 1

    dbg: bc.DebugPort | None = None
    if dbg_port:
        dbg = bc.DebugPort(dbg_port, args.debug_baud, args.id, echo=not args.quiet_debug)
        ok_d, err_d = dbg.open()
        if not ok_d:
            mb.close()
            signal.signal(signal.SIGTERM, orig_sigterm)
            print(f"无法打开可选调试串口 {dbg_port} ({err_d})。请先关闭占用该串口的工具后重试。")
            return 1

    runner = BenchRunner(mb, dbg, args)
    all_ok = False
    print("=" * 66)
    print("  PMSM SDK — 台架标定与分级功能验收工具")
    print(f"  Modbus 串口 : {mb_port} @ {args.baud} bps (Addr={args.id})")
    if dbg is not None:
        print(f"  Debug  串口 : {dbg.device} @ {args.debug_baud} bps (可选日志监听)")
    else:
        print("  Debug  串口 : (未启用 — 默认单口 Modbus 模式)")
    print(f"  执行链      : {' -> '.join(groups)}")
    if auto_prepended:
        print("  安全门禁    : 已自动前置 openloop 只读硬件/换相认证，认证通过后方可进入闭环")
    print("=" * 66)

    try:
        ok_snap, err_snap = runner.capture_snapshot()
        if not ok_snap or runner.snap is None:
            print(f"初始化 V3 快照失败: {err_snap}")
            return 1
        runner.print_identity_card()
        runner.run_groups(groups)
    except bc.UserQuitError:
        print("\n  用户请求安全退出。")
    except KeyboardInterrupt:
        print("\n  收到中断信号，正在执行安全停机。")
        runner.emergency_stop("主流程中断")
    finally:
        print()
        runner.restore_snapshot()
        runner.finalize_calibration()
        if dbg is not None:
            dbg.close()
        mb.close()
        signal.signal(signal.SIGTERM, orig_sigterm)
        if runner.results:
            all_ok = runner.print_summary()

    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
