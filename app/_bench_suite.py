#!/usr/bin/env python3
"""
PMSM SDK V3 双口台架标定与分级功能验收工具
===================================================================
面向 SDK V3（要求支持 0x0012 CAPS、0x001C SENSOR_TYPE、0x001E SENSOR_CAP_MASK，
采用头文件 `.h` 单一真值传感契约），固定采用双口模式（Modbus RTU + 调试串口，
双口均兼容 TTL / RS-485 / USB-CDC 掉链重连与实时日志回显）。

安全递进分层与认证门禁 (L0 -> L5):
  L0 static     零发波协议/能力/基线/越界/分支守卫/影子/锁协议/200帧压测 -> GATE_BASE
  L1 passive    零发波人工激励（手盘转子 / NTC 升温 / FREE-BRAKE 阻尼手感）
  L2 nvm        零发波双槽 NVM 持久化（软复位 / 冷断电含双向 SDO 探活 / 二次覆盖 / 还原）
  L3 openloop   低压开环只读硬件认证：O01 LOCK_AXIS 电流极性 -> O02 OPEN_VF 接线与转向
                -> O03 OPEN_VF 运行态改参与 NVM 门禁 -> O04 VOLTAGE ±Uq 对称核验 -> GATE_HW_CERT（任一异常硬阻断 L4 闭环）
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
import _bench_diag as bd  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402

# 分组与预设别名
ATOMIC_GROUPS: tuple[str, ...] = ("static", "passive", "nvm", "openloop", "calib", "torque", "closedloop", "fault")
PRESET_EXPAND: dict[str, tuple[str, ...]] = {
    "static": ("static",),
    "dryrun": ("static", "passive", "nvm"),
    "commission": ("calib", "torque"),
    "full": ("static", "passive", "nvm", "openloop", "closedloop"),
    "drive": ("openloop", "closedloop"),
    "fault": ("fault",),
}

# PI 增益单步上限 (kit_mtr_od_default.c, Q16)
PI_MAX_VAL_Q16 = 500 * 65536
PI_GAIN_STEP_RULES: tuple[tuple[int, int, int], ...] = (
    (mt.REG_IQ_PI_KP, PI_MAX_VAL_Q16, 20 * 65536),
    (mt.REG_ID_PI_KP, PI_MAX_VAL_Q16, 20 * 65536),
    (mt.REG_SPD_PI_KP, PI_MAX_VAL_Q16, 10 * 65536),
    (mt.REG_IQ_PI_KI, 50 * 65536, 5 * 65536),
    (mt.REG_ID_PI_KI, 50 * 65536, 5 * 65536),
    (mt.REG_SPD_PI_KI, 50 * 65536, 2 * 65536),
)


@dataclass
class CertState:
    """本轮台架会话的递进硬件/参数认证令牌。"""

    base_ok: bool = False
    safety_cleared: bool = False
    cur_polarity_ok: bool = False
    open_vf_ok: bool = False
    commutation_ok: bool = False
    torque_ok: bool = False
    hw_gate_bypassed: bool = False

    def is_hw_certified(self, snap: bc.BoardSnapshot) -> bool:
        if self.hw_gate_bypassed:
            return True
        if not self.base_ok:
            return False
        need_cur = ((snap.caps & bc.CAP_HW_PHASE_CUR) != 0) and ((snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + 6))) != 0)
        if need_cur and not self.cur_polarity_ok:
            return False
        if snap.sensor_type == mt.SENSOR_NONE:
            need_vf = (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + 5))) != 0
            return (not need_vf) or self.open_vf_ok
        return self.open_vf_ok and self.commutation_ok

    def missing_hw_reasons(self, snap: bc.BoardSnapshot) -> list[str]:
        if self.hw_gate_bypassed:
            return []
        missing: list[str] = []
        if not self.base_ok:
            missing.append("基础握手/停机基线(L0)")
        need_cur = ((snap.caps & bc.CAP_HW_PHASE_CUR) != 0) and ((snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + 6))) != 0)
        if need_cur and not self.cur_polarity_ok:
            missing.append("三相电流采样极性(O01)")
        if snap.sensor_type == mt.SENSOR_NONE:
            need_vf = (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + 5))) != 0
            if need_vf and not self.open_vf_ok:
                missing.append("OPEN_VF 开环验证(O02)")
        else:
            if not self.open_vf_ok:
                missing.append("OPEN_VF 传感接线与正向判别(O02)")
            if not self.commutation_ok:
                missing.append("换相对称/传感器标定(O03)")
        return missing


class BenchUIAdapter:
    """台架套件 UI 桥接基类（默认 None 时走终端 stdin/stdout/KeyWatcher；GUI 子类接管门控、急停与用例进度）。"""

    def on_stage(self, group: str) -> None:
        pass

    def on_case_start(self, case_id: str, group: str, title: str) -> None:
        pass

    def on_case_done(self, res: bc.CaseResult) -> None:
        pass

    def on_live_status(self, text: str) -> None:
        pass

    def on_calib_macros(self, macros_text: str) -> None:
        pass

    def on_passive_monitor(self, active: bool, hint: str = "") -> None:
        pass

    def check_abort(self) -> str | None:
        return None

    def consume_early_done(self) -> bool:
        return False

    def prompt_choice(
        self,
        title: str,
        lines: list[str],
        choices: list[tuple[str, str]],
        *,
        is_motion: bool = False,
        default_key: str = "",
    ) -> str:
        raise NotImplementedError


def make_default_args(
    *,
    u_open: float = 0.08,
    vf_step: float | None = None,
    iq_test: float = 0.015,
    vel_pu: float = 0.20,
    pole_pairs: int = 7,
    spd_guard: float = 0.60,
    iq_guard: float = 0.30,
    unsafe_skip_hw_gate: bool = False,
) -> argparse.Namespace:
    """构造供 GUI / 外部脚本直接实例化 BenchRunner 的标准参数对象。"""
    return argparse.Namespace(
        u_open=float(u_open),
        vf_step=vf_step,
        iq_test=float(iq_test),
        vel_pu=float(vel_pu),
        pole_pairs=int(pole_pairs),
        spd_guard=float(spd_guard),
        iq_guard=float(iq_guard),
        unsafe_skip_hw_gate=bool(unsafe_skip_hw_gate),
        debug_reset_mode="auto",
        quiet_debug=True,
    )


# ============================================================
# 统一台架运行器 (L0 ~ L5)
# ============================================================
class BenchRunner:
    def __init__(
        self,
        mb: bc.ModbusDriver,
        dbg: bc.DebugPort | None,
        args: argparse.Namespace,
        *,
        ui: BenchUIAdapter | None = None,
    ) -> None:
        self.mb = mb
        self.dbg = dbg
        self.args = args
        self.ui = ui

        self.snap: bc.BoardSnapshot | None = None
        self.sys_ident: bc.SysIdentity | None = None
        self.od_profile: op.OdProfile | None = None
        self.od_entries: dict[int, op.EvaluatedOdObject] = {}
        self.cert = CertState()
        self.dirty_regs: set[int] = set()
        self.calibrated_regs: dict[int, int] = {}
        self.orig_sensor_regs: dict[int, int] = {}
        self.lock_touched = False
        self.nvm_flash_dirty = False
        self.motor_commanded = False

        # L3 跨步骤观测状态
        self.dir_sign: int | None = None
        self.measured_pole_ratio: float | None = None
        self.results: list[bc.CaseResult] = []
        self.calib_macros_text: str = ""

    def has_cap(self, mask: int) -> bool:
        return self.snap is not None and (self.snap.caps & mask) == mask

    def has_temp(self) -> bool:
        return self.snap is not None and self.snap.has_temp

    def has_mode(self, mode: int) -> bool:
        return self.snap is not None and (self.snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mode))) != 0

    def _read_opt(self, addr: int) -> int | None:
        ok, val, _, _ = self.mb.read_u32(addr)
        return val if ok else None

    # --------------------------------------------------------
    # 快照、停机与会话恢复
    # --------------------------------------------------------
    def capture_snapshot(self) -> tuple[bool, str]:
        ok_sys, ident, msg_sys = self.mb.read_sys_identity()
        if not ok_sys or ident is None:
            return False, f"无法读取高地址系统自描述区 (0xFE00..0xFE24): {msg_sys}"
        self.sys_ident = ident

        ok_caps, caps_val, exc_caps, msg_caps = self.mb.read_u32(mt.REG_CAPS)
        if not ok_caps or caps_val is None:
            if exc_caps == 0x02:
                return False, "目标缺少 0x0012 CAPS（非 SDK V3 固件），本工具仅支持 SDK V3"
            return False, f"无法读取 0x0012 CAPS: {msg_caps}"

        self.od_entries.clear()
        self.od_profile = None
        prof_arg = getattr(self.args, "profile", None)
        try:
            prof = op.load_od_profile(prof_arg) if prof_arg else op.auto_discover_profile(
                ident.board_tag_str, ident.od_schema_hash
            )
        except op.OdProfileError:
            prof = None
        if prof is not None:
            ok_v, _, _ = op.verify_profile_against_board(
                prof, board_tag_str=ident.board_tag_str, fw_schema_hash=ident.od_schema_hash
            )
            if ok_v:
                self.od_profile = prof
                for ev in prof.evaluate(
                    sensor_type=ident.sensor_type,
                    spd_reg_type=ident.spd_reg_type,
                    pos_reg_type=ident.pos_reg_type,
                ):
                    self.od_entries[ev.addr] = ev

        st_val = ident.sensor_type
        mask_val = ident.sensor_mask

        ok_cm, cm_val, _, msg_cm = self.mb.read_u32(mt.REG_CTRL_MODE)
        if not ok_cm or cm_val is None:
            return False, f"无法读取初始 CTRL_MODE: {msg_cm}"

        domain2: dict[int, int] = {}
        domain3: dict[int, int] = {}
        for meta in mt.OD_REGS:
            if meta.zone == 2:
                val = self._read_opt(meta.addr)
                if val is not None:
                    domain2[meta.addr] = val
            elif meta.zone == 3:
                val = self._read_opt(meta.addr)
                if val is not None:
                    domain3[meta.addr] = val

        self.orig_sensor_regs.clear()
        for reg in bc.SENSOR_MUTATING_REGS:
            if reg in domain2:
                self.orig_sensor_regs[reg] = domain2[reg]

        self.snap = bc.BoardSnapshot(
            caps=caps_val,
            sensor_type=st_val,
            sensor_cap_mask=mask_val,
            ctrl_mode=cm_val,
            stop_mode=self._read_opt(mt.REG_STOP_MODE),
            telem_group=self._read_opt(mt.REG_TELEM_GROUP),
            vf_step=self._read_opt(mt.REG_VF_STEP),
            pos_target=self._read_opt(mt.REG_POS_TARGET),
            domain2=domain2,
            domain3=domain3,
            has_temp=(caps_val & bc.CAP_HW_TEMP) != 0,
        )
        return True, ""

    def print_identity_card(self) -> None:
        assert self.snap is not None
        s_name = mt.SENSOR_TYPE_NAMES.get(self.snap.sensor_type, str(self.snap.sensor_type))
        d_inv = self.od_entries.get(mt.REG_SENSOR_INVERT)
        d_hall = self.od_entries.get(mt.REG_HALL_CW_SEQ)
        d_off = self.od_entries.get(mt.REG_SENSOR_OFFSET)
        print("\n  ┌──────────────────────── 固件与传感配置 ────────────────────────┐")
        if self.sys_ident is not None:
            print(
                f"  │  板卡铭牌    (0xFE04) : {self.sys_ident.board_tag_str}  "
                f"[App {self.sys_ident.fw_ver_str} · Core {self.sys_ident.core_ver_str} · Proto {self.sys_ident.proto_ver_str}]"
            )
            print(
                f"  │  字典契约    (0xFE22) : Hash={self.sys_ident.od_schema_hash_hex}  "
                f"[{self.od_profile.source_path.name if (self.od_profile and self.od_profile.source_path) else '未匹配外部JSON'}]"
            )
        print(f"  │  V3 能力掩码 (0xFE0C) : 0x{self.snap.caps:08X}")
        print(f"  │  固件传感    (0xFE0E) : {s_name} ({self.snap.sensor_type})  [掩码 0x{self.snap.sensor_cap_mask:02X}]")
        if self.snap.sensor_type == mt.SENSOR_HALL and mt.REG_HALL_CW_SEQ in self.orig_sensor_regs and (d_hall is None or d_hall.role == "hall_cw_seq"):
            print(f"  │  HALL_CW_SEQ (0x021A) : {mt.format_hall_seq(self.orig_sensor_regs[mt.REG_HALL_CW_SEQ])}")
        if self.snap.sensor_type in (mt.SENSOR_ABZ, mt.SENSOR_ABS_RAW) and mt.REG_SENSOR_INVERT in self.orig_sensor_regs and (d_inv is None or d_inv.role == "sensor_invert"):
            inv = self.orig_sensor_regs[mt.REG_SENSOR_INVERT]
            print(f"  │  SENSOR_INV  (0x0218) : {inv} ({'反向' if inv else '正向'})")
        if mt.REG_SENSOR_OFFSET in self.orig_sensor_regs and ((d_off is not None and d_off.writable) or self.snap.sensor_type == mt.SENSOR_ABS_RAW):
            off = self.orig_sensor_regs[mt.REG_SENSOR_OFFSET]
            print(f"  │  SENSOR_OFF  (0x0216) : {off} ticks ({off * 360.0 / 65536.0:.2f}°)")
        print(f"  │  初始模式    (0x0104) : {mt.CTRL_MODE_NAMES.get(self.snap.ctrl_mode, str(self.snap.ctrl_mode))}")
        print("  └──────────────────────────────────────────────────────────────┘")
        print("  提示: 传感器与板型身份由高位 0xFE00 导出，业务字典由外部 od_profile.json 描述。")

    def emergency_stop(self, reason: str = "") -> bool:
        if reason:
            print(f"\n  [STOP] 执行安全停机: {reason}")
        stopped_cmd = False
        for _ in range(3):
            ok_run, _, _ = self.mb.write_u16(mt.REG_RUN_CMD, 0)
            ok_vec, _ = self.mb.write_vectors(0.0, 0.0, 0.0, 0.0)
            if ok_run and ok_vec:
                stopped_cmd = True
                break
            time.sleep(0.04)

        self.motor_commanded = False
        deadline = time.monotonic() + 3.5
        last_state: int | None = None
        while time.monotonic() < deadline:
            ok, st, _, _ = self.mb.read_u32(mt.REG_MAIN_STATE)
            if ok and st is not None:
                last_state = st
                if st not in (bc.STATE_RUN, bc.STATE_RAMPDN):
                    if self.dbg is not None and self.dbg.is_open:
                        time.sleep(0.10)
                    return stopped_cmd
            time.sleep(0.04)

        st_txt = mt.MAIN_STATE_NAMES.get(last_state, str(last_state)) if last_state is not None else "通信失败"
        print(f"  [WARN] 安全停机后未确认退出有源态 (当前: {st_txt})，必要时请立即切断母线供电。")
        return False

    def wait_state(
        self,
        targets: tuple[int, ...],
        timeout_s: float = 4.0,
        require_quiescent: bool = False,
        allow_reconnect: bool = False,
    ) -> tuple[bool, bc.Zone0Sample | None]:
        deadline = time.monotonic() + timeout_s
        last_sample: bc.Zone0Sample | None = None
        miss = 0
        while time.monotonic() < deadline:
            ok, sample, _ = self.mb.read_zone0()
            if ok and sample is not None:
                miss = 0
                last_sample = sample
                if sample.state in targets and (not require_quiescent or sample.quiescent == 1):
                    return True, sample
            else:
                miss += 1
                if allow_reconnect and (self.mb.had_io_error or miss >= 4):
                    self.mb.reconnect(timeout_s=1.5)
                    miss = 0
            time.sleep(0.05)
        return False, last_sample

    def _restore_reg(self, addr: int, val: int, failures: list[str]) -> None:
        ok, _, msg = self.mb.write_u32(addr, val)
        if not ok:
            failures.append(f"0x{addr:04X}={val} ({msg})")
        else:
            self.dirty_regs.discard(addr)

    def restore_snapshot(self, quiet: bool = False) -> bool:
        if self.snap is None:
            return True
        if self.mb.had_io_error:
            self.mb.reconnect(timeout_s=2.0)
        failures: list[str] = []
        if self.lock_touched:
            ok, _, msg = self.mb.write_u16(mt.REG_LOCK_CTRL, 0)
            if ok:
                self.lock_touched = False
            else:
                failures.append(f"UNLOCK ({msg})")

        ok_st, st_val, _, _ = self.mb.read_u32(mt.REG_MAIN_STATE)
        if self.motor_commanded or (ok_st and st_val in (bc.STATE_RUN, bc.STATE_RAMPDN)):
            self.emergency_stop("退出前收口停机")

        orig_map: dict[int, int] = {}
        orig_map.update(self.snap.domain2)
        orig_map.update(self.snap.domain3)
        orig_map[mt.REG_CTRL_MODE] = self.snap.ctrl_mode
        if self.snap.stop_mode is not None:
            orig_map[mt.REG_STOP_MODE] = self.snap.stop_mode
        if self.snap.vf_step is not None:
            orig_map[mt.REG_VF_STEP] = self.snap.vf_step
        if self.snap.pos_target is not None:
            orig_map[mt.REG_POS_TARGET] = self.snap.pos_target
        if self.snap.telem_group is not None:
            orig_map[mt.REG_TELEM_GROUP] = self.snap.telem_group

        # 保留由 calib 显式标定出的传感器寄存器，由 finalize_calibration() 交由用户决策
        for addr in sorted(self.dirty_regs):
            if addr in self.calibrated_regs:
                continue
            if addr in orig_map:
                self._restore_reg(addr, orig_map[addr], failures)

        if self.nvm_flash_dirty:
            if not failures:
                if self.snap.telem_group is not None:
                    self.mb.write_u16(mt.REG_TELEM_GROUP, 0)
                ok_q, _ = self.wait_state((bc.STATE_READY,), timeout_s=1.2, require_quiescent=True)
                if ok_q:
                    saved, detail = self._trigger_nvm_save()
                    if saved:
                        self.nvm_flash_dirty = False
                        if not quiet:
                            print(f"  [RESTORE] 已将入口默认参数重新固化至 NVM ({detail})")
                if self.snap.telem_group is not None:
                    self.mb.write_u16(mt.REG_TELEM_GROUP, self.snap.telem_group)
            if self.nvm_flash_dirty:
                failures.append("Flash 中仍残留测试修改值，自动写回还原失败，请检查调试口连通性后重新保存")

        if failures:
            print("  [WARN] 以下状态未能自动还原，请手动核查:")
            for item in failures:
                print(f"         - {item}")
            return False
        if not quiet:
            print("  [RESTORE] 入口控制状态与临时修改参数已还原。")
        return True

    # --------------------------------------------------------
    # 门控、交互与发波监测窗
    # --------------------------------------------------------
    def _ask_choice(
        self,
        title: str,
        lines: list[str],
        choices: list[tuple[str, str]],
        cli_prompt: str,
        *,
        is_motion: bool = False,
        default_key: str = "",
    ) -> str:
        """统一交互询问：GUI 走非阻塞门控条，CLI 走终端 input()。"""
        if self.ui is not None:
            return self.ui.prompt_choice(
                title,
                lines,
                choices,
                is_motion=is_motion,
                default_key=default_key,
            ).strip().lower()
        return input(cli_prompt).strip().lower()

    def _emit_live_line(self, line_text: str) -> None:
        if self.ui is not None:
            self.ui.on_live_status(line_text)
        else:
            sys.stdout.write(f"\r  {line_text} ")
            sys.stdout.flush()

    def prompt_gate(
        self,
        title: str,
        lines: list[str],
        *,
        is_motion: bool = False,
        require_yes: bool = False,
        allow_skip: bool = True,
    ) -> str:
        tag = "[会启动电机发波]" if is_motion else "[人工确认 / 无发波]"
        print(f"\n  ┌── {tag} {title}")
        for line in lines:
            print(f"  │  {line}")
        if is_motion and self.ui is None:
            print("  │  急停热键: 运行中按 空格 / x / 回车 / Ctrl+C 立即停机")
        print("  └────────────────────────────────────────────────────────")

        if self.ui is not None:
            run_lbl = "✓ 确认发波执行" if is_motion else "✓ 确认继续"
            choices: list[tuple[str, str]] = [("y", run_lbl)]
            if allow_skip:
                choices.append(("s", "⏭ 跳过此项"))
            choices.append(("q", "✕ 安全中止"))
            ans = self.ui.prompt_choice(title, lines, choices, is_motion=is_motion, default_key=("" if require_yes else "y")).strip().lower()
            if ans in ("q", "quit"):
                raise bc.UserQuitError()
            if allow_skip and ans in ("s", "skip"):
                return "skip"
            return "run"

        skip_part = " | s 跳过" if allow_skip else ""
        if require_yes:
            prompt = f"  确认操作 [输入 y 执行{skip_part} | q 安全退出]: "
        else:
            prompt = f"  确认操作 [Enter 执行{skip_part} | q 安全退出]: "

        while True:
            raw = input(prompt).strip().lower()
            if raw in ("q", "quit"):
                raise bc.UserQuitError()
            if allow_skip and raw in ("s", "skip"):
                return "skip"
            if require_yes:
                if raw == "y":
                    return "run"
                print(f"  该项会施加闭环/较高幅值激励，请输入 y 确认执行{('，或 s 跳过' if allow_skip else '')} / q 退出。")
            else:
                if raw in ("", "y"):
                    return "run"
                print(f"  请输入 Enter(执行){('、s(跳过)' if allow_skip else '')} 或 q(退出)。")

    def prompt_continue_after_abort(self) -> None:
        raw = self._ask_choice(
            "已触发安全停机",
            ["已执行急停或安全中止。是否继续执行后续独立用例？"],
            [("c", "▶ 继续后续独立用例"), ("q", "✕ 安全退出")],
            "\n  已触发安全停机。是否继续执行后续独立用例？[c 继续 | q 安全退出]: ",
            is_motion=False,
        )
        if raw != "c":
            raise bc.UserQuitError()

    def _ensure_ready_for_motion(self) -> tuple[bool, bc.Zone0Sample | None, str]:
        ok_rdy, s = self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
        if not ok_rdy or s is None:
            st = mt.MAIN_STATE_NAMES.get(s.state, str(s.state)) if s else "通信异常"
            return False, s, f"未处于 READY/QUIESCENT=1 (State={st})"
        if s.fault != 0:
            return False, s, f"存在锁存故障 {mt.decode_fault_bits(s.fault)}"
        return True, s, ""

    def run_energized_window(
        self,
        duration_s: float,
        *,
        max_abs_cur: float | None = None,
        max_abs_spd: float | None = None,
        stop_on_done: Callable[[list[bc.Zone0Sample]], bool] | None = None,
    ) -> tuple[str, list[bc.Zone0Sample], str]:
        """在发波窗口内持续轮询域 0 并施加单键/UI 急停、故障、过流、超速与断链护栏。"""
        samples: list[bc.Zone0Sample] = []
        t0 = time.monotonic()
        miss = 0
        outcome = "OK"
        reason = ""

        def _loop_body(kw: bc.KeyWatcher | None) -> None:
            nonlocal miss, outcome, reason
            while True:
                if self.ui is not None:
                    abort_reason = self.ui.check_abort()
                    if abort_reason is not None:
                        outcome = "ESTOP"
                        reason = abort_reason
                        break
                elif kw is not None:
                    key = kw.check_estop()
                    if key is not None:
                        outcome = "ESTOP"
                        reason = f"按下急停键 ({key})"
                        break
                elapsed = time.monotonic() - t0
                if elapsed >= duration_s:
                    break

                ok, sample, msg = self.mb.read_zone0()
                if not ok or sample is None:
                    miss += 1
                    if miss >= 3:
                        outcome = "FAIL"
                        reason = f"连续 3 帧通信失败 ({msg})"
                        break
                    time.sleep(0.025)
                    continue

                miss = 0
                samples.append(sample)
                st_name = mt.MAIN_STATE_NAMES.get(sample.state, str(sample.state))
                temp_txt = f" T={sample.temp_c:.1f}°C" if self.has_temp() else ""
                tail_txt = "" if self.ui is not None else "  [空格/x/回车 急停]"
                self._emit_live_line(
                    f"[{elapsed:4.2f}/{duration_s:4.2f}s] {st_name:<6s} "
                    f"Spd={sample.spd_pu:+.3f} Id={sample.id_pu:+.3f} Iq={sample.iq_pu:+.3f} "
                    f"Vbus={sample.vbus_pu:.2f} E={sample.elec_ticks:5d} Pos={sample.pos_fbk}{temp_txt}{tail_txt}"
                )

                if sample.fault != 0:
                    outcome = "FAULT"
                    reason = f"触发故障 {mt.decode_fault_bits(sample.fault)}"
                    break
                if max_abs_cur is not None and (abs(sample.id_pu) > max_abs_cur or abs(sample.iq_pu) > max_abs_cur):
                    outcome = "GUARD_CUR"
                    reason = f"电流超限 (Id={sample.id_pu:+.3f}, Iq={sample.iq_pu:+.3f}, 限值 {max_abs_cur:.2f} PU)"
                    break
                if max_abs_spd is not None and abs(sample.spd_pu) > max_abs_spd:
                    outcome = "GUARD_SPD"
                    reason = f"|Spd|={abs(sample.spd_pu):.3f} 超过护栏 {max_abs_spd:.2f} PU"
                    break
                if stop_on_done is not None and stop_on_done(samples):
                    break
                time.sleep(0.038)

        if self.ui is not None:
            _loop_body(None)
            self.ui.on_live_status("")
        else:
            with bc.KeyWatcher() as kw:
                kw.drain()
                _loop_body(kw)
            if samples:
                print()
        return outcome, samples, reason

    # --------------------------------------------------------
    # NVM 保存与软复位辅助（V3 专属，双口自适应重枚举）
    # --------------------------------------------------------
    def _trigger_nvm_save(self, *, expect_reject: bool = False) -> tuple[bool, str]:
        if expect_reject:
            ok, exc, msg = self.mb.write_u32(mt.REG_SYS_CMD, mt.SYSCMD_NVM_SAVE)
            if not ok and exc == 0x06:
                return True, "SYS_CMD NVM_SAVE -> 0x06"
            return False, f"预期运行态 NVM_SAVE 返回 0x06，实际 ok={ok}, exc={exc} ({msg})"
        ok, exc, msg = self.mb.nvm_save(timeout_s=2.5)
        if not ok:
            return False, f"Modbus SYS_CMD 存盘失败 (exc={exc}): {msg}"
        return True, msg

    def _wait_device_reboot(
        self,
        *,
        expect_boot_log: bool,
        dbg_mark: int,
        dbg_disc_before: int,
        mb_disc_before: int,
        timeout_s: float = 6.0,
    ) -> tuple[bool, str]:
        """统一等待 MCU 重启回到 READY/QUIESCENT，按实测断链事实恢复 Modbus 与 Debug 双通道会话。"""
        reset_mode = getattr(self.args, "debug_reset_mode", "auto")
        regex = re.compile(r"KIT_NVM_Restore\s*:\s*(.+)")

        t_start = time.monotonic()
        min_ready_ts = t_start + (0.25 if expect_boot_log else 0.0)
        deadline = t_start + timeout_s
        boot_match: re.Match[str] | None = None
        last_sample: bc.Zone0Sample | None = None
        mb_ready = False
        mb_miss = 0
        mb_disc_seen = mb_disc_before
        dbg_disc_seen = dbg_disc_before
        mb_dropped = False
        dbg_dropped = False
        dbg_reconnected = False

        has_dbg = self.dbg is not None
        if not has_dbg:
            expect_boot_log = False

        while time.monotonic() < deadline:
            now = time.monotonic()
            rem = max(0.3, deadline - now)

            if self.dbg is not None:
                if self.dbg.disconnect_count > dbg_disc_seen or self.dbg.had_io_error or not self.dbg.is_open:
                    dbg_disc_seen = self.dbg.disconnect_count
                    dbg_dropped = True
                    dbg_reconnected = self.dbg.reconnect(timeout_s=min(2.5, rem))
                elif expect_boot_log and boot_match is None and reset_mode != "reenumerate":
                    for line in self.dbg.lines_since(dbg_mark):
                        m = regex.search(line)
                        if m is not None:
                            boot_match = m
                            break

            if not mb_ready:
                ok_z, sample, _ = self.mb.read_zone0()
                if self.mb.disconnect_count > mb_disc_seen or self.mb.had_io_error:
                    mb_disc_seen = self.mb.disconnect_count
                    mb_dropped = True
                    self.mb.reconnect(timeout_s=min(2.5, max(0.3, deadline - time.monotonic())))
                    mb_miss = 0
                elif ok_z and sample is not None:
                    mb_miss = 0
                    last_sample = sample
                    if (
                        (time.monotonic() >= min_ready_ts or boot_match is not None or dbg_dropped or mb_dropped)
                        and sample.state == bc.STATE_READY
                        and sample.quiescent == 1
                    ):
                        mb_ready = True
                else:
                    mb_miss += 1
                    if mb_miss >= 4:
                        self.mb.reconnect(timeout_s=min(2.0, max(0.3, deadline - time.monotonic())))
                        mb_miss = 0

            if mb_ready:
                if not has_dbg:
                    break
                if not expect_boot_log:
                    if (not dbg_dropped and self.dbg is not None and self.dbg.is_open) or dbg_reconnected:
                        break
                elif boot_match is not None:
                    break
                elif dbg_dropped and dbg_reconnected:
                    break
                elif not dbg_dropped and reset_mode == "reenumerate":
                    break
                elif not dbg_dropped and time.monotonic() >= t_start + 1.5:
                    break

            time.sleep(0.05)

        if not mb_ready:
            st = last_sample.state if last_sample else None
            return False, f"重启后未回到 READY/QUIESCENT (state={st})"
        if not has_dbg:
            return True, "Modbus READY (单口模式)"
        assert self.dbg is not None
        if (dbg_dropped or self.dbg.had_io_error or not self.dbg.is_open) and not dbg_reconnected:
            dbg_dropped = True
            dbg_reconnected = self.dbg.reconnect(timeout_s=2.5)
        if not expect_boot_log:
            if dbg_dropped and not dbg_reconnected:
                return False, "上电后调试串口重连失败"
            return True, ("调试口已重连" if dbg_dropped else "就绪")
        if boot_match is not None:
            return True, boot_match.group(1).strip()
        if reset_mode == "persistent":
            return False, "软复位完成，但未捕获 KIT_NVM_Restore 启动日志 (persistent 模式)"
        if dbg_dropped or mb_dropped or reset_mode == "reenumerate":
            if not self.dbg.ensure_connected(timeout_s=2.5):
                return False, "软复位后调试串口重枚举重连失败"
            return True, "重枚举已重连(开机日志跳过, Modbus READY)"
        return True, "Modbus READY (未捕获开机日志，请确认 Debug 口已连至日志 UART)"

    def _trigger_soft_reset(self) -> tuple[bool, str]:
        self.mb.ensure_connected(timeout_s=2.0)
        has_dbg_open = self.dbg is not None and self.dbg.is_open
        mark = self.dbg.mark() if (self.dbg is not None and has_dbg_open) else 0
        dbg_disc_before = self.dbg.disconnect_count if self.dbg is not None else 0
        mb_disc_before = self.mb.disconnect_count
        ok, exc, msg = self.mb.soft_reset()
        if not ok:
            return False, f"Modbus SYS_CMD 软复位失败 (exc={exc}): {msg}"
        return self._wait_device_reboot(
            expect_boot_log=has_dbg_open,
            dbg_mark=mark,
            dbg_disc_before=dbg_disc_before,
            mb_disc_before=mb_disc_before,
            timeout_s=6.0,
        )

    # --------------------------------------------------------
    # 统一用例执行器
    # --------------------------------------------------------
    def record_direct(self, case_id: str, group: str, title: str, status: str, detail: str, elapsed_s: float = 0.0) -> None:
        res = bc.CaseResult(case_id, group, title, status, detail, elapsed_s)
        self.results.append(res)
        if self.ui is not None:
            self.ui.on_case_done(res)
        print(f"\n[{case_id}] {title}")
        print(f"  => [{status}] {detail}")

    def run_case(self, case_id: str, group: str, title: str, fn: Callable[[], tuple[str, str]]) -> str:
        if self.ui is not None:
            if self.ui.check_abort() is not None:
                raise bc.UserQuitError()
            self.ui.on_case_start(case_id, group, title)
        print(f"\n[{case_id}] {title}")
        t0 = time.monotonic()
        try:
            status, detail = fn()
        except bc.UserQuitError:
            elapsed = time.monotonic() - t0
            res = bc.CaseResult(case_id, group, title, "ABORT", "用户退出", elapsed)
            self.results.append(res)
            if self.ui is not None:
                self.ui.on_case_done(res)
            raise
        except KeyboardInterrupt:
            elapsed = time.monotonic() - t0
            self.emergency_stop("收到 Ctrl+C")
            res = bc.CaseResult(case_id, group, title, "ABORT", "Ctrl+C 急停", elapsed)
            self.results.append(res)
            if self.ui is not None:
                self.ui.on_case_done(res)
            print("  => [ABORT] Ctrl+C 急停")
            self.prompt_continue_after_abort()
            return "ABORT"
        except Exception as exc:
            elapsed = time.monotonic() - t0
            if self.motor_commanded:
                self.emergency_stop("用例执行异常")
            res = bc.CaseResult(case_id, group, title, "FAIL", f"脚本异常: {exc}", elapsed)
            self.results.append(res)
            if self.ui is not None:
                self.ui.on_case_done(res)
            print(f"  => [FAIL] 脚本异常: {exc}")
            return "FAIL"

        elapsed = time.monotonic() - t0
        res = bc.CaseResult(case_id, group, title, status, detail, elapsed)
        self.results.append(res)
        if self.ui is not None:
            self.ui.on_case_done(res)
        print(f"  => [{status}] {detail} ({elapsed:.2f}s)")
        if status == "ABORT":
            self.prompt_continue_after_abort()
        return status

    # --------------------------------------------------------
    # L0 轻量预检（仅当跳过完整 static 但要发波时自动运行）
    # --------------------------------------------------------
    def ensure_base_preflight(self) -> bool:
        assert self.snap is not None
        if self.cert.base_ok:
            return True

        def b00() -> tuple[str, str]:
            assert self.snap is not None
            ok_z4, ident, msg_z4 = self.mb.read_sys_identity()
            if not ok_z4 or ident is None:
                return "FAIL", f"系统自描述块 (0xFE00) 握手失败: {msg_z4}"

            samples: list[bc.Zone0Sample] = []
            for _ in range(5):
                ok_z, s, msg_z = self.mb.read_zone0()
                if not ok_z or s is None:
                    return "FAIL", f"读域 0 基线失败: {msg_z}"
                samples.append(s)
                time.sleep(0.04)

            last = samples[-1]
            if last.fault != 0:
                f_txt = mt.decode_fault_bits(last.fault)
                if (last.fault & bc.FAULT_BIT_SENSOR) != 0:
                    return "FAIL", f"检测到传感器故障锁存 ({f_txt})，严禁发波！请先检查传感器供电与接线"
                resettable = (last.status_flags & bc.STAT_FAULT_RESETTABLE) != 0
                if resettable:
                    ans = self._ask_choice(
                        "检测到可复位故障",
                        [f"当前锁存故障: {f_txt}，是否尝试下发 FAULT_CLR (0x0102=1) 并复检？"],
                        [("y", "✓ 清故障并复检"), ("n", "✕ 保持故障中止")],
                        f"  检测到可复位故障 {f_txt}，是否尝试 FAULT_CLR (0x0102=1) 并复检 [y/n]: ",
                    )
                    if ans == "y":
                        self.mb.write_u16(mt.REG_FAULT_CLR, 1)
                        ok_rdy, s_after = self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
                        if ok_rdy and s_after is not None and s_after.fault == 0:
                            last = s_after
                            samples = [s_after]
                        else:
                            f2 = mt.decode_fault_bits(s_after.fault) if s_after else "通信异常"
                            return "FAIL", f"故障复位后未恢复 READY ({f2})"
                    else:
                        return "ABORT", f"存在锁存故障 {f_txt}"
                else:
                    return "FAIL", f"存在不可复位故障 {f_txt}"

            if last.state != bc.STATE_READY or last.quiescent != 1:
                st_name = mt.MAIN_STATE_NAMES.get(last.state, str(last.state))
                return "FAIL", f"未处于 READY/QUIESCENT=1 (State={st_name}, Q={last.quiescent})"

            avg_vbus = sum(s.vbus_pu for s in samples) / len(samples)
            avg_id0 = sum(s.id_pu for s in samples) / len(samples)
            avg_iq0 = sum(s.iq_pu for s in samples) / len(samples)
            if not (0.20 <= avg_vbus <= 3.50):
                return "FAIL", f"母线电压越界 Vbus={avg_vbus:.3f} PU (期望 [0.20, 3.50])"
            if abs(avg_id0) > 0.03 or abs(avg_iq0) > 0.03:
                return "FAIL", f"停机零漂偏大 Id0={avg_id0:+.4f}, Iq0={avg_iq0:+.4f} PU (期望 <=0.03)"
            if self.has_cap(bc.CAP_FEAT_OFFSET_CALIB) and (last.status_flags & bc.STAT_OFFSET_VALID) == 0:
                return "FAIL", "OFFSET_VALID=0 (零漂自校未完成)"

            self.cert.base_ok = True
            s_name = mt.SENSOR_TYPE_NAMES.get(self.snap.sensor_type, str(self.snap.sensor_type))
            temp_txt = f", Temp={last.temp_c:.1f}°C" if self.has_temp() else ""
            dbg_txt = ", Debug LOG=ON" if (self.dbg is not None and self.dbg.is_open) else ""
            return "PASS", (
                f"{ident.board_tag_str} {ident.fw_ver_str}, Sensor={s_name}, READY/Q=1, Vbus={avg_vbus:.3f} PU, "
                f"Id0={avg_id0:+.4f}, Iq0={avg_iq0:+.4f}{temp_txt}{dbg_txt}"
            )

        st = self.run_case("B00_preflight", "preflight", "V3 握手、0xFE00 自描述与停机基线门禁", b00)
        return st == "PASS"

    def ensure_safety_clearance(self) -> None:
        assert self.snap is not None
        if self.cert.safety_cleared:
            return
        s_name = mt.SENSOR_TYPE_NAMES.get(self.snap.sensor_type, str(self.snap.sensor_type))
        sensor_note = (
            "当前为 NONE (无传感器开环)，仅检查板级电流采样极性与开环拖转。"
            if self.snap.sensor_type == mt.SENSOR_NONE
            else f"请确认 {s_name} 传感器已可靠接入对应物理接口并上电，且将作为本电机反馈源。"
        )
        self.prompt_gate(
            "发波前安全放行确认",
            [
                "1. 直流母线电源已设置电流限制（建议 1~2 A）。",
                "2. 电机处于空载状态，转轴及联轴器周围无遮挡物。",
                f"3. {sensor_note}",
            ],
            is_motion=False,
            allow_skip=False,
        )
        self.cert.safety_cleared = True

    # --------------------------------------------------------
    # L0: static（全自动零发波协议与基线自检）
    # --------------------------------------------------------
    def _s01_probe_caps(self) -> tuple[str, str]:
        assert self.snap is not None
        ok18, regs18, _, msg18 = self.mb.read_regs(mt.REG_FAULT_CODE, 18)
        if not ok18 or regs18 is None:
            return "FAIL", f"count=18 读失败: {msg18}"
        ok26, regs26, _, msg26 = self.mb.read_regs(mt.REG_FAULT_CODE, 26)
        if not ok26 or regs26 is None:
            return "FAIL", f"count=26 读失败: {msg26}"

        ok_sys, ident, msg_sys = self.mb.read_sys_identity()
        if not ok_sys or ident is None:
            return "FAIL", f"系统自描述块 (0xFE00, count={mt.SYS_REG_COUNT}) 读失败: {msg_sys}"

        prof_s = "无外部JSON"
        if self.od_profile is not None:
            ok_v, kind_v, _ = op.verify_profile_against_board(
                self.od_profile, board_tag_str=ident.board_tag_str, fw_schema_hash=ident.od_schema_hash
            )
            prof_s = f"JSON({len(self.od_profile.objects)}项,{kind_v})" if ok_v else f"JSON不匹配({kind_v})"

        s_name = mt.SENSOR_TYPE_NAMES.get(self.snap.sensor_type, str(self.snap.sensor_type))
        return (
            "PASS",
            f"Z0(18/26) & 0xFE00({ident.board_tag_str} App={ident.fw_ver_str}/Core={ident.core_ver_str}/Proto={ident.proto_ver_str}, "
            f"UID={ident.uid32_hex}, {ident.foc_freq_hz}Hz, pp={ident.pole_pairs}, {s_name}, Hash={ident.od_schema_hash_hex}) & {prof_s} OK",
        )

    def _s02_idle_baseline(self) -> tuple[str, str]:
        assert self.snap is not None
        samples: list[bc.Zone0Sample] = []
        for _ in range(5):
            ok, sample, msg = self.mb.read_zone0()
            if not ok or sample is None:
                return "FAIL", f"读域 0 失败: {msg}"
            samples.append(sample)
            time.sleep(0.05)

        last = samples[-1]
        avg_id0 = sum(s.id_pu for s in samples) / len(samples)
        avg_iq0 = sum(s.iq_pu for s in samples) / len(samples)
        errs: list[str] = []
        if last.fault != 0:
            errs.append(f"Fault={mt.decode_fault_bits(last.fault)}")
        if last.state != bc.STATE_READY:
            errs.append(f"State={mt.MAIN_STATE_NAMES.get(last.state, last.state)}")
        if last.quiescent != 1:
            errs.append(f"Quiescent={last.quiescent}")
        if not (0 <= last.elec_ticks <= 65535 and 0 <= last.mech_ticks <= 65535):
            errs.append(f"角度越界 E={last.elec_ticks}, M={last.mech_ticks}")
        if not (0.2 <= last.vbus_pu <= 3.5):
            errs.append(f"Vbus={last.vbus_pu:.3f} PU 超出常规窗 [0.2, 3.5]")
        if abs(avg_id0) > 0.03 or abs(avg_iq0) > 0.03:
            errs.append(f"停机零漂偏大 Id0={avg_id0:+.4f}, Iq0={avg_iq0:+.4f}")
        if self.has_cap(bc.CAP_FEAT_OFFSET_CALIB) and (last.status_flags & bc.STAT_OFFSET_VALID) == 0:
            errs.append("OFFSET_VALID=0")

        temp_txt = ""
        if self.has_temp():
            temps = [s.temp_c for s in samples]
            t_avg = sum(temps) / len(temps)
            t_span = max(temps) - min(temps)
            temp_txt = f", Temp={t_avg:.1f}°C (Δ={t_span:.1f}°C)"
            if not (-10.0 <= t_avg <= 70.0):
                errs.append(f"常温读数异常 {t_avg:.1f}°C")
            if t_span > 2.0:
                errs.append(f"温度抖动过大 {t_span:.1f}°C")
        if errs:
            return "FAIL", "; ".join(errs)

        # S01 已过且 S02 全绿 -> 颁发 GATE_BASE
        if any(r.case_id == "S01_probe_caps" and r.status == "PASS" for r in self.results):
            self.cert.base_ok = True
        return "PASS", f"READY, Quiescent=1, Vbus={last.vbus_pu:.3f} PU, Id={avg_id0:+.3f}, Iq={avg_iq0:+.3f}{temp_txt}"

    def _s03_od_negative(self) -> tuple[str, str]:
        assert self.snap is not None
        checks: list[tuple[str, bool, int | None, int]] = []

        def expect_exc(label: str, ok: bool, exc: int | None, expected: int) -> None:
            checks.append((label, (not ok) and exc == expected, exc, expected))

        # 地址 / 对齐 / 读写权限 / 未激活分支 -> 0x02 (ILLEGAL DATA ADDRESS)
        ok, _, exc, _ = self.mb.read_regs(0x00FE, 2)
        expect_exc("读未映射 0x00FE", ok, exc, 0x02)
        ok, exc, _ = self.mb.write_u16(0x0105, 0)
        expect_exc("写奇数地址 0x0105", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(mt.REG_FAULT_CLR)
        expect_exc("读只写 0x0102", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(mt.REG_SYNC_TOKEN)
        expect_exc("读只写 0x0116", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(mt.REG_SYS_CMD)
        expect_exc("读只写 0x011E", ok, exc, 0x02)
        ok, exc, _ = self.mb.write_u32(mt.REG_FAULT_CODE, 0)
        expect_exc("写只读 0x0000", ok, exc, 0x02)
        ok, exc, _ = self.mb.write_u32(mt.REG_SYS_MAGIC, 0)
        expect_exc("写只读 0xFE00", ok, exc, 0x02)
        if 0x0020 not in self.od_entries:
            ok, _, exc, _ = self.mb.read_u32(0x0020)
            expect_exc("读未映射 0x0020", ok, exc, 0x02)
        if 0x0400 not in self.od_entries:
            ok, _, exc, _ = self.mb.read_u32(0x0400)
            expect_exc("读未映射 0x0400", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(0xFDFE)
        expect_exc("读未映射 0xFDFE", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(mt.REG_POS_MODE)
        expect_exc("读已移除 0x010C", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(mt.REG_POS_BASE)
        expect_exc("读已移除 0x0214", ok, exc, 0x02)
        ok, _, exc, _ = self.mb.read_u32(0x021C)
        expect_exc("读未映射 0x021C", ok, exc, 0x02)

        # 数值越界 / 非法枚举 -> 0x03 (ILLEGAL DATA VALUE)
        ok, exc, _ = self.mb.write_u32(mt.REG_LD_PU, 11 * 65536)
        expect_exc("LD_PU>10 PU", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u32(mt.REG_SPD_TARGET, int(1.5 * 65536))
        expect_exc("SPD_TARGET>1 PU", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u32(mt.REG_UD_SHADOW, int(1.5 * 65536))
        expect_exc("UD_SHADOW>1 PU", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u16(mt.REG_CTRL_MODE, 99)
        expect_exc("CTRL_MODE=99", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u16(mt.REG_STOP_MODE, 2)
        expect_exc("STOP_MODE=2", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u32(mt.REG_SYS_CMD, 0x12345678)
        expect_exc("SYS_CMD 非法魔数", ok, exc, 0x03)

        # 状态门控拒绝 -> 0x06 (SLAVE DEVICE BUSY: 非故障态清故障)
        ok, exc, _ = self.mb.write_u16(mt.REG_FAULT_CLR, 1)
        expect_exc("READY态清故障", ok, exc, 0x06)

        st = self.snap.sensor_type
        d_off = self.od_entries.get(mt.REG_SENSOR_OFFSET)
        d_inv = self.od_entries.get(mt.REG_SENSOR_INVERT)
        d_hall = self.od_entries.get(mt.REG_HALL_CW_SEQ)
        has_inv_reg = d_inv is None or d_inv.role == "sensor_invert"
        has_hall_reg = d_hall is None or d_hall.role == "hall_cw_seq"
        off_writable = (d_off is not None and d_off.writable) if d_off is not None else (st == mt.SENSOR_ABS_RAW)

        if off_writable:
            ok, exc, _ = self.mb.write_u32(mt.REG_SENSOR_OFFSET, 65536)
            expect_exc("SENSOR_OFFSET=65536 越界", ok, exc, 0x03)
        else:
            ok, exc, _ = self.mb.write_u32(mt.REG_SENSOR_OFFSET, 123)
            expect_exc("非可写态禁写 SENSOR_OFFSET", ok, exc, 0x02)

        if st == mt.SENSOR_HALL:
            if has_inv_reg:
                ok, _, exc, _ = self.mb.read_u32(mt.REG_SENSOR_INVERT)
                expect_exc("HALL 禁读 SENSOR_INVERT", ok, exc, 0x02)
                ok, exc, _ = self.mb.write_u16(mt.REG_SENSOR_INVERT, 1)
                expect_exc("HALL 禁写 SENSOR_INVERT", ok, exc, 0x02)
            if has_hall_reg:
                ok, exc, _ = self.mb.write_u32(mt.REG_HALL_CW_SEQ, 0x00462317)
                expect_exc("HALL_CW_SEQ 非法码 7", ok, exc, 0x03)
                ok, exc, _ = self.mb.write_u32(mt.REG_HALL_CW_SEQ, 0x00462311)
                expect_exc("HALL_CW_SEQ 重复码", ok, exc, 0x03)
        elif st in (mt.SENSOR_ABZ, mt.SENSOR_ABS_RAW):
            if has_inv_reg:
                ok, exc, _ = self.mb.write_u16(mt.REG_SENSOR_INVERT, 2)
                expect_exc("SENSOR_INVERT=2 越界", ok, exc, 0x03)
            if has_hall_reg:
                ok, _, exc, _ = self.mb.read_u32(mt.REG_HALL_CW_SEQ)
                expect_exc("非 HALL 禁读 HALL_CW_SEQ", ok, exc, 0x02)
        else:
            if has_inv_reg:
                ok, _, exc, _ = self.mb.read_u32(mt.REG_SENSOR_INVERT)
                expect_exc("NONE 禁读 SENSOR_INVERT", ok, exc, 0x02)
            if has_hall_reg:
                ok, _, exc, _ = self.mb.read_u32(mt.REG_HALL_CW_SEQ)
                expect_exc("NONE 禁读 HALL_CW_SEQ", ok, exc, 0x02)

        failed = [f"{name}(got={exc}, exp=0x{exp:02X})" for name, passed, exc, exp in checks if not passed]
        if failed:
            return "FAIL", "异常码不符: " + ", ".join(failed)
        return "PASS", f"全部 {len(checks)} 项负向请求均按细粒度异常码拒绝 (0x02/0x03/0x06)"

    def _s04_reg_branch_and_step(self) -> tuple[str, str]:
        assert self.snap is not None
        ok_pi, _, exc_pi, _ = self.mb.read_u32(mt.REG_SPD_PI_KP)
        ok_lsef, _, exc_lsef, _ = self.mb.read_u32(mt.REG_SPD_LSEF_KP)
        if ok_pi and ok_lsef:
            return "FAIL", "速度环 PI (0x0300) 与 LSEF (0x030C) 同时可读，分支守卫异常"
        if not ok_pi and not ok_lsef:
            return "FAIL", f"速度环 PI(exc={exc_pi}) 与 LSEF(exc={exc_lsef}) 均不可读"
        branch = "PI" if ok_pi else "LSEF"
        inactive_exc = exc_lsef if ok_pi else exc_pi
        if inactive_exc != 0x02:
            return "FAIL", f"未激活速度环分支未返回 0x02 (实际: {inactive_exc})"

        for addr, max_val, max_step in PI_GAIN_STEP_RULES:
            if addr not in self.snap.domain3:
                continue
            cur = mt.u32_to_s32(self.snap.domain3[addr])
            jump = max_step + (5 * 65536)
            probe = cur + jump if (cur + jump <= max_val) else cur - jump
            if probe < 0 or probe > max_val:
                continue
            self.dirty_regs.add(addr)
            ok_wr, exc_wr, msg_wr = self.mb.write_u32(addr, probe)
            if ok_wr:
                self.mb.write_u32(addr, cur)
                return "FAIL", f"0x{addr:04X} 超步长写入未被拒绝 (probe={probe})"
            self.dirty_regs.discard(addr)
            if exc_wr != 0x03:
                return "FAIL", f"0x{addr:04X} 超步长未返回 0x03 (实际: {msg_wr})"
            return "PASS", f"速度环分支={branch} (互斥返回 0x02), 0x{addr:04X} 超步长写入返回 0x03"

        return "PASS", f"速度环分支={branch} (互斥返回 0x02), 无带步长限制的激活 PI 增益可探"

    def _s05_param_rw_quiescent(self) -> tuple[str, str]:
        assert self.snap is not None
        edits: list[tuple[int, int, int, bool]] = []
        if mt.REG_LD_PU in self.snap.domain2:
            orig = self.snap.domain2[mt.REG_LD_PU]
            test = orig + 100 if orig + 100 <= 10 * 65536 else orig - 100
            edits.append((mt.REG_LD_PU, orig, test, False))
        for gain_addr in (mt.REG_SPD_LSEF_KP, mt.REG_SPD_PI_KP, mt.REG_IQ_PI_KP):
            if gain_addr in self.snap.domain3:
                orig = self.snap.domain3[gain_addr]
                test = orig + 10 if orig + 10 <= PI_MAX_VAL_Q16 else orig - 10
                edits.append((gain_addr, orig, test, False))
                break

        st = self.snap.sensor_type
        d_inv = self.od_entries.get(mt.REG_SENSOR_INVERT)
        d_hall = self.od_entries.get(mt.REG_HALL_CW_SEQ)
        d_off = self.od_entries.get(mt.REG_SENSOR_OFFSET)
        if st == mt.SENSOR_HALL and mt.REG_HALL_CW_SEQ in self.snap.domain2 and (d_hall is None or d_hall.role == "hall_cw_seq"):
            orig = self.snap.domain2[mt.REG_HALL_CW_SEQ]
            seq = mt.unpack_hall_seq(orig)
            if seq is not None:
                edits.append((mt.REG_HALL_CW_SEQ, orig, mt.pack_hall_seq(seq[1:] + seq[:1]), True))
        elif st in (mt.SENSOR_ABZ, mt.SENSOR_ABS_RAW):
            if mt.REG_SENSOR_OFFSET in self.snap.domain2 and ((d_off is not None and d_off.writable) or st == mt.SENSOR_ABS_RAW):
                orig = self.snap.domain2[mt.REG_SENSOR_OFFSET]
                test = 123 if orig != 123 else 234
                edits.append((mt.REG_SENSOR_OFFSET, orig, test, True))
            if mt.REG_SENSOR_INVERT in self.snap.domain2 and (d_inv is None or d_inv.role == "sensor_invert"):
                orig = self.snap.domain2[mt.REG_SENSOR_INVERT]
                edits.append((mt.REG_SENSOR_INVERT, orig, orig ^ 1, True))

        touched_sensor = False
        try:
            for addr, orig, test, is_sensor in edits:
                self.dirty_regs.add(addr)
                if is_sensor:
                    touched_sensor = True
                ok_w, _, msg_w = self.mb.write_u32(addr, test)
                if not ok_w:
                    return "FAIL", f"写 0x{addr:04X}={test} 失败: {msg_w}"
                ok_r, got, _, msg_r = self.mb.read_u32(addr)
                if not ok_r or got != (test & 0xFFFFFFFF):
                    return "FAIL", f"回读 0x{addr:04X} 不符: 期望 {test}, 实际 {got} ({msg_r})"
                if not is_sensor:
                    ok_q, q_val, _, _ = self.mb.read_u32(mt.REG_QUIESCENT)
                    if not ok_q or q_val != 1:
                        return "FAIL", f"修改非传感参数 0x{addr:04X} 后 QUIESCENT 变为 {q_val}"
        finally:
            for addr, orig, _, _ in edits:
                ok_bw, _, _ = self.mb.write_u32(addr, orig)
                if ok_bw:
                    self.dirty_regs.discard(addr)
            if touched_sensor:
                self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)

        for addr, orig, _, _ in edits:
            ok_r, got, _, _ = self.mb.read_u32(addr)
            if not ok_r or got != (orig & 0xFFFFFFFF):
                self.dirty_regs.add(addr)
                return "FAIL", f"还原 0x{addr:04X} 校验失败: 期望 {orig}, 实际 {got}"
        return "PASS", f"读写回环与还原通过 ({len(edits)} 项)，非传感改参保持 QUIESCENT=1"

    def _s06_shadow_sync(self) -> tuple[str, str]:
        vals = (
            (mt.REG_ID_SHADOW, 1000),
            (mt.REG_IQ_SHADOW, 2000),
            (mt.REG_UD_SHADOW, 3000),
            (mt.REG_UQ_SHADOW, 4000),
        )
        try:
            for addr, val in vals:
                ok, _, msg = self.mb.write_u32(addr, val)
                if not ok:
                    return "FAIL", f"写影子 0x{addr:04X} 失败: {msg}"
                ok_r, got, _, _ = self.mb.read_u32(addr)
                if not ok_r or got != val:
                    return "FAIL", f"回读影子 0x{addr:04X} 不符: 期望 {val}, 实际 {got}"
            ok0, _, msg0 = self.mb.write_u16(mt.REG_SYNC_TOKEN, 0)
            if not ok0:
                return "FAIL", f"SYNC_TOKEN=0 无操作写失败: {msg0}"
            ok2, exc2, _ = self.mb.write_u16(mt.REG_SYNC_TOKEN, 2)
            if ok2 or exc2 != 0x03:
                return "FAIL", f"SYNC_TOKEN=2 未返回 0x03 (ok={ok2}, exc={exc2})"
            ok1, _, msg1 = self.mb.write_u16(mt.REG_SYNC_TOKEN, 1)
            if not ok1:
                return "FAIL", f"SYNC_TOKEN=1 提交失败: {msg1}"
        finally:
            self.mb.write_vectors(0.0, 0.0, 0.0, 0.0)
        return "PASS", "Idq/Udq 影子暂存、SYNC_TOKEN=0 无操作与 =1 提交均通过，已清零"

    def _s07_mode_and_stop_mode(self) -> tuple[str, str]:
        assert self.snap is not None
        checked_ok = 0
        checked_deny = 0
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        try:
            for mode in range(7):
                allowed = self.has_mode(mode)
                ok, exc, msg = self.mb.write_u16(mt.REG_CTRL_MODE, mode)
                if allowed:
                    if not ok:
                        return "FAIL", f"允许模式 {mode} 切入失败: {msg}"
                    checked_ok += 1
                else:
                    if ok or exc != 0x02:
                        return "FAIL", f"未支持模式 {mode} 未返回 0x02 (ok={ok}, exc={exc})"
                    checked_deny += 1
        finally:
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        stop_note = ""
        if self.snap.stop_mode is not None:
            self.dirty_regs.add(mt.REG_STOP_MODE)
            try:
                ok_f, _, msg_f = self.mb.write_u16(mt.REG_STOP_MODE, 0)
                if not ok_f:
                    return "FAIL", f"切 STOP_MODE=FREE 失败: {msg_f}"
                time.sleep(0.08)
                ok_sf, sf_f, _, _ = self.mb.read_u32(mt.REG_STATUS_FLAGS)
                if not ok_sf or sf_f is None or (sf_f & bc.STAT_BRAKE_ACTIVE) != 0:
                    return "FAIL", f"FREE 下 BRAKE_ACTIVE 未清零 (STATUS=0x{(sf_f or 0):08X})"

                ok_b, exc_b, msg_b = self.mb.write_u16(mt.REG_STOP_MODE, 1)
                if self.has_cap(bc.CAP_HW_BRAKE):
                    if not ok_b:
                        return "FAIL", f"切 STOP_MODE=BRAKE 失败: {msg_b}"
                    time.sleep(0.08)
                    ok_sb, sf_b, _, _ = self.mb.read_u32(mt.REG_STATUS_FLAGS)
                    if not ok_sb or sf_b is None or (sf_b & bc.STAT_BRAKE_ACTIVE) == 0:
                        return "FAIL", f"BRAKE 下 BRAKE_ACTIVE 未置位 (STATUS=0x{(sf_b or 0):08X})"
                    stop_note = ", FREE/BRAKE 状态位一致"
                else:
                    if ok_b or exc_b != 0x02:
                        return "FAIL", f"无刹车能力时 BRAKE 未返回 0x02 (exc={exc_b})"
                    stop_note = ", FREE 通过 / BRAKE 已拒绝"
            finally:
                if self.mb.write_u16(mt.REG_STOP_MODE, self.snap.stop_mode)[0]:
                    self.dirty_regs.discard(mt.REG_STOP_MODE)

        return "PASS", f"模式允许={checked_ok} / 拒绝={checked_deny}{stop_note}"

    def _s08_fault_clr_and_telem(self) -> tuple[str, str]:
        assert self.snap is not None
        ok1, exc1, _ = self.mb.write_u16(mt.REG_FAULT_CLR, 1)
        if ok1 or exc1 != 0x06:
            return "FAIL", f"READY 态 FAULT_CLR=1 未返回 0x06 (ok={ok1}, exc={exc1})"
        ok0, exc0, _ = self.mb.write_u16(mt.REG_FAULT_CLR, 0)
        if ok0 or exc0 != 0x03:
            return "FAIL", f"FAULT_CLR=0 未返回 0x03 (ok={ok0}, exc={exc0})"

        if self.snap.telem_group is None:
            return "PASS", "FAULT_CLR 门控正常 (0x06/0x03)；0x0106 未挂载（无探针发行版）"
        self.dirty_regs.add(mt.REG_TELEM_GROUP)
        try:
            for g in (0, 5):
                ok_w, _, msg_w = self.mb.write_u16(mt.REG_TELEM_GROUP, g)
                ok_r, got, _, _ = self.mb.read_u32(mt.REG_TELEM_GROUP)
                if not ok_w or not ok_r or got != g:
                    return "FAIL", f"TELEM_GROUP={g} 读写失败 (got={got}, {msg_w})"
            ok_bad, exc_bad, _ = self.mb.write_u16(mt.REG_TELEM_GROUP, 99)
            if ok_bad or exc_bad != 0x03:
                return "FAIL", f"TELEM_GROUP=99 未返回 0x03 (ok={ok_bad}, exc={exc_bad})"
        finally:
            if self.mb.write_u16(mt.REG_TELEM_GROUP, self.snap.telem_group)[0]:
                self.dirty_regs.discard(mt.REG_TELEM_GROUP)
        return "PASS", "FAULT_CLR 门控与 0x0106 遥测组切换/越界检查通过"

    def _s09_protocol_lock(self) -> tuple[str, str]:
        assert self.snap is not None
        self.lock_touched = True
        try:
            ok_lk, _, msg_lk = self.mb.write_u16(mt.REG_LOCK_CTRL, 1)
            if not ok_lk:
                return "FAIL", f"写入 LOCK 失败: {msg_lk}"
            ok_rd, _, _, msg_rd = self.mb.read_u32(mt.REG_MAIN_STATE)
            if not ok_rd:
                return "FAIL", f"LOCK 态读被拦截: {msg_rd}"
            ok_wr, exc_wr, _ = self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)
            if ok_wr or exc_wr != 0x04:
                return "FAIL", f"LOCK 态写未返回 0x04 (ok={ok_wr}, exc={exc_wr})"
        finally:
            ok_un, _, msg_un = self.mb.write_u16(mt.REG_LOCK_CTRL, 0)
            if ok_un:
                self.lock_touched = False
        if self.lock_touched:
            return "FAIL", f"UNLOCK 失败: {msg_un}"
        ok_after, _, msg_after = self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)
        if not ok_after:
            return "FAIL", f"UNLOCK 后写入仍失败: {msg_after}"
        return "PASS", "LOCK 读放行 / 写返回 0x04 / UNLOCK 恢复正常"

    def _s10_comm_burst(self) -> tuple[str, str]:
        assert self.snap is not None
        total = 200
        rtts_ms: list[float] = []
        for i in range(total):
            t0 = time.monotonic()
            rem = i % 4
            if rem == 0:
                ok, regs, _, msg = self.mb.read_regs(mt.REG_FAULT_CODE, 28)
                if not ok or regs is None:
                    return "FAIL", f"第 {i + 1} 帧批量读失败: {msg}"
                fault = mt.regs_to_u32(regs[0], regs[1])
                if (fault & ~mt.VALID_FAULT_MASK) != 0:
                    return "FAIL", f"第 {i + 1} 帧 Fault 掩码非法: 0x{fault:08X}"
            elif rem == 1:
                ok, val, _, msg = self.mb.read_u32(mt.REG_MAIN_STATE)
                if not ok or val is None or not (0 <= val <= 7):
                    return "FAIL", f"第 {i + 1} 帧状态读异常: val={val} ({msg})"
            elif rem == 2:
                ok, _, msg = self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)
                if not ok:
                    return "FAIL", f"第 {i + 1} 帧 FC=06 写回环失败: {msg}"
            else:
                ok, _, msg = self.mb.write_u32(mt.REG_CTRL_MODE, self.snap.ctrl_mode)
                if not ok:
                    return "FAIL", f"第 {i + 1} 帧 FC=10 写回环失败: {msg}"
            rtts_ms.append((time.monotonic() - t0) * 1000.0)
        avg_ms = sum(rtts_ms) / len(rtts_ms)
        max_ms = max(rtts_ms)
        return "PASS", f"{total}/{total} 帧成功 (avg={avg_ms:.1f} ms, max={max_ms:.1f} ms)"

    # --------------------------------------------------------
    # L1: passive（无发波人工物理激励）
    # --------------------------------------------------------
    def _p01_manual_rotor(self) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_cap(bc.CAP_FBK_ANGLE):
            return "SKIP", "当前配置无位置传感器 (FBK_ANGLE=0)"
        choice = self.prompt_gate(
            "手盘转子与位置传感器检查",
            [
                "脚本将临时切换至 STOP_MODE=FREE（如支持），不输出 PWM。",
                "开始后请在 15 s 内手动顺时针、再逆时针各缓慢转动转子约一圈。",
                "转完后可按 空格 / 回车 提前结算。",
            ],
        )
        if choice == "skip":
            return "SKIP", "用户跳过"

        switched_mode = False
        if self.snap.ctrl_mode in (5, 6) and self.has_mode(4):
            self.dirty_regs.add(mt.REG_CTRL_MODE)
            if self.mb.write_u16(mt.REG_CTRL_MODE, 4)[0]:
                switched_mode = True
                time.sleep(0.02)

        if self.snap.stop_mode is not None:
            self.dirty_regs.add(mt.REG_STOP_MODE)
            self.mb.write_u16(mt.REG_STOP_MODE, 0)
            time.sleep(0.06)

        elec_travel = 0
        mech_travel = 0
        min_spd = 0.0
        max_spd = 0.0
        prev: bc.Zone0Sample | None = None
        fault_seen = 0
        try:
            t0 = time.monotonic()
            if self.ui is not None:
                self.ui.on_passive_monitor(True, "手盘转子监测中（最长 15 s）— 转满正反后可点「✓ 结束当前监测」")

            def _spin_loop(kw: bc.KeyWatcher | None) -> None:
                nonlocal elec_travel, mech_travel, min_spd, max_spd, prev, fault_seen
                while time.monotonic() - t0 < 15.0:
                    if self.ui is not None:
                        if self.ui.check_abort() is not None or self.ui.consume_early_done():
                            break
                    elif kw is not None and kw.check_estop() is not None:
                        break
                    ok, s, _ = self.mb.read_zone0()
                    if not ok or s is None:
                        time.sleep(0.05)
                        continue
                    if s.fault != 0:
                        fault_seen = s.fault
                        break
                    if prev is not None:
                        elec_travel += abs(bc.wrap_delta_u16(s.elec_ticks, prev.elec_ticks))
                        mech_travel += abs(bc.wrap_delta_u16(s.mech_ticks, prev.mech_ticks))
                    prev = s
                    min_spd = min(min_spd, s.spd_pu)
                    max_spd = max(max_spd, s.spd_pu)
                    tail = "" if self.ui is not None else "  [空格/回车结束]"
                    self._emit_live_line(
                        f"E={s.elec_ticks:5d} (累计={elec_travel/65536.0:.2f} 电圈) "
                        f"M={s.mech_ticks:5d} (累计={mech_travel/65536.0:.2f} 机圈) "
                        f"Spd={s.spd_pu:+.3f} Pos={s.pos_fbk}{tail}"
                    )
                    time.sleep(0.04)

            if self.ui is not None:
                _spin_loop(None)
                self.ui.on_live_status("")
            else:
                with bc.KeyWatcher() as kw:
                    kw.drain()
                    _spin_loop(kw)
                print()
        finally:
            if self.ui is not None:
                self.ui.on_passive_monitor(False)
            if self.snap.stop_mode is not None:
                if self.mb.write_u16(mt.REG_STOP_MODE, self.snap.stop_mode)[0]:
                    self.dirty_regs.discard(mt.REG_STOP_MODE)
            if switched_mode:
                if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                    self.dirty_regs.discard(mt.REG_CTRL_MODE)

        if fault_seen != 0:
            return "FAIL", f"手盘期间触发故障 {mt.decode_fault_bits(fault_seen)}"
        if elec_travel < 32768:
            return "FAIL", f"电角度累计变化不足 ({elec_travel} ticks)"
        if self.has_cap(bc.CAP_FBK_SPD_DIRECT) and not (max_spd > 0.005 and min_spd < -0.005):
            return "FAIL", f"未同时观测到正负速度 (min={min_spd:+.3f}, max={max_spd:+.3f} PU)"
        return "PASS", f"电角累计 {elec_travel/65536.0:.2f} 圈, 机角累计 {mech_travel/65536.0:.2f} 圈, Spd∈[{min_spd:+.3f}, {max_spd:+.3f}] PU"

    def _p02_ntc_warmup(self) -> tuple[str, str]:
        if not self.has_temp():
            return "SKIP", "目标不支持 NTC 温度遥测"
        ok0, s0, msg0 = self.mb.read_zone0()
        if not ok0 or s0 is None:
            return "FAIL", f"读取初始温度失败: {msg0}"
        base_c = s0.temp_c
        target_delta = 1.5
        choice = self.prompt_gate(
            "NTC 升温单调性检查",
            [
                f"当前温度: {base_c:.1f} °C（目标上升 >= {target_delta:.1f} °C，即 >= {base_c + target_delta:.1f} °C）。",
                "请用手指按压板载 NTC，最长等待 25 s；达成目标自动结束，也可提前结束。",
            ],
        )
        if choice == "skip":
            return "SKIP", "用户跳过"

        min_c = base_c
        max_c = base_c
        t0 = time.monotonic()
        fault_res: tuple[str, str] | None = None
        try:
            if self.ui is not None:
                self.ui.on_passive_monitor(True, f"NTC 升温监测中（目标 >= {base_c + target_delta:.1f} °C）")

            def _ntc_loop(kw: bc.KeyWatcher | None) -> None:
                nonlocal min_c, max_c, fault_res
                while time.monotonic() - t0 < 25.0:
                    if self.ui is not None:
                        if self.ui.check_abort() is not None or self.ui.consume_early_done():
                            break
                    elif kw is not None and kw.check_estop() is not None:
                        break
                    ok, s, _ = self.mb.read_zone0()
                    if not ok or s is None:
                        time.sleep(0.1)
                        continue
                    if s.fault != 0:
                        fault_res = ("FAIL", f"监测期间触发故障 {mt.decode_fault_bits(s.fault)}")
                        break
                    min_c = min(min_c, s.temp_c)
                    max_c = max(max_c, s.temp_c)
                    tail = "" if self.ui is not None else "  [空格/回车结束]"
                    self._emit_live_line(
                        f"当前={s.temp_c:.1f} °C  基线={base_c:.1f} °C  Δ={s.temp_c - base_c:+.1f} °C  "
                        f"(峰值 {max_c:.1f} °C){tail}"
                    )
                    if s.temp_c - base_c >= target_delta:
                        break
                    time.sleep(0.2)

            if self.ui is not None:
                _ntc_loop(None)
                self.ui.on_live_status("")
            else:
                with bc.KeyWatcher() as kw:
                    kw.drain()
                    _ntc_loop(kw)
                print()
        finally:
            if self.ui is not None:
                self.ui.on_passive_monitor(False)

        if fault_res is not None:
            return fault_res

        if max_c - base_c < target_delta:
            hint = "（温度反而明显下降，疑似上下拉极性反接）" if (base_c - min_c) >= target_delta else ""
            return "FAIL", f"温升不足: {base_c:.1f} -> 峰值 {max_c:.1f} °C, 最低 {min_c:.1f} °C{hint}"
        return "PASS", f"温度由 {base_c:.1f} °C 上升至 {max_c:.1f} °C (Δ=+{max_c - base_c:.1f} °C)"

    def _p03_brake_feel(self) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_cap(bc.CAP_HW_BRAKE) or self.snap.stop_mode is None:
            return "SKIP", "目标不支持主动电子刹车 (HW_BRAKE=0)"
        choice = self.prompt_gate(
            "FREE 与 BRAKE 停机阻尼手感对比",
            ["脚本将依次切至 FREE 与 BRAKE，请轻转转子核对手感差异（无持续驱动转矩）。"],
        )
        if choice == "skip":
            return "SKIP", "用户跳过"

        self.dirty_regs.add(mt.REG_STOP_MODE)
        try:
            self.mb.write_u16(mt.REG_STOP_MODE, 0)
            time.sleep(0.08)
            step1 = self._ask_choice(
                "FREE / BRAKE 手感对比 [1/2]",
                ["已切 FREE (自由滑行)，请用手轻转转子感受当前阻尼，然后切换至 BRAKE。"],
                [("", "▶ 切换至 BRAKE"), ("q", "✕ 中止")],
                "  [1/2] 已切 FREE (滑行)，请轻转转子后按 Enter 切 BRAKE: ",
            )
            if step1 in ("q", "quit"):
                raise bc.UserQuitError()
            self.mb.write_u16(mt.REG_STOP_MODE, 1)
            time.sleep(0.08)
            ok_s, sf, _, _ = self.mb.read_u32(mt.REG_STATUS_FLAGS)
            if not ok_s or sf is None or (sf & bc.STAT_BRAKE_ACTIVE) == 0:
                return "FAIL", f"BRAKE_ACTIVE 未置位 (STATUS=0x{(sf or 0):08X})"
            ans = self._ask_choice(
                "FREE / BRAKE 手感对比 [2/2]",
                ["已切 BRAKE (BRAKE_ACTIVE=1)，请再次轻转转子：是否感到明显阻尼增大？"],
                [("y", "✓ 阻尼明显增大"), ("n", "✖ 无明显变化")],
                "  [2/2] 已切 BRAKE (BRAKE_ACTIVE=1)，是否感到明显阻尼增大 [y/n]: ",
            )
            return ("PASS", "FREE/BRAKE 手感与状态位均正常") if ans == "y" else ("FAIL", "用户反馈阻尼无明显变化")
        finally:
            if self.mb.write_u16(mt.REG_STOP_MODE, self.snap.stop_mode)[0]:
                self.dirty_regs.discard(mt.REG_STOP_MODE)

    # --------------------------------------------------------
    # L2: nvm（双槽持久化闭环，冷重启带双向 SDO 探活）
    # --------------------------------------------------------
    def _nvm_targets(self) -> list[tuple[int, int, int, int]]:
        assert self.snap is not None
        items: list[tuple[int, int, int, int]] = []
        if mt.REG_LD_PU in self.snap.domain2:
            o = self.snap.domain2[mt.REG_LD_PU]
            step = 100 if o + 200 <= 10 * 65536 else -100
            items.append((mt.REG_LD_PU, o, o + step, o + 2 * step))
        if mt.REG_IQ_PI_KP in self.snap.domain3:
            o = self.snap.domain3[mt.REG_IQ_PI_KP]
            v1 = o + 20 if o + 20 <= PI_MAX_VAL_Q16 else o - 20
            items.append((mt.REG_IQ_PI_KP, o, v1, v1))
        for addr in (mt.REG_SPD_LSEF_KP, mt.REG_SPD_PI_KP):
            if addr in self.snap.domain3:
                o = self.snap.domain3[addr]
                v1 = o + 10 if o + 10 <= PI_MAX_VAL_Q16 else o - 10
                items.append((addr, o, v1, v1))
                break
        if self.snap.sensor_type == mt.SENSOR_ABS_RAW and mt.REG_SENSOR_OFFSET in self.snap.domain2:
            o = self.snap.domain2[mt.REG_SENSOR_OFFSET]
            v1 = 123 if o != 123 else 234
            items.append((mt.REG_SENSOR_OFFSET, o, v1, v1))
        return items

    def _verify_reg_values(self, pairs: list[tuple[int, int]]) -> tuple[bool, str]:
        mismatches: list[str] = []
        for addr, expected in pairs:
            ok, got, _, msg = self.mb.read_u32(addr)
            if not ok or got != (expected & 0xFFFFFFFF):
                mismatches.append(f"0x{addr:04X}:期望 {expected}, 实际 {got} ({msg})")
        if mismatches:
            return False, "; ".join(mismatches)
        return True, ""

    def run_nvm_group(self) -> None:
        assert self.snap is not None
        items = self._nvm_targets()
        if not items:
            self.record_direct("N00_nvm_setup", "nvm", "NVM 目标选参", "SKIP", "无可读写域 2/3 参数")
            return
        choice = self.prompt_gate(
            "NVM 双槽持久化闭环测试",
            [
                "触发方式: Modbus SYS_CMD (0x011E) 自动存盘与软复位（单口自闭环）",
                f"将临时改写 {len(items)} 项参数: " + ", ".join(f"0x{a:04X}" for a, _, _, _ in items),
                "全程不启动电机；末尾自动写回入口默认值并再次固化校验。",
            ],
        )
        if choice == "skip":
            self.record_direct("N01_nvm_suite", "nvm", "NVM 持久化闭环", "SKIP", "用户跳过")
            return

        if self.snap.telem_group is not None:
            self.dirty_regs.add(mt.REG_TELEM_GROUP)
            self.mb.write_u16(mt.REG_TELEM_GROUP, 0)

        saved_v1 = False

        def n01() -> tuple[str, str]:
            nonlocal saved_v1
            touched_sensor = False
            for addr, _, v1, _ in items:
                self.dirty_regs.add(addr)
                ok, _, msg = self.mb.write_u32(addr, v1)
                if not ok:
                    return "FAIL", f"写 0x{addr:04X}={v1} 失败: {msg}"
                if addr in bc.SENSOR_MUTATING_REGS:
                    touched_sensor = True
                else:
                    ok_q, q, _, _ = self.mb.read_u32(mt.REG_QUIESCENT)
                    if not ok_q or q != 1:
                        return "FAIL", f"写非传感参数 0x{addr:04X} 后 QUIESCENT={q}"
            if touched_sensor:
                ok_q, _ = self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)
                if not ok_q:
                    return "FAIL", "修改传感参数后 1.0 s 内未恢复 READY/QUIESCENT"
            self.nvm_flash_dirty = True
            ok_s, det_s = self._trigger_nvm_save()
            if not ok_s:
                return "FAIL", det_s
            ok_r, det_r = self._trigger_soft_reset()
            if not ok_r:
                return "FAIL", det_r
            if self.snap is not None and self.snap.telem_group is not None:
                self.mb.write_u16(mt.REG_TELEM_GROUP, 0)
            ok_v, det_v = self._verify_reg_values([(a, v1) for a, _, v1, _ in items])
            if not ok_v:
                return "FAIL", f"软复位回读不一致: {det_v}"
            saved_v1 = True
            return "PASS", f"{det_s}; Restore={det_r}; {len(items)} 项一致"

        def n02() -> tuple[str, str]:
            if not saved_v1:
                return "SKIP", "前置 N01 未通过"
            dbg_disc_before = self.dbg.disconnect_count if self.dbg is not None else 0
            mb_disc_before = self.mb.disconnect_count
            c = self.prompt_gate(
                "NVM 完全断电重启验证",
                [
                    "请彻底断开母线与 USB/调试器供电 2~3 s 后重新上电。",
                    "等待板卡重新进入待机状态后再按 Enter 执行回读。",
                ],
            )
            if c == "skip":
                return "SKIP", "用户跳过冷断电重启"
            ok_rdy, det_rdy = self._wait_device_reboot(
                expect_boot_log=False,
                dbg_mark=0,
                dbg_disc_before=dbg_disc_before,
                mb_disc_before=mb_disc_before,
                timeout_s=8.0,
            )
            if not ok_rdy:
                return "FAIL", f"上电后未能恢复会话 ({det_rdy})"
            if self.snap is not None and self.snap.telem_group is not None:
                self.mb.write_u16(mt.REG_TELEM_GROUP, 0)
            ok_v, det_v = self._verify_reg_values([(a, v1) for a, _, v1, _ in items])
            if not ok_v:
                return "FAIL", f"断电回读不一致: {det_v}"
            return "PASS", f"冷重启后 {len(items)} 项参数完全一致 ({det_rdy})"

        def n03() -> tuple[str, str]:
            if not saved_v1:
                return "SKIP", "前置 N01 未通过"
            addr0, _, _, v2 = items[0]
            ok_w, _, msg_w = self.mb.write_u32(addr0, v2)
            if not ok_w:
                return "FAIL", f"二次改写 0x{addr0:04X}={v2} 失败: {msg_w}"
            ok_s, det_s = self._trigger_nvm_save()
            if not ok_s:
                return "FAIL", det_s
            ok_imm, _, _, msg_imm = self.mb.read_u32(addr0)
            if not ok_imm:
                return "FAIL", f"Save OK 后 Modbus 首帧读取失败: {msg_imm}"
            ok_r, det_r = self._trigger_soft_reset()
            if not ok_r:
                return "FAIL", det_r
            if self.snap is not None and self.snap.telem_group is not None:
                self.mb.write_u16(mt.REG_TELEM_GROUP, 0)
            ok_v, det_v = self._verify_reg_values([(a, v2_i) for a, _, _, v2_i in items])
            if not ok_v:
                return "FAIL", f"二次覆盖回读不一致: {det_v}"
            return "PASS", f"双槽覆盖与擦写后串口首帧恢复通过 ({det_s}; Restore={det_r})"

        def n04() -> tuple[str, str]:
            touched_sensor = False
            for addr, orig, _, _ in items:
                ok_w, _, msg_w = self.mb.write_u32(addr, orig)
                if not ok_w:
                    return "FAIL", f"写回默认 0x{addr:04X}={orig} 失败: {msg_w}"
                if addr in bc.SENSOR_MUTATING_REGS:
                    touched_sensor = True
            if touched_sensor:
                ok_q, _ = self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)
                if not ok_q:
                    return "FAIL", "还原传感参数后 1.0 s 内未恢复 READY/QUIESCENT"
            ok_s, det_s = self._trigger_nvm_save()
            if not ok_s:
                return "FAIL", f"保存默认值失败: {det_s}"
            self.nvm_flash_dirty = False
            ok_r, det_r = self._trigger_soft_reset()
            if not ok_r:
                return "FAIL", det_r
            ok_v, det_v = self._verify_reg_values([(a, orig) for a, orig, _, _ in items])
            if not ok_v:
                return "FAIL", f"默认值还原核对失败: {det_v}"
            for addr, _, _, _ in items:
                self.dirty_regs.discard(addr)
            if self.snap is not None and self.snap.telem_group is not None:
                if self.mb.write_u16(mt.REG_TELEM_GROUP, self.snap.telem_group)[0]:
                    self.dirty_regs.discard(mt.REG_TELEM_GROUP)
            return "PASS", f"入口默认值已写回并固化核对完成 ({det_s}; Restore={det_r})"

        self.run_case("N01_save_soft_reset", "nvm", "NVM 首次改参保存与软复位回读", n01)
        self.run_case("N02_power_cycle", "nvm", "NVM 完全断电重启回读与双向探活", n02)
        self.run_case("N03_pingpong_recovery", "nvm", "NVM 二次覆盖与擦写后串口恢复", n03)
        self.run_case("N04_restore_defaults", "nvm", "NVM 还原默认值并固化校验", n04)

    # --------------------------------------------------------
    # L3 公共发波原语: LOCK_AXIS(0°), OPEN_VF 拖转, VOLTAGE ±Uq 对称核验
    # --------------------------------------------------------
    def _o01_lock_polarity(self) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_cap(bc.CAP_HW_PHASE_CUR) or not self.has_mode(6):
            return "SKIP", "固件不支持相电流采样或 LOCK_AXIS 模式"

        u0 = abs(float(self.args.u_open))
        while True:
            choice = self.prompt_gate(
                "LOCK_AXIS 三矢量电流采样极性核验",
                [
                    "模式: LOCK_AXIS (6)，依次施加 3 组静态电压矢量，每组保持 0.85 s：",
                    f"  V1: Ud=+{u0:.3f}, Uq=0.000 PU  |  V2: Ud=0.000, Uq=+{u0:.3f} PU  |  V3: Ud=-{u0:.3f}, Uq=0.000 PU",
                    f"软护栏: |Id|,|Iq| <= {self.args.iq_guard:.2f} PU；转子会随矢量轻微对齐至 0°/90°/180° 电角。",
                ],
                is_motion=True,
            )
            if choice == "skip":
                return "SKIP", "用户跳过"

            ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
            if not ok_rdy:
                return "FAIL", msg_rdy

            vectors = (
                ("V1 (+Ud, 0)", +u0, 0.0),
                ("V2 (0, +Uq)", 0.0, +u0),
                ("V3 (-Ud, 0)", -u0, 0.0),
            )
            measured: list[tuple[float, float]] = []
            outcome = "OK"
            reason = ""
            self.dirty_regs.add(mt.REG_CTRL_MODE)
            try:
                ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 6)
                if not ok_m:
                    return "FAIL", f"切至 LOCK_AXIS 失败: {msg_m}"
                ok_v0, msg_v0 = self.mb.write_vectors(0.0, 0.0, +u0, 0.0)
                if not ok_v0:
                    return "FAIL", msg_v0
                ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
                if not ok_en:
                    return "FAIL", f"使能 LOCK_AXIS 失败: {msg_en}"
                self.motor_commanded = True

                for label, ud_cmd, uq_cmd in vectors:
                    print(f"  -> 施加 {label}: Ud={ud_cmd:+.3f}, Uq={uq_cmd:+.3f} PU ...")
                    ok_v, msg_v = self.mb.write_vectors(0.0, 0.0, ud_cmd, uq_cmd)
                    if not ok_v:
                        outcome = "FAIL"
                        reason = msg_v
                        break
                    outcome, samples, reason = self.run_energized_window(0.85, max_abs_cur=self.args.iq_guard)
                    if outcome != "OK":
                        break
                    tail = samples[len(samples) // 2 :] if len(samples) >= 4 else samples
                    if not tail:
                        outcome = "FAIL"
                        reason = f"{label} 未采到有效电流样本"
                        break
                    avg_id = sum(s.id_pu for s in tail) / len(tail)
                    avg_iq = sum(s.iq_pu for s in tail) / len(tail)
                    measured.append((avg_id, avg_iq))
                    print(f"     稳态均值: Id={avg_id:+.4f} PU, Iq={avg_iq:+.4f} PU (n={len(tail)})")
            finally:
                self.emergency_stop(reason if outcome != "OK" else "")
                if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                    self.dirty_regs.discard(mt.REG_CTRL_MODE)

            if outcome == "ESTOP":
                return "ABORT", reason
            if outcome != "OK" or len(measured) != 3:
                return "FAIL", reason or "三矢量测量不完整"

            diag = bd.diagnose_current_polarity(measured[0], measured[1], measured[2])
            print(f"\n  [诊断] {diag.summary}")
            print(f"  [建议] {diag.recommendation}")
            if diag.ok:
                self.args.u_open = u0
                self.cert.cur_polarity_ok = True
                return "PASS", f"U={u0:.3f} PU; {diag.summary}"

            if diag.code == "NO_CURRENT" and u0 < 0.20:
                next_u = min(round(u0 + 0.03, 3), 0.20)
                ans = self._ask_choice(
                    "开环电流偏小，是否抬升测试电压复测 O01",
                    [
                        "若死区压降较大（如 48V + 1µs 死区约吃掉 ~0.04 PU），可适当抬高电压提高信噪比。",
                        f"拟将开环电压由 {u0:.3f} PU 抬升至 {next_u:.3f} PU 立即复测。",
                    ],
                    [("y", f"▶ 抬升至 {next_u:.3f} PU 复测"), ("n", "✕ 中止")],
                    f"  提示: 若死区压降较大（如 48V + 1µs 死区约吃掉 ~0.04 PU），可适当抬高电压提高信噪比。\n"
                    f"  是否将开环测试电压抬升至 {next_u:.3f} PU 立即复测 O01？[Enter/y=复测 | n=中止]: ",
                    is_motion=True,
                )
                if ans in ("", "y"):
                    u0 = next_u
                    self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
                    continue

            return "FAIL", f"{diag.code}: {diag.summary} | {diag.recommendation}"

    def _resolve_vf_step_q16(self) -> int:
        assert self.snap is not None
        if self.args.vf_step is not None:
            return int(round(abs(self.args.vf_step) * 65536.0))
        if self.snap.vf_step is not None and (4 * 65536 <= self.snap.vf_step <= 20 * 65536):
            return self.snap.vf_step
        return 12 * 65536

    def _run_open_vf_drag(
        self,
        *,
        title: str,
        target_elec_revs: float,
        max_duration_s: float = 6.5,
        allow_skip: bool = True,
    ) -> tuple[str, dict[str, Any]]:
        assert self.snap is not None
        u_vf = abs(float(self.args.u_open))
        vf_step_q16 = self._resolve_vf_step_q16()

        choice = self.prompt_gate(
            title,
            [
                f"模式: OPEN_VF (5), Ud=+{u_vf:.3f} PU, Uq=0, VF_STEP={vf_step_q16 / 65536.0:.1f} ticks/拍。",
                f"目标电角行程: {target_elec_revs:.1f} 电圈 (最长 {max_duration_s:.1f} s)，软护栏: |Id|,|Iq| <= {self.args.iq_guard:.2f} PU。",
            ],
            is_motion=True,
            allow_skip=allow_skip,
        )
        if choice == "skip":
            return "SKIP", {}

        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", {"reason": msg_rdy}

        elec_cmd_travel = 0
        prev_elec: int | None = None

        def reached_target(buf: list[bc.Zone0Sample]) -> bool:
            nonlocal elec_cmd_travel, prev_elec
            cur = buf[-1].elec_ticks
            if prev_elec is not None:
                elec_cmd_travel += bc.wrap_delta_u16(cur, prev_elec)
            prev_elec = cur
            return elec_cmd_travel >= int(target_elec_revs * 65536.0)

        outcome = "OK"
        samples: list[bc.Zone0Sample] = []
        reason = ""
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        if self.snap.vf_step is not None:
            self.dirty_regs.add(mt.REG_VF_STEP)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 5)
            if not ok_m:
                return "FAIL", {"reason": f"切至 OPEN_VF 失败: {msg_m}"}
            ok_vf, _, msg_vf = self.mb.write_u32(mt.REG_VF_STEP, vf_step_q16)
            if not ok_vf:
                return "FAIL", {"reason": f"写 VF_STEP 失败: {msg_vf}"}
            ok_v, msg_v = self.mb.write_vectors(0.0, 0.0, +u_vf, 0.0)
            if not ok_v:
                return "FAIL", {"reason": msg_v}
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", {"reason": f"使能 OPEN_VF 失败: {msg_en}"}
            self.motor_commanded = True
            outcome, samples, reason = self.run_energized_window(
                max_duration_s,
                max_abs_cur=self.args.iq_guard,
                stop_on_done=reached_target,
            )
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.snap.vf_step is not None and self.mb.write_u32(mt.REG_VF_STEP, self.snap.vf_step)[0]:
                self.dirty_regs.discard(mt.REG_VF_STEP)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        if outcome != "OK":
            return outcome, {"reason": reason, "samples": samples}
        if len(samples) < 4:
            return "FAIL", {"reason": "OPEN_VF 采样帧数过少"}

        start_idx = min(2, len(samples) // 6)
        seg = samples[start_idx:]
        pos_delta = bc.wrap_delta_s32(seg[-1].pos_fbk, seg[0].pos_fbk)
        elec_seg = sum(bc.wrap_delta_u16(b.elec_ticks, a.elec_ticks) for a, b in zip(seg, seg[1:]))
        avg_spd = sum(s.spd_pu for s in seg) / len(seg)
        return "OK", {
            "elec_revs": elec_seg / 65536.0,
            "pos_delta_ticks": pos_delta,
            "mech_revs": pos_delta / 65536.0,
            "avg_spd_pu": avg_spd,
        }

    def _o02_open_vf_check(self, *, allow_reversed: bool) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_mode(5):
            return "SKIP", "固件不支持 OPEN_VF 模式"

        # 标定模式下，若 HALL 当前 0x021A 非合法格雷环，先置为规范基环以防持续 WAIT_RESYNC
        if allow_reversed and self.snap.sensor_type == mt.SENSOR_HALL:
            cur_packed = self._read_opt(mt.REG_HALL_CW_SEQ)
            cur_seq = mt.unpack_hall_seq(cur_packed) if cur_packed is not None else None
            if cur_seq is None or not bd.is_valid_hall_gray_cycle(cur_seq):
                canon = mt.pack_hall_seq(bd.CANONICAL_HALL_SEQ)
                print(
                    f"  [INFO] 当前 0x021A ({mt.format_hall_seq(cur_packed or 0)}) 非标准 120° 霍尔环，"
                    f"先临时置为规范基环 {mt.format_hall_seq(canon)} 以采集真实转向..."
                )
                ok_w, _, msg_w = self.mb.write_u32(mt.REG_HALL_CW_SEQ, canon)
                if not ok_w:
                    return "FAIL", f"写入规范 Hall 环失败: {msg_w}"
                self.dirty_regs.add(mt.REG_HALL_CW_SEQ)
                self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)

        pp = max(int(self.args.pole_pairs), 1)
        target_elec_revs = max(5.0, 1.25 * pp)
        outcome, info = self._run_open_vf_drag(
            title="OPEN_VF 低速拖转（传感器接线与转向检测）",
            target_elec_revs=target_elec_revs,
            max_duration_s=6.5,
        )
        if outcome == "SKIP":
            return "SKIP", "用户跳过"
        if outcome == "ESTOP":
            return "ABORT", info.get("reason", "用户急停")
        if outcome != "OK":
            return "FAIL", info.get("reason", "OPEN_VF 拖转异常")

        elec_revs: float = info["elec_revs"]
        mech_revs: float = info["mech_revs"]
        avg_spd: float = info["avg_spd_pu"]
        if elec_revs < 1.5:
            return "FAIL", f"开环虚拟电角步进不足 ({elec_revs:.2f} 电圈)"

        if self.snap.sensor_type == mt.SENSOR_NONE:
            self.cert.open_vf_ok = True
            return "PASS", f"无传感开环电角步进 {elec_revs:.2f} 电圈，全程无故障"

        min_expected_mech = max(0.15, 0.25 * (elec_revs / pp))
        if abs(mech_revs) < min_expected_mech:
            return (
                "FAIL",
                f"指令电角前进 {elec_revs:.2f} 圈，但传感累计机角仅 {mech_revs:+.3f} 圈"
                "（疑似传感器未接/掉线，或 --u-open 过低导致未跟转）",
            )

        self.dir_sign = 1 if mech_revs > 0.0 else -1
        ratio = elec_revs / abs(mech_revs)
        self.measured_pole_ratio = ratio

        if not allow_reversed and self.dir_sign < 0:
            return (
                "FAIL",
                f"传感器计数方向与三相正转相反 (传感 {mech_revs:+.3f} 机圈, 电/机比={ratio:.2f})，"
                "已阻断闭环！请运行 `[3] commission` 执行在线标定",
            )

        dir_txt = "同向 (+1)" if self.dir_sign > 0 else "反向 (-1，待 O03 标定修正)"
        ratio_warn = ""
        if self.args.pole_pairs > 0:
            rel_diff = abs(ratio - self.args.pole_pairs) / float(self.args.pole_pairs)
            if rel_diff > 0.18:
                ratio_warn = f" | [WARN] 电/机比={ratio:.2f} 偏离设定极对数 {self.args.pole_pairs}"
        detail = (
            f"指令 {elec_revs:.2f} 电圈 -> 传感 {mech_revs:+.3f} 机圈, 方向={dir_txt}, "
            f"平均 Spd={avg_spd:+.3f} PU, 电/机比={ratio:.2f}{ratio_warn}"
        )
        self.cert.open_vf_ok = True
        return ("WARN" if ratio_warn else "PASS"), detail

    def _lock_axis_zero(self, title: str) -> tuple[bool, str]:
        assert self.snap is not None
        u0 = abs(float(self.args.u_open))
        self.prompt_gate(
            title,
            [
                "模式: LOCK_AXIS (6)，两段式消除 180° 死区并精确锁至 0° 电角：",
                f"  段 1: (Ud=0, Uq=+{u0:.3f} PU) 保持 0.35 s -> 段 2: (Ud=+{u0:.3f} PU, Uq=0) 保持 0.70 s。",
                "锁稳后将平滑释放 PWM（若支持 BRAKE 则以被动短路阻尼防回弹）。",
            ],
            is_motion=True,
            allow_skip=False,
        )

        if self.has_cap(bc.CAP_HW_BRAKE) and self.snap.stop_mode is not None:
            self.dirty_regs.add(mt.REG_STOP_MODE)
            self.mb.write_u16(mt.REG_STOP_MODE, 1)

        outcome = "OK"
        reason = ""
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 6)
            if not ok_m:
                return False, f"切至 LOCK_AXIS 失败: {msg_m}"
            ok_v1, msg_v1 = self.mb.write_vectors(0.0, 0.0, 0.0, +u0)
            if not ok_v1:
                return False, msg_v1
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return False, f"使能 LOCK_AXIS 失败: {msg_en}"
            self.motor_commanded = True

            print("  -> 段 1/2: 预偏至 +90° (打破 180° 死区)...")
            outcome, _, reason = self.run_energized_window(0.35, max_abs_cur=self.args.iq_guard)
            if outcome == "OK":
                print("  -> 段 2/2: 平滑拉入并锁定至 0° 电角...")
                ok_v2, msg_v2 = self.mb.write_vectors(0.0, 0.0, +u0, 0.0)
                if not ok_v2:
                    outcome = "FAIL"
                    reason = msg_v2
                else:
                    outcome, _, reason = self.run_energized_window(0.70, max_abs_cur=self.args.iq_guard)
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        if outcome != "OK":
            return False, f"两段式 LOCK_AXIS (0°) 中断: {reason}"
        return True, ""

    def _run_voltage_symmetry_pair(
        self,
        *,
        u_volt: float,
        duration_s: float = 1.4,
        ask_gate: bool = True,
    ) -> tuple[str, float, float, str]:
        assert self.snap is not None
        if not self.has_mode(4):
            return "SKIP", 0.0, 0.0, "固件不支持 VOLTAGE 模式"

        if ask_gate:
            c = self.prompt_gate(
                "VOLTAGE 有角开环 ±Uq 正反转对称性核验",
                [
                    f"模式: VOLTAGE (4), Ud=0, 依次施加 Uq=+{u_volt:.3f} PU 与 Uq=-{u_volt:.3f} PU，各 {duration_s:.1f} s。",
                    f"软护栏: |Spd| <= {self.args.spd_guard:.2f} PU, |Id|,|Iq| <= {self.args.iq_guard:.2f} PU。",
                ],
                is_motion=True,
            )
            if c == "skip":
                return "SKIP", 0.0, 0.0, "用户跳过"

        speeds: list[float] = []
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        try:
            for tag, sign in (("正转 (+Uq)", +1.0), ("反转 (-Uq)", -1.0)):
                ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
                if not ok_rdy:
                    return "FAIL", 0.0, 0.0, f"{tag}: {msg_rdy}"
                outcome = "OK"
                samples: list[bc.Zone0Sample] = []
                reason = ""
                try:
                    ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 4)
                    if not ok_m:
                        return "FAIL", 0.0, 0.0, f"切至 VOLTAGE 失败: {msg_m}"
                    ok_v, msg_v = self.mb.write_vectors(0.0, 0.0, 0.0, sign * u_volt)
                    if not ok_v:
                        return "FAIL", 0.0, 0.0, msg_v
                    ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
                    if not ok_en:
                        return "FAIL", 0.0, 0.0, f"使能 VOLTAGE 失败: {msg_en}"
                    self.motor_commanded = True
                    print(f"  -> 执行 {tag}: Uq={sign * u_volt:+.3f} PU ...")
                    outcome, samples, reason = self.run_energized_window(
                        duration_s,
                        max_abs_cur=self.args.iq_guard,
                        max_abs_spd=self.args.spd_guard,
                    )
                finally:
                    self.emergency_stop(reason if outcome != "OK" else "")

                if outcome == "ESTOP":
                    return "ABORT", 0.0, 0.0, reason
                if outcome != "OK":
                    return "FAIL", 0.0, 0.0, f"{tag}: {reason}"
                tail = samples[len(samples) // 2 :] if len(samples) >= 4 else samples
                if not tail:
                    return "FAIL", 0.0, 0.0, f"{tag} 无有效样本"
                speeds.append(sum(s.spd_pu for s in tail) / len(tail))
                self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
        finally:
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        spd_pos, spd_neg = speeds[0], speeds[1]
        dirs_ok, asym = bd.compute_speed_asymmetry(spd_pos, spd_neg)
        if not dirs_ok or abs(spd_pos) < 0.005 or abs(spd_neg) < 0.005:
            return (
                "FAIL",
                spd_pos,
                spd_neg,
                f"正反转速度极性或幅值异常: +Uq -> {spd_pos:+.3f} PU, -Uq -> {spd_neg:+.3f} PU",
            )
        if asym >= 0.25:
            return (
                "WARN",
                spd_pos,
                spd_neg,
                f"+Uq={spd_pos:+.3f}, -Uq={spd_neg:+.3f} PU (不对称度 {asym * 100:.1f}% >= 25%，疑似安装偏移或机械阻力不均)",
            )
        if asym >= 0.12:
            return (
                "WARN",
                spd_pos,
                spd_neg,
                f"+Uq={spd_pos:+.3f}, -Uq={spd_neg:+.3f} PU (轻微不对称 {asym * 100:.1f}%)",
            )
        return (
            "PASS",
            spd_pos,
            spd_neg,
            f"+Uq={spd_pos:+.3f}, -Uq={spd_neg:+.3f} PU (对称度良好，差 {asym * 100:.1f}%)",
        )

    # --------------------------------------------------------
    # L3a: openloop（只读硬件与换相认证，不修改任何标定寄存器）
    # --------------------------------------------------------
    def _o03_run_gate(self) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_mode(5):
            return "SKIP", "固件不支持 OPEN_VF 模式"
        u_vf = abs(float(self.args.u_open))
        vf_step_q16 = self._resolve_vf_step_q16()
        if self.prompt_gate(
            "OPEN_VF 运行态写参数与 NVM 门禁",
            [
                f"模式: OPEN_VF (5), Ud=+{u_vf:.3f} PU, Uq=0, VF_STEP={vf_step_q16 / 65536.0:.1f} ticks/拍（复用已验证开环参数，无飞车风险）。",
                f"软护栏: |Id|,|Iq| <= {self.args.iq_guard:.2f} PU；进入 RUN 后自动尝试写 0x0200=12345（预期异常 0x06），并校验 NVM 保存被拒 (-3)，随后立即停机。",
            ],
            is_motion=True,
        ) == "skip":
            return "SKIP", "用户跳过"

        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", msg_rdy

        self.dirty_regs.add(mt.REG_CTRL_MODE)
        if self.snap.vf_step is not None:
            self.dirty_regs.add(mt.REG_VF_STEP)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 5)
            if not ok_m:
                return "FAIL", f"切至 OPEN_VF 失败: {msg_m}"
            ok_vf, _, msg_vf = self.mb.write_u32(mt.REG_VF_STEP, vf_step_q16)
            if not ok_vf:
                return "FAIL", f"写 VF_STEP 失败: {msg_vf}"
            ok_v, msg_v = self.mb.write_vectors(0.0, 0.0, +u_vf, 0.0)
            if not ok_v:
                return "FAIL", msg_v
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", f"使能 OPEN_VF 失败: {msg_en}"
            self.motor_commanded = True

            ok_run, s_run = self.wait_state((bc.STATE_RUN,), timeout_s=2.0)
            if not ok_run or s_run is None:
                return "FAIL", "未进入 RUN 态"
            if s_run.fault != 0:
                return "FAIL", f"OPEN_VF 运行态触发故障: {mt.decode_fault_bits(s_run.fault)}"
            if max(abs(s_run.id_pu), abs(s_run.iq_pu)) > self.args.iq_guard:
                return "FAIL", f"OPEN_VF 电流超护栏 (Id={s_run.id_pu:+.3f}, Iq={s_run.iq_pu:+.3f} PU)"
            if s_run.quiescent != 0:
                return "FAIL", f"RUN 态 QUIESCENT={s_run.quiescent} (预期 0)"
            if (s_run.status_flags & bc.STAT_DRIVE_ALLOWED) == 0:
                return "FAIL", "RUN 态 DRIVE_ALLOWED=0"

            ok_wr, exc_wr, _ = self.mb.write_u32(mt.REG_LD_PU, 12345)
            if ok_wr or exc_wr != 0x06:
                self.dirty_regs.add(mt.REG_LD_PU)
                return "FAIL", f"RUN 态写 LD_PU 未返回 0x06 (ok={ok_wr}, exc={exc_wr})"

            ok_nvm, det_nvm = self._trigger_nvm_save(expect_reject=True)
            if not ok_nvm:
                return "FAIL", f"RUN 态 NVM 门禁失败: {det_nvm}"
            return "PASS", f"OPEN_VF RUN 态 QUIESCENT=0, 写 LD_PU 返回 0x06, NVM 拒绝 ({det_nvm})"
        finally:
            self.emergency_stop()
            if self.snap.vf_step is not None and self.mb.write_u32(mt.REG_VF_STEP, self.snap.vf_step)[0]:
                self.dirty_regs.discard(mt.REG_VF_STEP)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

    def _o04_voltage_verify(self) -> tuple[str, str]:
        assert self.snap is not None
        if self.snap.sensor_type == mt.SENSOR_NONE:
            return "SKIP", "无位置传感器 (NONE)，跳过有角电压核验"
        if not self.has_mode(4):
            return "SKIP", "固件不支持 VOLTAGE 模式"

        u_volt = abs(float(self.args.u_open))
        st, sp, sn, detail = self._run_voltage_symmetry_pair(u_volt=u_volt, duration_s=1.4, ask_gate=True)
        if st == "SKIP":
            return "SKIP", detail
        if st == "ABORT":
            return "ABORT", detail
        if st == "FAIL":
            return "FAIL", f"{detail}（已阻断闭环，请运行 `[3] commission` 标定传感器）"

        _, asym = bd.compute_speed_asymmetry(sp, sn)
        if asym >= 0.25:
            return "FAIL", f"{detail}（不对称度 >= 25%，已阻断闭环，请运行 `[3] commission` 排查）"
        self.cert.commutation_ok = True
        return st, f"Uq=±{u_volt:.3f} PU: {detail}"

    def run_openloop_group(self) -> None:
        assert self.snap is not None
        if not self.ensure_base_preflight():
            self.record_direct("O00_gate", "openloop", "开环前置门禁", "BLOCKED", "前置停机基线未通过，已阻断开环发波")
            return
        self.ensure_safety_clearance()

        st1 = self.run_case("O01_lock_polarity", "openloop", "LOCK_AXIS 三矢量电流采样极性认证", self._o01_lock_polarity)
        if st1 in ("FAIL", "ABORT"):
            self.record_direct("O02_open_vf", "openloop", "OPEN_VF 传感接线与转向认证", "BLOCKED", "前置 O01 电流采样极性未通过，已阻断")
            self.record_direct("O03_run_gate", "openloop", "OPEN_VF 运行态写参数与 NVM 门禁", "BLOCKED", "前置 O01 电流采样极性未通过，已阻断")
            self.record_direct("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", "BLOCKED", "前置 O01 电流采样极性未通过，已阻断")
            return

        st2 = self.run_case(
            "O02_open_vf",
            "openloop",
            "OPEN_VF 传感接线与正向认证",
            lambda: self._o02_open_vf_check(allow_reversed=False),
        )
        if st2 in ("FAIL", "ABORT"):
            self.record_direct("O03_run_gate", "openloop", "OPEN_VF 运行态写参数与 NVM 门禁", "BLOCKED", "前置 O02 拖转/转向未通过，已阻断")
            self.record_direct("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", "BLOCKED", "前置 O02 拖转/转向未通过，已阻断")
            return

        st3 = self.run_case("O03_run_gate", "openloop", "OPEN_VF 运行态写参数与 NVM 门禁", self._o03_run_gate)
        if st3 == "ABORT":
            self.record_direct("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", "BLOCKED", "前置 O03 用户急停中止，已阻断")
            return

        self.run_case("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", self._o04_voltage_verify)

    # --------------------------------------------------------
    # L3b: calib（在线极性检查与传感器标定，输出 .h 宏）
    # --------------------------------------------------------
    def _calib_hall(self) -> tuple[str, str]:
        cur_packed = self._read_opt(mt.REG_HALL_CW_SEQ)
        cur_seq = mt.unpack_hall_seq(cur_packed) if cur_packed is not None else None
        if cur_seq is None or not bd.is_valid_hall_gray_cycle(cur_seq):
            return "FAIL", f"当前 0x021A ({cur_packed}) 非合法 120° 霍尔环，无法合成正转表"

        ok_lk, err_lk = self._lock_axis_zero("HALL 0° 电角锁轴定位")
        if not ok_lk:
            return "FAIL", err_lk

        assert self.snap is not None
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 4)
        if not ok_m:
            return "FAIL", f"锁轴后切至 VOLTAGE 读物理角失败: {msg_m}"

        # 等待锁轴释放后的机械回弹/齿槽松弛彻底静止，避免写入探针序列后误跨 1 个 Hall 边沿退化为边界角
        self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)

        self.dirty_regs.add(mt.REG_HALL_CW_SEQ)
        probe_seq: tuple[int, ...] = cur_seq
        e2: int | None = None
        idx0: int | None = None
        center_err = 0
        for attempt_shift in (1, 2):
            probe_seq = bd.rotate_hall_seq(cur_seq, attempt_shift)
            ok_wp, _, msg_wp = self.mb.write_u32(mt.REG_HALL_CW_SEQ, mt.pack_hall_seq(probe_seq))
            if not ok_wp:
                return "FAIL", f"写入 Hall 居中探针序列失败: {msg_wp}"
            time.sleep(0.05)

            ok_e1, e1, _, msg_e1 = self.mb.read_u32(mt.REG_ELEC_ANGLE)
            time.sleep(0.025)
            ok_e2, e2, _, msg_e2 = self.mb.read_u32(mt.REG_ELEC_ANGLE)
            if not ok_e1 or e1 is None or not ok_e2 or e2 is None:
                return "FAIL", f"读取锁轴后电角度失败: {msg_e1 or msg_e2}"
            if abs(bc.wrap_delta_u16(e2, e1)) > 200:
                if attempt_shift == 1:
                    self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
                    continue
                return "FAIL", f"停机后转子仍在移动 (E1={e1}, E2={e2})，请检查阻尼或重试"

            idx0, center_err = bd.infer_hall_sector_index(e2)
            if idx0 is not None:
                break
            if attempt_shift == 1:
                print(
                    f"  [HALL] 首次居中探针读得边界角 E={e2}（疑似释放回弹跨沿），等待静止后自动复测一次..."
                )
                self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)

        if idx0 is None:
            return "FAIL", f"锁轴后电角 E={e2} 未落于任意 HALL_ANGLE_CENTER（偏离 {center_err:+d} ticks）"

        r0 = probe_seq[idx0]
        assert self.dir_sign is not None
        candidates = bd.build_hall_candidates(cur_seq, r0, self.dir_sign)
        base_seq = candidates[0][1]
        print(f"  [HALL] 0° 锁轴原始扇区 r0 = {r0} (探针下标 {idx0}, 居中偏差 {center_err:+d} ticks)")
        print(f"  [HALL] 基准候选 (shift=0): {list(base_seq)} (0x{mt.pack_hall_seq(base_seq):08X})")

        u_volt = abs(float(self.args.u_open))
        c_gate = self.prompt_gate(
            "HALL 候选相序表 VOLTAGE ±Uq 双向对称性择优",
            [
                f"模式: VOLTAGE (4), Ud=0, Uq=±{u_volt:.3f} PU (每向 1.4 s)，护栏: |Spd|<={self.args.spd_guard:.2f}, |I|<={self.args.iq_guard:.2f} PU。",
                f"先测 0° 锁轴候选 {list(base_seq)}；若遇 30° 交界受阻或不对称 >= 12%，自动复测相邻 (+1 / -1) 候选并择优。",
            ],
            is_motion=True,
        )
        if c_gate == "skip":
            packed0 = mt.pack_hall_seq(base_seq)
            self.mb.write_u32(mt.REG_HALL_CW_SEQ, packed0)
            self.calibrated_regs[mt.REG_HALL_CW_SEQ] = packed0
            self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
            return "WARN", f"仅锁轴得 {list(base_seq)} (跳过 VOLTAGE 核验，未颁发换相认证)"

        evals: list[bd.HallCandidateEval] = []
        for idx_c, (shift, cand_seq) in enumerate(candidates):
            packed = mt.pack_hall_seq(cand_seq)
            print(f"\n  [HALL 候选 {idx_c + 1}/{len(candidates)} | shift={shift:+d}] 写入 {list(cand_seq)} (0x{packed:08X}) ...")
            ok_w, _, msg_w = self.mb.write_u32(mt.REG_HALL_CW_SEQ, packed)
            if not ok_w:
                return "FAIL", f"写入 0x021A=0x{packed:08X} 失败: {msg_w}"
            ok_q, _ = self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
            if not ok_q:
                return "FAIL", "写入 0x021A 后 1.5 s 内未恢复 READY/QUIESCENT=1"

            st, sp, sn, sym_detail = self._run_voltage_symmetry_pair(u_volt=u_volt, duration_s=1.4, ask_gate=False)
            if st == "ABORT":
                return "ABORT", sym_detail
            _, asym = bd.compute_speed_asymmetry(sp, sn)
            ev = bd.HallCandidateEval(shift, cand_seq, st, sp, sn, asym, sym_detail)
            evals.append(ev)
            print(f"    -> 结论 [{st}]: {sym_detail}")
            if st == "PASS" and asym < 0.12:
                break
            if idx_c == 0:
                print("    [INFO] shift=0 候选双向受阻或不对称度偏高（疑似 30° 霍尔交界），继续验证相邻候选...")

        best = bd.pick_best_hall_candidate(evals)
        if best is None:
            summary_all = "; ".join(f"shift={e.shift:+d}:{e.detail}" for e in evals)
            return "FAIL", f"全部 {len(evals)} 组候选均未通过双向核验 ({summary_all})"

        best_packed = mt.pack_hall_seq(best.seq)
        ok_wb, _, msg_wb = self.mb.write_u32(mt.REG_HALL_CW_SEQ, best_packed)
        if not ok_wb:
            return "FAIL", f"回写最优 Hall 表 0x{best_packed:08X} 失败: {msg_wb}"
        self.calibrated_regs[mt.REG_HALL_CW_SEQ] = best_packed
        self.dirty_regs.discard(mt.REG_HALL_CW_SEQ)
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        if best.asym < 0.25:
            self.cert.commutation_ok = True
        shift_note = f"（交界自动修正 {best.shift:+d} 扇区）" if best.shift != 0 else ""
        note = f"CWSequence={list(best.seq)} (0x{best_packed:08X}){shift_note}; VOLTAGE: {best.detail}"
        if best.status == "WARN":
            print("  [NOTE] 按出厂零偏契约，HALL 下不写 0x0216；请核对电机霍尔是否存在 30° 安装偏移。")
        return ("WARN" if best.status == "WARN" else "PASS"), note

    def _calib_abz(self) -> tuple[str, str]:
        cur_inv = self._read_opt(mt.REG_SENSOR_INVERT)
        if cur_inv is None:
            return "FAIL", "无法读取 0x0218 (SENSOR_INVERT)"
        assert self.dir_sign is not None
        if self.dir_sign < 0:
            new_inv = cur_inv ^ 1
            print(f"  [ABZ] 检测到方向相反，翻转 0x0218 (SENSOR_INVERT): {cur_inv} -> {new_inv}")
            ok_w, _, msg_w = self.mb.write_u16(mt.REG_SENSOR_INVERT, new_inv)
            if not ok_w:
                return "FAIL", f"写 0x0218={new_inv} 失败: {msg_w}"
            self.calibrated_regs[mt.REG_SENSOR_INVERT] = new_inv
            ok_q, _ = self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
            if not ok_q:
                return "FAIL", "修改 0x0218 后未恢复 READY/QUIESCENT=1"

            pp = max(int(self.args.pole_pairs), 1)
            outcome, info = self._run_open_vf_drag(
                title="ABZ 取反后 OPEN_VF 复验方向 (+1)",
                target_elec_revs=max(3.0, 0.6 * pp),
                max_duration_s=4.5,
                allow_skip=False,
            )
            if outcome != "OK":
                return "FAIL", f"ABZ 复验拖转失败: {info.get('reason', outcome)}"
            if info["mech_revs"] <= 0.0:
                return "FAIL", f"ABZ 翻转 0x0218 后方向仍为负 ({info['mech_revs']:+.3f} 圈)"
            self.dir_sign = 1
            self.cert.commutation_ok = True
            return "PASS", f"SENSOR_INVERT={new_inv}，OPEN_VF 复验正向一致 (+{info['mech_revs']:.3f} 机圈)；0x0216 保持出厂零偏 0"

        self.calibrated_regs[mt.REG_SENSOR_INVERT] = cur_inv
        self.cert.commutation_ok = True
        return "PASS", f"SENSOR_INVERT={cur_inv} 方向已正向一致；0x0216 / ZActiveOffset 保持出厂零偏 0"

    def _calib_abs(self) -> tuple[str, str]:
        cur_inv = self._read_opt(mt.REG_SENSOR_INVERT)
        cur_off = self._read_opt(mt.REG_SENSOR_OFFSET)
        if cur_inv is None or cur_off is None:
            return "FAIL", "无法读取 ABS 传感器寄存器 0x0216 / 0x0218"

        assert self.dir_sign is not None
        final_inv = cur_inv
        if self.dir_sign < 0:
            final_inv = cur_inv ^ 1
            print(f"  [ABS] 检测到方向相反，先翻转 0x0218 (SENSOR_INVERT): {cur_inv} -> {final_inv}")
            ok_w, _, msg_w = self.mb.write_u16(mt.REG_SENSOR_INVERT, final_inv)
            if not ok_w:
                return "FAIL", f"写 0x0218={final_inv} 失败: {msg_w}"
            self.calibrated_regs[mt.REG_SENSOR_INVERT] = final_inv
            ok_q, _ = self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
            if not ok_q:
                return "FAIL", "修改 0x0218 后未恢复 READY/QUIESCENT=1"

            pp = max(int(self.args.pole_pairs), 1)
            outcome, info = self._run_open_vf_drag(
                title="ABS 取反后 OPEN_VF 复验方向 (+1)",
                target_elec_revs=max(3.0, 0.6 * pp),
                max_duration_s=4.5,
                allow_skip=False,
            )
            if outcome != "OK" or info.get("mech_revs", 0.0) <= 0.0:
                return "FAIL", f"ABS 取反复验失败: {info.get('reason', outcome)}"
            self.dir_sign = 1

        ans = self._ask_choice(
            "ABS 绝对值编码器零点方式选择",
            [
                "该绝对值编码器芯片是否已通过 SPI/MTP 完成硬件零点校准？",
                "• 已硬件置零：将 0x0216 设为 0 并执行 ±Uq 对称核验",
                "• 自动标定：执行 0° 锁轴粗标并自动写入 0x0216",
            ],
            [("y", "✓ 已硬件 MTP 置零 (0x0216=0)"), ("n", "▶ 锁轴自动标定 0x0216"), ("q", "✕ 中止")],
            "\n  该绝对值编码器芯片是否已通过 SPI/MTP 完成硬件零点校准？\n"
            "  [y=已硬件置零(将 0x0216 设为 0 并对称核验) | n=由脚本锁轴标定 0x0216]: ",
            is_motion=True,
        )
        if ans == "q":
            raise bc.UserQuitError()

        u_volt = abs(float(self.args.u_open))
        if ans == "y":
            ok_o, _, msg_o = self.mb.write_u32(mt.REG_SENSOR_OFFSET, 0)
            if not ok_o:
                return "FAIL", f"清零 0x0216 失败: {msg_o}"
            self.calibrated_regs[mt.REG_SENSOR_OFFSET] = 0
            self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
            st, sp, sn, sym_detail = self._run_voltage_symmetry_pair(u_volt=u_volt)
            if st in ("FAIL", "ABORT"):
                return st, sym_detail
            _, asym = bd.compute_speed_asymmetry(sp, sn)
            if asym < 0.25 and st != "SKIP":
                self.cert.commutation_ok = True
            return ("WARN" if st == "WARN" else "PASS"), f"SENSOR_INVERT={final_inv}, SENSOR_OFFSET=0 (MTP); {sym_detail}"

        self.dirty_regs.add(mt.REG_SENSOR_OFFSET)
        ok_o0, _, msg_o0 = self.mb.write_u32(mt.REG_SENSOR_OFFSET, 0)
        if not ok_o0:
            return "FAIL", f"清零 0x0216 失败: {msg_o0}"
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        ok_lk, err_lk = self._lock_axis_zero("ABS 0° 电角锁轴粗标")
        if not ok_lk:
            return "FAIL", err_lk
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 4)
        if not ok_m:
            return "FAIL", f"切至 VOLTAGE 读取物理角失败: {msg_m}"
        self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
        ok_e, raw_elec, _, msg_e = self.mb.read_u32(mt.REG_ELEC_ANGLE)
        if not ok_e or raw_elec is None:
            return "FAIL", f"读取锁轴后电角度失败: {msg_e}"

        offset = (-raw_elec) & 0xFFFF
        print(f"  [ABS] 0° 锁轴原始电角={raw_elec} ticks -> 粗标 SENSOR_OFFSET={offset} ticks ({offset * 360.0 / 65536.0:.2f}°)")
        ok_wo, _, msg_wo = self.mb.write_u32(mt.REG_SENSOR_OFFSET, offset)
        if not ok_wo:
            return "FAIL", f"写 0x0216={offset} 失败: {msg_wo}"
        self.calibrated_regs[mt.REG_SENSOR_OFFSET] = offset
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        st, sp, sn, sym_detail = self._run_voltage_symmetry_pair(u_volt=u_volt)
        if st in ("FAIL", "ABORT"):
            return st, sym_detail

        _, asym = bd.compute_speed_asymmetry(sp, sn)
        if asym > 0.04 and st != "SKIP":
            tune = self._ask_choice(
                "ABS 零偏 ±Uq 对称度微调",
                [f"当前正反转不对称度 {asym * 100:.1f}%，是否执行最多 3 轮 ±Uq 零偏微调？"],
                [("y", "▶ 执行 ±Uq 零偏微调"), ("n", "跳过微调")],
                f"  当前正反转不对称度 {asym * 100:.1f}%，是否执行最多 3 轮 ±Uq 零偏微调 [y/N]: ",
                is_motion=True,
            )
            if tune == "y":
                step = 512
                best_off = offset
                best_asym = asym
                for it in range(3):
                    improved = False
                    for cand in ((best_off + step) & 0xFFFF, (best_off - step) & 0xFFFF):
                        self.mb.write_u32(mt.REG_SENSOR_OFFSET, cand)
                        self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)
                        st_c, sp_c, sn_c, det_c = self._run_voltage_symmetry_pair(
                            u_volt=u_volt, duration_s=1.1, ask_gate=False
                        )
                        if st_c in ("ABORT", "FAIL"):
                            return st_c, det_c
                        _, asym_c = bd.compute_speed_asymmetry(sp_c, sn_c)
                        print(f"    [微调 #{it + 1}] offset={cand} -> asym={asym_c * 100:.1f}%")
                        if asym_c < best_asym:
                            best_off = cand
                            best_asym = asym_c
                            sym_detail = det_c
                            improved = True
                            break
                    step //= 2
                    if best_asym < 0.03 or step < 64 or not improved:
                        break
                offset = best_off
                asym = best_asym
                self.mb.write_u32(mt.REG_SENSOR_OFFSET, offset)
                self.calibrated_regs[mt.REG_SENSOR_OFFSET] = offset
                self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        if asym < 0.25 and st != "SKIP":
            self.cert.commutation_ok = True
        return "PASS", f"SENSOR_INVERT={final_inv}, SENSOR_OFFSET={offset} ({offset * 360.0 / 65536.0:.2f}°); {sym_detail}"

    def _o03_sensor_calib(self) -> tuple[str, str]:
        assert self.snap is not None
        if self.snap.sensor_type == mt.SENSOR_NONE:
            return "SKIP", "当前为 NONE 无传感器模式"
        if self.dir_sign is None:
            self.dir_sign = 1
        if self.snap.sensor_type == mt.SENSOR_HALL:
            return self._calib_hall()
        if self.snap.sensor_type == mt.SENSOR_ABZ:
            return self._calib_abz()
        if self.snap.sensor_type == mt.SENSOR_ABS_RAW:
            return self._calib_abs()
        return "SKIP", f"传感器类型 {self.snap.sensor_type} 无内置自动标定流程"

    def run_calib_group(self) -> None:
        assert self.snap is not None
        if not self.ensure_base_preflight():
            self.record_direct("O00_gate", "calib", "标定前置门禁", "BLOCKED", "前置停机基线未通过，已阻断标定发波")
            return
        self.ensure_safety_clearance()

        st1 = self.run_case("O01_lock_polarity", "calib", "LOCK_AXIS 三矢量电流采样极性检查", self._o01_lock_polarity)
        if st1 in ("FAIL", "ABORT"):
            self.record_direct("O02_open_vf", "calib", "OPEN_VF 拖转判向", "BLOCKED", "电流采样极性异常，严禁继续标定！请修正 board_cfg.h")
            self.record_direct("O03_sensor_calib", "calib", "传感器在线标定", "BLOCKED", "前置 O01 未通过，已阻断")
            return

        st2 = self.run_case(
            "O02_open_vf",
            "calib",
            "OPEN_VF 传感接线与转向判别",
            lambda: self._o02_open_vf_check(allow_reversed=True),
        )
        if st2 in ("FAIL", "ABORT"):
            self.record_direct("O03_sensor_calib", "calib", "传感器在线标定", "BLOCKED", "前置 O02 拖转/接线检查未通过，已阻断")
            return

        self.run_case("O03_sensor_calib", "calib", "传感器极性与相序在线标定", self._o03_sensor_calib)

    # --------------------------------------------------------
    # L4: torque & closedloop（强制硬件认证门禁 + 内环优先于外环）
    # --------------------------------------------------------
    def _check_hw_cert_gate(self, group_name: str, case_ids: list[tuple[str, str]]) -> bool:
        assert self.snap is not None
        if self.cert.is_hw_certified(self.snap):
            return True
        missing = "、".join(self.cert.missing_hw_reasons(self.snap))
        if self.args.unsafe_skip_hw_gate:
            ans = self._ask_choice(
                "强制跳过开环硬件认证门禁",
                [
                    f"尚未完成本轮开环认证 ({missing})，检测到 unsafe_skip_hw_gate。",
                    "确认强行跳过硬件认证直接进入闭环？",
                ],
                [("y", "⚠ 确认强行跳过进闭环"), ("n", "✕ 保持阻断")],
                f"\n  ⚠️  尚未完成本轮开环认证 ({missing})，检测到 --unsafe-skip-hw-gate。\n"
                "  确认强行跳过硬件认证直接进入闭环？[输入 y 确认 | 其他=阻断]: ",
                is_motion=True,
            )
            if ans == "y":
                self.cert.hw_gate_bypassed = True
                return True
        for cid, title in case_ids:
            self.record_direct(cid, group_name, title, "BLOCKED", f"硬件/参数认证未通过 ({missing})，已硬阻断闭环")
        return False

    def _c01_torque_bi(self) -> tuple[str, str]:
        assert self.snap is not None
        if self.snap.sensor_type == mt.SENSOR_NONE:
            return "SKIP", "无位置传感器不支持 TORQUE 闭环"
        if not self.has_mode(1):
            return "SKIP", "固件不支持 TORQUE 模式"

        iq_cmd = abs(float(self.args.iq_test))
        dur = 1.2
        spd_lim = min(float(self.args.spd_guard), 0.50)
        lines = [
            f"模式: TORQUE (1), Id=0, 依次施加 Iq=+{iq_cmd:.3f} PU 与 Iq=-{iq_cmd:.3f} PU，各最长 {dur:.1f} s。",
            f"软护栏: |Spd| <= {spd_lim:.2f} PU, |Id|,|Iq| <= {self.args.iq_guard:.2f} PU（空载加速达超速护栏自动停机）。",
        ]
        if self.snap.sensor_type == mt.SENSOR_ABZ:
            lines.append("提示: ABZ 闭环启动依赖 IPD / Z 相初始对齐；若未配置 IPD 或未接 Z 相可输入 s 跳过。")

        choice = self.prompt_gate("TORQUE 双向小电流闭环验证", lines, is_motion=True, require_yes=True)
        if choice == "skip":
            return "SKIP", "用户跳过"

        peaks: list[float] = []
        id_avgs: list[float] = []
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        try:
            for tag, sign in (("正向 (+Iq)", +1.0), ("反向 (-Iq)", -1.0)):
                ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
                if not ok_rdy:
                    return "FAIL", f"{tag}: {msg_rdy}"
                outcome = "OK"
                samples: list[bc.Zone0Sample] = []
                reason = ""
                try:
                    ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, 1)
                    if not ok_m:
                        return "FAIL", f"切至 TORQUE 失败: {msg_m}"
                    ok_v, msg_v = self.mb.write_vectors(0.0, sign * iq_cmd, 0.0, 0.0)
                    if not ok_v:
                        return "FAIL", msg_v
                    ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
                    if not ok_en:
                        return "FAIL", f"使能 TORQUE 失败: {msg_en}"
                    self.motor_commanded = True
                    print(f"  -> 执行 {tag}: Iq={sign * iq_cmd:+.3f} PU ...")
                    outcome, samples, reason = self.run_energized_window(
                        dur, max_abs_cur=self.args.iq_guard, max_abs_spd=spd_lim
                    )
                finally:
                    self.emergency_stop(reason if outcome != "OK" else "")

                if outcome == "ESTOP":
                    return "ABORT", reason
                if outcome in ("FAULT", "FAIL", "GUARD_CUR"):
                    return "FAIL", f"{tag}: {reason}"
                if not samples:
                    return "FAIL", f"{tag} 无有效样本"

                peak_spd = max(samples, key=lambda s: abs(s.spd_pu)).spd_pu
                avg_id = sum(s.id_pu for s in samples) / len(samples)
                if peak_spd * sign <= 0.005:
                    return "FAIL", f"{tag} 转向异常: 峰值速度={peak_spd:+.3f} PU (期望同号)"
                peaks.append(peak_spd)
                id_avgs.append(avg_id)
                self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
        finally:
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        self.cert.torque_ok = True
        return (
            "PASS",
            f"+Iq 峰值 Spd={peaks[0]:+.3f} PU (Id均值={id_avgs[0]:+.3f}), "
            f"-Iq 峰值 Spd={peaks[1]:+.3f} PU (Id均值={id_avgs[1]:+.3f})，全程无故障",
        )

    def _run_velocity_dir(self, label: str, target_pu: float) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_mode(2):
            return "SKIP", "当前配置不支持 VELOCITY 模式"
        dur = 2.5
        if self.prompt_gate(
            f"速度闭环 {label}",
            [
                f"模式: VELOCITY (2), 给定: {target_pu:+.2f} PU, 时长: {dur:.1f} s。",
                f"软护栏: |Spd| <= {self.args.spd_guard:.2f} PU, |Iq| <= {self.args.iq_guard:.2f} PU。",
            ],
            is_motion=True,
        ) == "skip":
            return "SKIP", "用户跳过"

        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", msg_rdy

        self.dirty_regs.add(mt.REG_CTRL_MODE)
        outcome = "OK"
        samples: list[bc.Zone0Sample] = []
        reason = ""
        try:
            self.mb.write_u16(mt.REG_CTRL_MODE, 2)
            self.mb.write_u32(mt.REG_SPD_TARGET, mt.float_to_q16(target_pu))
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", f"使能失败: {msg_en}"
            self.motor_commanded = True
            outcome, samples, reason = self.run_energized_window(
                dur, max_abs_spd=self.args.spd_guard, max_abs_cur=self.args.iq_guard
            )
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        if outcome == "ESTOP":
            return "ABORT", reason
        if outcome != "OK":
            return "FAIL", reason
        tail = samples[len(samples) // 2 :] if len(samples) >= 4 else samples
        if not tail:
            return "FAIL", "未采到有效运行样本"
        avg_spd = sum(s.spd_pu for s in tail) / len(tail)
        avg_iq = sum(s.iq_pu for s in tail) / len(tail)
        if avg_spd * target_pu <= 0 or abs(avg_spd - target_pu) > max(0.08, abs(target_pu) * 0.45):
            return "FAIL", f"稳态跟踪异常: 期望 {target_pu:+.3f}, 实测均值 {avg_spd:+.3f} PU"
        ok_stop, _ = self.wait_state((bc.STATE_READY,), timeout_s=3.0, require_quiescent=True)
        if not ok_stop:
            return "FAIL", "停机后 3 s 内未恢复 READY/QUIESCENT=1"
        return "PASS", f"稳态均值 Spd={avg_spd:+.3f} PU (给定 {target_pu:+.3f}), Iq={avg_iq:+.3f} PU, 已停稳"

    def _c04_position_step(self) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_mode(3):
            return "SKIP", "当前配置不支持 POSITION 模式"
        ok_rdy, s0, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy or s0 is None:
            return "FAIL", msg_rdy

        step_ticks = 16384  # +0.25 机械圈 (+90°)
        tol_ticks = 4096
        start_pos = s0.pos_fbk
        target_pos = mt.u32_to_s32((start_pos + step_ticks) & 0xFFFFFFFF)
        if self.prompt_gate(
            "位置闭环相对 1/4 圈阶跃",
            [
                f"模式: POSITION (3), 当前位置={start_pos}, 目标位置={target_pos} (+{step_ticks} ticks = +90°)。",
                f"最长时长: 3.5 s, 软护栏: |Spd| <= {self.args.spd_guard:.2f} PU, |Iq| <= {self.args.iq_guard:.2f} PU。",
            ],
            is_motion=True,
            require_yes=True,
        ) == "skip":
            return "SKIP", "用户跳过"

        self.dirty_regs.update((mt.REG_CTRL_MODE, mt.REG_POS_TARGET))

        def settled_v3(buf: list[bc.Zone0Sample]) -> bool:
            if len(buf) < 6:
                return False
            return all(
                abs(bc.wrap_delta_s32(s.pos_fbk, target_pos)) <= tol_ticks and abs(s.spd_pu) < 0.03
                for s in buf[-6:]
            )

        outcome = "OK"
        samples: list[bc.Zone0Sample] = []
        reason = ""
        try:
            self.mb.write_u16(mt.REG_CTRL_MODE, 3)
            self.mb.write_u32(mt.REG_POS_TARGET, target_pos)
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", f"使能失败: {msg_en}"
            self.motor_commanded = True
            outcome, samples, reason = self.run_energized_window(
                3.5, max_abs_spd=self.args.spd_guard, max_abs_cur=self.args.iq_guard, stop_on_done=settled_v3
            )
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.snap.pos_target is not None and self.mb.write_u32(mt.REG_POS_TARGET, self.snap.pos_target)[0]:
                self.dirty_regs.discard(mt.REG_POS_TARGET)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        if outcome == "ESTOP":
            return "ABORT", reason
        if outcome != "OK":
            return "FAIL", reason
        end_pos = samples[-1].pos_fbk if samples else start_pos
        err = bc.wrap_delta_s32(end_pos, target_pos)
        if abs(err) > tol_ticks:
            return "FAIL", f"未收敛至容差 ±{tol_ticks} ticks: 终点位置={end_pos}, 误差={err:+d}"
        return "PASS", f"位置 {start_pos} -> {end_pos} (目标={target_pos}, 误差={err:+d} ticks)"

    def run_torque_group(self) -> None:
        if not self._check_hw_cert_gate("torque", [("C01_torque_bi", "TORQUE 双向小电流闭环验证")]):
            return
        self.ensure_safety_clearance()
        self.run_case("C01_torque_bi", "torque", "TORQUE 双向小电流闭环验证", self._c01_torque_bi)

    def run_closedloop_group(self) -> None:
        assert self.snap is not None
        outer_cases: list[tuple[str, str, Callable[[], tuple[str, str]]]] = [
            ("C02_vel_fwd", "速度闭环低速正转跟踪", lambda: self._run_velocity_dir("正转", +abs(self.args.vel_pu))),
            ("C03_vel_rev", "速度闭环低速反转跟踪", lambda: self._run_velocity_dir("反转", -abs(self.args.vel_pu))),
            ("C04_pos_step", "位置闭环相对 1/4 圈阶跃", self._c04_position_step),
        ]
        all_specs = [("C01_torque_bi", "TORQUE 双向小电流闭环验证")] + [(c, t) for c, t, _ in outer_cases]
        if not self._check_hw_cert_gate("closedloop", all_specs):
            return
        self.ensure_safety_clearance()

        if not self.cert.torque_ok:
            st_c1 = self.run_case("C01_torque_bi", "closedloop", "TORQUE 双向小电流闭环验证", self._c01_torque_bi)
            if st_c1 in ("FAIL", "ABORT"):
                for cid, title, _ in outer_cases:
                    self.record_direct(cid, "closedloop", title, "BLOCKED", "前置 C01 转矩内环未通过，已硬阻断外环闭环")
                return

        for cid, title, fn in outer_cases:
            self.run_case(cid, "closedloop", title, fn)

    # --------------------------------------------------------
    # L5: fault（外部故障注入与冷却复位监听）
    # --------------------------------------------------------
    def _f01_external_fault_monitor(self) -> tuple[str, str]:
        if self.prompt_gate(
            "外部故障注入与冷却复位监听",
            [
                "无发波监听：请主动注入一次外部故障（例如调低电源至欠压、或短接硬件保护引脚）。",
                "脚本将在 30 s 内监听进入 FAULT，实测冷却锁定计时，随后引导撤除故障源并复位。",
            ],
        ) == "skip":
            return "SKIP", "用户跳过"

        print("  等待外部故障触发（最长 30 s）...")
        fault_code = 0
        fault_t0 = 0.0
        aborted_wait = False

        def _fault_wait_loop(kw: bc.KeyWatcher | None) -> None:
            nonlocal fault_code, fault_t0, aborted_wait
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline:
                if self.ui is not None:
                    if self.ui.check_abort() is not None or self.ui.consume_early_done():
                        aborted_wait = True
                        return
                elif kw is not None and kw.check_estop() is not None:
                    aborted_wait = True
                    return
                ok, s, _ = self.mb.read_zone0()
                if ok and s is not None and (s.state == bc.STATE_FAULT or s.fault != 0):
                    fault_code = s.fault
                    fault_t0 = time.monotonic()
                    print(f"  [FAULT] 捕获故障: State={mt.MAIN_STATE_NAMES.get(s.state, s.state)}, Code={mt.decode_fault_bits(s.fault)}")
                    return
                rem = max(0.0, deadline - time.monotonic())
                self._emit_live_line(f"等待外部故障进入... 剩余 {rem:4.1f} s")
                time.sleep(0.05)

        if self.ui is not None:
            self.ui.on_passive_monitor(True, "等待外部故障注入（最长 30 s）")
            try:
                _fault_wait_loop(None)
                self.ui.on_live_status("")
            finally:
                self.ui.on_passive_monitor(False)
        else:
            with bc.KeyWatcher() as kw:
                kw.drain()
                _fault_wait_loop(kw)
            print()

        if aborted_wait:
            return "ABORT", "用户取消故障监听"
        if fault_code == 0:
            return "FAIL", "30 s 内未检测到故障进入"

        lock_s: float | None = None
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            if self.ui is not None and self.ui.check_abort() is not None:
                return "ABORT", "用户取消冷却监听"
            ok, s, _ = self.mb.read_zone0()
            if ok and s is not None and (s.status_flags & bc.STAT_FAULT_RESETTABLE) != 0:
                lock_s = time.monotonic() - fault_t0
                break
            time.sleep(0.05)
        if lock_s is None:
            return "FAIL", "15 s 内未置位 FAULT_RESETTABLE"
        print(f"  冷却锁定结束: 约 {lock_s:.2f} s (普通故障预期 ~3 s，严重故障预期 ~9 s)")

        raw = self._ask_choice(
            "外部故障冷却完成，准备复位",
            [
                f"已捕获故障 {mt.decode_fault_bits(fault_code)}，冷却锁定约 {lock_s:.2f} s。",
                "请先撤除外部故障源，再点击发送 FAULT_CLR=1 复位至 READY。",
            ],
            [("", "▶ 已撤除故障源，发送 FAULT_CLR=1"), ("q", "✕ 退出")],
            "  请撤除外部故障源后按 Enter 发送 FAULT_CLR=1 [q=退出]: ",
        )
        if raw in ("q", "quit"):
            raise bc.UserQuitError()
        ok_clr, _, msg_clr = self.mb.write_u16(mt.REG_FAULT_CLR, 1)
        if not ok_clr:
            return "FAIL", f"发送 FAULT_CLR 失败: {msg_clr}"
        ok_rdy, s_end = self.wait_state((bc.STATE_READY,), timeout_s=4.0)
        if not ok_rdy or s_end is None or s_end.fault != 0:
            code_txt = mt.decode_fault_bits(s_end.fault) if s_end else "通信失败"
            return "FAIL", f"复位后未恢复 READY (Fault={code_txt})"
        return "PASS", f"故障={mt.decode_fault_bits(fault_code)}, 锁定={lock_s:.2f} s, 已复位恢复 READY"

    # --------------------------------------------------------
    # 主分组调度与标定收尾
    # --------------------------------------------------------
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

    def finalize_calibration(self) -> None:
        """若本轮执行了在线标定 (calib)，汇总 .h 宏并引导用户处理在线 RAM / ABS NVM 固化。"""
        if not self.calibrated_regs or self.snap is None:
            return
        macro_lines: list[str] = []
        print("\n" + "=" * 78)
        print("  传感器标定宏汇总 (Config/motor_preset_profile_a.h)")
        print("-" * 78)
        if mt.REG_HALL_CW_SEQ in self.calibrated_regs:
            seq = mt.unpack_hall_seq(self.calibrated_regs[mt.REG_HALL_CW_SEQ])
            if seq is not None:
                c_arr = ", ".join(f"{x}U" for x in seq)
                line = f"#define PRESET_HALL_CW_SEQ            {{ {c_arr} }}"
                macro_lines.append(line)
                print(f"    {line}")
        if mt.REG_SENSOR_INVERT in self.calibrated_regs:
            inv = self.calibrated_regs[mt.REG_SENSOR_INVERT]
            macro = "PRESET_ABZ_INVERT_DIR" if self.snap.sensor_type == mt.SENSOR_ABZ else "PRESET_ABS_INVERT_DIR"
            line = f"#define {macro:<29s} ({inv}U)"
            macro_lines.append(line)
            print(f"    {line}")
        if mt.REG_SENSOR_OFFSET in self.calibrated_regs:
            off = self.calibrated_regs[mt.REG_SENSOR_OFFSET]
            line = f"#define PRESET_ABS_ELEC_OFFSET_TICKS  ({off}U)"
            macro_lines.append(line)
            print(f"    {line}")
        print("-" * 78)
        self.calib_macros_text = "\n".join(macro_lines)
        if self.ui is not None and self.calib_macros_text:
            self.ui.on_calib_macros(self.calib_macros_text)

        changed = {
            reg: val
            for reg, val in self.calibrated_regs.items()
            if self.orig_sensor_regs.get(reg) != val
        }
        if not changed:
            print("  当前固件头文件 (.h) 中的传感器标定参数与实测完全一致，无需修改。")
            print("=" * 78)
            return

        print("  本次标定更新了以下在线 RAM 寄存器：")
        change_lines: list[str] = []
        for reg, val in changed.items():
            meta = mt.REG_BY_ADDR.get(reg)
            name = meta.name if meta else f"0x{reg:04X}"
            old_v = self.orig_sensor_regs.get(reg)
            old_txt = mt.format_od_value(reg, old_v) if old_v is not None else "N/A"
            new_txt = mt.format_od_value(reg, val)
            tag = " [L2 可存 NVM]" if (reg == mt.REG_SENSOR_OFFSET and self.snap.sensor_type == mt.SENSOR_ABS_RAW) else " [L1 仅 RAM，请回填 .h]"
            row_txt = f"0x{reg:04X} {name:<14s}: {old_txt} -> {new_txt}{tag}"
            change_lines.append(row_txt)
            print(f"    {row_txt}")

        has_fail = any(r.status in ("FAIL", "ABORT") for r in self.results)
        if has_fail:
            ans = self._ask_choice(
                "存在未通过项：标定寄存器收尾",
                ["本次标定存在未通过项，是否还原上述标定寄存器至入口原值？"] + change_lines,
                [("y", "↺ 还原至入口原值"), ("n", "保留当前 RAM 值")],
                "\n  存在未通过项。是否还原上述标定寄存器至入口原值？[Y=还原 | n=保留 RAM 值]: ",
            )
            if ans != "n":
                for reg in changed:
                    if reg in self.orig_sensor_regs:
                        self.mb.write_u32(reg, self.orig_sensor_regs[reg])
                self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)
                print("  已还原标定寄存器至入口原值。")
            print("=" * 78)
            return

        has_l2_abs = self.snap.sensor_type == mt.SENSOR_ABS_RAW and mt.REG_SENSOR_OFFSET in changed
        if has_l2_abs:
            ans = self._ask_choice(
                "ABS 零偏 (0x0216) 标定收尾",
                ["检测到 ABS 零偏变更，请选择是否持久化写入 NVM Flash："] + change_lines,
                [("y", "💾 保存 0x0216 至 NVM"), ("", "仅保留 RAM (回填 .h)"), ("r", "↺ 还原原值")],
                "\n  检测到 ABS 零偏 (0x0216) 变更。是否持久化写入 NVM Flash？\n"
                "  [y=保存 0x0216 至 NVM | Enter=仅留 RAM 并回填 .h | r=还原原值]: ",
            )
        else:
            print("\n  提示: Hall 相序 (0x021A) 与 ABZ/ABS 取反 (0x0218) 为编译期 .h 真值，不写入 NVM。")
            ans = self._ask_choice(
                "标定寄存器收尾",
                ["Hall 相序与 ABZ/ABS 取反为编译期 .h 真值，不写入 NVM。请选择收尾动作："] + change_lines,
                [("", "✓ 保留当前 RAM 标定值"), ("r", "↺ 还原至入口原值")],
                "  收尾动作 [Enter=保留当前 RAM 标定值 | r=还原至入口原值]: ",
            )

        if ans == "r":
            for reg in changed:
                if reg in self.orig_sensor_regs:
                    self.mb.write_u32(reg, self.orig_sensor_regs[reg])
            self.wait_state((bc.STATE_READY,), timeout_s=1.0, require_quiescent=True)
            print("  已还原标定寄存器至入口原值。")
        elif has_l2_abs and ans == "y":
            if self.snap.telem_group is not None:
                self.mb.write_u16(mt.REG_TELEM_GROUP, 0)
            ok_s, det_s = self._trigger_nvm_save()
            if not ok_s:
                print(f"  ❌ NVM 保存失败: {det_s}")
            else:
                print(f"  ✅ NVM 保存成功 ({det_s})")
                chk_rst = self._ask_choice(
                    "ABS 零偏 NVM 掉电保持复核",
                    ["NVM 保存成功。是否立即软复位并回读核验 0x0216 掉电保持？"],
                    [("y", "⚡ 立即软复位回读核验"), ("n", "跳过")],
                    "  是否立即软复位并回读核验 0x0216 掉电保持？[y/N]: ",
                )
                if chk_rst == "y":
                    ok_r, det_r = self._trigger_soft_reset()
                    if not ok_r:
                        print(f"  ❌ 复位核验失败: {det_r}")
                    else:
                        got = self._read_opt(mt.REG_SENSOR_OFFSET)
                        exp = changed[mt.REG_SENSOR_OFFSET]
                        if got == exp:
                            print(f"  ✅ 软复位完成 ({det_r})，ABS 0x0216={exp} 回读一致！")
                        else:
                            print(f"  ❌ 复位回读不一致: 0x0216 期望 {exp}, 实际 {got}")
        print("=" * 78)

    def print_summary(self) -> bool:
        counts = {"PASS": 0, "WARN": 0, "FAIL": 0, "SKIP": 0, "ABORT": 0, "BLOCKED": 0}
        print("\n" + "=" * 78)
        print("  PMSM SDK V3 台架标定与分级功能验收汇总")
        print("-" * 78)
        for r in self.results:
            counts[r.status] = counts.get(r.status, 0) + 1
            print(f"  [{r.status:<7s}] {r.case_id:<20s} | {r.elapsed_s:5.2f}s | {r.detail}")
        print("-" * 78)
        print(
            f"  总计: {len(self.results)}  "
            f"PASS={counts['PASS']}  WARN={counts['WARN']}  FAIL={counts['FAIL']}  "
            f"BLOCKED={counts['BLOCKED']}  SKIP={counts['SKIP']}  ABORT={counts['ABORT']}"
        )
        print("=" * 78)
        return counts["FAIL"] == 0 and counts["ABORT"] == 0 and counts["BLOCKED"] == 0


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
        description="PMSM SDK V3 双口台架标定与分级功能验收工具（Modbus + 调试口）",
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
    parser.add_argument("--u-open", type=float, default=0.08, help="LOCK_AXIS / OPEN_VF / VOLTAGE 开环测试电压 PU (默认: 0.08)")
    parser.add_argument("--vf-step", type=float, default=None, help="覆盖 OPEN_VF 单拍电角增量 (ticks/拍，默认自动选取)")
    parser.add_argument("--iq-test", type=float, default=0.015, help="TORQUE 双向闭环验证电流幅值 PU (默认: 0.015)")
    parser.add_argument("--vel-pu", type=float, default=0.20, help="VELOCITY 速度闭环给定幅值 PU (默认: 0.20)")
    parser.add_argument("--pole-pairs", type=int, default=7, help="预期电机极对数，用于 OPEN_VF 电/机比校核 (0=跳过，默认: 7)")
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
    print("  PMSM SDK V3 — 台架标定与分级功能验收工具")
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
