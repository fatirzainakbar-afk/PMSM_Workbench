#!/usr/bin/env python3
"""
PMSM SDK — 台架验收运行框架、安全快照与 GUI 适配器底座
===================================================================
承载 CertState、BenchUIAdapter、make_default_args 以及 BenchRunnerBase
（快照/还原、急停、上电安全窗、NVM/软复位辅助、预检与汇总报告）。
用例实现拆分于 `_bench_cases_static.py` 与 `_bench_cases_motion.py`。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
import re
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
    "commission": ("calib",),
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
    open_volt_ok: bool = False
    commutation_ok: bool = False
    torque_ok: bool = False
    hw_gate_bypassed: bool = False

    def is_hw_certified(self, snap: bc.BoardSnapshot) -> bool:
        if self.hw_gate_bypassed:
            return True
        if not self.base_ok:
            return False
        need_cur = ((snap.caps & bc.CAP_HW_PHASE_CUR) != 0) and (
            (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_LOCK_AXIS))) != 0
        )
        if need_cur and not self.cur_polarity_ok:
            return False
        if snap.sensor_type == mt.SENSOR_NONE:
            need_open_drag = (
                (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_VOLT))) != 0
                or (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_CURR))) != 0
            )
            return (not need_open_drag) or self.open_volt_ok
        return self.open_volt_ok and self.commutation_ok

    def missing_hw_reasons(self, snap: bc.BoardSnapshot) -> list[str]:
        if self.hw_gate_bypassed:
            return []
        missing: list[str] = []
        if not self.base_ok:
            missing.append("基础握手/停机基线(L0)")
        need_cur = ((snap.caps & bc.CAP_HW_PHASE_CUR) != 0) and (
            (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_LOCK_AXIS))) != 0
        )
        if need_cur and not self.cur_polarity_ok:
            missing.append("三相电流采样极性(O01)")
        if snap.sensor_type == mt.SENSOR_NONE:
            need_open_drag = (
                (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_VOLT))) != 0
                or (snap.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_CURR))) != 0
            )
            if need_open_drag and not self.open_volt_ok:
                missing.append("开环强拖验证(O02)")
        else:
            if not self.open_volt_ok:
                missing.append("开环传感接线与正向判别(O02)")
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
    i_drag: float = 0.06,
    open_drive: str = "auto",
    open_step: float | None = None,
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
        i_drag=float(i_drag),
        open_drive=str(open_drive),
        open_step=open_step,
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
class BenchRunnerBase:
    def __init__(
        self,
        mb: bc.ModbusDriver,
        dbg: bc.DebugPort | None,
        args: argparse.Namespace,
        *,
        ui: BenchUIAdapter | None = None,
        telem: Any = None,
    ) -> None:
        self.mb = mb
        self.dbg = dbg
        self.args = args
        self.ui = ui
        self.telem = telem

        self.snap: bc.BoardSnapshot | None = None
        self.sys_ident: bc.SysIdentity | None = None
        self.od_profile: op.OdProfile | None = None
        self.od_entries: dict[int, op.EvaluatedOdObject] = {}
        self.cert = CertState()
        self.dirty_regs: set[int] = set()
        self.calibrated_regs: dict[int, int] = {}
        self.calibrated_hall_offset_ticks: int | None = None
        self.orig_sensor_regs: dict[int, int] = {}
        self.lock_touched = False
        self.nvm_flash_dirty = False
        self.motor_commanded = False

        # L3 跨步骤观测状态
        self.dir_sign: int | None = None
        self.measured_pole_ratio: float | None = None
        self.probed_u_safe_pu: float | None = None
        self.open_curr_verified: bool | None = None
        self.results: list[bc.CaseResult] = []
        self.calib_macros_text: str = ""

    def seed_from_trust(self, seed: dict[str, Any] | None) -> None:
        """从上位机会话信任缓存注入已验证的硬件令牌与探压/拖转上下文（供单步或续跑无缝衔接）。"""
        if not seed:
            return
        if seed.get("base_ok"):
            self.cert.base_ok = True
        if seed.get("cur_polarity_ok"):
            self.cert.cur_polarity_ok = True
        if seed.get("open_volt_ok"):
            self.cert.open_volt_ok = True
        if seed.get("commutation_ok"):
            self.cert.commutation_ok = True
        if seed.get("torque_ok"):
            self.cert.torque_ok = True
        if seed.get("hw_gate_bypassed"):
            self.cert.hw_gate_bypassed = True
        u_safe = seed.get("probed_u_safe_pu")
        if u_safe is not None and float(u_safe) > 0.0:
            self.probed_u_safe_pu = float(u_safe)
        if seed.get("open_curr_verified") is not None:
            self.open_curr_verified = bool(seed["open_curr_verified"])
        if seed.get("dir_sign") is not None:
            self.dir_sign = int(seed["dir_sign"])
        pr = seed.get("measured_pole_ratio")
        if pr is not None and float(pr) > 0.0:
            self.measured_pole_ratio = float(pr)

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
                return False, "目标缺少 0x0012 CAPS（非 PMSM SDK 固件），本工具仅支持 PMSM SDK"
            return False, f"无法读取 0x0012 CAPS: {msg_caps}"

        self.od_entries.clear()
        self.od_profile = None
        prof_arg = getattr(self.args, "profile", None)
        try:
            prof = op.load_od_profile(prof_arg) if prof_arg else op.auto_discover_profile(
                ident.board_tag_str,
                ident.od_schema_hash,
                ext_profile_id=ident.ext_profile_id_str,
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
            open_step=self._read_opt(mt.REG_OPEN_STEP),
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
        print(f"  │  内核能力掩码 (0xFE0C) : 0x{self.snap.caps:08X}")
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
        if self.snap.open_step is not None:
            orig_map[mt.REG_OPEN_STEP] = self.snap.open_step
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

    def finalize_calibration(self) -> None:
        """若本轮执行了在线标定 (calib)，汇总 .h 宏并引导用户处理在线 RAM / ABS NVM 固化。"""
        if not self.calibrated_regs or self.snap is None:
            return
        macro_lines: list[str] = []
        print("\n" + "=" * 78)
        print("  传感器标定宏汇总")
        print("-" * 78)
        if mt.REG_HALL_CW_SEQ in self.calibrated_regs:
            seq = mt.unpack_hall_seq(self.calibrated_regs[mt.REG_HALL_CW_SEQ])
            if seq is not None:
                c_arr = ", ".join(f"{x}U" for x in seq)
                line = f"#define PRESET_HALL_CW_SEQ            {{ {c_arr} }}"
                macro_lines.append(line)
                print(f"    {line}")
            if self.calibrated_hall_offset_ticks is not None:
                line_off = f"#define PRESET_HALL_ELEC_OFFSET_TICKS ({self.calibrated_hall_offset_ticks}U)"
                macro_lines.append(line_off)
                print(f"    {line_off}")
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
        if self.snap.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW) and macro_lines:
            line_cal = "#define PRESET_SENSOR_CALIBRATED      (1U)"
            macro_lines.append(line_cal)
            print(f"    {line_cal}")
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
        print("  PMSM SDK 台架标定与分级功能验收汇总")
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


