#!/usr/bin/env python3
"""
PMSM SDK — 台架验收带电开环、传感器标定、闭环与故障测试组 (L3~L5)
===================================================================
作为 Mixin 注入 `_bench_suite.BenchRunner`，覆盖 openloop / calib / torque / closedloop / fault。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import math
from pathlib import Path
import sys
import time
from typing import Any

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _bench_diag as bd  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _telem_proto as tp  # noqa: E402


class BenchMotionCasesMixin:
    """L3 openloop/calib、L4 torque/closedloop 与 L5 fault 测试用例集合。"""

    def _effective_u_open(self) -> float:
        probed = getattr(self, "probed_u_safe_pu", None)
        if probed is not None and probed > 0.0:
            return float(probed)
        return abs(float(self.args.u_open))

    def _effective_i_drag(self) -> float:
        raw = abs(float(getattr(self.args, "i_drag", 0.06)))
        guard_cap = max(0.03, float(self.args.iq_guard) * 0.50)
        return max(0.025, min(raw, 0.20, guard_cap))

    def _probe_safe_lock_voltage(self, u_cap: float, i_target: float) -> tuple[str, float, float, str]:
        """在 LOCK_AXIS (1) 下仅按电流模长 |I|=hypot(Id,Iq) 阶梯探压（对极性/相序错误完全免疫）。"""
        assert self.snap is not None
        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", self._effective_u_open(), 0.0, msg_rdy

        u_max = max(0.04, min(abs(float(u_cap)), 0.28))
        grid = [
            u for u in (0.015, 0.030, 0.045, 0.060, 0.075, 0.090, 0.105, 0.120, 0.140, 0.160, 0.180, 0.200, 0.220, 0.250, 0.280)
            if u <= u_max + 1e-6
        ]
        if not grid or abs(grid[-1] - u_max) > 0.005:
            grid.append(round(u_max, 3))

        cur_abort = max(i_target * 1.5, float(self.args.iq_guard) * 0.75)
        u_prev, i_prev = 0.0, 0.0
        u_found, i_found = grid[-1], 0.0
        outcome = "OK"
        reason = ""
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_LOCK_AXIS)
            if not ok_m:
                return "FAIL", u_found, 0.0, f"切至 LOCK_AXIS 失败: {msg_m}"
            ok_v0, msg_v0 = self.mb.write_vectors(0.0, 0.0, grid[0], 0.0)
            if not ok_v0:
                return "FAIL", u_found, 0.0, msg_v0
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", u_found, 0.0, f"使能 LOCK_AXIS 失败: {msg_en}"
            self.motor_commanded = True

            for u_try in grid:
                ok_v, msg_v = self.mb.write_vectors(0.0, 0.0, u_try, 0.0)
                if not ok_v:
                    outcome, reason = "FAIL", msg_v
                    break
                outcome, samples, reason = self.run_energized_window(0.18, max_abs_cur=self.args.iq_guard)
                if outcome != "OK":
                    break
                tail = samples[len(samples) // 2 :] if len(samples) >= 2 else samples
                if not tail:
                    continue
                avg_id = sum(s.id_pu for s in tail) / len(tail)
                avg_iq = sum(s.iq_pu for s in tail) / len(tail)
                i_mag = math.hypot(avg_id, avg_iq)
                print(f"    [探压] Ud=+{u_try:.3f} PU -> |I|={i_mag:.4f} PU (目标 {i_target:.3f} PU)")
                u_found, i_found = u_try, i_mag
                if i_mag >= i_target:
                    if i_mag > i_target * 1.25 and u_prev > 0.0 and i_mag > i_prev + 1e-4:
                        frac = (i_target - i_prev) / (i_mag - i_prev)
                        u_found = round(u_prev + (u_try - u_prev) * max(0.0, min(1.0, frac)), 3)
                        i_found = i_target
                    break
                if i_mag >= cur_abort:
                    break
                u_prev, i_prev = u_try, i_mag
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)
            self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)

        return outcome, max(0.015, u_found), i_found, reason

    def _resolve_open_drive_mode(self) -> tuple[str, int, str]:
        """根据配置与静止电流环 0.25 s 自检，决定开环强拖采用 OPEN_CURR (I/F) 还是 OPEN_VOLT (U_safe)。"""
        assert self.snap is not None
        pref = str(getattr(self.args, "open_drive", "auto")).strip().lower()
        if pref == "volt" or not self.has_mode(mt.CTRL_MODE_OPEN_CURR):
            return "OK", mt.CTRL_MODE_OPEN_VOLT, "OPEN_VOLT"
        if getattr(self, "open_curr_verified", None) is True:
            return "OK", mt.CTRL_MODE_OPEN_CURR, "OPEN_CURR (I/F)"
        if getattr(self, "open_curr_verified", None) is False and pref == "auto":
            return "OK", mt.CTRL_MODE_OPEN_VOLT, "OPEN_VOLT (已回退)"

        # 未验证过电流内环：先执行 0.25 s 静止 OPEN_CURR (OpenStep=0, Id=i_check, Iq=0) 自检
        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            if pref == "curr":
                return "FAIL", mt.CTRL_MODE_OPEN_CURR, msg_rdy
            return "OK", mt.CTRL_MODE_OPEN_VOLT, "OPEN_VOLT (就绪失败回退)"

        i_check = self._effective_i_drag()
        outcome = "OK"
        samples: list[bc.Zone0Sample] = []
        reason = ""
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        if self.snap.open_step is not None:
            self.dirty_regs.add(mt.REG_OPEN_STEP)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_OPEN_CURR)
            if not ok_m:
                outcome, reason = "FAIL", f"切至 OPEN_CURR 失败: {msg_m}"
            else:
                ok_s, _, msg_s = self.mb.write_u32(mt.REG_OPEN_STEP, 0)
                ok_v, msg_v = self.mb.write_vectors(+i_check, 0.0, 0.0, 0.0) if ok_s else (False, msg_s)
                if not ok_v:
                    outcome, reason = "FAIL", msg_v
                else:
                    ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
                    if not ok_en:
                        outcome, reason = "FAIL", f"使能静止 OPEN_CURR 失败: {msg_en}"
                    else:
                        self.motor_commanded = True
                        outcome, samples, reason = self.run_energized_window(0.25, max_abs_cur=self.args.iq_guard)
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.snap.open_step is not None and self.mb.write_u32(mt.REG_OPEN_STEP, self.snap.open_step)[0]:
                self.dirty_regs.discard(mt.REG_OPEN_STEP)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)
            self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)

        if outcome == "ESTOP":
            return "ABORT", mt.CTRL_MODE_OPEN_CURR, reason

        tail = samples[len(samples) // 2 :] if len(samples) >= 2 else samples
        avg_id = (sum(s.id_pu for s in tail) / len(tail)) if tail else 0.0
        avg_iq = (sum(s.iq_pu for s in tail) / len(tail)) if tail else 0.0
        healthy = (
            outcome == "OK"
            and len(tail) >= 2
            and (0.45 * i_check <= avg_id <= 1.65 * i_check)
            and (abs(avg_iq) <= max(0.025, 0.50 * i_check))
        )
        if healthy:
            self.open_curr_verified = True
            print(f"  [I/F 自检] 静止 OPEN_CURR 电流环闭稳 (Id={avg_id:+.4f}/{i_check:.4f}, Iq={avg_iq:+.4f} PU) -> 启用 OPEN_CURR (I/F) 强拖")
            return "OK", mt.CTRL_MODE_OPEN_CURR, "OPEN_CURR (I/F)"

        self.open_curr_verified = False
        diag_txt = (
            f"静止 OPEN_CURR 电流环自检未达标 (outcome={outcome}, Id={avg_id:+.4f}/目标 {i_check:.4f}, Iq={avg_iq:+.4f} PU"
            + (f", {reason}" if reason else "")
            + ")"
        )
        if pref == "curr":
            return "FAIL", mt.CTRL_MODE_OPEN_CURR, diag_txt
        print(f"  [I/F 自检] {diag_txt} -> 自动回退 OPEN_VOLT (U_safe={self._effective_u_open():.3f} PU)")
        return "OK", mt.CTRL_MODE_OPEN_VOLT, "OPEN_VOLT (自动回退)"

    def _o01_lock_polarity(self) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_cap(bc.CAP_HW_PHASE_CUR) or not self.has_mode(mt.CTRL_MODE_LOCK_AXIS):
            return "SKIP", "固件不支持相电流采样或 LOCK_AXIS 模式"

        i_probe = self._effective_i_drag()
        u_cap = max(abs(float(self.args.u_open)), 0.22)
        u0 = abs(float(self.args.u_open))
        auto_probed = False
        probe_note = ""
        while True:
            gate_lines = (
                [
                    f"模式: LOCK_AXIS ({mt.CTRL_MODE_LOCK_AXIS})，先执行 0° 阶梯自适应探压（目标模长 |I|≈{i_probe:.3f} PU，上限 {u_cap:.2f} PU，对极性错误免疫），",
                    "随后以探得的安全电压 U_safe 依次施加 V1(+Ud)/V2(+Uq)/V3(-Ud) 三组静态矢量，每组保持 0.85 s。",
                    f"软护栏: |Id|,|Iq| <= {self.args.iq_guard:.2f} PU；转子会随矢量轻微对齐至 0°/90°/180° 电角。",
                ]
                if not auto_probed
                else [
                    f"模式: LOCK_AXIS ({mt.CTRL_MODE_LOCK_AXIS})，使用抬升后电压 U={u0:.3f} PU 复测 3 组静态矢量：",
                    f"  V1: Ud=+{u0:.3f}, Uq=0.000 PU  |  V2: Ud=0.000, Uq=+{u0:.3f} PU  |  V3: Ud=-{u0:.3f}, Uq=0.000 PU",
                    f"软护栏: |Id|,|Iq| <= {self.args.iq_guard:.2f} PU。",
                ]
            )
            choice = self.prompt_gate("LOCK_AXIS 自适应探压与三矢量电流采样极性核验", gate_lines, is_motion=True)
            if choice == "skip":
                return "SKIP", "用户跳过"

            if not auto_probed:
                print(f"  -> [0/3] 自适应阶梯探压 (目标 |I|≈{i_probe:.3f} PU, 上限 {u_cap:.2f} PU)...")
                p_out, u_safe, i_mag, p_reason = self._probe_safe_lock_voltage(u_cap, i_probe)
                if p_out == "ESTOP":
                    return "ABORT", p_reason
                if p_out != "OK":
                    return "FAIL", f"自适应探压中断: {p_reason}"
                u0 = u_safe
                auto_probed = True
                probe_note = f"自适应探压 U_safe={u0:.3f} PU (|I|={i_mag:.3f} PU); "
                print(f"  -> 自适应探压完成: U_safe={u0:.3f} PU (|I|={i_mag:.4f} PU)")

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
                ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_LOCK_AXIS)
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
                self.probed_u_safe_pu = u0
                self.args.u_open = u0
                self.cert.cur_polarity_ok = True
                return "PASS", f"{probe_note}{diag.summary}"

            if diag.code == "NO_CURRENT" and u0 < 0.28:
                next_u = min(round(u0 + 0.04, 3), 0.28)
                ans = self._ask_choice(
                    "开环电流偏小，是否抬升测试电压复测 O01",
                    [
                        "若死区压降较大或电机电阻偏大，可适当抬高电压提高信噪比。",
                        f"拟将开环电压由 {u0:.3f} PU 抬升至 {next_u:.3f} PU 立即复测。",
                    ],
                    [("y", f"▶ 抬升至 {next_u:.3f} PU 复测"), ("n", "✕ 中止")],
                    f"  提示: 若死区压降较大或绕组电阻偏大，可适当抬高电压提高信噪比。\n"
                    f"  是否将开环测试电压抬升至 {next_u:.3f} PU 立即复测 O01？[Enter/y=复测 | n=中止]: ",
                    is_motion=True,
                )
                if ans in ("", "y"):
                    u0 = next_u
                    probe_note = f"U={u0:.3f} PU; "
                    self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)
                    continue

            return "FAIL", f"{diag.code}: {diag.summary} | {diag.recommendation}"

    def _resolve_open_step_q16(self) -> int:
        assert self.snap is not None
        if self.args.open_step is not None:
            return int(round(abs(self.args.open_step) * 65536.0))
        if self.snap.open_step is not None and (4 * 65536 <= self.snap.open_step <= 20 * 65536):
            return self.snap.open_step
        return 12 * 65536

    def _run_open_volt_drag(
        self,
        *,
        title: str,
        target_elec_revs: float,
        max_duration_s: float = 6.5,
        allow_skip: bool = True,
    ) -> tuple[str, dict[str, Any]]:
        assert self.snap is not None
        u_open = self._effective_u_open()
        i_drag = self._effective_i_drag()
        open_step_q16 = self._resolve_open_step_q16()

        st_drv, drive_mode, drive_label = self._resolve_open_drive_mode()
        if st_drv != "OK":
            return st_drv, {"reason": drive_label}
        use_curr = drive_mode == mt.CTRL_MODE_OPEN_CURR
        exc_txt = f"Id=+{i_drag:.3f} PU, Iq=0 (I/F 恒流)" if use_curr else f"Ud=+{u_open:.3f} PU, Uq=0 (开环电压)"

        choice = self.prompt_gate(
            title,
            [
                f"模式: {drive_label} ({drive_mode}), {exc_txt}, OPEN_STEP={open_step_q16 / 65536.0:.1f} ticks/拍。",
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
        if self.snap.open_step is not None:
            self.dirty_regs.add(mt.REG_OPEN_STEP)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, drive_mode)
            if not ok_m:
                return "FAIL", {"reason": f"切至 {drive_label} 失败: {msg_m}"}
            ok_step, _, msg_step = self.mb.write_u32(mt.REG_OPEN_STEP, open_step_q16)
            if not ok_step:
                return "FAIL", {"reason": f"写 OPEN_STEP 失败: {msg_step}"}
            ok_v, msg_v = (
                self.mb.write_vectors(+i_drag, 0.0, 0.0, 0.0)
                if use_curr
                else self.mb.write_vectors(0.0, 0.0, +u_open, 0.0)
            )
            if not ok_v:
                return "FAIL", {"reason": msg_v}
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", {"reason": f"使能 {drive_label} 失败: {msg_en}"}
            self.motor_commanded = True
            outcome, samples, reason = self.run_energized_window(
                max_duration_s,
                max_abs_cur=self.args.iq_guard,
                stop_on_done=reached_target,
            )
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.snap.open_step is not None and self.mb.write_u32(mt.REG_OPEN_STEP, self.snap.open_step)[0]:
                self.dirty_regs.discard(mt.REG_OPEN_STEP)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

        if outcome != "OK":
            return outcome, {"reason": reason, "samples": samples}
        if len(samples) < 4:
            return "FAIL", {"reason": f"{drive_label} 采样帧数过少"}

        start_idx = min(2, len(samples) // 6)
        seg = samples[start_idx:]
        pos_delta = bc.wrap_delta_s32(seg[-1].pos_fbk, seg[0].pos_fbk)
        elec_seg = sum(bc.wrap_delta_u16(b.elec_ticks, a.elec_ticks) for a, b in zip(seg, seg[1:]))
        avg_spd = sum(s.spd_pu for s in seg) / len(seg)
        return "OK", {
            "drive_label": drive_label,
            "elec_revs": elec_seg / 65536.0,
            "pos_delta_ticks": pos_delta,
            "mech_revs": pos_delta / 65536.0,
            "avg_spd_pu": avg_spd,
        }

    def _o02_open_volt_check(self, *, allow_reversed: bool) -> tuple[str, str]:
        assert self.snap is not None
        if not self.has_mode(mt.CTRL_MODE_OPEN_VOLT) and not self.has_mode(mt.CTRL_MODE_OPEN_CURR):
            return "SKIP", "固件不支持 OPEN_VOLT / OPEN_CURR 开环强拖模式"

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
        outcome, info = self._run_open_volt_drag(
            title="OPEN_VOLT 低速拖转（传感器接线与转向检测）",
            target_elec_revs=target_elec_revs,
            max_duration_s=6.5,
        )
        if outcome == "SKIP":
            return "SKIP", "用户跳过"
        if outcome == "ESTOP":
            return "ABORT", info.get("reason", "用户急停")
        if outcome != "OK":
            return "FAIL", info.get("reason", "OPEN_VOLT 拖转异常")

        elec_revs: float = info["elec_revs"]
        mech_revs: float = info["mech_revs"]
        avg_spd: float = info["avg_spd_pu"]
        if elec_revs < 1.5:
            return "FAIL", f"开环虚拟电角步进不足 ({elec_revs:.2f} 电圈)"

        if self.snap.sensor_type == mt.SENSOR_NONE:
            self.cert.open_volt_ok = True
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
            f"[{info.get('drive_label', 'OPEN')}] 指令 {elec_revs:.2f} 电圈 -> 传感 {mech_revs:+.3f} 机圈, 方向={dir_txt}, "
            f"平均 Spd={avg_spd:+.3f} PU, 电/机比={ratio:.2f}{ratio_warn}"
        )
        self.cert.open_volt_ok = True
        return ("WARN" if ratio_warn else "PASS"), detail

    def _lock_axis_zero(self, title: str) -> tuple[bool, str]:
        assert self.snap is not None
        u0 = self._effective_u_open()
        self.prompt_gate(
            title,
            [
                f"模式: LOCK_AXIS ({mt.CTRL_MODE_LOCK_AXIS})，两段式消除 180° 死区并精确锁至 0° 电角：",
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
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_LOCK_AXIS)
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

    def _resolve_slow_open_step_q16(self, target_elec_hz: float = 2.0) -> int:
        foc_hz = (
            float(self.sys_ident.foc_freq_hz)
            if (self.sys_ident is not None and self.sys_ident.foc_freq_hz > 0)
            else 20000.0
        )
        ticks_per_foc = max(2.0, min(10.0, float(target_elec_hz) * 65536.0 / foc_hz))
        step_q16 = int(round(ticks_per_foc * 65536.0))
        if self.args.open_step is not None:
            user_q16 = int(round(abs(float(self.args.open_step)) * 65536.0))
            step_q16 = max(2 * 65536, min(step_q16, user_q16))
        return step_q16

    def _run_open_volt_sweep_leg(
        self,
        *,
        direction: int,
        u_open: float,
        open_step_q16: int,
        target_elec_revs: float,
        max_duration_s: float = 6.5,
        drive_mode: int = mt.CTRL_MODE_OPEN_VOLT,
        i_drag: float | None = None,
    ) -> tuple[str, list[bc.Zone0Sample], str]:
        """执行单向无门控弹窗的纯开环扫沿段（支持 OPEN_CURR I/F 与 OPEN_VOLT；direction=+1/-1）。"""
        assert self.snap is not None
        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", [], msg_rdy

        use_curr = drive_mode == mt.CTRL_MODE_OPEN_CURR
        mode_name = "OPEN_CURR" if use_curr else "OPEN_VOLT"
        id_cmd = abs(float(i_drag)) if i_drag is not None else self._effective_i_drag()
        signed_step = abs(int(open_step_q16)) if direction >= 0 else -abs(int(open_step_q16))
        elec_travel = 0
        prev_elec: int | None = None
        target_ticks = int(round(abs(float(target_elec_revs)) * 65536.0))

        def reached_target(buf: list[bc.Zone0Sample]) -> bool:
            nonlocal elec_travel, prev_elec
            cur = buf[-1].elec_ticks
            if prev_elec is not None:
                delta = bc.wrap_delta_u16(cur, prev_elec)
                elec_travel += delta if direction >= 0 else -delta
            prev_elec = cur
            return elec_travel >= target_ticks

        outcome = "OK"
        samples: list[bc.Zone0Sample] = []
        reason = ""
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        if self.snap.open_step is not None:
            self.dirty_regs.add(mt.REG_OPEN_STEP)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, drive_mode)
            if not ok_m:
                return "FAIL", [], f"切至 {mode_name} 失败: {msg_m}"
            ok_step, _, msg_step = self.mb.write_u32(mt.REG_OPEN_STEP, signed_step & 0xFFFFFFFF)
            if not ok_step:
                return "FAIL", [], f"写 OPEN_STEP={signed_step} 失败: {msg_step}"
            ok_v, msg_v = (
                self.mb.write_vectors(+id_cmd, 0.0, 0.0, 0.0)
                if use_curr
                else self.mb.write_vectors(0.0, 0.0, abs(u_open), 0.0)
            )
            if not ok_v:
                return "FAIL", [], msg_v
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", [], f"使能 {mode_name} 失败: {msg_en}"
            self.motor_commanded = True
            outcome, samples, reason = self.run_energized_window(
                max_duration_s,
                max_abs_cur=self.args.iq_guard,
                stop_on_done=reached_target,
            )
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.snap.open_step is not None and self.mb.write_u32(mt.REG_OPEN_STEP, self.snap.open_step)[0]:
                self.dirty_regs.discard(mt.REG_OPEN_STEP)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)
            self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)

        return outcome, samples, reason

    def _lock_axis_at_angle(
        self,
        angle_deg: float,
        u0: float,
        *,
        hold_s: float = 0.45,
        prebias: bool = False,
    ) -> tuple[str, str]:
        """在 LOCK_AXIS (1) 纯开环下将定子矢量施加至指定电角度 angle_deg 并平滑释放。"""
        assert self.snap is not None
        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", msg_rdy

        if self.has_cap(bc.CAP_HW_BRAKE) and self.snap.stop_mode is not None:
            self.dirty_regs.add(mt.REG_STOP_MODE)
            self.mb.write_u16(mt.REG_STOP_MODE, 1)

        rad = math.radians(angle_deg)
        ud = abs(u0) * math.cos(rad)
        uq = abs(u0) * math.sin(rad)

        outcome = "OK"
        reason = ""
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_LOCK_AXIS)
            if not ok_m:
                return "FAIL", f"切至 LOCK_AXIS 失败: {msg_m}"
            if prebias:
                pre_rad = math.radians(angle_deg + 90.0)
                ok_v0, msg_v0 = self.mb.write_vectors(0.0, 0.0, abs(u0) * math.cos(pre_rad), abs(u0) * math.sin(pre_rad))
                if not ok_v0:
                    return "FAIL", msg_v0
                ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
                if not ok_en:
                    return "FAIL", f"使能 LOCK_AXIS 失败: {msg_en}"
                self.motor_commanded = True
                outcome, _, reason = self.run_energized_window(0.25, max_abs_cur=self.args.iq_guard)
                if outcome == "OK":
                    ok_v1, msg_v1 = self.mb.write_vectors(0.0, 0.0, ud, uq)
                    if not ok_v1:
                        outcome, reason = "FAIL", msg_v1
                    else:
                        outcome, _, reason = self.run_energized_window(hold_s, max_abs_cur=self.args.iq_guard)
            else:
                ok_v1, msg_v1 = self.mb.write_vectors(0.0, 0.0, ud, uq)
                if not ok_v1:
                    return "FAIL", msg_v1
                ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
                if not ok_en:
                    return "FAIL", f"使能 LOCK_AXIS 失败: {msg_en}"
                self.motor_commanded = True
                outcome, _, reason = self.run_energized_window(hold_s, max_abs_cur=self.args.iq_guard)
        finally:
            self.emergency_stop(reason if outcome != "OK" else "")
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)
            self.wait_state((bc.STATE_READY,), timeout_s=2.0, require_quiescent=True)

        return outcome, reason

    def _read_hall_code_stopped(self, cur_seq: tuple[int, ...]) -> tuple[int | None, str]:
        """在停机 READY 态（零发波，0U 亦放行）通过旋转探针表读取当前物理原始霍尔码 1..6。"""
        assert self.snap is not None
        self.dirty_regs.add(mt.REG_CTRL_MODE)
        ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_VOLTAGE)
        if not ok_m:
            return None, f"停机态切 VOLTAGE 读传感器电角失败: {msg_m}"
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        self.dirty_regs.add(mt.REG_HALL_CW_SEQ)
        for shift in (1, 2):
            probe_seq = bd.rotate_hall_seq(cur_seq, shift)
            ok_wp, _, msg_wp = self.mb.write_u32(mt.REG_HALL_CW_SEQ, mt.pack_hall_seq(probe_seq))
            if not ok_wp:
                return None, f"写入 Hall 探针序列失败: {msg_wp}"
            time.sleep(0.04)
            ok_e1, e1, _, msg_e1 = self.mb.read_u32(mt.REG_ELEC_ANGLE)
            time.sleep(0.02)
            ok_e2, e2, _, msg_e2 = self.mb.read_u32(mt.REG_ELEC_ANGLE)
            if not ok_e1 or e1 is None or not ok_e2 or e2 is None:
                return None, f"读取霍尔电角失败: {msg_e1 or msg_e2}"
            if abs(bc.wrap_delta_u16(e2, e1)) > 200:
                self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
                continue
            idx0, _ = bd.infer_hall_sector_index(e2)
            if idx0 is not None:
                return int(probe_seq[idx0]), ""
        return None, "停机态未能读得有效 HALL_ANGLE_CENTER（疑似卡在边沿或转子仍在微动）"

    def _prepare_hall_geo_stream(self) -> tuple[int, int, tp.TelemSchema, float] | None:
        """尝试启用高速 DATA 通道的 hall_v2 遥测组（如 32: BIN_HALL_GEO）供纯开环扫沿直读 hall_raw。"""
        telem = getattr(self, "telem", None)
        if telem is None or not telem.is_connected():
            return None

        foc_hz = (
            float(self.sys_ident.foc_freq_hz)
            if (self.sys_ident is not None and self.sys_ident.foc_freq_hz > 0)
            else 20000.0
        )
        profile = getattr(telem, "board_profile", None)
        gid: int | None = None
        schema: tp.TelemSchema | None = None

        if profile is not None and getattr(profile, "telem_groups", None) is not None:
            for g in profile.telem_groups.custom:
                if g.flags_layout in tp.HALL_FLAGS_LAYOUTS and g.mode == "bin32":
                    cand = tp.resolve_telem_schema(
                        g.id,
                        sensor_type=mt.SENSOR_HALL,
                        has_adrc=getattr(telem, "has_adrc", False),
                        profile=profile,
                    )
                    if cand is not None:
                        gid = int(g.id)
                        schema = cand
                        break

        if schema is None:
            cand32 = tp.resolve_telem_schema(
                32,
                sensor_type=mt.SENSOR_HALL,
                has_adrc=getattr(telem, "has_adrc", False),
                profile=profile,
            )
            if cand32 is not None and cand32.flags_layout in tp.HALL_FLAGS_LAYOUTS:
                gid = 32
                schema = cand32

        if gid is None or schema is None:
            return None

        div = max(1, int(round(foc_hz / 5000.0)))
        telem.begin_reconfig()
        try:
            ok_d, _, _ = self.mb.write_u32(mt.REG_TELEM_DIV, div)
            ok_g, _, _ = self.mb.write_u32(mt.REG_TELEM_GROUP, gid)
            if not ok_d or not ok_g:
                telem.cancel_reconfig()
                return None
        except Exception:
            telem.cancel_reconfig()
            return None

        telem.flush_rx()
        telem.configure_stream(schema_id=gid, fs_foc_hz=foc_hz, div=div, clear_ring=True)
        base_cnt = telem.frame_counter()
        deadline = time.monotonic() + 1.2
        while time.monotonic() < deadline:
            if not telem.is_connected():
                break
            if telem.frame_counter() > base_cnt:
                return gid, div, schema, foc_hz
            time.sleep(0.015)

        self.mb.write_u32(mt.REG_TELEM_GROUP, 0)
        telem.configure_stream(protocol="off", schema_id=0, clear_ring=False)
        return None

    def _run_voltage_symmetry_pair(
        self,
        *,
        u_volt: float,
        duration_s: float = 1.4,
        ask_gate: bool = True,
    ) -> tuple[str, float, float, str]:
        assert self.snap is not None
        if not self.has_mode(mt.CTRL_MODE_VOLTAGE):
            return "SKIP", 0.0, 0.0, "固件不支持 VOLTAGE 模式"

        if ask_gate:
            c = self.prompt_gate(
                "VOLTAGE 有角换相电压直驱 ±Uq 正反转对称性核验",
                [
                    f"模式: VOLTAGE ({mt.CTRL_MODE_VOLTAGE}，有角换相电压直驱/无电流环), Ud=0, 依次施加 Uq=+{u_volt:.3f} PU 与 Uq=-{u_volt:.3f} PU，各 {duration_s:.1f} s。",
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
                    ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_VOLTAGE)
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
        if not self.has_mode(mt.CTRL_MODE_OPEN_VOLT) and not self.has_mode(mt.CTRL_MODE_OPEN_CURR):
            return "SKIP", "固件不支持 OPEN_VOLT / OPEN_CURR 模式"
        u_open = self._effective_u_open()
        i_drag = self._effective_i_drag()
        open_step_q16 = self._resolve_open_step_q16()
        st_drv, drive_mode, drive_label = self._resolve_open_drive_mode()
        if st_drv != "OK":
            return st_drv, drive_label
        use_curr = drive_mode == mt.CTRL_MODE_OPEN_CURR
        exc_txt = f"Id=+{i_drag:.3f} PU, Iq=0" if use_curr else f"Ud=+{u_open:.3f} PU, Uq=0"
        if self.prompt_gate(
            f"{drive_label} 运行态写参数与 NVM 门禁",
            [
                f"模式: {drive_label} ({drive_mode}), {exc_txt}, OPEN_STEP={open_step_q16 / 65536.0:.1f} ticks/拍（复用已验证开环参数，无飞车风险）。",
                f"软护栏: |Id|,|Iq| <= {self.args.iq_guard:.2f} PU；进入 RUN 后自动尝试写 0x0200=12345（预期异常 0x06），并校验 NVM 保存被拒 (-3)，随后立即停机。",
            ],
            is_motion=True,
        ) == "skip":
            return "SKIP", "用户跳过"

        ok_rdy, _, msg_rdy = self._ensure_ready_for_motion()
        if not ok_rdy:
            return "FAIL", msg_rdy

        self.dirty_regs.add(mt.REG_CTRL_MODE)
        if self.snap.open_step is not None:
            self.dirty_regs.add(mt.REG_OPEN_STEP)
        try:
            ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, drive_mode)
            if not ok_m:
                return "FAIL", f"切至 {drive_label} 失败: {msg_m}"
            ok_step, _, msg_step = self.mb.write_u32(mt.REG_OPEN_STEP, open_step_q16)
            if not ok_step:
                return "FAIL", f"写 OPEN_STEP 失败: {msg_step}"
            ok_v, msg_v = (
                self.mb.write_vectors(+i_drag, 0.0, 0.0, 0.0)
                if use_curr
                else self.mb.write_vectors(0.0, 0.0, +u_open, 0.0)
            )
            if not ok_v:
                return "FAIL", msg_v
            ok_en, _, msg_en = self.mb.write_u16(mt.REG_RUN_CMD, 1)
            if not ok_en:
                return "FAIL", f"使能 {drive_label} 失败: {msg_en}"
            self.motor_commanded = True

            ok_run, s_run = self.wait_state((bc.STATE_RUN,), timeout_s=2.0)
            if not ok_run or s_run is None:
                return "FAIL", "未进入 RUN 态"
            if s_run.fault != 0:
                return "FAIL", f"{drive_label} 运行态触发故障: {mt.decode_fault_bits(s_run.fault)}"
            if max(abs(s_run.id_pu), abs(s_run.iq_pu)) > self.args.iq_guard:
                return "FAIL", f"{drive_label} 电流超护栏 (Id={s_run.id_pu:+.3f}, Iq={s_run.iq_pu:+.3f} PU)"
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
            return "PASS", f"{drive_label} RUN 态 QUIESCENT=0, 写 LD_PU 返回 0x06, NVM 拒绝 ({det_nvm})"
        finally:
            self.emergency_stop()
            if self.snap.open_step is not None and self.mb.write_u32(mt.REG_OPEN_STEP, self.snap.open_step)[0]:
                self.dirty_regs.discard(mt.REG_OPEN_STEP)
            if self.mb.write_u16(mt.REG_CTRL_MODE, self.snap.ctrl_mode)[0]:
                self.dirty_regs.discard(mt.REG_CTRL_MODE)

    def _o04_voltage_verify(self) -> tuple[str, str]:
        assert self.snap is not None
        if self.snap.sensor_type == mt.SENSOR_NONE:
            return "SKIP", "无位置传感器 (NONE)，跳过有角电压核验"
        if not self.has_mode(mt.CTRL_MODE_VOLTAGE):
            return "SKIP", "固件不支持 VOLTAGE 模式"

        u_volt = self._effective_u_open()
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
            self.record_direct("O02_open_volt", "openloop", "OPEN_VOLT 传感接线与转向认证", "BLOCKED", "前置 O01 电流采样极性未通过，已阻断")
            self.record_direct("O03_run_gate", "openloop", "OPEN_VOLT 运行态写参数与 NVM 门禁", "BLOCKED", "前置 O01 电流采样极性未通过，已阻断")
            self.record_direct("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", "BLOCKED", "前置 O01 电流采样极性未通过，已阻断")
            return

        st2 = self.run_case(
            "O02_open_volt",
            "openloop",
            "OPEN_VOLT 传感接线与正向认证",
            lambda: self._o02_open_volt_check(allow_reversed=False),
        )
        if st2 in ("FAIL", "ABORT"):
            self.record_direct("O03_run_gate", "openloop", "OPEN_VOLT 运行态写参数与 NVM 门禁", "BLOCKED", "前置 O02 拖转/转向未通过，已阻断")
            self.record_direct("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", "BLOCKED", "前置 O02 拖转/转向未通过，已阻断")
            return

        st3 = self.run_case("O03_run_gate", "openloop", "OPEN_VOLT 运行态写参数与 NVM 门禁", self._o03_run_gate)
        if st3 == "ABORT":
            self.record_direct("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", "BLOCKED", "前置 O03 用户急停中止，已阻断")
            return

        self.run_case("O04_voltage_sym", "openloop", "VOLTAGE ±Uq 双向换相对称认证", self._o04_voltage_verify)

    # --------------------------------------------------------
    # L3b: calib（100% 纯开环极性检查与传感器标定，0U/1U 均适用，输出 .h 宏）
    # --------------------------------------------------------
    def _calib_hall_via_open_volt_sweep(
        self,
        gid: int,
        div: int,
        schema: tp.TelemSchema,
        foc_hz: float,
    ) -> tuple[str, str]:
        """方式 1（主链路）：利用 DATA 遥测直读 hall_raw，执行双向慢速开环 (OPEN_CURR/OPEN_VOLT) 扫沿消摩擦求解 CWSequence 与偏置。"""
        assert self.snap is not None
        u_open = self._effective_u_open()
        i_drag = self._effective_i_drag()
        open_slow = self._resolve_slow_open_step_q16(target_elec_hz=2.0)
        telem = getattr(self, "telem", None)
        assert telem is not None

        st_drv, drive_mode, drive_label = self._resolve_open_drive_mode()
        if st_drv != "OK":
            self.mb.write_u32(mt.REG_TELEM_GROUP, 0)
            try:
                telem.configure_stream(protocol="off", schema_id=0, clear_ring=False)
            except Exception:
                pass
            return st_drv, drive_label
        use_curr = drive_mode == mt.CTRL_MODE_OPEN_CURR
        exc_txt = f"Id=+{i_drag:.3f} PU, Iq=0 (I/F 恒流)" if use_curr else f"Ud=+{u_open:.3f} PU, Uq=0 (开环电压)"

        gate = self.prompt_gate(
            f"HALL 纯开环双向 {drive_label} 扫沿标定（零闭环/零 VOLTAGE）",
            [
                f"模式: {drive_label} ({drive_mode}) + 高速遥测组 {gid} (hall_raw @ {foc_hz / div:.0f} Hz)，100% 纯开环（PRESET_SENSOR_CALIBRATED=0U 可跑）。",
                f"施加 {exc_txt}, OPEN_STEP=±{open_slow / 65536.0:.1f} ticks/拍，正反各慢拖 2.6 电圈。",
                "算法对 6 条物理霍尔跳变沿取正反均值抵消负载/摩擦滞后，直接解出唯一 CWSequence 与连续安装偏移。",
            ],
            is_motion=True,
        )
        if gate == "skip":
            self.mb.write_u32(mt.REG_TELEM_GROUP, 0)
            try:
                telem.configure_stream(protocol="off", schema_id=0, clear_ring=False)
            except Exception:
                pass
            return "SKIP", "用户跳过 HALL 纯开环双向扫沿标定"

        rec: dict[str, Any] | None = None
        try:
            telem.start_recording("hall_idle")
            print(f"  -> [1/2] 正向慢速 {drive_label} 扫沿 (2.6 电圈)...")
            telem.set_recording_phase("hall_fwd")
            out_f, _, msg_f = self._run_open_volt_sweep_leg(
                direction=+1,
                u_open=u_open,
                open_step_q16=open_slow,
                target_elec_revs=2.6,
                max_duration_s=6.5,
                drive_mode=drive_mode,
                i_drag=i_drag,
            )
            telem.set_recording_phase("hall_gap")
            if out_f == "ESTOP":
                return "ABORT", msg_f
            if out_f != "OK":
                return "FAIL", f"正向 {drive_label} 扫沿失败: {msg_f}"

            print(f"  -> [2/2] 反向慢速 {drive_label} 扫沿 (2.6 电圈)...")
            telem.set_recording_phase("hall_rev")
            out_r, _, msg_r = self._run_open_volt_sweep_leg(
                direction=-1,
                u_open=u_open,
                open_step_q16=open_slow,
                target_elec_revs=2.6,
                max_duration_s=6.5,
                drive_mode=drive_mode,
                i_drag=i_drag,
            )
            telem.set_recording_phase("hall_end")
            if out_r == "ESTOP":
                return "ABORT", msg_r
            if out_r != "OK":
                return "FAIL", f"反向 {drive_label} 扫沿失败: {msg_r}"
        finally:
            try:
                rec = telem.stop_recording()
            except Exception:
                rec = None
            self.mb.write_u32(mt.REG_TELEM_GROUP, 0)
            try:
                telem.configure_stream(protocol="off", schema_id=0, clear_ring=False)
            except Exception:
                pass

        if rec is None or not rec.get("bin_frames"):
            return "FAIL", "未录得有效 BIN_HALL_GEO 遥测帧，无法执行双向扫沿解算"

        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, foc_hz, expected_div=div)
        phases = list(rec["phases"])
        elec_arr = cols.get("elec_angle_deg")
        if elec_arr is None:
            elec_arr = cols.get("elec_angle")
        if elec_arr is None:
            for f in schema.fields:
                if f.name == "elec_angle" or f.kind == "angle_deg":
                    elec_arr = cols.get(f.col_name)
                    if elec_arr is not None:
                        break
        hall_arr = cols.get("hall_raw")
        if elec_arr is None or hall_arr is None:
            return "FAIL", f"遥测组 {gid} 缺少 elec_angle_deg 或 hall_raw 字段 (实际键: {sorted(cols.keys())})"

        n_frames = min(len(phases), len(elec_arr), len(hall_arr))
        fwd_idx = [i for i in range(n_frames) if phases[i] == "hall_fwd"]
        rev_idx = [i for i in range(n_frames) if phases[i] == "hall_rev"]
        # 丢弃每段前 18% 起步过渡拍（约 0.45 电圈），只保留稳态跟转的 ~2.1 电圈
        fwd_idx = fwd_idx[len(fwd_idx) // 5 :]
        rev_idx = rev_idx[len(rev_idx) // 5 :]
        fwd_e = [float(elec_arr[i]) for i in fwd_idx]
        fwd_h = [int(hall_arr[i]) for i in fwd_idx]
        rev_e = [float(elec_arr[i]) for i in rev_idx]
        rev_h = [int(hall_arr[i]) for i in rev_idx]

        res = bd.analyze_hall_open_volt_sweep(fwd_e, fwd_h, rev_e, rev_h, min_stable_samples=3)
        if not res.ok:
            return "FAIL", res.reason

        packed = mt.pack_hall_seq(res.cw_seq)
        ok_w, _, msg_w = self.mb.write_u32(mt.REG_HALL_CW_SEQ, packed)
        if not ok_w:
            return "FAIL", f"写入 0x021A=0x{packed:08X} 失败: {msg_w}"
        self.calibrated_regs[mt.REG_HALL_CW_SEQ] = packed
        self.dirty_regs.discard(mt.REG_HALL_CW_SEQ)
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        # 若实测残余中心偏置 < 8° 视作标准 0° 安装（输出 0U）；否则显式输出实测偏移 ticks（覆盖 30° 偏置电机）
        out_off_ticks = 0 if abs(res.offset_deg) < 8.0 else res.elec_offset_ticks
        self.calibrated_hall_offset_ticks = out_off_ticks
        self.cert.commutation_ok = True

        w_txt = "/".join(f"{w:.1f}°" for w in res.sector_widths_deg)
        drops = int(seq_stats.get("dropped_frames", 0))
        print(
            f"  [HALL 纯开环扫沿] CWSequence={list(res.cw_seq)} (0x{packed:08X}) | "
            f"残余偏置={res.offset_deg:+.1f}° (输出 PRESET_HALL_ELEC_OFFSET_TICKS={out_off_ticks}U)"
        )
        print(
            f"  [HALL 边沿诊断] 正沿={res.fwd_edge_count}, 反沿={res.rev_edge_count}, "
            f"均值滞后角={res.mean_lag_deg:+.1f}°, 扇区宽=[{w_txt}], 丢帧={drops}"
        )
        off_note = f", ElecOffset={out_off_ticks}U ({res.offset_deg:+.1f}°)" if out_off_ticks != 0 else f", 偏置={res.offset_deg:+.1f}°(归零)"
        return "PASS", f"纯开环双向扫沿 ({drive_label}): CWSequence={list(res.cw_seq)} (0x{packed:08X}){off_note}, 滞后={res.mean_lag_deg:+.1f}°"

    def _calib_hall_via_multilock(self, cur_seq: tuple[int, ...]) -> tuple[str, str]:
        """单口 CMD 纯开环兜底：LOCK_AXIS 六点静态锁轴（0° 组踩沿时自动切 30° 偏置组），零 VOLTAGE 依赖。"""
        u0 = self._effective_u_open()
        gate = self.prompt_gate(
            "HALL 纯开环多点 LOCK_AXIS 静态标定（未连 DATA 通道自动兜底）",
            [
                "当前未连接 DATA 高速遥测通道，自动切换至纯开环多点 LOCK_AXIS 标定（零 VOLTAGE 依赖，0U 可跑）。",
                f"依次施加 0°/60°/120°/180°/240°/300° 静态矢量 (U={u0:.3f} PU)；若遇 30° 霍尔交界自动补测 30° 偏置六点。",
            ],
            is_motion=True,
        )
        if gate == "skip":
            return "SKIP", "用户跳过 HALL 多点锁轴标定"

        def _probe_grid(base_deg: float) -> tuple[str, list[int], str]:
            codes: list[int] = []
            for k in range(6):
                ang = base_deg + 60.0 * k
                out, msg = self._lock_axis_at_angle(ang, u0, hold_s=0.45, prebias=(k == 0))
                if out == "ESTOP":
                    return "ABORT", [], msg
                if out != "OK":
                    return "FAIL", [], f"LOCK_AXIS {ang:.0f}° 失败: {msg}"
                code, msg_c = self._read_hall_code_stopped(cur_seq)
                if code is None:
                    return "FAIL", [], f"{ang:.0f}° 读霍尔码失败: {msg_c}"
                codes.append(code)
                print(f"    [LOCK {ang:5.1f}°] 原始霍尔码 = {code}")
            return "OK", codes, ""

        print("  -> [1/1] 采集 0° 基准六点网格 (0°..300°)...")
        st0, codes0, msg0 = _probe_grid(0.0)
        if st0 != "OK":
            return st0, msg0

        ml = bd.solve_hall_multilock(codes0)
        if not ml.ok:
            print(f"  [INFO] 0° 网格读得 {codes0}（疑似 30° 霍尔交界踩沿），自动补测 +30° 偏置网格...")
            st30, codes30, msg30 = _probe_grid(30.0)
            if st30 != "OK":
                return st30, msg30
            ml = bd.solve_hall_multilock(codes0, codes30)
            if not ml.ok:
                return "FAIL", ml.reason

        packed = mt.pack_hall_seq(ml.cw_seq)
        ok_w, _, msg_w = self.mb.write_u32(mt.REG_HALL_CW_SEQ, packed)
        if not ok_w:
            return "FAIL", f"写入 0x021A=0x{packed:08X} 失败: {msg_w}"
        self.calibrated_regs[mt.REG_HALL_CW_SEQ] = packed
        self.dirty_regs.discard(mt.REG_HALL_CW_SEQ)
        self.calibrated_hall_offset_ticks = ml.elec_offset_ticks
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
        self.cert.commutation_ok = True

        off_note = f", 检出 +30° 偏移 (ElecOffset={ml.elec_offset_ticks}U)" if ml.used_shifted_grid else ""
        return "PASS", f"纯开环多点锁轴: CWSequence={list(ml.cw_seq)} (0x{packed:08X}){off_note}"

    def _calib_hall(self) -> tuple[str, str]:
        cur_packed = self._read_opt(mt.REG_HALL_CW_SEQ)
        cur_seq = mt.unpack_hall_seq(cur_packed) if cur_packed is not None else None
        if cur_seq is None or not bd.is_valid_hall_gray_cycle(cur_seq):
            cur_seq = bd.CANONICAL_HALL_SEQ

        stream_info = self._prepare_hall_geo_stream()
        if stream_info is not None:
            gid, div, schema, foc_hz = stream_info
            return self._calib_hall_via_open_volt_sweep(gid, div, schema, foc_hz)

        if not self.has_mode(mt.CTRL_MODE_LOCK_AXIS):
            return "FAIL", "未连接 DATA 高速遥测流且固件不支持 LOCK_AXIS，无法执行纯开环 Hall 标定"
        return self._calib_hall_via_multilock(cur_seq)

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
            outcome, info = self._run_open_volt_drag(
                title="ABZ 取反后 OPEN_VOLT 复验方向 (+1)",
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
            return "PASS", f"SENSOR_INVERT={new_inv}，OPEN_VOLT 复验正向一致 (+{info['mech_revs']:.3f} 机圈)；0x0216 保持出厂零偏 0"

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
            outcome, info = self._run_open_volt_drag(
                title="ABS 取反后 OPEN_VOLT 复验方向 (+1)",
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
                "• 已硬件置零：将 0x0216 设为 0（无需额外旋转）",
                "• 纯开环自动标定：执行双向慢速 OPEN_VOLT 扫沿消摩擦求解并写入 0x0216（0U 可跑）",
            ],
            [("y", "✓ 已硬件 MTP 置零 (0x0216=0)"), ("n", "▶ 纯开环双向扫沿标定 0x0216"), ("q", "✕ 中止")],
            "\n  该绝对值编码器芯片是否已通过 SPI/MTP 完成硬件零点校准？\n"
            "  [y=已硬件置零(将 0x0216 设为 0) | n=由脚本纯开环双向扫沿标定 0x0216]: ",
            is_motion=True,
        )
        if ans == "q":
            raise bc.UserQuitError()

        if ans == "y":
            ok_o, _, msg_o = self.mb.write_u32(mt.REG_SENSOR_OFFSET, 0)
            if not ok_o:
                return "FAIL", f"清零 0x0216 失败: {msg_o}"
            self.calibrated_regs[mt.REG_SENSOR_OFFSET] = 0
            self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
            self.cert.commutation_ok = True
            return "PASS", f"SENSOR_INVERT={final_inv}, SENSOR_OFFSET=0 (MTP 硬件零点)"

        u_open = self._effective_u_open()
        i_drag = self._effective_i_drag()
        open_slow = self._resolve_slow_open_step_q16(target_elec_hz=2.0)
        pp = max(int(self.args.pole_pairs), 1)
        st_drv, drive_mode, drive_label = self._resolve_open_drive_mode()
        if st_drv != "OK":
            return st_drv, drive_label
        use_curr = drive_mode == mt.CTRL_MODE_OPEN_CURR
        exc_txt = f"Id=+{i_drag:.3f} PU, Iq=0 (I/F 恒流)" if use_curr else f"Ud=+{u_open:.3f} PU, Uq=0 (开环电压)"
        gate = self.prompt_gate(
            f"ABS 纯开环双向 {drive_label} 扫沿零偏标定（零闭环/零 VOLTAGE）",
            [
                f"模式: {drive_label} ({drive_mode}), {exc_txt}, OPEN_STEP=±{open_slow / 65536.0:.1f} ticks/拍，正反各慢拖 2.2 电圈。",
                "利用同拍 (虚拟电角, ABS 机械角) 取正反均值抵消负载与摩擦滞后，直接解算精确 SENSOR_OFFSET (0x0216)。",
            ],
            is_motion=True,
        )
        if gate == "skip":
            return "SKIP", "用户跳过 ABS 零偏标定"

        self.dirty_regs.add(mt.REG_SENSOR_OFFSET)
        ok_o0, _, msg_o0 = self.mb.write_u32(mt.REG_SENSOR_OFFSET, 0)
        if not ok_o0:
            return "FAIL", f"清零 0x0216 失败: {msg_o0}"
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)

        print(f"  -> [1/2] ABS 正向慢速 {drive_label} 扫沿 (2.2 电圈)...")
        out_f, samp_f, msg_f = self._run_open_volt_sweep_leg(
            direction=+1,
            u_open=u_open,
            open_step_q16=open_slow,
            target_elec_revs=2.2,
            max_duration_s=6.5,
            drive_mode=drive_mode,
            i_drag=i_drag,
        )
        if out_f == "ESTOP":
            return "ABORT", msg_f
        if out_f != "OK":
            return "FAIL", f"ABS 正向扫沿失败: {msg_f}"

        print(f"  -> [2/2] ABS 反向慢速 {drive_label} 扫沿 (2.2 电圈)...")
        out_r, samp_r, msg_r = self._run_open_volt_sweep_leg(
            direction=-1,
            u_open=u_open,
            open_step_q16=open_slow,
            target_elec_revs=2.2,
            max_duration_s=6.5,
            drive_mode=drive_mode,
            i_drag=i_drag,
        )
        if out_r == "ESTOP":
            return "ABORT", msg_r
        if out_r != "OK":
            return "FAIL", f"ABS 反向扫沿失败: {msg_r}"

        seg_f = samp_f[len(samp_f) // 4 :]
        seg_r = samp_r[len(samp_r) // 4 :]
        fwd_pairs = [(s.elec_ticks, s.mech_ticks) for s in seg_f]
        rev_pairs = [(s.elec_ticks, s.mech_ticks) for s in seg_r]
        res = bd.analyze_abs_open_volt_sweep(fwd_pairs, rev_pairs, pp)
        if not res.ok:
            return "FAIL", res.reason

        offset = res.offset_ticks
        print(
            f"  [ABS 纯开环扫沿] SENSOR_OFFSET={offset} ticks ({res.offset_deg:.2f}°), "
            f"负载滞后={res.lag_deg:+.1f}°, Rf={res.r_fwd:.3f}, Rr={res.r_rev:.3f}"
        )
        ok_wo, _, msg_wo = self.mb.write_u32(mt.REG_SENSOR_OFFSET, offset)
        if not ok_wo:
            return "FAIL", f"写 0x0216={offset} 失败: {msg_wo}"
        self.calibrated_regs[mt.REG_SENSOR_OFFSET] = offset
        self.dirty_regs.discard(mt.REG_SENSOR_OFFSET)
        self.wait_state((bc.STATE_READY,), timeout_s=1.5, require_quiescent=True)
        self.cert.commutation_ok = True
        return "PASS", f"纯开环双向扫沿: SENSOR_INVERT={final_inv}, SENSOR_OFFSET={offset} ({res.offset_deg:.2f}°), 滞后={res.lag_deg:+.1f}°"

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
            self.record_direct("O02_open_volt", "calib", "OPEN_VOLT 拖转判向", "BLOCKED", "电流采样极性异常，严禁继续标定！请修正 board_cfg.h")
            self.record_direct("O03_sensor_calib", "calib", "传感器在线标定", "BLOCKED", "前置 O01 未通过，已阻断")
            return

        st2 = self.run_case(
            "O02_open_volt",
            "calib",
            "OPEN_VOLT 传感接线与转向判别",
            lambda: self._o02_open_volt_check(allow_reversed=True),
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
        if not self.has_mode(mt.CTRL_MODE_TORQUE):
            return "SKIP", "固件不支持 TORQUE 模式"

        iq_cmd = abs(float(self.args.iq_test))
        dur = 1.2
        spd_lim = min(float(self.args.spd_guard), 0.50)
        lines = [
            f"模式: TORQUE ({mt.CTRL_MODE_TORQUE}), Id=0, 依次施加 Iq=+{iq_cmd:.3f} PU 与 Iq=-{iq_cmd:.3f} PU，各最长 {dur:.1f} s。",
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
                    ok_m, _, msg_m = self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_TORQUE)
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
        if not self.has_mode(mt.CTRL_MODE_VELOCITY):
            return "SKIP", "当前配置不支持 VELOCITY 模式"
        dur = 2.5
        if self.prompt_gate(
            f"速度闭环 {label}",
            [
                f"模式: VELOCITY ({mt.CTRL_MODE_VELOCITY}), 给定: {target_pu:+.2f} PU, 时长: {dur:.1f} s。",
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
            self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_VELOCITY)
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
        if not self.has_mode(mt.CTRL_MODE_POSITION):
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
                f"模式: POSITION ({mt.CTRL_MODE_POSITION}), 当前位置={start_pos}, 目标位置={target_pos} (+{step_ticks} ticks = +90°)。",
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
            self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_POSITION)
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
