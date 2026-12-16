#!/usr/bin/env python3
"""
PMSM SDK V3 — 台架验收带电开环、传感器标定、闭环与故障测试组 (L3~L5)
===================================================================
作为 Mixin 注入 `_bench_suite.BenchRunner`，覆盖 openloop / calib / torque / closedloop / fault。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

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


class BenchMotionCasesMixin:
    """L3 openloop/calib、L4 torque/closedloop 与 L5 fault 测试用例集合。"""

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
