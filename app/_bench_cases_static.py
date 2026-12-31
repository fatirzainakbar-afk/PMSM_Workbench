#!/usr/bin/env python3
"""
PMSM SDK — 台架验收静态与无功测试组 (L0 static / L1 passive / L2 nvm)
===================================================================
作为 Mixin 注入 `_bench_suite.BenchRunner`，所有用例均为零发波安全操作。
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
import _od_profile as op  # noqa: E402
from _bench_runner import PI_GAIN_STEP_RULES, PI_MAX_VAL_Q16  # noqa: E402


class BenchStaticCasesMixin:
    """L0 static、L1 passive 与 L2 nvm 测试用例集合。"""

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
        checks: list[tuple[str, bool, int | None, tuple[int, ...]]] = []

        def expect_exc(label: str, ok: bool, exc: int | None, expected: int | tuple[int, ...]) -> None:
            exp_t = (expected,) if isinstance(expected, int) else tuple(expected)
            checks.append((label, (not ok) and (exc in exp_t), exc, exp_t))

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
        if 0x010C not in self.od_entries:
            ok, _, exc, _ = self.mb.read_u32(0x010C)
            expect_exc("读已移除 0x010C", ok, exc, 0x02)
        if 0x0214 not in self.od_entries:
            ok, _, exc, _ = self.mb.read_u32(0x0214)
            expect_exc("读已移除 0x0214", ok, exc, 0x02)
        if 0x021C not in self.od_entries:
            ok, _, exc, _ = self.mb.read_u32(0x021C)
            expect_exc("读未映射 0x021C", ok, exc, 0x02)
        elif 0x02FC not in self.od_entries:
            ok, _, exc, _ = self.mb.read_u32(0x02FC)
            expect_exc("读未映射 0x02FC", ok, exc, 0x02)

        # 数值越界 / 非法枚举 -> 0x03 (ILLEGAL DATA VALUE)
        ok, exc, _ = self.mb.write_u32(mt.REG_LD_PU, 11 * 65536)
        expect_exc("LD_PU>10 PU", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u32(mt.REG_SPD_TARGET, int(1.5 * 65536))
        expect_exc("SPD_TARGET>1 PU", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u32(mt.REG_UD_SHADOW, int(1.5 * 65536))
        expect_exc("UD_SHADOW>1 PU", ok, exc, 0x03)
        ok, exc, _ = self.mb.write_u16(mt.REG_CTRL_MODE, 99)
        expect_exc("CTRL_MODE=99", ok, exc, 0x03)
        ident = self.sys_ident
        has_brake = ident is None or ident.caps == 0 or bool(ident.caps & bc.CAP_HW_BRAKE)
        has_sys_cmd = ident is None or ident.chan_caps == 0 or ident.has_sys_nvm or ident.has_sys_reset
        ok, exc, _ = self.mb.write_u16(mt.REG_STOP_MODE, 2)
        expect_exc("STOP_MODE=2", ok, exc, 0x03 if has_brake else (0x02, 0x03))
        ok, exc, _ = self.mb.write_u32(mt.REG_SYS_CMD, 0x12345678)
        expect_exc("SYS_CMD 非法魔数", ok, exc, 0x03 if has_sys_cmd else (0x02, 0x03))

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

        failed = [
            f"{name}(got={exc}, exp={'/'.join(f'0x{e:02X}' for e in exp_t)})"
            for name, passed, exc, exp_t in checks
            if not passed
        ]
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
            # 逆序 LIFO 还原全部试验寄存器（Hall/ABS 标定参数均经 TRACK_RESET 复位下游并保持既有对齐状态）
            for addr, orig, _, _ in reversed(edits):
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
            for mode in range(len(mt.CTRL_MODE_NAMES)):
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
                ok, regs, _, msg = self.mb.read_regs(mt.REG_FAULT_CODE, 26)
                if not ok or regs is None:
                    return "FAIL", f"第 {i + 1} 帧批量读失败: {msg}"
                fault = mt.regs_to_u32(regs[0], regs[1])
                if (fault & ~mt.VALID_FAULT_MASK) != 0:
                    return "FAIL", f"第 {i + 1} 帧 Fault 掩码非法: 0x{fault:08X}"
            elif rem == 1:
                ok, val, _, msg = self.mb.read_u32(mt.REG_MAIN_STATE)
                if not ok or val is None or not (0 <= val <= 8):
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
        if (
            self.snap.ctrl_mode in (mt.CTRL_MODE_LOCK_AXIS, mt.CTRL_MODE_OPEN_VOLT, mt.CTRL_MODE_OPEN_CURR)
            and self.has_mode(mt.CTRL_MODE_VOLTAGE)
        ):
            self.dirty_regs.add(mt.REG_CTRL_MODE)
            if self.mb.write_u16(mt.REG_CTRL_MODE, mt.CTRL_MODE_VOLTAGE)[0]:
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
        ident = self.sys_ident
        if ident is not None and ident.chan_caps != 0 and not ident.has_sys_nvm:
            self.record_direct("N00_nvm_cap", "nvm", "NVM 持久化闭环", "SKIP", "固件 0xFE0A 未声明 NVM 存盘能力 (纯 RAM 模式)")
            return
        has_soft_reset = ident is None or ident.chan_caps == 0 or ident.has_sys_reset
        items = self._nvm_targets()
        if not items:
            self.record_direct("N00_nvm_setup", "nvm", "NVM 目标选参", "SKIP", "无可读写域 2/3 参数")
            return
        choice = self.prompt_gate(
            "NVM 双槽持久化闭环测试",
            [
                "触发方式: Modbus SYS_CMD (0x011E) 自动存盘与软复位（单口自闭环）"
                if has_soft_reset
                else "触发方式: Modbus SYS_CMD (0x011E) 存盘（固件未声明软复位，由 N02 手动断电核验）",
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
            det_r = "SKIP(无软复位)"
            if has_soft_reset:
                ok_r, det_r = self._trigger_soft_reset()
                if not ok_r:
                    return "FAIL", det_r
                if self.snap is not None and self.snap.telem_group is not None:
                    self.mb.write_u16(mt.REG_TELEM_GROUP, 0)
            ok_v, det_v = self._verify_reg_values([(a, v1) for a, _, v1, _ in items])
            if not ok_v:
                return "FAIL", f"回读不一致: {det_v}"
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
            det_r = "SKIP(无软复位)"
            if has_soft_reset:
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
            det_r = "SKIP(无软复位)"
            if has_soft_reset:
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
    # L3 公共发波原语: LOCK_AXIS(0°), OPEN_VOLT 拖转, VOLTAGE ±Uq 对称核验
    # --------------------------------------------------------
