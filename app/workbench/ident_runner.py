#!/usr/bin/env python3
"""
PMSM Workbench — L1 半自动离线电机本体参数辨识编排工作器（零 Qt 依赖）
==========================================================================
职责与安全边界：
  1. 严格只使用域 1 (`0x0100..0x011C`) 运行指令驱动激励与高速遥测切流，
     对域 2 / 域 3 (`0x0200..0xFDFF`) 配置参数 **100% 零写入**，不递增固件 `OD_EPOCH`，
     不触发 NVM 脏态，不自动计算或回写任何 PI / ADRC 控制增益。
  2. 运行期间置位 `modbus.experiment_active = True` 暂停后台轮询；任何异常或用户急停时
     在 `finally` 块内无条件清零电压/电流矢量、下发停机、等待 `QUIESCENT == 1` 并还原原有
     `CTRL_MODE` 与 `TELEM_GROUP / TELEM_DIV`。
  3. 三大物理阶段通过回调接口与 UI 非阻塞安全门控条同步，支持单阶段独立执行或全流程向导执行。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable

import numpy as np

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _param_ident as pi  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402

MODE_LOCK_AXIS = mt.CTRL_MODE_LOCK_AXIS
MODE_OPEN_VOLT = mt.CTRL_MODE_OPEN_VOLT
MODE_OPEN_CURR = mt.CTRL_MODE_OPEN_CURR
MODE_VOLTAGE = mt.CTRL_MODE_VOLTAGE
MODE_TORQUE = mt.CTRL_MODE_TORQUE
MODE_VELOCITY = mt.CTRL_MODE_VELOCITY

STD_GROUP_BIN_CTRL = 16
STD_GROUP_BIN_INNER = 17


class IdentAbortError(Exception):
    """参数辨识被用户急停、安全护栏或通信/能力异常中止。"""

    def __init__(self, message: str, *, exc_code: int | None = None, err_kind: str = "") -> None:
        super().__init__(message)
        self.exc_code = exc_code
        self.err_kind = err_kind


@dataclass(frozen=True)
class IdentRunConfig:
    """参数辨识安全激励限幅配置（纯标幺控制量 + 基准覆盖）。"""

    target_i_pu: float = 0.15       # 静止电阻/电感测试目标稳态电流 (PU, 20A板卡对应 3.0A < OC_WARN 5.0A)
    max_u_static_pu: float = 0.18   # 静止阶段开环电压硬上限 (PU, 48V板卡对应相峰值 5.0V)
    max_spd_rot_pu: float = 0.48    # 旋转阶段最高允许目标转速上限 (PU, 降低旋转动能防单向电源再生泵升)
    spd_guard_pu: float = 0.65      # 旋转阶段实时超速急停护栏 (PU)
    i_guard_pu: float = 0.50        # 全阶段实时过流急停护栏 (PU, 20A板卡对应 10.0A)
    q_axis_locked: bool = False     # True=用户已机械锁紧转轴，允许较长 Q 轴脉冲
    spd_min_pu: float = 0.0         # 固件 0xFE16 声明的速度闭环最低转速幅值下限 (PU)
    spd_max_pu: float = 1.0         # 固件 0xFE18 声明的速度闭环最高转速幅值上限 (PU)
    ident_rounds: int = 3           # 单次点击默认自动执行的离线辨识轮数（多轮 R² 加权融合抑制齿槽相位与摩擦随机离散）


@dataclass
class IdentSessionState:
    """跨阶段保留的已辨识结果、闭环动态测试结果、显式对比报告与原始录波缓存。"""

    scale: pi.BaseScale | None = None
    stage1: pi.Stage1RsResult | None = None
    stage2_d: pi.Stage2InductanceResult | None = None
    stage2_q: pi.Stage2InductanceResult | None = None
    stage3: pi.Stage3RotationalResult | None = None
    verify_cur: pi.ClosedLoopCurVerifyResult | None = None
    verify_spd: pi.ClosedLoopSpdVerifyResult | None = None
    comparison: pi.ParamCompareReport | None = None
    raw_archives: dict[str, dict[str, Any]] | None = None

    def all_params(self) -> list[pi.IdentifiedParam]:
        items: list[pi.IdentifiedParam] = []
        if self.stage1 is not None:
            items.append(self.stage1.rs_param)
            items.append(self.stage1.vdead_param)
        if self.stage2_d is not None:
            items.append(self.stage2_d.l_param)
        if self.stage2_q is not None:
            items.append(self.stage2_q.l_param)
        if self.stage3 is not None:
            items.append(self.stage3.flux_param)
            items.append(self.stage3.inertia_param)
            items.append(self.stage3.viscous_param)
            items.append(self.stage3.coulomb_param)
        if self.verify_cur is not None:
            items.append(self.verify_cur.row_item)
        if self.verify_spd is not None:
            items.append(self.verify_spd.row_item)
        return items


@dataclass(frozen=True)
class IdentCallbacks:
    """后台辨识线程向主界面投递非阻塞状态、门控询问与阶段结果的纯回调契约。"""

    on_log: Callable[[str], None]
    on_stage_status: Callable[[str], None]
    on_live_telemetry: Callable[[str], None]
    on_confirm_gate: Callable[[str, str, tuple[tuple[str, str], ...]], str]
    on_stage1_done: Callable[[pi.Stage1RsResult], None]
    on_stage2_done: Callable[[pi.Stage2InductanceResult, pi.Stage2InductanceResult], None]
    on_stage3_done: Callable[[pi.Stage3RotationalResult], None]
    on_verify_cur_done: Callable[[pi.ClosedLoopCurVerifyResult], None] = lambda _r: None
    on_verify_spd_done: Callable[[pi.ClosedLoopSpdVerifyResult], None] = lambda _r: None


class ParamIdentRunner:
    """离线电机本体参数辨识编排器（在独立守护线程中运行）。"""

    def __init__(
        self,
        *,
        modbus: ModbusService,
        telem: LiveTelemetryEngine,
        scale: pi.BaseScale,
        cfg: IdentRunConfig,
        session: IdentSessionState,
        callbacks: IdentCallbacks,
        abort_evt: threading.Event,
    ) -> None:
        self._mb = modbus
        self._telem = telem
        self._scale = scale
        self._cfg = cfg
        self._sess = session
        self._cb = callbacks
        self._abort_evt = abort_evt
        if self._sess.raw_archives is None:
            self._sess.raw_archives = {}
        self._sess.scale = scale

    # ------------------------------------------------------------------
    # 基础总线与安全护栏原语
    # ------------------------------------------------------------------
    def _check_abort(self, where: str = "") -> None:
        if self._abort_evt.is_set():
            suffix = f" ({where})" if where else ""
            raise IdentAbortError(f"用户触发急停/中止{suffix}")
        if not self._mb.is_connected():
            raise IdentAbortError("CMD (Modbus) 控制通道已断开")
        if not self._telem.is_connected():
            raise IdentAbortError("DATA (高速遥测) 通道已断开")

    def _read_u32(self, addr: int, label: str = "") -> int:
        ok, val, exc, msg = self._mb.read_u32(addr)
        if not ok or val is None:
            tag = label or f"0x{addr:04X}"
            ek, _ = self._mb.last_error_meta()
            raise IdentAbortError(f"读寄存器 {tag} 失败: {msg}", exc_code=exc, err_kind=ek)
        return int(val)

    def _write_u32(self, addr: int, val: int, label: str = "") -> None:
        ok, exc, msg = self._mb.write_u32(addr, int(val) & 0xFFFFFFFF)
        if not ok:
            tag = label or f"0x{addr:04X}"
            ek, _ = self._mb.last_error_meta()
            raise IdentAbortError(f"写寄存器 {tag} 失败: {msg}", exc_code=exc, err_kind=ek)

    def _set_udq(self, ud_pu: float, uq_pu: float) -> None:
        ok, msg = self._mb.write_vectors(0.0, 0.0, ud_pu, uq_pu)
        if not ok:
            ek, exc = self._mb.last_error_meta()
            raise IdentAbortError(f"写入 Ud/Uq 矢量失败: {msg}", exc_code=exc, err_kind=ek)

    def _set_idq(self, id_pu: float, iq_pu: float) -> None:
        ok, msg = self._mb.write_vectors(id_pu, iq_pu, 0.0, 0.0)
        if not ok:
            ek, exc = self._mb.last_error_meta()
            raise IdentAbortError(f"写入 Id/Iq 闭环参考矢量失败: {msg}", exc_code=exc, err_kind=ek)

    def _set_spd_target(self, spd_pu: float) -> None:
        raw_s32 = int(round(max(-1.0, min(1.0, float(spd_pu))) * tp.Q16_SCALE))
        self._write_u32(mt.REG_SPD_TARGET, raw_s32 & 0xFFFFFFFF, f"SPD_TARGET={spd_pu:+.3f}")

    def _zero_vectors_best_effort(self) -> None:
        ok, _ = self._mb.write_vectors(0.0, 0.0, 0.0, 0.0)
        if not ok:
            for addr in (mt.REG_ID_SHADOW, mt.REG_IQ_SHADOW, mt.REG_UD_SHADOW, mt.REG_UQ_SHADOW):
                self._mb.write_u32(addr, 0)
            self._mb.write_u32(mt.REG_SYNC_TOKEN, 1)

    def _read_zone0_core(self) -> tuple[int, int, float, float, float, float, int, int]:
        """单帧读取域 0 前 9 项 (18 寄存器): fault, state, spd, iq, id, vbus, elec_ticks, mech_ticks, quiescent。"""
        ok, regs, exc, msg = self._mb.read_regs(mt.REG_FAULT_CODE, 18)
        if not ok or regs is None or len(regs) < 18:
            ek, _ = self._mb.last_error_meta()
            raise IdentAbortError(f"读取域 0 状态失败: {msg}", exc_code=exc, err_kind=ek)
        fault = mt.regs_to_u32(regs[0], regs[1])
        state = mt.regs_to_u32(regs[2], regs[3])
        spd = mt.u32_to_s32(mt.regs_to_u32(regs[4], regs[5])) / tp.Q16_SCALE
        iq = mt.u32_to_s32(mt.regs_to_u32(regs[6], regs[7])) / tp.Q16_SCALE
        id_v = mt.u32_to_s32(mt.regs_to_u32(regs[8], regs[9])) / tp.Q16_SCALE
        vbus = mt.u32_to_s32(mt.regs_to_u32(regs[10], regs[11])) / tp.Q16_SCALE
        mech_ticks = mt.regs_to_u32(regs[14], regs[15]) & 0xFFFF
        quiescent = mt.regs_to_u32(regs[16], regs[17])
        return fault, state, spd, iq, id_v, vbus, mech_ticks, quiescent

    def _ensure_ready_and_quiescent(self, timeout_s: float = 3.5) -> float:
        """预检板卡无故障、母压正常且处于 READY + QUIESCENT=1 停稳态，返回实时 Vbus(PU)。"""
        deadline = time.monotonic() + timeout_s
        last_state = -1
        last_q = 0
        vbus = 0.0
        while time.monotonic() < deadline:
            self._check_abort("wait_ready")
            fault, state, spd, _, _, vbus, _, quiescent = self._read_zone0_core()
            last_state, last_q = state, quiescent
            if fault != 0:
                raise IdentAbortError(f"驱动器存在故障锁存: 0x{fault:08X} ({mt.decode_fault_bits(fault)})，请先清除故障")
            if state in (bc.STATE_RUN, bc.STATE_RAMPDN):
                self._mb.write_u32(mt.REG_RUN_CMD, 0)
            elif state == bc.STATE_READY and quiescent == 1:
                if not (0.20 <= vbus <= 3.50):
                    vbus_v = vbus * self._scale.vbase_v
                    raise IdentAbortError(f"直流母线电压异常 (Vbus≈{vbus_v:.1f} V)，请检查主电源上电状态")
                return vbus
            time.sleep(0.06)
        st_name = mt.MAIN_STATE_NAMES.get(last_state, str(last_state))
        raise IdentAbortError(f"等待电机进入 READY 停稳态超时 (当前 State={st_name}, Quiescent={last_q})")

    def _stop_and_wait_quiescent(self, timeout_s: float = 4.0) -> None:
        ok_stop, _ = self._mb.emergency_stop()
        if not ok_stop:
            return
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if not self._mb.is_connected():
                return
            ok, regs, _, _ = self._mb.read_regs(mt.REG_FAULT_CODE, 18, retries=1, probe_alive=False)
            if ok and regs is not None and len(regs) >= 18:
                state = mt.regs_to_u32(regs[2], regs[3])
                quiescent = mt.regs_to_u32(regs[16], regs[17])
                if state in (bc.STATE_IDLE, bc.STATE_READY, bc.STATE_FAULT) and quiescent == 1:
                    return
            time.sleep(0.05)

    def _resolve_inner_group_id(self) -> int:
        return tp.resolve_telem_role("inner", profile=self._telem.board_profile, default=STD_GROUP_BIN_INNER)

    def _resolve_ctrl_group_id(self) -> int:
        return tp.resolve_telem_role("ctrl", profile=self._telem.board_profile, default=STD_GROUP_BIN_CTRL)

    def _prepare_stream(
        self,
        group_id: int,
        div: int,
        timeout_s: float = 1.5,
        *,
        fallback_group_id: int | None = None,
    ) -> tp.TelemSchema:
        profile = self._telem.board_profile
        active_gid = int(group_id)
        schema = tp.resolve_telem_schema(
            active_gid,
            sensor_type=self._telem.sensor_type,
            has_adrc=self._telem.has_adrc,
            profile=profile,
        ) or tp.STANDARD_TELEM_SCHEMAS[STD_GROUP_BIN_CTRL]
        self._telem.begin_reconfig()
        try:
            self._write_u32(mt.REG_TELEM_DIV, div, f"TELEM_DIV={div}")
            try:
                self._write_u32(mt.REG_TELEM_GROUP, active_gid, f"TELEM_GROUP={active_gid}")
            except IdentAbortError as exc:
                if (
                    exc.exc_code == 0x03
                    and fallback_group_id is not None
                    and int(fallback_group_id) != active_gid
                ):
                    active_gid = int(fallback_group_id)
                    schema = tp.resolve_telem_schema(
                        active_gid,
                        sensor_type=self._telem.sensor_type,
                        has_adrc=self._telem.has_adrc,
                        profile=profile,
                    ) or tp.STANDARD_TELEM_SCHEMAS[STD_GROUP_BIN_CTRL]
                    self._write_u32(mt.REG_TELEM_GROUP, active_gid, f"TELEM_GROUP={active_gid}")
                else:
                    raise
        except Exception:
            self._telem.cancel_reconfig()
            raise
        self._telem.flush_rx()
        self._telem.configure_stream(
            schema_id=active_gid,
            fs_foc_hz=self._scale.foc_freq_hz,
            div=div,
            clear_ring=True,
        )
        base_cnt = self._telem.frame_counter()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._check_abort("wait_telem_stream")
            if not self._telem.is_connected():
                raise IdentAbortError("USB-CDC 遥测串口已断开")
            if self._telem.frame_counter() > base_cnt:
                return schema
            time.sleep(0.015)
        raise IdentAbortError(f"{timeout_s:.1f} s 内未收到 DATA 通道遥测帧 (组={active_gid}, 分频={div})，请检查 USB-CDC 连接")

    def _wait_guarded(
        self,
        duration_s: float,
        phase_label: str,
        *,
        check_speed: bool,
        vbus_guard_pu: float | None = None,
    ) -> dict[str, float]:
        """在指定驻留时长内以 15 ms 监护实时电流/转速软护栏与 120 ms 轮询硬件故障及母线泵升。"""
        now0 = time.monotonic()
        deadline = now0 + max(0.0, duration_s)
        # 短于 120 ms 的毫秒级暂态脉冲期由 20 kHz DATA 流每拍执行过流软护栏，避免入口同步阻塞 18 寄存器 Modbus 轮询拉长脉宽
        last_poll = now0 if duration_s < 0.12 else 0.0
        last_ui = 0.0
        snap_vals: dict[str, float] = {}
        while time.monotonic() < deadline:
            self._check_abort(phase_label)
            latest = self._telem.ring.latest_values()
            if latest:
                snap_vals = latest
                id_v = float(latest.get("id_fbk", 0.0))
                iq_v = float(latest.get("iq_fbk", 0.0))
                i_mag = math.hypot(id_v, iq_v) if ("id_fbk" in latest and "iq_fbk" in latest) else max(abs(id_v), abs(iq_v))
                if i_mag > self._cfg.i_guard_pu:
                    i_a = i_mag * self._scale.ibase_a
                    g_a = self._cfg.i_guard_pu * self._scale.ibase_a
                    raise IdentAbortError(
                        f"触发过流安全护栏: |I|={i_a:.2f} A > {g_a:.2f} A ({phase_label})"
                    )
                if check_speed:
                    w_v = float(latest.get("spd_meas", latest.get("spd_obs", latest.get("spd_filt", 0.0))))
                    if abs(w_v) > self._cfg.spd_guard_pu:
                        w_rpm = abs(w_v) * self._scale.spd_base_rpm
                        g_rpm = self._cfg.spd_guard_pu * self._scale.spd_base_rpm
                        raise IdentAbortError(
                            f"触发超速安全护栏: |n|={w_rpm:.0f} rpm > {g_rpm:.0f} rpm ({phase_label})"
                        )

            now = time.monotonic()
            if now - last_poll >= 0.12:
                last_poll = now
                fault, state, spd, iq, id_m, vbus, _, _ = self._read_zone0_core()
                if fault != 0:
                    raise IdentAbortError(f"运行期触发硬件故障: 0x{fault:08X} ({mt.decode_fault_bits(fault)})")
                if vbus_guard_pu is not None and vbus > vbus_guard_pu:
                    raise IdentAbortError(
                        f"触发母线再生泵升过压护栏: Vbus={vbus * self._scale.vbase_v:.1f} V > "
                        f"{vbus_guard_pu * self._scale.vbase_v:.1f} V ({phase_label})"
                    )
                if check_speed and abs(spd) > self._cfg.spd_guard_pu:
                    raise IdentAbortError(f"Modbus 超速护栏触发: |n|={abs(spd)*self._scale.spd_base_rpm:.0f} rpm")
                if math.hypot(id_m, iq) > self._cfg.i_guard_pu * 1.10:
                    raise IdentAbortError(f"Modbus 过流护栏触发: |I|={math.hypot(id_m, iq)*self._scale.ibase_a:.2f} A")
                if now - last_ui >= 0.12:
                    last_ui = now
                    self._cb.on_live_telemetry(
                        f"[{phase_label}] State={mt.MAIN_STATE_NAMES.get(state, state)} | "
                        f"n={spd*self._scale.spd_base_rpm:+.0f} rpm | "
                        f"Id={id_m*self._scale.ibase_a:+.2f} A | "
                        f"Iq={iq*self._scale.ibase_a:+.2f} A | "
                        f"Vbus={vbus*self._scale.vbase_v:.1f} V"
                    )

            time.sleep(min(0.015, max(0.0, deadline - time.monotonic())))
        return snap_vals

    def _wait_enter_run(self, timeout_s: float = 2.0) -> None:
        """下发 RUN_CMD=1 后等待状态机完成可选 ALIGN 并正式进入 RUN (5)。"""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self._check_abort("wait_run")
            fault, state, _, _, _, _, _, _ = self._read_zone0_core()
            if fault != 0:
                raise IdentAbortError(f"启动阶段触发故障: 0x{fault:08X} ({mt.decode_fault_bits(fault)})")
            if state == bc.STATE_RUN:
                return
            time.sleep(0.03)
        raise IdentAbortError("启动超时：电机未能进入 RUN 运行态")

    def _wait_current_decay(self, phase_label: str, min_dwell_s: float = 0.09, max_dwell_s: float = 0.35) -> None:
        """脉冲间消磁等待：至少驻留 min_dwell_s，并确认实时残余电流已回落至零基线 (< 0.004 PU)。"""
        self._wait_guarded(min_dwell_s, phase_label, check_speed=False)
        extra_budget = max(0.0, max_dwell_s - min_dwell_s)
        t0 = time.monotonic()
        while time.monotonic() - t0 < extra_budget:
            self._check_abort(phase_label)
            latest = self._telem.ring.latest_values()
            id_v = abs(float(latest.get("id_fbk", 0.0))) if latest else 0.0
            iq_v = abs(float(latest.get("iq_fbk", 0.0))) if latest else 0.0
            if max(id_v, iq_v) < 0.004:
                return
            time.sleep(0.015)

    # ------------------------------------------------------------------
    # 三大物理辨识阶段实现
    # ------------------------------------------------------------------
    def _exec_stage1_rs(self) -> pi.Stage1RsResult:
        n_rounds = max(1, int(self._cfg.ident_rounds))
        self._cb.on_stage_status("阶段 1/3：静止锁轴多台阶直流辨识 (Rs / Vdead)")
        vbus_pu = self._ensure_ready_and_quiescent()
        vbus_v = vbus_pu * self._scale.vbase_v
        inner_gid = self._resolve_inner_group_id()
        self._cb.on_log(f"[Stage 1] 板卡就绪 (Vbus≈{vbus_v:.1f} V)，切换 LOCK_AXIS (0°) 与内环组 {inner_gid} 高速遥测...")

        div = 1
        schema = self._prepare_stream(
            inner_gid,
            div=div,
            fallback_group_id=(STD_GROUP_BIN_INNER if inner_gid != STD_GROUP_BIN_INNER else None),
        )
        self._write_u32(mt.REG_CTRL_MODE, MODE_LOCK_AXIS, "CTRL_MODE=LOCK_AXIS")
        self._set_udq(0.0, 0.0)
        self._write_u32(mt.REG_RUN_CMD, 1, "RUN_CMD=1")
        self._wait_enter_run()

        self._telem.start_recording("pre_dc")
        try:
            self._wait_guarded(0.06, "pre_dc", check_speed=False)

            # 第 0 步渐进式微电压探针：防止超低内阻电机首拍过流，同时前置校验电流采样极性与通道相序
            target_i = min(self._cfg.target_i_pu, self._cfg.i_guard_pu * 0.60)
            probe_cap = min(0.045, self._cfg.max_u_static_pu * 0.45)
            u_probe = min(0.016, probe_cap)
            i_probe = 0.0
            vd_floor = 0.0
            self._telem.set_recording_phase("probe_dc")
            for cand_u in (0.016, 0.028, 0.042):
                u_probe = min(cand_u, probe_cap)
                self._set_udq(u_probe, 0.0)
                snap_p = self._wait_guarded(0.11, "probe_dc", check_speed=False)
                id_p = float(snap_p.get("id_fbk", 0.0))
                iq_p = float(snap_p.get("iq_fbk", 0.0))
                mag_p = math.hypot(id_p, iq_p)
                if mag_p < 0.006:
                    vd_floor = u_probe * 0.90
                elif mag_p >= 0.015:
                    if id_p <= 0.0 or abs(iq_p) > 0.45 * id_p:
                        raise IdentAbortError(
                            f"检测到 +Ud 锁轴电流极性或相序异常 (Id={id_p*self._scale.ibase_a:+.2f} A, "
                            f"Iq={iq_p*self._scale.ibase_a:+.2f} A)，"
                            f"请先在「台架标定与验收」执行电流采样极性核验 (O01)"
                        )
                    i_probe = id_p
                if i_probe >= max(0.018, target_i * 0.28) or u_probe >= probe_cap - 1e-4:
                    break

            if i_probe > 0.012:
                vd_est = max(vd_floor, min(u_probe * 0.45, 0.015))
                u_top_est = vd_est + max(0.004, u_probe - vd_est) * (target_i / i_probe) * 1.06
                u_top = max(u_probe * 1.25, min(self._cfg.max_u_static_pu, u_top_est))
            else:
                u_top = self._cfg.max_u_static_pu

            u_steps = np.linspace(max(0.020, u_top * 0.32), u_top, 4)
            self._cb.on_log(
                "[Stage 1] 自适应规划 4 档直流锁轴相电压台阶: "
                + ", ".join(f"{u * self._scale.vbase_v:.2f}" for u in u_steps)
                + " V"
            )

            for r_idx in range(n_rounds):
                if r_idx > 0:
                    self._telem.set_recording_phase(f"r{r_idx}_cool_dc")
                    self._set_udq(0.0, 0.0)
                    self._wait_guarded(0.08, "cool_dc", check_speed=False)

                for idx, u_val in enumerate(u_steps):
                    ph_name = f"r{r_idx}_dc_step_{idx}"
                    self._telem.set_recording_phase(ph_name)
                    self._set_udq(float(u_val), 0.0)
                    dwell_s = (0.25 if idx == 0 else 0.18) if r_idx == 0 else (0.21 if idx == 0 else 0.15)
                    snap = self._wait_guarded(dwell_s, f"dc_step_{idx + 1}", check_speed=False)
                    id_cur = float(snap.get("id_fbk", 0.0))
                    iq_cur = float(snap.get("iq_fbk", 0.0))
                    if math.hypot(id_cur, iq_cur) >= 0.018 and (id_cur <= 0.0 or abs(iq_cur) > 0.45 * id_cur):
                        raise IdentAbortError(
                            f"锁轴电流极性或相序异常 (Id={id_cur*self._scale.ibase_a:+.2f} A, "
                            f"Iq={iq_cur*self._scale.ibase_a:+.2f} A)，已中止后续激励"
                        )
                    i_cur = max(0.0, id_cur)
                    if r_idx == 0:
                        self._cb.on_log(
                            f"  · 台阶 {idx + 1}/4: Ud = {u_val * self._scale.vbase_v:.2f} V "
                            f"-> Id ≈ {i_cur * self._scale.ibase_a:.2f} A"
                        )
                    if i_cur >= self._cfg.i_guard_pu * 0.72 and idx >= 1:
                        if r_idx == 0:
                            self._cb.on_log("  · 当前电流已达安全窗口上限，提前完成高档台阶采样")
                        u_steps = u_steps[: idx + 1]
                        break

            self._telem.set_recording_phase("post_dc")
            self._set_udq(0.0, 0.0)
            self._wait_guarded(0.06, "post_dc", check_speed=False)
        finally:
            rec = self._telem.stop_recording()
            self._stop_and_wait_quiescent()

        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, self._scale.foc_freq_hz, expected_div=div)
        phases = list(rec["phases"])
        assert self._sess.raw_archives is not None
        self._sess.raw_archives["stage1_rs"] = {"cols": cols, "phases": np.asarray(phases), "seq_stats": seq_stats}

        round_res1 = [
            pi.fit_rs_dc_steps(cols, phases, self._scale, phase_prefix=f"r{r_idx}_dc_step_")
            for r_idx in range(n_rounds)
        ]
        res1 = pi.fuse_stage1_results(round_res1, self._scale)
        self._sess.stage1 = res1
        self._cb.on_log(f"[Stage 1 结果] {res1.summary} (帧数={len(phases)}, 丢帧={seq_stats['dropped_frames']})")
        for w in res1.warnings:
            self._cb.on_log(f"  [提示] {w}")
        self._cb.on_stage1_done(res1)
        if not res1.ok:
            raise IdentAbortError(res1.summary)
        return res1

    def _exec_stage2_inductance(self, res1: pi.Stage1RsResult) -> tuple[pi.Stage2InductanceResult, pi.Stage2InductanceResult]:
        n_rounds = max(1, int(self._cfg.ident_rounds))
        self._cb.on_stage_status("阶段 2/3：静止 D/Q 轴脉冲暂态辨识 (Ld / Lq)")
        self._ensure_ready_and_quiescent()

        rs_pu = res1.rs_param.pu_val
        vd_pu = res1.vdead_param.pu_val
        i_pulse_target = min(self._cfg.target_i_pu * 1.15, self._cfg.i_guard_pu * 0.60)
        u_pulse = pi.recommend_pulse_voltage_pu(
            rs_pu,
            vd_pu,
            target_i_pu=i_pulse_target,
            max_u_pu=self._cfg.max_u_static_pu,
        )
        u_align = pi.recommend_pulse_voltage_pu(
            rs_pu,
            vd_pu,
            target_i_pu=min(0.065, max(0.035, i_pulse_target * 0.70)),
            max_u_pu=self._cfg.max_u_static_pu * 0.85,
        )
        # D 轴预偏置保持电压：维持 ~25% 目标电流使三相越过死区零电流区并死锁转子抵抗齿槽回弹
        u_hold_d = pi.recommend_pulse_voltage_pu(
            rs_pu,
            vd_pu,
            target_i_pu=max(0.016, min(0.028, i_pulse_target * 0.26)),
            max_u_pu=min(u_pulse * 0.55, self._cfg.max_u_static_pu * 0.55),
        )
        i_est_a = (max(0.0, u_pulse - vd_pu) / rs_pu) * self._scale.ibase_a
        self._cb.on_log(
            f"[Stage 2] 按已测 Rs={res1.rs_param.si_text} 设定欧姆自限流脉冲电压 "
            f"U_pulse = {u_pulse * self._scale.vbase_v:.2f} V (稳态电流上限 ≈ {i_est_a:.2f} A)"
        )

        div = 1
        inner_gid = self._resolve_inner_group_id()
        schema = self._prepare_stream(
            inner_gid,
            div=div,
            fallback_group_id=(STD_GROUP_BIN_INNER if inner_gid != STD_GROUP_BIN_INNER else None),
        )
        self._write_u32(mt.REG_CTRL_MODE, MODE_LOCK_AXIS, "CTRL_MODE=LOCK_AXIS")
        self._set_udq(0.0, 0.0)
        self._write_u32(mt.REG_RUN_CMD, 1, "RUN_CMD=1")
        self._wait_enter_run()

        is_low_fs = self._scale.foc_freq_hz < 5000.0
        d_dwell_s = 0.055 if is_low_fs else 0.028
        tau_ed_est = 0.012 if is_low_fs else 0.0018
        delta_mech_degs: list[float] = [0.0] * n_rounds

        self._telem.start_recording("stage2_init")
        try:
            for r_idx in range(n_rounds):
                # 交替从 +90° / -90° 两侧拉向 0° 吸合，结合上一轮 Q 轴脉冲微转跨过不同定转子齿槽相位，消除齿槽与静摩擦初态偏差
                q_nudge = u_align if (r_idx % 2 == 0) else (-u_align)
                self._telem.set_recording_phase(f"r{r_idx}_align")
                self._set_udq(0.0, q_nudge)
                self._wait_guarded(0.13 if r_idx == 0 else 0.10, "align_q", check_speed=False)
                self._set_udq(u_align, 0.0)
                self._wait_guarded(0.32 if r_idx == 0 else 0.22, "align_d", check_speed=False)
                self._set_udq(u_hold_d, 0.0)
                self._wait_guarded(0.18 if r_idx == 0 else 0.14, "hold_d", check_speed=False)

                self._telem.set_recording_phase(f"r{r_idx}_pre_d")
                self._wait_guarded(0.032, "pre_d", check_speed=False)

                self._telem.set_recording_phase(f"r{r_idx}_pulse_d")
                self._set_udq(u_pulse, 0.0)
                self._wait_guarded(d_dwell_s, "pulse_d", check_speed=False)

                self._telem.set_recording_phase(f"r{r_idx}_relax_d")
                self._set_udq(u_hold_d, 0.0)
                self._wait_guarded(0.018, "relax_d", check_speed=False)

                if r_idx == 0:
                    _, snap_d = self._telem.ring.snapshot(window_s=0.12, selected=["ud_ref", "id_fbk"])
                    ud_sn = snap_d.get("ud_ref")
                    id_sn = snap_d.get("id_fbk")
                    if ud_sn is not None and id_sn is not None and len(ud_sn) >= 16:
                        u_hi_mask = ud_sn >= (u_hold_d + 0.70 * max(0.01, u_pulse - u_hold_d))
                        hi_idx = np.where(u_hi_mask)[0]
                        if len(hi_idx) >= 6:
                            i_seg_d = id_sn[hi_idx[0] : hi_idx[-1] + 1]
                            i0_d = float(np.median(id_sn[max(0, hi_idx[0] - 12) : max(1, hi_idx[0])]))
                            di_max_d = float(np.max(i_seg_d)) - i0_d
                            if di_max_d > 0.008:
                                hit_63 = np.where((i_seg_d - i0_d) >= 0.632 * di_max_d)[0]
                                if len(hit_63) > 0:
                                    tau_ed_est = max(0.00025, min(0.025, float(hit_63[0] + 1) / self._scale.foc_freq_hz))

                if self._cfg.q_axis_locked:
                    q_dwell_s = max(0.025, min(0.065, 10.0 * tau_ed_est))
                else:
                    q_dwell_s = max(0.006, min(0.050, 6.5 * tau_ed_est))
                pre_q_dwell = max(0.014, min(0.075, 7.5 * tau_ed_est))

                self._telem.set_recording_phase(f"r{r_idx}_reseat_d")
                self._set_udq(u_align, 0.0)
                self._wait_guarded(0.14, "reseat_d", check_speed=False)
                self._set_udq(u_hold_d, 0.0)
                self._wait_guarded(0.055, "hold_pre_q", check_speed=False)
                _, _, _, _, _, _, mech_0, _ = self._read_zone0_core()

                self._telem.set_recording_phase(f"r{r_idx}_pre_q")
                self._set_udq(0.0, 0.0)
                self._wait_guarded(pre_q_dwell, "pre_q", check_speed=False)

                self._telem.set_recording_phase(f"r{r_idx}_pulse_q")
                self._set_udq(0.0, u_pulse)
                self._wait_guarded(q_dwell_s, "pulse_q", check_speed=False)

                self._telem.set_recording_phase(f"r{r_idx}_relax_q")
                self._set_udq(0.0, 0.0)
                self._wait_guarded(0.055, "relax_q", check_speed=False)
                _, _, _, _, _, _, mech_1, _ = self._read_zone0_core()

                diff_ticks = ((int(mech_1) - int(mech_0) + 32768) % 65536) - 32768
                delta_mech_degs[r_idx] = diff_ticks * (360.0 / 65536.0)
        finally:
            rec = self._telem.stop_recording()
            self._stop_and_wait_quiescent()

        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, self._scale.foc_freq_hz, expected_div=div)
        phases = list(rec["phases"])
        assert self._sess.raw_archives is not None
        self._sess.raw_archives["stage2_rl"] = {
            "cols": cols,
            "phases": np.asarray(phases),
            "seq_stats": seq_stats,
            "delta_mech_deg": float(np.median(delta_mech_degs)),
        }

        d_list = [
            pi.fit_inductance_pulse(
                cols,
                phases,
                self._scale,
                rs_pu=rs_pu,
                v_dead_pu=vd_pu,
                axis="d",
                pre_phase=f"r{r_idx}_pre_d",
                pulse_phase=f"r{r_idx}_pulse_d",
            )
            for r_idx in range(n_rounds)
        ]
        q_list = [
            pi.fit_inductance_pulse(
                cols,
                phases,
                self._scale,
                rs_pu=rs_pu,
                v_dead_pu=vd_pu,
                axis="q",
                pre_phase=f"r{r_idx}_pre_q",
                pulse_phase=f"r{r_idx}_pulse_q",
                delta_mech_deg=delta_mech_degs[r_idx],
            )
            for r_idx in range(n_rounds)
        ]
        res_d = pi.fuse_stage2_results(d_list, self._scale)
        res_q = pi.fuse_stage2_results(q_list, self._scale)
        self._sess.stage2_d = res_d
        self._sess.stage2_q = res_q

        self._cb.on_log(f"[Stage 2 结果] {res_d.summary}")
        self._cb.on_log(
            f"[Stage 2 结果] {res_q.summary} (Q轴脉冲期 Δθm={float(np.median(delta_mech_degs)):+.2f}°, 丢帧={seq_stats['dropped_frames']})"
        )
        for w in (*res_d.warnings, *res_q.warnings):
            self._cb.on_log(f"  [提示] {w}")
        self._cb.on_stage2_done(res_d, res_q)
        return res_d, res_q

    def _exec_stage3_rotational(
        self,
        res1: pi.Stage1RsResult,
        ld_pu: float,
        lq_pu: float,
        *,
        require_confirm: bool = True,
    ) -> pi.Stage3RotationalResult:
        n_rounds = max(1, int(self._cfg.ident_rounds))
        max_rpm = self._cfg.max_spd_rot_pu * self._scale.spd_base_rpm
        guard_rpm = self._cfg.spd_guard_pu * self._scale.spd_base_rpm
        if require_confirm:
            ans = self._cb.on_confirm_gate(
                "⚠️ 阶段 3 安全确认：即将进入空载正向旋转辨识 (ψf / J / B / Tc)",
                f"请确认电机转轴已脱开机械负载且周围无缠绕风险。\n"
                f"电机将以有角换相电压直驱模式 (MODE_VOLTAGE) 平滑正向旋转至最高约 {max_rpm:.0f} rpm，"
                f"超速急停护栏 {guard_rpm:.0f} rpm；运行期间按 Space / Esc 可随时急停。",
                (("go", "✓ 已确认空载安全，开始旋转辨识"), ("q", "取消阶段 3")),
            )
            if ans != "go":
                raise IdentAbortError("用户已取消阶段 3 空载旋转辨识")

        self._cb.on_stage_status("阶段 3/3：空载开环自同步多台阶旋转辨识 (ψf / J / B / Tc)")
        vbus0_pu = self._ensure_ready_and_quiescent()
        # 单向开关电源再生泵升保护：限制母压抬升不超过静止基线的 +10%（48V 板卡 <= 52.8V，低于 D1 SMCJ54A 的 54V 关断阈值）
        vbus_guard_pu = vbus0_pu * 1.10
        if vbus0_pu > 1.25:
            vbus_guard_pu = min(vbus_guard_pu, 1.115 * math.sqrt(3.0))

        rs_pu = res1.rs_param.pu_val
        vd_pu = max(0.0, res1.vdead_param.pu_val)
        div = 2 if self._scale.foc_freq_hz >= 10000.0 else 1
        ctrl_gid = self._resolve_ctrl_group_id()
        alt_gid = STD_GROUP_BIN_CTRL if ctrl_gid != STD_GROUP_BIN_CTRL else None
        schema = self._prepare_stream(ctrl_gid, div=div, fallback_group_id=alt_gid)

        self._write_u32(mt.REG_CTRL_MODE, MODE_VOLTAGE, "CTRL_MODE=VOLTAGE")
        self._set_udq(0.0, 0.0)
        self._write_u32(mt.REG_RUN_CMD, 1, "RUN_CMD=1")
        self._wait_enter_run(timeout_s=3.0)

        self._telem.start_recording("rot_probe")
        try:
            # 1. 欧姆自限流起步探针：按已测 Rs 约束零速堵转电流上限，且一旦检测到反向起转立即中止
            i_stall_cap = min(max(0.04, self._cfg.target_i_pu * 1.35), self._cfg.i_guard_pu * 0.48)
            u_stall_max = max(0.05, min(0.32, vd_pu + i_stall_cap * rs_pu))
            u1_init = max(0.04, min(u_stall_max, vd_pu + max(0.03, 0.65 * i_stall_cap * rs_pu)))
            probe_grid = np.linspace(u1_init, u_stall_max, 3)

            u1 = float(probe_grid[0])
            w1 = 0.0
            for attempt, cand_u in enumerate(probe_grid):
                u1 = float(cand_u)
                self._set_udq(0.0, u1)
                snap1 = self._wait_guarded(
                    0.50, f"rot_probe_{attempt + 1}", check_speed=True, vbus_guard_pu=vbus_guard_pu
                )
                w1 = float(snap1.get("spd_meas", snap1.get("spd_obs", snap1.get("spd_filt", 0.0))))
                if w1 <= -0.025:
                    raise IdentAbortError(
                        f"施加正向 +Uq={u1*self._scale.vbase_v:.2f} V 时检测到反向旋转 "
                        f"(n={w1*self._scale.spd_base_rpm:+.0f} rpm)，传感器方向或霍尔相序相反，"
                        f"请先在「台架标定与验收」子页完成传感器标定"
                    )
                if w1 >= 0.08:
                    break

            if w1 < 0.06:
                raise IdentAbortError(
                    f"在安全限流起步电压 Uq={u1*self._scale.vbase_v:.2f} V 下电机未正向起转 "
                    f"(n={w1*self._scale.spd_base_rpm:+.0f} rpm)，"
                    f"请先核对传感器相序/极性、确认转轴空载，或在「激励限幅」适当调高测试目标电流"
                )

            # 正式采集首轮台阶 1 稳速段并标定安全三台阶电压 (u1, u2, u3)
            self._telem.set_recording_phase("r0_vq_step_1")
            snap1 = self._wait_guarded(0.72, "vq_step_1", check_speed=True, vbus_guard_pu=vbus_guard_pu)
            w1 = max(0.06, float(snap1.get("spd_meas", snap1.get("spd_obs", snap1.get("spd_filt", w1)))))

            ke_est = max(0.12, (u1 - vd_pu) / w1)
            w_top = min(0.72, self._cfg.max_spd_rot_pu, self._cfg.spd_guard_pu * 0.82)
            w_top = max(w1 + 0.14, w_top)
            w2_target = 0.5 * (w1 + w_top)

            u2 = min(0.80, max(u1 + 0.04, vd_pu + ke_est * w2_target))
            u3 = min(0.84, max(u2 + 0.04, vd_pu + ke_est * w_top))

            i_step_cap = min(max(0.05, self._cfg.target_i_pu * 1.35), self._cfg.i_guard_pu * 0.45)
            du_up = max(0.04, i_step_cap * rs_pu)
            u2 = min(u2, u1 + du_up)
            u3 = min(u3, u2 + du_up)
            self._cb.on_log(
                f"[Stage 3] 起转探针 n1 ≈ {w1*self._scale.spd_base_rpm:.0f} rpm -> "
                f"自适应三台阶相电压 Uq = [{u1*self._scale.vbase_v:.2f}, "
                f"{u2*self._scale.vbase_v:.2f}, {u3*self._scale.vbase_v:.2f}] V"
            )

            du_dn = max(0.025, 0.40 * i_step_cap * rs_pu)
            n_dec_steps = max(3, min(8, int(math.ceil(max(0.0, u3 - u1) / du_dn))))
            dec_levels = np.linspace(u3, u1, n_dec_steps + 1)[1:]

            for r_idx in range(n_rounds):
                if r_idx > 0:
                    self._telem.set_recording_phase(f"r{r_idx}_vq_step_1")
                    self._set_udq(0.0, u1)
                    self._wait_guarded(0.62, "vq_step_1", check_speed=True, vbus_guard_pu=vbus_guard_pu)

                self._telem.set_recording_phase(f"r{r_idx}_vq_step_2")
                self._set_udq(0.0, u2)
                self._wait_guarded(
                    0.80 if r_idx == 0 else 0.72, "vq_step_2", check_speed=True, vbus_guard_pu=vbus_guard_pu
                )

                self._telem.set_recording_phase(f"r{r_idx}_vq_step_3")
                self._set_udq(0.0, u3)
                self._wait_guarded(
                    0.80 if r_idx == 0 else 0.72, "vq_step_3", check_speed=True, vbus_guard_pu=vbus_guard_pu
                )

                # 多级小步缓降减速至 u1：依靠机械摩擦自然耗散旋转动能，严防再生泵升过压，同时为下一轮平滑衔接低速基线
                self._telem.set_recording_phase(f"r{r_idx}_vq_decel")
                for idx_d, u_dec in enumerate(dec_levels):
                    self._set_udq(0.0, float(u_dec))
                    dwell_d = 0.28 if idx_d == len(dec_levels) - 1 else 0.16
                    self._wait_guarded(dwell_d, "vq_decel", check_speed=True, vbus_guard_pu=vbus_guard_pu)
        finally:
            rec = self._telem.stop_recording()
            self._stop_and_wait_quiescent(timeout_s=5.0)

        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, self._scale.foc_freq_hz, expected_div=div)
        phases = list(rec["phases"])
        assert self._sess.raw_archives is not None
        self._sess.raw_archives["stage3_rot"] = {"cols": cols, "phases": np.asarray(phases), "seq_stats": seq_stats}

        ph_arr = np.asarray(phases)
        r3_list: list[pi.Stage3RotationalResult] = []
        for r_idx in range(n_rounds):
            r_pref = f"r{r_idx}_vq_"
            hits = np.where(np.char.startswith(ph_arr.astype(str), r_pref))[0]
            if len(hits) < 40:
                continue
            s0, s1 = int(hits[0]), int(hits[-1]) + 1
            sub_cols = {k: (v[s0:s1] if len(v) >= s1 else v) for k, v in cols.items()}
            sub_ph = phases[s0:s1]
            r3_list.append(
                pi.fit_flux_and_mechanics(
                    sub_cols,
                    sub_ph,
                    self._scale,
                    rs_pu=rs_pu,
                    ld_pu=ld_pu,
                    lq_pu=lq_pu,
                    steady_prefix=f"r{r_idx}_vq_step_",
                )
            )
        if not r3_list:
            r3_list.append(
                pi.fit_flux_and_mechanics(cols, phases, self._scale, rs_pu=rs_pu, ld_pu=ld_pu, lq_pu=lq_pu, steady_prefix="r0_vq_step_")
            )

        res3 = pi.fuse_stage3_results(r3_list, self._scale)
        self._sess.stage3 = res3
        self._cb.on_log(f"[Stage 3 结果] {res3.summary} (帧数={len(phases)}, 丢帧={seq_stats['dropped_frames']})")
        for w in res3.warnings:
            self._cb.on_log(f"  [提示] {w}")
        self._cb.on_stage3_done(res3)
        if not res3.ok and res3.flux_param.quality == "FAIL":
            raise IdentAbortError(res3.summary)
        return res3

    # ------------------------------------------------------------------
    # 阶段 4（独立闭环动态测试，零隐式对比）：① 电流内环阶跃 + ② 速度外环阶跃
    # ------------------------------------------------------------------
    def _exec_verify_current_loop(self) -> pi.ClosedLoopCurVerifyResult:
        self._cb.on_stage_status("闭环测试 1/2: 力矩闭环 (MODE_TORQUE) D 轴电流阶跃带宽与固件 PI 零点测量")
        vbus = self._ensure_ready_and_quiescent()
        vbus_v = vbus * self._scale.vbase_v

        i_step = min(self._cfg.target_i_pu, self._cfg.i_guard_pu * 0.60, 0.30)
        i_step = max(0.030, i_step)
        i_bias = max(0.018, min(0.032, i_step * 0.34))
        self._cb.on_log(
            f"[闭环测试 ①] 板卡就绪 (Vbus≈{vbus_v:.1f} V)，切换 MODE_TORQUE 测量固件电流内环响应: "
            f"Id = {i_bias*self._scale.ibase_a:.2f} A -> {i_step*self._scale.ibase_a:.2f} A"
        )

        div = 1
        inner_gid = self._resolve_inner_group_id()
        schema = self._prepare_stream(
            inner_gid,
            div=div,
            fallback_group_id=(STD_GROUP_BIN_INNER if inner_gid != STD_GROUP_BIN_INNER else None),
        )
        self._write_u32(mt.REG_CTRL_MODE, MODE_TORQUE, "CTRL_MODE=TORQUE")
        self._set_idq(0.0, 0.0)
        self._write_u32(mt.REG_RUN_CMD, 1, "RUN_CMD=1")
        self._wait_enter_run()

        # 先以小直轴电流将转子平滑吸合至当前霍尔扇区中心并越过死区零电流夹断区
        self._set_idq(i_bias, 0.0)
        self._wait_guarded(0.18, "cl_align_d", check_speed=False)

        self._telem.start_recording("cl_pre_d")
        try:
            self._wait_guarded(0.035, "cl_pre_d", check_speed=False)

            self._telem.set_recording_phase("cl_step_d")
            self._set_idq(i_step, 0.0)
            self._wait_guarded(0.065, "cl_step_d", check_speed=False)

            self._telem.set_recording_phase("cl_down_d")
            self._set_idq(i_bias, 0.0)
            self._wait_guarded(0.030, "cl_down_d", check_speed=False)
        finally:
            rec = self._telem.stop_recording()
            self._stop_and_wait_quiescent()

        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, self._scale.foc_freq_hz, expected_div=div)
        phases = list(rec["phases"])
        assert self._sess.raw_archives is not None
        self._sess.raw_archives["verify_cur_cl"] = {"cols": cols, "phases": np.asarray(phases), "seq_stats": seq_stats}

        res_c = pi.evaluate_closed_loop_current(cols, phases, self._scale)
        self._sess.verify_cur = res_c
        self._cb.on_log(f"[闭环测试 ① 结果] {res_c.summary} (帧数={len(phases)}, 丢帧={seq_stats['dropped_frames']})")
        for w in res_c.warnings:
            self._cb.on_log(f"  [提示] {w}")
        self._cb.on_verify_cur_done(res_c)
        return res_c

    def _exec_verify_speed_loop(self, *, require_confirm: bool = True) -> pi.ClosedLoopSpdVerifyResult:
        w_min_fw = max(0.0, float(self._cfg.spd_min_pu))
        w_max_fw = max(0.25, float(self._cfg.spd_max_pu))
        w_low = max(0.13, w_min_fw + 0.03)
        w_cap = min(w_max_fw * 0.85, self._cfg.max_spd_rot_pu, self._cfg.spd_guard_pu * 0.75, 0.65)
        # 采用温和的 Δω ≈ 0.13~0.16 PU 阶跃步幅，兼顾清晰的加减速信噪比与无斜坡 PI 固件的低冲击电流 (< i_guard)
        w_high = min(w_cap, w_low + 0.15)
        if w_high < w_low + 0.08:
            w_high = min(w_max_fw, self._cfg.spd_guard_pu * 0.85, w_low + 0.10)

        low_rpm = w_low * self._scale.spd_base_rpm
        high_rpm = w_high * self._scale.spd_base_rpm
        guard_rpm = self._cfg.spd_guard_pu * self._scale.spd_base_rpm

        if require_confirm:
            ans = self._cb.on_confirm_gate(
                "⚠️ 闭环动态测试确认：即将进入速度闭环 (MODE_VELOCITY) 加减速测试",
                f"请确认电机转轴已脱开机械负载且周围无缠绕风险。\n"
                f"电机将以固件当前烧录的速度闭环参数在 {low_rpm:.0f} <-> {high_rpm:.0f} rpm 之间平滑加减速（超速急停护栏 {guard_rpm:.0f} rpm）；"
                f"运行期间按 Space / Esc 可随时急停。",
                (("go", "✓ 已确认空载安全，开始速度闭环测试"), ("q", "取消速度闭环测试")),
            )
            if ans != "go":
                raise IdentAbortError("用户取消了速度闭环动态测试")

        self._cb.on_stage_status("闭环测试 2/2: 速度闭环 (MODE_VELOCITY) 轨迹跟踪与固件 LESO2 b0 测量")
        vbus0 = self._ensure_ready_and_quiescent()
        vbus_guard_pu = max(vbus0 * 1.10, vbus0 + (3.5 / max(1.0, self._scale.vbase_v)))
        self._cb.on_log(
            f"[闭环测试 ②] 切换 MODE_VELOCITY 测量固件速度外环响应: "
            f"{low_rpm:.0f} rpm -> {high_rpm:.0f} rpm -> {low_rpm:.0f} rpm "
            f"(母线再生过压护栏 <= {vbus_guard_pu * self._scale.vbase_v:.1f} V)"
        )

        div = 1 if self._scale.foc_freq_hz <= 20000.0 else 2
        ctrl_gid = self._resolve_ctrl_group_id()
        alt_gid = STD_GROUP_BIN_CTRL if ctrl_gid != STD_GROUP_BIN_CTRL else None
        schema = self._prepare_stream(ctrl_gid, div=div, fallback_group_id=alt_gid)
        self._write_u32(mt.REG_CTRL_MODE, MODE_VELOCITY, "CTRL_MODE=VELOCITY")
        w_boot = max(w_min_fw + 0.01, min(w_low, 0.08)) if w_min_fw < 0.08 else w_low
        self._set_spd_target(w_boot)
        self._write_u32(mt.REG_RUN_CMD, 1, "RUN_CMD=1")
        self._wait_enter_run()
        if w_boot < w_low - 1e-4:
            self._wait_guarded(0.22, "cl_spd_boot", check_speed=True, vbus_guard_pu=vbus_guard_pu)
            self._set_spd_target(w_low)

        self._telem.start_recording("cl_spd_low1")
        try:
            # 先在低速平台驻留稳速并核验正向闭环起转正常
            snap0 = self._wait_guarded(0.35, "cl_spd_low1", check_speed=True, vbus_guard_pu=vbus_guard_pu)
            w_chk = float(snap0.get("spd_obs", snap0.get("spd_meas", snap0.get("spd_filt", 0.0))))
            if w_chk < -0.04:
                raise IdentAbortError(
                    f"速度闭环下检测到反向旋转 (n={w_chk*self._scale.spd_base_rpm:+.0f} rpm)，请核查传感器方向或相序"
                )
            self._wait_guarded(0.55, "cl_spd_low1", check_speed=True, vbus_guard_pu=vbus_guard_pu)

            self._telem.set_recording_phase("cl_spd_acc")
            self._set_spd_target(w_high)
            self._wait_guarded(0.95, "cl_spd_acc", check_speed=True, vbus_guard_pu=vbus_guard_pu)

            self._telem.set_recording_phase("cl_spd_dec")
            self._set_spd_target(w_low)
            self._wait_guarded(0.85, "cl_spd_dec", check_speed=True, vbus_guard_pu=vbus_guard_pu)
        finally:
            rec = self._telem.stop_recording()
            self._stop_and_wait_quiescent(timeout_s=5.0)

        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, self._scale.foc_freq_hz, expected_div=div)
        phases = list(rec["phases"])
        assert self._sess.raw_archives is not None
        self._sess.raw_archives["verify_spd_cl"] = {"cols": cols, "phases": np.asarray(phases), "seq_stats": seq_stats}

        res_s = pi.evaluate_closed_loop_speed(cols, phases, self._scale)
        self._sess.verify_spd = res_s
        self._cb.on_log(f"[闭环测试 ② 结果] {res_s.summary} (帧数={len(phases)}, 丢帧={seq_stats['dropped_frames']})")
        for w in res_s.warnings:
            self._cb.on_log(f"  [提示] {w}")
        self._cb.on_verify_spd_done(res_s)
        return res_s

    # ------------------------------------------------------------------
    # 对外运行入口（自动保存并无痕还原域 1 控制模式与遥测配置）
    # ------------------------------------------------------------------
    def run_task(self, task: str) -> tuple[bool, str]:
        """执行指定任务: 'all' | 'stage1' | 'stage2' | 'stage3' | 'verify' | 'verify_cur' | 'verify_spd'。"""
        self._mb.experiment_active = True
        # 启动任何新测试时，旧的显式对比报告立即失效，需由用户在新数据就绪后重新点击对比
        self._sess.comparison = None
        orig_mode: int | None = None
        orig_group: int | None = None
        orig_div: int | None = None
        orig_spd_raw: int | None = None
        aborted_exc: IdentAbortError | None = None
        unexpected_err: str = ""
        try:
            self._check_abort("init")
            ok_m, m_val, _, _ = self._mb.read_u32(mt.REG_CTRL_MODE)
            if ok_m and m_val is not None:
                orig_mode = int(m_val)
            ok_g, g_val, _, _ = self._mb.read_u32(mt.REG_TELEM_GROUP)
            if ok_g and g_val is not None:
                orig_group = int(g_val)
            ok_d, d_val, _, _ = self._mb.read_u32(mt.REG_TELEM_DIV)
            if ok_d and d_val is not None:
                orig_div = int(d_val)
            if task in ("verify", "verify_spd"):
                ok_s, s_val, _, _ = self._mb.read_u32(mt.REG_SPD_TARGET)
                if ok_s and s_val is not None:
                    orig_spd_raw = int(s_val)

            if task == "stage1":
                r1 = self._exec_stage1_rs()
                return True, f"阶段 1 完成 — {r1.summary}"

            if task == "stage2":
                if self._sess.stage1 is None or not self._sess.stage1.ok:
                    r1 = self._exec_stage1_rs()
                else:
                    r1 = self._sess.stage1
                rd, rq = self._exec_stage2_inductance(r1)
                return (rd.ok and rq.ok), f"阶段 2 完成 — {rd.l_param.symbol}={rd.l_param.si_text}, {rq.l_param.symbol}={rq.l_param.si_text}"

            if task == "stage1_2":
                r1 = self._exec_stage1_rs()
                rd, rq = self._exec_stage2_inductance(r1)
                return (
                    r1.ok and rd.ok and rq.ok,
                    f"电气参数辨识完成 — {r1.rs_param.symbol}={r1.rs_param.si_text}, "
                    f"{rd.l_param.symbol}={rd.l_param.si_text}, {rq.l_param.symbol}={rq.l_param.si_text}",
                )

            if task == "stage3":
                if self._sess.stage1 is None or not self._sess.stage1.ok:
                    raise IdentAbortError("请先执行阶段 1（静止电阻辨识），阶段 3 需使用 Rs 扣除定子欧姆压降")
                ld_pu = self._sess.stage2_d.l_param.pu_val if (self._sess.stage2_d is not None and self._sess.stage2_d.ok) else 0.0
                lq_pu = self._sess.stage2_q.l_param.pu_val if (self._sess.stage2_q is not None and self._sess.stage2_q.ok) else 0.0
                r3 = self._exec_stage3_rotational(self._sess.stage1, ld_pu, lq_pu, require_confirm=True)
                return r3.ok, f"阶段 3 完成 — {r3.summary}"

            if task == "all":
                r1 = self._exec_stage1_rs()
                rd, rq = self._exec_stage2_inductance(r1)
                ld_pu = rd.l_param.pu_val if rd.ok else 0.0
                lq_pu = rq.l_param.pu_val if rq.ok else 0.0
                r3 = self._exec_stage3_rotational(r1, ld_pu, lq_pu, require_confirm=True)
                return (r1.ok and rd.ok and rq.ok and r3.ok), "全流程参数辨识完成（零配置参数写回）"

            if task == "verify_cur":
                rc = self._exec_verify_current_loop()
                return rc.ok, f"电流闭环测试完成 — {rc.summary}"

            if task == "verify_spd":
                rs = self._exec_verify_speed_loop(require_confirm=True)
                return rs.ok, f"速度闭环测试完成 — {rs.summary}"

            if task == "verify":
                rc = self._exec_verify_current_loop()
                rs = self._exec_verify_speed_loop(require_confirm=True)
                return (rc.ok and rs.ok), f"闭环动态测试完成 — 电流环 {rc.row_item.si_text}, 速度环 {rs.row_item.symbol}={rs.row_item.si_text}"

            return False, f"未知辨识任务: {task}"

        except IdentAbortError as exc:
            aborted_exc = exc
            msg = str(exc)
            self._cb.on_log(f"[中止] {msg}")
            self._cb.on_stage_status(f"已中止 — {msg}")
            return False, msg
        except Exception as exc:
            unexpected_err = f"未预期异常: {exc}"
            self._cb.on_log(f"[异常] {unexpected_err}")
            self._cb.on_stage_status(f"执行异常 — {unexpected_err}")
            return False, unexpected_err
        finally:
            try:
                if aborted_exc is not None or unexpected_err:
                    err_txt = str(aborted_exc) if aborted_exc is not None else unexpected_err
                    rep = self._mb.recover_after_failure(
                        err_txt,
                        exc_code=(aborted_exc.exc_code if aborted_exc is not None else None),
                        err_kind=(aborted_exc.err_kind if aborted_exc is not None else ""),
                        telem=self._telem,
                        requires_motion=True,
                        restore_entry={
                            "ctrl_mode": orig_mode,
                            "telem_div": orig_div,
                            "telem_group": orig_group if orig_group is not None else 0,
                        },
                    )
                    if rep.failure_kind in ("capability_unsupported", "link_lost", "state_rejected"):
                        self._cb.on_log(f"[善后诊断] {rep.user_title}: {rep.user_message.splitlines()[-1]}")
                        self._cb.on_stage_status(f"⚠ {rep.user_title} — {err_txt}")
                else:
                    self._stop_and_wait_quiescent(timeout_s=3.5)
                    if self._mb.is_connected():
                        if orig_spd_raw is not None and orig_spd_raw != 0:
                            self._mb.write_u32(mt.REG_SPD_TARGET, orig_spd_raw)
                        if orig_mode is not None:
                            self._mb.write_u32(mt.REG_CTRL_MODE, orig_mode)
                        if orig_div is not None and orig_group is not None:
                            self._telem.begin_reconfig()
                            self._mb.write_u32(mt.REG_TELEM_DIV, orig_div)
                            self._mb.write_u32(mt.REG_TELEM_GROUP, orig_group)
                            self._telem.flush_rx()
                            if orig_group > 0:
                                self._telem.configure_stream(
                                    schema_id=orig_group,
                                    fs_foc_hz=self._scale.foc_freq_hz,
                                    div=orig_div,
                                    clear_ring=False,
                                )
                            else:
                                self._telem.configure_stream(
                                    protocol="off",
                                    schema_id=0,
                                    div=orig_div,
                                    clear_ring=False,
                                )
                                if getattr(self._telem, "_reconfig_active", False):
                                    self._telem.cancel_reconfig()
            except Exception:
                pass
            finally:
                self._mb.experiment_active = False
