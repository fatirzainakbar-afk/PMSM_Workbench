#!/usr/bin/env python3
"""
PMSM Workbench — 设备能力信任缓存与自适应 5 阶段标定验收流水线模型 (L1, 零 Qt 依赖)
====================================================================================
将固件自声明能力 (Declared: 0xFE00 系统自描述 + 0x0014 STATUS_FLAGS 实时对齐态)
与上位机实证状态 (Verified: 本会话已通过的极性/标定/辨识/闭环证据) 正交解耦：

  1. 跨板隔离: 以 (board_tag, uid32) 为键分别维护每块板卡的信任账本，互不串扰；
  2. 五类生命周期精细失效矩阵:
     - 短时断链重连 (指纹/epoch/对齐态一致)   → 保留全部已实测状态与探压/标定上下文；
     - 在线改参 (od_epoch 递增)               → 保留物理层 (极性/Rs/Ld/Lq/传感接线/ψf/J)，仅将闭环态标为 STALE；
     - 软复位/掉电重启 (od_epoch 回落或显式)  → 保留物理层，清 RAM 态并刷新 0x0014 对齐态，闭环态标为 STALE；
     - 重烧固件 (0U → 1U 或签名变化)          → 同传感/极对数下保留物理层 (U_safe/Rs/Ld/Lq/接线)，0U→1U 自动解锁 Stage 3~4；
     - 更换不同板卡 (DeviceKey 变化)          → 切换至该板卡独立账本，绝不沿用他板信任。
  3. 传感器自适应 5 阶段 11 步流水线:
     - HALL / ABS_RAW: 绝对式传感器，Align=NONE (0U) 时自动阻断 Stage 2c/3/4 并提示回填 C 宏重烧 1U；
     - ABZ: 相对式传感器，上电 Align=NONE 属正常待对准态，由固件 ALIGN 槽运行期自动对准，不阻断 Stage 3/4；
     - NONE: 无感/开环板，自动将传感标定与闭环步骤标为 NOT_APPLICABLE。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import sys
import time
from typing import Any

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402


# 实时对齐等级（解码自 0x0014 STATUS_FLAGS bit9..10）
ALIGN_NONE = 0
ALIGN_ROUGH = 1
ALIGN_ABSOLUTE = 2

ALIGN_LEVEL_LABELS: dict[int, str] = {
    ALIGN_NONE: "NONE (未对准/0U)",
    ALIGN_ROUGH: "ROUGH (粗对准)",
    ALIGN_ABSOLUTE: "ABSOLUTE (绝对对齐/1U)",
}

# 节点信任等级
TRUST_UNVERIFIED = "UNVERIFIED"
TRUST_DECLARED = "DECLARED"
TRUST_VERIFIED = "VERIFIED"
TRUST_STALE = "STALE"
TRUST_FAILED = "FAILED"
TRUST_NA = "NOT_APPLICABLE"

# 节点当前可执行性
AVAIL_READY = "READY"
AVAIL_BLOCKED_PREREQ = "BLOCKED_PREREQ"
AVAIL_BLOCKED_REFLASH_1U = "BLOCKED_REFLASH_1U"
AVAIL_BLOCKED_LINK = "BLOCKED_LINK"
AVAIL_NA = "NOT_APPLICABLE"

# 5 阶段定义
STAGES: tuple[tuple[str, str, str], ...] = (
    ("stage0", "Stage 0 · 静默体检", "零发波协议握手、安全门禁与无发波体检"),
    ("stage1", "Stage 1 · 功率与电气底层", "静止发波探压、三相电流极性与定子 Rs/Ld/Lq 辨识（无需传感器，0U 可跑）"),
    ("stage2", "Stage 2 · 传感接线与在线标定", "开环强拖 (I/F 或 U_safe) 接线判向、相序/零偏标定与有角换相对称核验"),
    ("stage3", "Stage 3 · 旋转本体参数辨识", "有角电压直驱辨识反电势磁链 ψf 与机械参数 J/B/Tc（需已标定 + DATA）"),
    ("stage4", "Stage 4 · 闭环控制与终验", "力矩/速度/位置闭环功能验收、闭环带宽实测与参数对比分析"),
)

# 11 步固定拓扑元数据: (step_id, stage_id, engine, target_id, default_title, default_desc, detail_tab)
STEP_SPECS: tuple[tuple[str, str, str, str, str, str, int], ...] = (
    ("s0_static", "stage0", "bench", "static", "协议与停机基线自检", "S01~S10 零发波协议、能力、权限与 200 帧通信压测", 1),
    ("s0_passive", "stage0", "bench", "passive_nvm", "无发波体检与 NVM 持久性", "手盘编码器/NTC 升温/刹车手感及双槽 NVM 存盘验证（可选）", 1),
    ("s1_cur_polarity", "stage1", "bench", "o01_polarity", "自适应探压与三相电流极性核验", "LOCK_AXIS 模长探压得 U_safe，三矢量核验相电流符号与相序", 1),
    ("s1_elec_ident", "stage1", "ident", "stage1_2", "定子电阻与电感辨识 (Rs/Ld/Lq)", "LOCK_AXIS 多台阶直流回归 Rs/Vdead + 20 kHz 脉冲暂态拟合 Ld/Lq", 2),
    ("s2_sensor_wiring", "stage2", "bench", "o02_wiring", "开环拖转与传感接线/极对数核验", "优先 0.25 s 静测电流环启用 OPEN_CURR (I/F) 强拖，核验转向与电/机比", 1),
    ("s2_sensor_calib", "stage2", "bench", "o03_calib", "传感器相序与零偏在线标定", "开环双向扫沿消除摩擦滞后，输出预设 C 宏（0U/1U 均适用）", 1),
    ("s2_commutation_sym", "stage2", "bench", "o03_o04_sym", "有角换相对称与运行门禁认证", "运行态写参数/NVM 门禁 + VOLTAGE (±Uq) 双向换相对称核验", 1),
    ("s3_mech_ident", "stage3", "ident", "stage3", "旋转反电势与机械惯量辨识 (ψf/J/B)", "MODE_VOLTAGE 多台阶空载运行，辨识 ψf、J、B 与 Tc（需先测 Rs）", 2),
    ("s4_torque_loop", "stage4", "bench", "torque", "力矩/电流内环双向闭环验收", "C01 MODE_TORQUE ±Iq 双向闭环跟踪与防反拖护栏验收", 1),
    ("s4_motion_loops", "stage4", "bench", "closedloop", "速度与位置外环闭环验收", "C02~C04 VELOCITY 正反转跟踪与 POSITION +90° 阶跃验收", 1),
    ("s4_cl_verify_compare", "stage4", "ident", "verify_compare", "闭环动态实测与参数对比分析", "实测电流环带宽 fc / 速度环 b0 并生成固件 vs 辨识对照报告", 2),
)

STEP_SPEC_BY_ID: dict[str, tuple[str, str, str, str, str, str, int]] = {s[0]: s for s in STEP_SPECS}
ALL_STEP_IDS: tuple[str, ...] = tuple(s[0] for s in STEP_SPECS)

# 物理/硬件层节点（改参/软复位/0U→1U 重烧时保留）
PHYSICAL_LAYER_STEPS: frozenset[str] = frozenset({
    "s1_cur_polarity",
    "s1_elec_ident",
    "s2_sensor_wiring",
    "s3_mech_ident",
})

# 闭环与运行期强耦合节点（改参/软复位/重烧时标为 STALE）
CLOSED_LOOP_STEPS: frozenset[str] = frozenset({
    "s2_commutation_sym",
    "s4_torque_loop",
    "s4_motion_loops",
    "s4_cl_verify_compare",
})


def align_level_from_status_flags(status_flags: int) -> int:
    """从 0x0014 STATUS_FLAGS bit9..10 解码实时对齐等级。"""
    flags = int(status_flags)
    if (flags & bc.STAT_ALIGN_ABS) != 0:
        return ALIGN_ABSOLUTE
    if (flags & bc.STAT_ALIGN_ROUGH) != 0:
        return ALIGN_ROUGH
    return ALIGN_NONE


@dataclass(frozen=True)
class DeviceKey:
    """跨板卡隔离主键。"""

    board_tag: int
    uid32: int


@dataclass(frozen=True)
class DeviceFingerprint:
    """单次建链的固件配置指纹。"""

    board_tag: int
    board_tag_str: str
    uid32: int
    fw_ver: int
    core_ver: int
    sensor_type: int
    pole_pairs: int
    motor_caps: int
    chan_caps: int
    od_schema_hash: int

    @property
    def key(self) -> DeviceKey:
        return DeviceKey(self.board_tag, self.uid32)

    @classmethod
    def from_identity(cls, ident: bc.SysIdentity) -> DeviceFingerprint:
        return cls(
            board_tag=int(ident.board_tag),
            board_tag_str=ident.board_tag_str,
            uid32=int(ident.uid32),
            fw_ver=int(ident.fw_ver),
            core_ver=int(ident.core_ver),
            sensor_type=int(ident.sensor_type),
            pole_pairs=int(ident.pole_pairs),
            motor_caps=int(ident.caps),
            chan_caps=int(ident.chan_caps),
            od_schema_hash=int(ident.od_schema_hash),
        )


@dataclass
class StepRecord:
    """单步骤的持久化会话信任记录。"""

    trust: str = TRUST_UNVERIFIED
    summary: str = ""
    stale_reason: str = ""
    updated_at: float = 0.0


@dataclass
class BoardTrustRecord:
    """单块板卡（按 DeviceKey 隔离）的完整信任缓存账本。"""

    fingerprint: DeviceFingerprint
    last_od_epoch: int = 0
    align_level: int = ALIGN_NONE
    align_known: bool = False
    align_bits_supported: bool = False
    awaiting_first_status: bool = False
    hw_trusted_override: bool = False

    # 跨步骤共享物理量与运行期实测令牌（无缝回灌 BenchRunner）
    base_ok: bool = False
    probed_u_safe_pu: float | None = None
    open_curr_verified: bool | None = None
    dir_sign: int | None = None
    measured_pole_ratio: float | None = None
    calib_macros_text: str = ""
    has_rs: bool = False
    has_elec_ident: bool = False
    has_mech_ident: bool = False
    has_cl_verify: bool = False

    steps: dict[str, StepRecord] = field(default_factory=lambda: {sid: StepRecord() for sid in ALL_STEP_IDS})
    last_event_banner: str = ""
    last_event_kind: str = "info"  # "info" | "ok" | "warn"

    def ensure_steps(self) -> None:
        for sid in ALL_STEP_IDS:
            if sid not in self.steps:
                self.steps[sid] = StepRecord()


@dataclass(frozen=True)
class ResolvedStepView:
    """面向 UI 与调度器的单步骤求值视图（不可变快照）。"""

    step_id: str
    stage_id: str
    engine: str
    target_id: str
    title: str
    desc: str
    detail_tab: int
    trust: str
    availability: str
    badge_text: str
    reason_text: str
    summary_text: str
    can_run: bool
    is_optional: bool = False


@dataclass(frozen=True)
class ResolvedPipelineView:
    """面向 Tab 4 向导页的 5 阶段自适应流水线完整快照。"""

    connected: bool
    board_label: str
    sensor_label: str
    align_level: int
    align_label: str
    needs_reflash_1u: bool
    hw_trusted_override: bool
    banner_text: str
    banner_kind: str
    steps: tuple[ResolvedStepView, ...]
    recommended_queue: tuple[str, ...]
    verified_count: int
    declared_count: int
    applicable_count: int

    def step_by_id(self, step_id: str) -> ResolvedStepView | None:
        for s in self.steps:
            if s.step_id == step_id:
                return s
        return None


class DeviceTrustCache:
    """
    会话级多板卡能力信任缓存中枢（纯 L1，无 Qt 依赖）。
    负责管理固件 Declared × 上位机 Verified 状态、5 类精细失效矩阵、
    传感器自适应 5 阶段流水线求值，以及与 BenchRunner / ParamIdent 的双向桥接。
    """

    def __init__(self) -> None:
        self._boards: dict[DeviceKey, BoardTrustRecord] = {}
        self._active_key: DeviceKey | None = None
        self._connected: bool = False

    @property
    def active_record(self) -> BoardTrustRecord | None:
        if self._active_key is None:
            return None
        return self._boards.get(self._active_key)

    @property
    def is_connected(self) -> bool:
        return self._connected and (self.active_record is not None)

    def _mark_stale(self, rec: BoardTrustRecord, step_ids: tuple[str, ...] | frozenset[str], reason: str) -> bool:
        changed = False
        for sid in step_ids:
            sr = rec.steps.get(sid)
            if sr is not None and sr.trust == TRUST_VERIFIED:
                sr.trust = TRUST_STALE
                sr.stale_reason = reason
                changed = True
        return changed

    def _seed_declared_defaults(self, rec: BoardTrustRecord) -> None:
        """根据当前固件传感类型与 0x0014 对齐态更新 Declared 默认标签（不覆盖已有 VERIFIED）。"""
        fp = rec.fingerprint
        sr_cal = rec.steps["s2_sensor_calib"]
        if fp.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW) and rec.align_known:
            if rec.align_level == ALIGN_ABSOLUTE:
                if sr_cal.trust in (TRUST_UNVERIFIED, TRUST_STALE):
                    sr_cal.trust = TRUST_DECLARED
                    if not sr_cal.summary:
                        sr_cal.summary = "固件自声明 1U 绝对对齐 (可重测核验)"
            elif rec.align_level == ALIGN_NONE:
                if sr_cal.trust == TRUST_DECLARED:
                    sr_cal.trust = TRUST_UNVERIFIED
                    sr_cal.summary = ""

    # =========================================================================
    # 生命周期 5 类事件处理
    # =========================================================================
    def on_connected(
        self,
        ident: bc.SysIdentity,
        *,
        status_flags: int | None = None,
        od_epoch: int | None = None,
    ) -> tuple[str, str]:
        """
        CMD 握手成功时更新活动板卡账本，返回 (event_code, human_note)。
        event_code ∈ {'new_board', 'reconnected_same', 'epoch_bumped', 'reboot_detected',
                      'reflash_0u_to_1u', 'reflash_same_sensor', 'reflash_sensor_changed', 'switched_board'}
        """
        fp = DeviceFingerprint.from_identity(ident)
        eff_epoch = int(od_epoch) if (od_epoch is not None and od_epoch > 0) else int(ident.od_epoch)
        prev_active_key = self._active_key
        existing = self._boards.get(fp.key)

        self._active_key = fp.key
        self._connected = True

        if existing is None:
            align_bits_ok = (fp.core_ver >= 0x040000) or (
                status_flags is not None and (int(status_flags) & (bc.STAT_ALIGN_ROUGH | bc.STAT_ALIGN_ABS)) != 0
            )
            rec = BoardTrustRecord(
                fingerprint=fp,
                last_od_epoch=eff_epoch,
                align_level=align_level_from_status_flags(status_flags) if status_flags is not None else ALIGN_NONE,
                align_known=(status_flags is not None),
                align_bits_supported=align_bits_ok,
                awaiting_first_status=(status_flags is None),
            )
            self._seed_declared_defaults(rec)
            self._boards[fp.key] = rec
            if prev_active_key is not None and prev_active_key != fp.key:
                rec.last_event_banner = f"已切换至新板卡 {fp.board_tag_str} (UID=0x{fp.uid32:08X})，建立独立信任缓存"
                rec.last_event_kind = "info"
                return "switched_board", rec.last_event_banner
            rec.last_event_banner = ""
            rec.last_event_kind = "info"
            return "new_board", f"已建立板卡 {fp.board_tag_str} 初始信任缓存"

        rec = existing
        rec.ensure_steps()
        old_fp = rec.fingerprint
        old_align = rec.align_level
        old_align_known = rec.align_known
        old_epoch = rec.last_od_epoch
        new_align = align_level_from_status_flags(status_flags) if status_flags is not None else old_align
        new_align_known = (status_flags is not None) or old_align_known

        rec.fingerprint = fp
        if eff_epoch > 0:
            rec.last_od_epoch = eff_epoch
        rec.align_level = new_align
        rec.align_known = new_align_known
        rec.align_bits_supported = (
            (fp.core_ver >= 0x040000)
            or rec.align_bits_supported
            or (status_flags is not None and (int(status_flags) & (bc.STAT_ALIGN_ROUGH | bc.STAT_ALIGN_ABS)) != 0)
        )
        rec.awaiting_first_status = status_flags is None

        switched = prev_active_key is not None and prev_active_key != fp.key

        # 判别固件签名或传感/能力配置是否变化（重烧固件）
        fw_changed = (
            old_fp.fw_ver != fp.fw_ver
            or old_fp.core_ver != fp.core_ver
            or old_fp.od_schema_hash != fp.od_schema_hash
            or old_fp.motor_caps != fp.motor_caps
            or old_fp.chan_caps != fp.chan_caps
        )
        sensor_changed = (old_fp.sensor_type != fp.sensor_type) or (old_fp.pole_pairs != fp.pole_pairs)
        upgraded_0u_to_1u = (
            fp.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW)
            and old_align_known
            and old_align == ALIGN_NONE
            and status_flags is not None
            and new_align == ALIGN_ABSOLUTE
        )

        if sensor_changed:
            # 传感类型或极对数变化：仅保留定子电气层 (s1_cur_polarity, s1_elec_ident)
            self._mark_stale(
                rec,
                ("s0_static", "s0_passive", "s2_sensor_wiring", "s2_sensor_calib", "s2_commutation_sym", "s3_mech_ident")
                + tuple(CLOSED_LOOP_STEPS),
                "检测到传感器类型或极对数变更",
            )
            rec.open_curr_verified = None
            rec.dir_sign = None
            rec.measured_pole_ratio = None
            rec.has_mech_ident = False
            rec.has_cl_verify = False
            self._seed_declared_defaults(rec)
            rec.last_event_banner = "检测到传感器类型或极对数变更：已保留电流极性与定子 Rs/Ld/Lq 缓存，传感与闭环项已置为待复测"
            rec.last_event_kind = "warn"
            return "reflash_sensor_changed", rec.last_event_banner

        if upgraded_0u_to_1u:
            # 0U → 1U 重烧生效：保留物理底层 (U_safe / Rs / Ld / Lq / 接线)，解锁 Stage 3~4！
            self._mark_stale(rec, ("s0_static", "s0_passive") + tuple(CLOSED_LOOP_STEPS), "检测到 0U→1U 重烧标定生效")
            rec.open_curr_verified = None
            rec.has_cl_verify = False
            sr_cal = rec.steps["s2_sensor_calib"]
            if sr_cal.trust != TRUST_VERIFIED:
                sr_cal.trust = TRUST_DECLARED
            sr_cal.summary = "已检测到 0U→1U 重烧生效 (Align=ABSOLUTE)，Stage 3~4 已自动解锁"
            rec.last_event_banner = (
                "✓ 检测到 0U→1U 标定固件重烧生效 (Align=ABSOLUTE)：已保留 U_safe、电流极性、Rs/Ld/Lq 与接线信任，Stage 3~4 已自动解锁！"
            )
            rec.last_event_kind = "ok"
            return "reflash_0u_to_1u", rec.last_event_banner

        if fw_changed:
            # 同传感固件重烧：保留物理层 (s1_cur_polarity, s1_elec_ident, s2_sensor_wiring)
            self._mark_stale(
                rec,
                ("s0_static", "s0_passive", "s3_mech_ident") + tuple(CLOSED_LOOP_STEPS),
                "检测到固件版本或字典契约更新",
            )
            rec.open_curr_verified = None
            rec.has_cl_verify = False
            self._seed_declared_defaults(rec)
            rec.last_event_banner = "检测到固件重烧/版本变更：已保留物理层信任 (电流极性/Rs/Ld/Lq/接线)，协议与闭环项已置为待复测"
            rec.last_event_kind = "warn"
            return "reflash_same_sensor", rec.last_event_banner

        if eff_epoch > 0 and old_epoch > 0 and eff_epoch < old_epoch:
            # 软复位 / 掉电重启
            self._apply_reboot_invalidation(rec, "检测到板卡掉电或软复位重连")
            self._seed_declared_defaults(rec)
            return "reboot_detected", rec.last_event_banner

        if eff_epoch > 0 and old_epoch > 0 and eff_epoch > old_epoch:
            # 离线期间有改参
            self._apply_od_edit_invalidation(rec, "检测到对象字典参数变更 (od_epoch 递增)")
            self._seed_declared_defaults(rec)
            return "epoch_bumped", rec.last_event_banner

        # 短时断链重连（同板、同指纹、同 epoch、同对齐态）→ 完整保留！
        self._seed_declared_defaults(rec)
        if switched:
            rec.last_event_banner = f"已切回板卡 {fp.board_tag_str} (UID=0x{fp.uid32:08X})，恢复本会话信任缓存"
            rec.last_event_kind = "info"
            return "switched_board", rec.last_event_banner
        rec.last_event_banner = "已恢复同板卡会话信任缓存（指纹与参数版本一致，无需重测已验证项）"
        rec.last_event_kind = "info"
        return "reconnected_same", rec.last_event_banner

    def on_disconnected(self) -> None:
        """断链时仅标记离线，不清空会话缓存（以便短时重连或 0U→1U 重烧后按指纹匹配继承）。"""
        self._connected = False

    def _apply_od_edit_invalidation(self, rec: BoardTrustRecord, reason: str) -> None:
        rec.open_curr_verified = None
        rec.has_cl_verify = False
        changed = self._mark_stale(rec, CLOSED_LOOP_STEPS, reason)
        if changed:
            rec.last_event_banner = f"{reason}：已保留底层物理与本体辨识结果，闭环项已标为「已失效」待复测"
            rec.last_event_kind = "warn"

    def _apply_reboot_invalidation(self, rec: BoardTrustRecord, reason: str) -> None:
        rec.open_curr_verified = None
        rec.has_cl_verify = False
        self._mark_stale(rec, CLOSED_LOOP_STEPS, reason)
        rec.last_event_banner = f"{reason}：已保留物理层信任 (电流极性/Rs/Ld/Lq/接线)，闭环项需重测"
        rec.last_event_kind = "warn"

    def on_od_epoch_changed(self, new_epoch: int) -> str | None:
        """200 ms 轮询检测到 od_epoch 变化时调用，返回变更类型 ('od_edit' | 'reboot' | None)。"""
        rec = self.active_record
        if rec is None or new_epoch <= 0:
            return None
        old_epoch = rec.last_od_epoch
        rec.last_od_epoch = int(new_epoch)
        if old_epoch <= 0 or new_epoch == old_epoch:
            return None
        if new_epoch < old_epoch:
            self._apply_reboot_invalidation(rec, "检测到板卡复位重启")
            return "reboot"
        self._apply_od_edit_invalidation(rec, "检测到对象字典参数修改")
        return "od_edit"

    def on_soft_reset(self) -> None:
        """上位机主动触发软复位时调用。"""
        rec = self.active_record
        if rec is None:
            return
        self._apply_reboot_invalidation(rec, "检测到板卡软复位")
        rec.last_od_epoch = 0

    def update_live_status_flags(self, status_flags: int) -> bool:
        """
        每拍 200 ms 轮询喂入 0x0014 STATUS_FLAGS。
        仅在对齐等级变化或首次捕获时返回 True（避免无意义 UI 重绘）。
        """
        rec = self.active_record
        if rec is None:
            return False
        new_align = align_level_from_status_flags(status_flags)
        if (int(status_flags) & (bc.STAT_ALIGN_ROUGH | bc.STAT_ALIGN_ABS)) != 0:
            rec.align_bits_supported = True
        first_seen = not rec.align_known
        was_awaiting = rec.awaiting_first_status
        rec.awaiting_first_status = False
        old_align = rec.align_level
        if not first_seen and new_align == old_align:
            return False

        rec.align_known = True
        rec.align_level = new_align
        fp = rec.fingerprint

        if first_seen:
            if fp.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW) and new_align == ALIGN_ABSOLUTE:
                sr_cal = rec.steps["s2_sensor_calib"]
                if sr_cal.trust == TRUST_UNVERIFIED:
                    sr_cal.trust = TRUST_DECLARED
                    sr_cal.summary = "固件自声明 1U 绝对对齐 (可重测核验)"
            return True

        # 运行期内或重连首帧检测到对齐态变化
        if fp.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW):
            if old_align == ALIGN_NONE and new_align == ALIGN_ABSOLUTE:
                if was_awaiting:
                    # 重连后首帧 STATUS_FLAGS 捕获到 0U→1U 重烧生效：保留物理层并复位 RAM 态
                    self._mark_stale(rec, ("s0_static", "s0_passive") + tuple(CLOSED_LOOP_STEPS), "检测到 0U→1U 重烧标定生效")
                    rec.open_curr_verified = None
                    rec.has_cl_verify = False
                sr_cal = rec.steps["s2_sensor_calib"]
                if sr_cal.trust != TRUST_VERIFIED:
                    sr_cal.trust = TRUST_DECLARED
                sr_cal.summary = (
                    "已检测到 0U→1U 重烧生效 (Align=ABSOLUTE)，Stage 3~4 已自动解锁"
                    if was_awaiting
                    else "固件已进入绝对对齐态 (Align=ABSOLUTE)"
                )
                rec.last_event_banner = (
                    "✓ 检测到 0U→1U 标定固件重烧生效 (Align=ABSOLUTE)：已保留 U_safe、电流极性、Rs/Ld/Lq 与接线信任，Stage 3~4 已自动解锁！"
                    if was_awaiting
                    else "✓ 固件对齐态升级为 ABSOLUTE，Stage 3~4 已解锁"
                )
                rec.last_event_kind = "ok"
            elif old_align != ALIGN_NONE and new_align == ALIGN_NONE:
                self._mark_stale(rec, CLOSED_LOOP_STEPS, "固件对齐态降级为 NONE")
                sr_cal = rec.steps["s2_sensor_calib"]
                if sr_cal.trust == TRUST_DECLARED:
                    sr_cal.trust = TRUST_UNVERIFIED
                rec.last_event_banner = "⚠ 固件对齐态降级为 NONE，闭环阶段已重新加锁"
                rec.last_event_kind = "warn"
        return True

    # =========================================================================
    # 用户显式控制：信任硬件 / 重置当前板卡缓存
    # =========================================================================
    def set_hw_trusted_override(self, trusted: bool) -> None:
        rec = self.active_record
        if rec is None:
            return
        rec.hw_trusted_override = bool(trusted)
        if trusted:
            rec.last_event_banner = "已开启「信任当前硬件」：允许跳过开环前置直接执行 Stage 3/4（0U 未标定硬门禁仍生效）"
            rec.last_event_kind = "info"
        else:
            rec.last_event_banner = "已关闭「信任当前硬件」：恢复严格逐级前置依赖检查"
            rec.last_event_kind = "info"

    def reset_active_board(self) -> None:
        rec = self.active_record
        if rec is None:
            return
        fp = rec.fingerprint
        fresh = BoardTrustRecord(
            fingerprint=fp,
            last_od_epoch=rec.last_od_epoch,
            align_level=rec.align_level,
            align_known=rec.align_known,
            align_bits_supported=rec.align_bits_supported,
            hw_trusted_override=False,
        )
        self._seed_declared_defaults(fresh)
        fresh.last_event_banner = "已重置当前板卡信任缓存至固件初始声明态"
        fresh.last_event_kind = "info"
        self._boards[fp.key] = fresh

    # =========================================================================
    # 与 BenchRunner / ParamIdent 双向桥接
    # =========================================================================
    def export_bench_seed(self) -> dict[str, Any]:
        """导出供 BenchRunner 预填充的已实测硬件上下文与 CertState 令牌。"""
        rec = self.active_record
        if rec is None:
            return {}
        s0_ok = rec.base_ok or rec.steps["s0_static"].trust == TRUST_VERIFIED
        cur_ok = rec.steps["s1_cur_polarity"].trust == TRUST_VERIFIED
        wir_ok = rec.steps["s2_sensor_wiring"].trust == TRUST_VERIFIED
        comm_ok = (
            rec.steps["s2_commutation_sym"].trust == TRUST_VERIFIED
            or rec.steps["s2_sensor_calib"].trust == TRUST_VERIFIED
            or (
                rec.fingerprint.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW)
                and rec.align_level == ALIGN_ABSOLUTE
                and rec.steps["s2_sensor_calib"].trust == TRUST_DECLARED
            )
        )
        trq_ok = rec.steps["s4_torque_loop"].trust == TRUST_VERIFIED
        return {
            "base_ok": s0_ok,
            "cur_polarity_ok": cur_ok,
            "open_volt_ok": wir_ok,
            "commutation_ok": comm_ok,
            "torque_ok": trq_ok,
            "hw_gate_bypassed": rec.hw_trusted_override,
            "probed_u_safe_pu": rec.probed_u_safe_pu,
            "open_curr_verified": rec.open_curr_verified,
            "dir_sign": rec.dir_sign,
            "measured_pole_ratio": rec.measured_pole_ratio,
        }

    def record_bench_case(
        self,
        res: bc.CaseResult,
        *,
        probed_u_safe_pu: float | None = None,
        open_curr_verified: bool | None = None,
        dir_sign: int | None = None,
        measured_pole_ratio: float | None = None,
        calib_macros_text: str = "",
    ) -> None:
        """从单条台架用例结果增量更新信任账本。"""
        rec = self.active_record
        if rec is None:
            return
        now = time.time()
        cid = res.case_id
        st = res.status
        ok_like = st in ("PASS", "WARN")

        if probed_u_safe_pu is not None and probed_u_safe_pu > 0.0:
            rec.probed_u_safe_pu = float(probed_u_safe_pu)
        if open_curr_verified is not None:
            rec.open_curr_verified = bool(open_curr_verified)
        if dir_sign is not None:
            rec.dir_sign = int(dir_sign)
        if measured_pole_ratio is not None and measured_pole_ratio > 0.0:
            rec.measured_pole_ratio = float(measured_pole_ratio)
        if calib_macros_text.strip():
            rec.calib_macros_text = calib_macros_text.strip()

        def _set(sid: str, passed: bool, summary: str) -> None:
            sr = rec.steps[sid]
            sr.updated_at = now
            sr.stale_reason = ""
            sr.summary = summary
            if st in ("SKIP", "BLOCKED"):
                return
            sr.trust = TRUST_VERIFIED if passed else TRUST_FAILED

        if cid == "B00_preflight" and ok_like:
            rec.base_ok = True
        elif cid == "S02_idle_baseline" and ok_like:
            rec.base_ok = True
        elif cid == "S10_comm_burst":
            if ok_like:
                rec.base_ok = True
            _set("s0_static", ok_like, res.detail)
        elif cid.startswith("S") and not ok_like and st in ("FAIL", "ABORT"):
            _set("s0_static", False, f"{cid}: {res.detail}")
        elif cid.startswith("P") or cid.startswith("N"):
            if st in ("FAIL", "ABORT"):
                _set("s0_passive", False, f"{cid}: {res.detail}")
            elif ok_like and rec.steps["s0_passive"].trust != TRUST_FAILED:
                _set("s0_passive", True, f"{cid}: {res.detail}")
        elif cid == "O01_lock_polarity":
            _set("s1_cur_polarity", ok_like, res.detail)
        elif cid == "O02_open_volt":
            _set("s2_sensor_wiring", ok_like, res.detail)
        elif cid == "O03_sensor_calib":
            _set("s2_sensor_calib", ok_like, res.detail)
            if ok_like and rec.fingerprint.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW) and rec.align_level == ALIGN_NONE:
                rec.last_event_banner = (
                    "✓ 传感器标定 C 宏已生成！请将 C 宏写入板级预设头文件并重烧固件 (PRESET_SENSOR_CALIBRATED=1U)；"
                    "重连后将自动保留 U_safe / 极性 / Rs/Ld/Lq 并解锁 Stage 3~4。"
                )
                rec.last_event_kind = "ok"
        elif cid in ("O03_run_gate", "O04_voltage_sym"):
            if st in ("FAIL", "ABORT"):
                _set("s2_commutation_sym", False, f"{cid}: {res.detail}")
            elif cid == "O04_voltage_sym" and ok_like:
                _set("s2_commutation_sym", True, res.detail)
        elif cid == "C01_torque_bi":
            _set("s4_torque_loop", ok_like, res.detail)
        elif cid in ("C02_vel_fwd", "C03_vel_rev", "C04_pos_step"):
            if st in ("FAIL", "ABORT"):
                _set("s4_motion_loops", False, f"{cid}: {res.detail}")
            elif ok_like and rec.steps["s4_motion_loops"].trust != TRUST_FAILED:
                _set("s4_motion_loops", True, f"{cid}: {res.detail}")

    def record_ident_update(
        self,
        step_id: str,
        *,
        ok: bool,
        summary: str,
        has_rs: bool | None = None,
        has_elec: bool | None = None,
        has_mech: bool | None = None,
        has_cl_verify: bool | None = None,
    ) -> None:
        """从参数辨识或显式对比报告更新信任账本。"""
        rec = self.active_record
        if rec is None or step_id not in rec.steps:
            return
        if has_rs is not None:
            rec.has_rs = bool(has_rs)
        if has_elec is not None:
            rec.has_elec_ident = bool(has_elec)
        if has_mech is not None:
            rec.has_mech_ident = bool(has_mech)
        if has_cl_verify is not None:
            rec.has_cl_verify = bool(has_cl_verify)
        sr = rec.steps[step_id]
        sr.updated_at = time.time()
        sr.stale_reason = ""
        sr.summary = summary
        sr.trust = TRUST_VERIFIED if ok else TRUST_FAILED

    # =========================================================================
    # 自适应 5 阶段流水线求值器（纯函数投影，驱动 Tab 4 视图与一键顺序调度）
    # =========================================================================
    def resolve_pipeline(self, caps: Any) -> ResolvedPipelineView:
        rec = self.active_record
        cmd_ok = bool(caps.links.cmd_connected and rec is not None and self._connected)
        data_ok = bool(caps.links.data_connected)

        if not cmd_ok or rec is None:
            empty_steps = tuple(
                ResolvedStepView(
                    step_id=sid,
                    stage_id=stg,
                    engine=eng,
                    target_id=tgt,
                    title=title,
                    desc=desc,
                    detail_tab=dtab,
                    trust=TRUST_UNVERIFIED,
                    availability=AVAIL_BLOCKED_LINK,
                    badge_text="未连接",
                    reason_text="请先连接顶部 CMD (Modbus) 通道",
                    summary_text="",
                    can_run=False,
                    is_optional=(sid == "s0_passive"),
                )
                for sid, stg, eng, tgt, title, desc, dtab in STEP_SPECS
            )
            return ResolvedPipelineView(
                connected=False,
                board_label="未连接板卡",
                sensor_label="—",
                align_level=ALIGN_NONE,
                align_label="—",
                needs_reflash_1u=False,
                hw_trusted_override=False,
                banner_text="请先在顶部连接 CMD 通道（如需参数辨识与纯开环 Hall 扫沿，请同时连接 DATA 通道）。",
                banner_kind="info",
                steps=empty_steps,
                recommended_queue=(),
                verified_count=0,
                declared_count=0,
                applicable_count=len(empty_steps),
            )

        fp = rec.fingerprint
        ui = caps.ui
        eng = caps.engine
        modes = set(ui.supported_ctrl_modes)
        has_cur = bool(fp.motor_caps == 0 or (fp.motor_caps & bc.CAP_HW_PHASE_CUR))
        has_fbk_angle = bool(fp.motor_caps == 0 or (fp.motor_caps & bc.CAP_FBK_ANGLE))
        has_sensor = fp.sensor_type != mt.SENSOR_NONE
        is_abs_sensor = fp.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW)
        # 仅当固件支持 0x0014 bit9..10 对齐态 (Core >= 4.0.0 或已上报对齐位) 且 HALL/ABS_RAW 处于 Align=NONE 时触发 0U 重烧门禁；
        # 第三方/早期固件 (core_ver==0) 与 ABZ (上电 NONE 属待运行期自动对准) 绝不误锁。
        needs_reflash_1u = bool(
            is_abs_sensor and rec.align_bits_supported and rec.align_known and rec.align_level == ALIGN_NONE
        )
        has_data_cap = bool(eng.fw_has_data_telem and ui.has_bin32)

        def _is_passed(sid: str) -> bool:
            return rec.steps[sid].trust == TRUST_VERIFIED

        def _is_passed_or_declared(sid: str) -> bool:
            return rec.steps[sid].trust in (TRUST_VERIFIED, TRUST_DECLARED)

        s1_cur_app = has_cur and (mt.CTRL_MODE_LOCK_AXIS in modes)
        s1_cur_done = (not s1_cur_app) or _is_passed("s1_cur_polarity") or rec.hw_trusted_override
        s2_wir_app = (mt.CTRL_MODE_OPEN_VOLT in modes) or (mt.CTRL_MODE_OPEN_CURR in modes)
        s2_wir_done = (not s2_wir_app) or _is_passed("s2_sensor_wiring") or rec.hw_trusted_override
        s2_cal_done = (not has_sensor) or _is_passed_or_declared("s2_sensor_calib") or rec.hw_trusted_override
        s2_sym_done = _is_passed("s2_commutation_sym") or _is_passed("s2_sensor_calib") or (
            is_abs_sensor and rec.align_level == ALIGN_ABSOLUTE
        ) or rec.hw_trusted_override
        hw_certified = s1_cur_done and s2_wir_done and (s2_sym_done if has_sensor else True)

        sensor_name = mt.SENSOR_TYPE_NAMES.get(fp.sensor_type, str(fp.sensor_type))
        if fp.sensor_type == mt.SENSOR_ABZ and rec.align_known and rec.align_level == ALIGN_NONE:
            align_label = "NONE (ABZ 待运行期自动对准)"
        elif is_abs_sensor and (not rec.align_bits_supported):
            align_label = "兼容态 (旧版/第三方未报对齐位)"
        elif rec.align_known:
            align_label = ALIGN_LEVEL_LABELS.get(rec.align_level, str(rec.align_level))
        else:
            align_label = "读取中..."

        resolved_steps: list[ResolvedStepView] = []
        recommended: list[str] = []

        for sid, stg, engine_name, tgt, def_title, def_desc, dtab in STEP_SPECS:
            sr = rec.steps[sid]
            title = def_title
            desc = def_desc
            applicable = True
            na_reason = ""
            avail = AVAIL_READY
            reason = ""
            is_opt = sid == "s0_passive"

            # 按传感器类型与固件能力动态重写标题、说明与适用性
            if sid == "s0_passive":
                if not eng.fw_has_nvm:
                    title = "无发波硬件交互体检（无片上 NVM）"
                    desc = "手盘转子 / NTC 升温 / FREE-BRAKE 阻尼手感核验（当前固件无 NVM，已自动略过存盘组）"

            elif sid == "s1_cur_polarity":
                if not s1_cur_app:
                    applicable = False
                    na_reason = "当前固件无相电流采样或不支持 LOCK_AXIS，已自动略过"

            elif sid == "s1_elec_ident":
                if not (s1_cur_app and has_data_cap):
                    applicable = False
                    na_reason = "需相电流采样 + LOCK_AXIS + BIN32 高速遥测能力，当前固件不适用"
                elif not data_ok:
                    avail = AVAIL_BLOCKED_LINK
                    reason = "请先连接顶栏 DATA 高速遥测通道"
                elif not s1_cur_done:
                    avail = AVAIL_BLOCKED_PREREQ
                    reason = "请先完成 Stage 1a「电流极性核验」，或开启「信任已标定硬件」"

            elif sid == "s2_sensor_wiring":
                if not s2_wir_app:
                    applicable = False
                    na_reason = "固件未启用 OPEN_VOLT / OPEN_CURR 开环强拖模式"
                else:
                    if not has_sensor:
                        title = "开环强拖运行核验 (无感板)"
                        desc = "OPEN_CURR (I/F) / OPEN_VOLT 开环强拖旋转检查（无位置传感器）"
                    if not s1_cur_done:
                        avail = AVAIL_BLOCKED_PREREQ
                        reason = "请先完成 Stage 1a「电流极性核验」，避免相序错误导致飞车/过流"

            elif sid == "s2_sensor_calib":
                if not has_sensor:
                    applicable = False
                    na_reason = "无位置传感器 (SENSOR_NONE)，无需传感标定"
                elif not (s2_wir_app or (mt.CTRL_MODE_LOCK_AXIS in modes)):
                    applicable = False
                    na_reason = "固件不支持开环或锁轴标定模式"
                else:
                    if fp.sensor_type == mt.SENSOR_HALL:
                        title = "霍尔 6 扇区映射与安装偏置标定"
                        desc = (
                            "双向开环扫沿消摩擦，自动求解 CWSequence 与电角零偏并输出 C 宏"
                            + ("（0U 必填）" if needs_reflash_1u else "（1U 可复测核验）")
                        )
                    elif fp.sensor_type == mt.SENSOR_ABZ:
                        title = "ABZ 编码器方向极性与 Z 相零偏核验"
                        desc = "核验 ABZ 计数方向 (InvertDir) 与 Z 相零偏；运行期由内核 ALIGN 槽自动对准"
                    elif fp.sensor_type == mt.SENSOR_ABS_RAW:
                        title = "ABS 绝对编码器零偏与方向标定"
                        desc = "锁轴与开环核验 ABS 方向及电角零偏，输出 C 宏（0U 需重烧 1U 生效）"
                    if not s2_wir_done:
                        avail = AVAIL_BLOCKED_PREREQ
                        reason = "请先完成 Stage 2a「传感接线与极对数核验」"

            elif sid == "s2_commutation_sym":
                if not (has_sensor and (mt.CTRL_MODE_VOLTAGE in modes)):
                    applicable = False
                    na_reason = "无传感器或固件不支持 MODE_VOLTAGE，已自动略过"
                elif needs_reflash_1u:
                    avail = AVAIL_BLOCKED_REFLASH_1U
                    reason = "当前固件 Align=NONE (0U)：请先将 Stage 2b 标定 C 宏写入固件并重烧 1U"
                elif not (s2_wir_done and s2_cal_done):
                    avail = AVAIL_BLOCKED_PREREQ
                    reason = "请先完成 Stage 2a/2b 传感接线与标定（或开启「信任已标定硬件」）"

            elif sid == "s3_mech_ident":
                if not (has_sensor and has_cur and has_fbk_angle and (mt.CTRL_MODE_VOLTAGE in modes) and has_data_cap):
                    applicable = False
                    na_reason = "需有角反馈 + 相电流 + MODE_VOLTAGE + DATA BIN32，当前固件不适用"
                elif needs_reflash_1u:
                    avail = AVAIL_BLOCKED_REFLASH_1U
                    reason = "当前固件 Align=NONE (0U)：需重烧 1U 标定固件后才可进入有角电压直驱"
                elif not data_ok:
                    avail = AVAIL_BLOCKED_LINK
                    reason = "请先连接顶栏 DATA 高速遥测通道"
                elif not (rec.has_rs or _is_passed("s1_elec_ident")):
                    avail = AVAIL_BLOCKED_PREREQ
                    reason = "请先完成 Stage 1b「定子电阻辨识 (Rs)」（Stage 3 需用 Rs 扣除欧姆压降）"

            elif sid == "s4_torque_loop":
                if not (has_sensor and has_cur and (mt.CTRL_MODE_TORQUE in modes)):
                    applicable = False
                    na_reason = "无传感器/无相电流或固件不支持 MODE_TORQUE，已自动略过"
                elif needs_reflash_1u:
                    avail = AVAIL_BLOCKED_REFLASH_1U
                    reason = "当前固件 Align=NONE (0U)：闭环已硬锁定，请重烧 1U 标定固件后解锁"
                elif not hw_certified:
                    avail = AVAIL_BLOCKED_PREREQ
                    reason = "请先通过开环硬件认证 (Stage 1a → 2a → 2b/2c)，或开启「信任已标定硬件」"

            elif sid == "s4_motion_loops":
                has_outer = (mt.CTRL_MODE_VELOCITY in modes) or (mt.CTRL_MODE_POSITION in modes)
                if not (has_sensor and has_outer):
                    applicable = False
                    na_reason = "无传感器或固件不支持 VELOCITY / POSITION 闭环模式"
                elif needs_reflash_1u:
                    avail = AVAIL_BLOCKED_REFLASH_1U
                    reason = "当前固件 Align=NONE (0U)：外环闭环已硬锁定，请重烧 1U 标定固件后解锁"
                elif not (hw_certified and (rec.hw_trusted_override or _is_passed("s4_torque_loop") or (not has_cur))):
                    avail = AVAIL_BLOCKED_PREREQ
                    reason = "请先通过 Stage 4a「力矩内环验收」（或开启「信任已标定硬件」）"

            elif sid == "s4_cl_verify_compare":
                has_cl_mode = (mt.CTRL_MODE_TORQUE in modes) or (mt.CTRL_MODE_VELOCITY in modes)
                if not (has_sensor and has_cur and has_cl_mode and has_data_cap):
                    applicable = False
                    na_reason = "需有感闭环 + 相电流 + DATA BIN32 高速遥测，当前固件不适用"
                elif needs_reflash_1u:
                    avail = AVAIL_BLOCKED_REFLASH_1U
                    reason = "当前固件 Align=NONE (0U)：请重烧 1U 标定固件后再执行闭环动态对比"
                elif not data_ok:
                    avail = AVAIL_BLOCKED_LINK
                    reason = "请先连接顶栏 DATA 高速遥测通道"
                elif not (hw_certified or rec.hw_trusted_override):
                    avail = AVAIL_BLOCKED_PREREQ
                    reason = "请先完成开环硬件认证（或开启「信任已标定硬件」）"

            if not applicable:
                eff_trust = TRUST_NA
                avail = AVAIL_NA
                badge = "不适用"
                reason = na_reason
                can_run = False
            else:
                eff_trust = sr.trust
                can_run = avail == AVAIL_READY
                if eff_trust == TRUST_VERIFIED:
                    badge = "✓ 已实测"
                elif eff_trust == TRUST_DECLARED:
                    badge = "◆ 固件已声明"
                elif eff_trust == TRUST_STALE:
                    badge = "↻ 已失效"
                    if not reason and sr.stale_reason:
                        reason = sr.stale_reason
                elif eff_trust == TRUST_FAILED:
                    badge = "✗ 未通过"
                elif avail == AVAIL_BLOCKED_REFLASH_1U:
                    badge = "🔒 待重烧 1U"
                elif avail == AVAIL_BLOCKED_LINK:
                    badge = "🔌 缺 DATA"
                elif avail == AVAIL_BLOCKED_PREREQ:
                    badge = "🔒 前置未过"
                else:
                    badge = "○ 待验证"

            resolved_steps.append(
                ResolvedStepView(
                    step_id=sid,
                    stage_id=stg,
                    engine=engine_name,
                    target_id=tgt,
                    title=title,
                    desc=desc,
                    detail_tab=dtab,
                    trust=eff_trust,
                    availability=avail,
                    badge_text=badge,
                    reason_text=reason,
                    summary_text=sr.summary,
                    can_run=can_run,
                    is_optional=is_opt,
                )
            )

            # 组装“一键顺序执行”默认推荐链（跳过可选项 s0_passive、不适用项、缺 DATA 项及已完成项）
            if applicable and (not is_opt) and eff_trust != TRUST_VERIFIED:
                if avail == AVAIL_BLOCKED_REFLASH_1U:
                    continue
                if avail == AVAIL_BLOCKED_LINK:
                    continue
                # 1U 固件上若 s2_sensor_calib 已 DECLARED，一键顺序验证默认跳到 s2_commutation_sym，仍可随时单步重标
                if sid == "s2_sensor_calib" and eff_trust == TRUST_DECLARED:
                    continue
                recommended.append(sid)

        applicable_steps = [s for s in resolved_steps if s.trust != TRUST_NA]
        verified_cnt = sum(1 for s in applicable_steps if s.trust == TRUST_VERIFIED)
        declared_cnt = sum(1 for s in applicable_steps if s.trust == TRUST_DECLARED)

        banner_text = rec.last_event_banner
        banner_kind = rec.last_event_kind
        if needs_reflash_1u and not banner_text:
            banner_text = (
                f"当前 {fp.board_tag_str} ({sensor_name}) 处于 0U 未标定态 (Align=NONE)："
                "可直接按顺序运行 Stage 0 → Stage 1 → Stage 2 生成 C 宏并重烧 1U 固件；重连后自动解锁 Stage 3~4。"
            )
            banner_kind = "warn"

        board_label = f"{fp.board_tag_str} · App {mt.decode_fw_ver(fp.fw_ver)} · UID 0x{fp.uid32:08X}"
        return ResolvedPipelineView(
            connected=True,
            board_label=board_label,
            sensor_label=f"{sensor_name} (p={fp.pole_pairs})" if fp.pole_pairs > 0 else sensor_name,
            align_level=rec.align_level,
            align_label=align_label,
            needs_reflash_1u=needs_reflash_1u,
            hw_trusted_override=rec.hw_trusted_override,
            banner_text=banner_text,
            banner_kind=banner_kind,
            steps=tuple(resolved_steps),
            recommended_queue=tuple(recommended),
            verified_count=verified_cnt,
            declared_count=declared_cnt,
            applicable_count=len(applicable_steps),
        )


# =============================================================================
# 零 Qt 离线单测（接入 pmsm_cli.py self-test）
# =============================================================================
def run_self_test() -> str:
    """校验 DeviceTrustCache 5 类失效矩阵、0U→1U 重烧继承、ABZ/Hall/NONE 自适应与模式位对齐。"""
    from workbench.capabilities import LinkSnapshot, resolve_session_capabilities

    all_modes_mask = sum(1 << (bc.CAP_MODE_BASE_SHIFT + m) for m in mt.CTRL_MODE_NAMES)
    full_caps = bc.CAP_HW_PHASE_CUR | bc.CAP_HW_TEMP | bc.CAP_HW_BRAKE | bc.CAP_FBK_ANGLE | all_modes_mask
    full_chan = (
        mt.CHAN_CAP_CMD_MODBUS
        | mt.CHAN_CAP_DATA_TELEM
        | mt.CHAN_CAP_TELEM_BIN32
        | mt.CHAN_CAP_SYS_NVM
        | mt.CHAN_CAP_SYS_RESET
    )

    def _mk_ident(
        *,
        tag: str = "C562",
        uid: int = 0x11223344,
        sensor: int = mt.SENSOR_HALL,
        fw_ver: int = 0x040000,
        caps: int = full_caps,
        chan_caps: int = full_chan,
        od_epoch: int = 1,
        schema_hash: int = 0x0793AD28,
        pole_pairs: int = 7,
    ) -> bc.SysIdentity:
        raw_tag = int.from_bytes(tag.encode("ascii").ljust(4, b"\x00")[:4], "little")
        return bc.SysIdentity(
            fw_ver=fw_ver,
            board_tag=raw_tag,
            caps=caps,
            sensor_type=sensor,
            sensor_mask=1 << sensor,
            foc_freq_hz=20000,
            pole_pairs=pole_pairs,
            spd_base_rpm=1000,
            spd_min_pu=0.0,
            spd_max_pu=1.0,
            reg_types_raw=0x00040101,
            uid32=uid,
            chan_caps=chan_caps,
            od_epoch=od_epoch,
            od_schema_hash=schema_hash,
            core_ver=0x040000,
            vbase_mv=27712,
            ibase_ma=20000,
        )

    links_both = LinkSnapshot(cmd_connected=True, data_connected=True)
    links_cmd_only = LinkSnapshot(cmd_connected=True, data_connected=False)

    # 1. 新装 0U Hall 板：Stage 0~2b 可走，Stage 2c/3/4 应被 0U 硬门禁锁定
    cache = DeviceTrustCache()
    id_0u = _mk_ident(sensor=mt.SENSOR_HALL)
    ev, _ = cache.on_connected(id_0u, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    assert ev == "new_board"
    caps_0u = resolve_session_capabilities(links_both, id_0u)
    assert caps_0u.ui.avail_ident_elec is True
    assert caps_0u.ui.avail_verify_cur is True
    assert caps_0u.ui.avail_verify_spd is True
    assert caps_0u.ui.show_open_step is True
    view = cache.resolve_pipeline(caps_0u)
    assert view.needs_reflash_1u is True
    assert view.step_by_id("s1_cur_polarity").can_run is True  # type: ignore[union-attr]
    assert view.step_by_id("s2_commutation_sym").availability == AVAIL_BLOCKED_REFLASH_1U  # type: ignore[union-attr]
    assert view.step_by_id("s3_mech_ident").availability == AVAIL_BLOCKED_REFLASH_1U  # type: ignore[union-attr]
    assert view.step_by_id("s4_torque_loop").availability == AVAIL_BLOCKED_REFLASH_1U  # type: ignore[union-attr]
    assert "s4_torque_loop" not in view.recommended_queue

    # 模拟 0U 板跑完 Stage 0 -> 1a -> 1b -> 2a -> 2b
    cache.record_bench_case(bc.CaseResult("S10_comm_burst", "static", "burst", "PASS", "200/200", 0.5))
    cache.record_bench_case(
        bc.CaseResult("O01_lock_polarity", "calib", "pol", "PASS", "U_safe=0.105 PU", 5.0),
        probed_u_safe_pu=0.105,
    )
    cache.record_ident_update("s1_elec_ident", ok=True, summary="Rs=1.13Ω, Ld=1.53mH", has_rs=True, has_elec=True)
    cache.record_bench_case(
        bc.CaseResult("O02_open_volt", "calib", "wiring", "PASS", "OPEN_CURR ratio=6.97", 4.0),
        open_curr_verified=True,
        dir_sign=1,
        measured_pole_ratio=6.97,
    )
    cache.record_bench_case(
        bc.CaseResult("O03_sensor_calib", "calib", "hall", "PASS", "CWSeq=[4,6,2,3,1,5]", 5.0),
        calib_macros_text="#define PRESET_SENSOR_CALIBRATED (1U)",
    )

    # 2. 短时断链重连（同指纹、同 epoch、同 0U）：全部保留
    cache.on_disconnected()
    ev_re, _ = cache.on_connected(id_0u, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    assert ev_re == "reconnected_same"
    seed = cache.export_bench_seed()
    assert seed["cur_polarity_ok"] is True and abs(seed["probed_u_safe_pu"] - 0.105) < 1e-6
    assert seed["open_curr_verified"] is True and seed["dir_sign"] == 1

    # 3. 0U → 1U 重烧固件重连：保留物理层 (U_safe, cur_polarity, Rs/Ld/Lq, wiring)，自动解锁 Stage 3~4！
    cache.on_disconnected()
    ev_1u, _ = cache.on_connected(id_0u, status_flags=bc.STAT_QUIESCENT | bc.STAT_ALIGN_ABS, od_epoch=1)
    assert ev_1u == "reflash_0u_to_1u"
    view_1u = cache.resolve_pipeline(caps_0u)
    assert view_1u.needs_reflash_1u is False
    assert view_1u.step_by_id("s1_cur_polarity").trust == TRUST_VERIFIED  # type: ignore[union-attr]
    assert view_1u.step_by_id("s1_elec_ident").trust == TRUST_VERIFIED  # type: ignore[union-attr]
    assert view_1u.step_by_id("s2_sensor_wiring").trust == TRUST_VERIFIED  # type: ignore[union-attr]
    assert view_1u.step_by_id("s3_mech_ident").can_run is True  # type: ignore[union-attr]
    assert view_1u.step_by_id("s4_torque_loop").can_run is True  # type: ignore[union-attr]
    assert cache.export_bench_seed()["open_curr_verified"] is None  # RAM 态复位

    # 4. 跑完闭环后发生 OD 改参 (od_epoch 递增) → 仅闭环变 STALE，物理层保持 VERIFIED
    cache.record_bench_case(bc.CaseResult("C01_torque_bi", "torque", "trq", "PASS", "Iq ok", 3.0))
    cache.record_ident_update("s3_mech_ident", ok=True, summary="ψf=0.025 Wb", has_mech=True)
    assert cache.on_od_epoch_changed(2) == "od_edit"
    view_ep = cache.resolve_pipeline(caps_0u)
    assert view_ep.step_by_id("s4_torque_loop").trust == TRUST_STALE  # type: ignore[union-attr]
    assert view_ep.step_by_id("s1_cur_polarity").trust == TRUST_VERIFIED  # type: ignore[union-attr]
    assert view_ep.step_by_id("s3_mech_ident").trust == TRUST_VERIFIED  # type: ignore[union-attr]

    # 5. 软复位 (od_epoch 回落) → 闭环保持 STALE，物理层保留
    cache.record_bench_case(bc.CaseResult("C01_torque_bi", "torque", "trq", "PASS", "Iq ok", 3.0))
    assert cache.on_od_epoch_changed(1) == "reboot"
    assert cache.active_record is not None
    assert cache.active_record.steps["s4_torque_loop"].trust == TRUST_STALE
    assert cache.active_record.steps["s1_elec_ident"].trust == TRUST_VERIFIED

    # 6. 切换至另一块板卡 (ABZ, Align=NONE)：隔离账本，且 ABZ Align=NONE 不触发 1U 重烧锁！
    id_abz = _mk_ident(tag="CBEV", uid=0x55667788, sensor=mt.SENSOR_ABZ)
    ev_sw, _ = cache.on_connected(id_abz, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    assert ev_sw == "switched_board"
    caps_abz = resolve_session_capabilities(links_cmd_only, id_abz)
    view_abz = cache.resolve_pipeline(caps_abz)
    assert view_abz.needs_reflash_1u is False
    assert view_abz.step_by_id("s1_cur_polarity").trust == TRUST_UNVERIFIED  # type: ignore[union-attr]
    assert view_abz.step_by_id("s1_elec_ident").availability == AVAIL_BLOCKED_LINK  # type: ignore[union-attr]
    assert view_abz.step_by_id("s4_torque_loop").availability == AVAIL_BLOCKED_PREREQ  # type: ignore[union-attr]

    # 7. 无感板 (SENSOR_NONE)：自动隐藏/略过传感标定与全部闭环
    id_none = _mk_ident(
        tag="OPEN",
        uid=0x99887766,
        sensor=mt.SENSOR_NONE,
        caps=bc.CAP_HW_PHASE_CUR
        | (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_LOCK_AXIS))
        | (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_VOLT))
        | (1 << (bc.CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_CURR)),
    )
    cache.on_connected(id_none, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    caps_none = resolve_session_capabilities(links_both, id_none)
    assert caps_none.ui.avail_ident_elec is True
    assert caps_none.ui.avail_ident_rot is False
    assert caps_none.ui.avail_verify_cur is False
    assert caps_none.ui.avail_verify_spd is False
    view_none = cache.resolve_pipeline(caps_none)
    assert view_none.step_by_id("s2_sensor_calib").trust == TRUST_NA  # type: ignore[union-attr]
    assert view_none.step_by_id("s4_torque_loop").trust == TRUST_NA  # type: ignore[union-attr]
    assert view_none.step_by_id("s1_cur_polarity").can_run is True  # type: ignore[union-attr]

    # 8. 真实 GUI 异步首帧场景：on_connected(status_flags=None) 后再喂首帧 STATUS_FLAGS 捕获 0U→1U
    cache2 = DeviceTrustCache()
    cache2.on_connected(id_0u, status_flags=None, od_epoch=1)
    assert cache2.update_live_status_flags(bc.STAT_QUIESCENT) is True
    cache2.record_bench_case(
        bc.CaseResult("O01_lock_polarity", "calib", "pol", "PASS", "U_safe=0.105 PU", 5.0),
        probed_u_safe_pu=0.105,
    )
    cache2.record_bench_case(
        bc.CaseResult("O02_open_volt", "calib", "wir", "PASS", "OPEN_CURR", 4.0),
        open_curr_verified=True,
    )
    cache2.on_disconnected()
    cache2.on_connected(id_0u, status_flags=None, od_epoch=1)
    assert cache2.update_live_status_flags(bc.STAT_QUIESCENT | bc.STAT_ALIGN_ABS) is True
    assert cache2.export_bench_seed()["cur_polarity_ok"] is True
    assert cache2.export_bench_seed()["open_curr_verified"] is None
    assert cache2.resolve_pipeline(caps_0u).needs_reflash_1u is False

    return "[PASS] 设备能力信任缓存与自适应 5 阶段流水线离线自检通过 (8/8 场景)"
