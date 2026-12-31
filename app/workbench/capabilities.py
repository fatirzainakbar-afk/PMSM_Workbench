#!/usr/bin/env python3
"""
PMSM Workbench — 五源统一全局会话策略与能力解析中枢 (L1, 零 Qt 依赖)
====================================================================
将全上位机五路正交输入汇聚为唯一的不可变 `SessionCapabilities` (别名 `WorkbenchPolicySnapshot`) 快照：
  1. 物理通道连接态 (`LinkSnapshot`: CMD / DATA / LOG / 离线 .npz 复盘 / 运行中任务)
  2. 固件自描述身份与实时状态 (`SysIdentity` 0xFE00..0xFE40 + `Zone0` 实时 state/quiescent/fault)
  3. 设备实证信任缓存 (`DeviceTrustCache`: 跨板隔离、0U→1U 重烧继承、5 类失效矩阵、熟台架信任开关)
  4. 声明式扩展包与契约指纹 (`manifest.json` + `od_profile.json` + `telem_groups.json` + `0xFE22` 校验态)
  5. 固件扩展令牌与工况插件集 (`0xFE2C EXT_PROFILE_ID` + `0xFE2E EXT_CAP_MASK` + 发现的 `exp_*.py`)

下游单向消费，彻底消除双轨门控与跨页口径分裂：
  - `caps.engine`       → 注入 L1 `ModbusService`、200/600 ms 轮询与 `_SafeExitWorker`，发帧前硬拦截未声明/0U 闭环/OD 指纹不符写操作（急停/清故障永远豁免）；
  - `caps.modes`        → 投影给 Tab 1 快捷控台 8 模式逐项可用态与锁定原因；
  - `caps.trust_header` → 投影给顶栏全局信任徽章；
  - `caps.ui`           → 投影给顶栏、标签页、示波器、OD 调参台与监控面板显隐；
  - `caps.experiments`  → 投影给 Tab 3 自动化实验逐工况分级（★板卡适配 / 通用兼容 / 门禁锁定 / 不支持）；
  - `caps.pipeline` / `caps.bench_presets` / `caps.ident_policy`
                        → 同步投影给 Tab 4 全部三子页（向导 / 验收用例与日志 / 辨识曲线与对比）。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import sys
from typing import Any, Sequence

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.trust_cache import (  # noqa: E402
    ALIGN_ABSOLUTE,
    ALIGN_NONE,
    ALIGN_ROUGH,
    AVAIL_BLOCKED_LINK,
    AVAIL_BLOCKED_PREREQ,
    AVAIL_BLOCKED_REFLASH_1U,
    AVAIL_NA,
    TRUST_DECLARED,
    TRUST_VERIFIED,
    DeviceTrustCache,
    ResolvedPipelineView,
)

# 0U 未标定 Hall/ABS 下被硬红线锁死的模式集合（需要已标定绝对电角）
_ANGLE_COMMUTATED_MODES: frozenset[int] = frozenset({
    mt.CTRL_MODE_VOLTAGE,
    mt.CTRL_MODE_TORQUE,
    mt.CTRL_MODE_VELOCITY,
    mt.CTRL_MODE_POSITION,
})


@dataclass(frozen=True)
class LinkSnapshot:
    """输入 1：当前物理通道连接态与会话活跃状态快照。"""

    cmd_connected: bool = False
    data_connected: bool = False
    log_connected: bool = False
    data_connecting: bool = False
    log_connecting: bool = False
    offline_scope: bool = False
    has_experiments: bool = False
    studio_running: bool = False
    bench_running: bool = False

    @property
    def link_mask(self) -> int:
        mask = 0
        if self.cmd_connected:
            mask |= 1 << 0
        if self.data_connected:
            mask |= 1 << 1
        if self.log_connected:
            mask |= 1 << 2
        return mask


@dataclass(frozen=True)
class ExtensionPolicy:
    """输入 4+5 解析结果：0xFE2C/0xFE2E 扩展令牌 + manifest/OD/telem_groups 校验态。"""

    has_ext_manifest: bool = False
    ext_profile_id: str = ""
    ext_cap_mask: int = 0
    allow_ext_od: bool = True
    allow_ext_telem: bool = True
    allow_ext_experiments: bool = True
    allow_ext_calibration: bool = False
    allow_ext_diag_view: bool = False
    profile_loaded: bool = False
    profile_status_kind: str = "none"  # "ok" | "hash_mismatch" | "none"
    od_hash_mismatch: bool = False
    recommended_exp_codes: tuple[str, ...] = ()


@dataclass(frozen=True)
class ModeAccess:
    """单个控制模式 (0..7) 的最终裁决态。"""

    mode_id: int
    name: str
    supported: bool
    allowed: bool
    reason: str = ""


@dataclass(frozen=True)
class TrustHeaderSummary:
    """顶栏全局信任徽章与快捷控台提示投影。"""

    visible: bool = False
    badge_text: str = ""
    badge_kind: str = "info"  # "ok" | "info" | "warn" | "err"
    tooltip: str = ""
    target_tab: str = "bench"  # "bench" | "od"
    needs_reflash_1u: bool = False
    hw_certified: bool = False
    hw_trusted_override: bool = False
    od_hash_mismatch: bool = False


@dataclass(frozen=True)
class ExperimentAccess:
    """Tab 3 单个自动化实验插件 (exp_*.py) 的最终裁决态。"""

    exp_id: str
    exp_code: str
    tier: str          # "recommended" | "compatible" | "blocked" | "unsupported"
    can_run: bool
    can_recommend: bool
    badge_text: str
    reason: str = ""
    needs_hw_trust: bool = False
    needs_reflash_1u: bool = False


@dataclass(frozen=True)
class BenchPresetAccess:
    """Tab 4 子页「验收用例与日志」中预设的最终裁决态。"""

    preset_key: str
    allowed: bool
    reason: str = ""


@dataclass(frozen=True)
class IdentControlsPolicy:
    """Tab 4 子页「辨识曲线与对比」中操作按钮的最终裁决态。"""

    can_run_all: bool = False
    reason_all: str = ""
    can_stage1: bool = False
    reason_stage1: str = ""
    can_stage2: bool = False
    reason_stage2: str = ""
    can_stage3: bool = False
    reason_stage3: str = ""
    can_verify_cur: bool = False
    can_verify_spd: bool = False
    reason_verify: str = ""
    banner_text: str = ""
    banner_kind: str = ""  # "" | "info" | "warn"
    needs_hw_trust: bool = False
    needs_reflash_1u: bool = False


@dataclass(frozen=True)
class EngineCapabilities:
    """L1 通信引擎、后台轮询与硬拦截门控表。"""

    cmd_connected: bool
    fw_has_data_telem: bool
    fw_has_log_uart: bool
    fw_has_nvm: bool
    fw_has_reset: bool
    fw_has_abs_mtp: bool
    fw_has_brake: bool
    fw_has_vel_mode: bool
    fw_has_vector_ctrl: bool
    fw_has_open_drag: bool
    sync_mode_addr: int | None

    # 精确链路开关
    poll_nvm_state: bool
    allow_nvm_save: bool
    allow_soft_reset: bool
    allow_vector_write: bool
    allow_telem_write: bool
    poll_vectors_allowed: bool

    # 动态组装的监控轮询与建链同步寄存器表（严禁触碰固件未声明寄存器）
    monitor_fast_regs: tuple[tuple[str, int], ...]
    monitor_slow_regs: tuple[tuple[str, int], ...]
    board_sync_regs: tuple[tuple[str, int], ...]

    # 全局硬红线守卫（L1 发帧前直接拦截，急停/清故障始终豁免）
    od_hash_mismatch: bool = False
    allow_od_write: bool = True
    blocked_ctrl_modes: frozenset[int] = frozenset()
    blocked_ctrl_mode_reason: str = ""
    allow_ext_telem: bool = True


@dataclass(frozen=True)
class UiCapabilities:
    """L3 界面各区域与子控件的纯声明式显隐/裁剪投影。"""

    # 顶栏连接入口与状态胶囊
    show_data_channel: bool
    show_log_channel: bool
    show_status_row: bool
    show_pill_cmd_core: bool
    show_pill_iq: bool
    show_pill_temp: bool
    show_pill_telem: bool

    # 顶层标签页
    show_tab_od: bool
    show_tab_studio: bool
    show_tab_bench: bool

    # Tab 1 实时监控子面板可用性
    avail_scope: bool
    avail_quick: bool
    avail_cli: bool
    avail_log: bool

    # Tab 1 快捷控制栏裁剪
    supported_ctrl_modes: tuple[int, ...]
    show_ctrl_mode_row: bool
    show_stop_mode_row: bool
    show_sync_mode_row: bool
    show_speed_box: bool
    show_vector_fold: bool
    show_open_step: bool
    pole_pairs: int
    sync_mode_addr: int | None

    # Tab 2 参数配置页裁剪
    show_nvm_save_btn: bool
    show_nvm_status: bool
    show_soft_reset_btn: bool

    # 示波器能力参数
    foc_freq_hz: int
    has_bin32: bool
    has_jf4: bool
    sensor_type: int | None
    has_adrc: bool
    telem_cmd_allowed: bool
    board_profile: op.OdProfile | None = None
    telem_groups: tuple[tp.TelemSchema, ...] = ()
    default_telem_group: int = 16

    # Tab 4 子页「辨识曲线与对比」静态硬件能力基线
    avail_ident_elec: bool = False
    avail_ident_rot: bool = False
    avail_verify_cur: bool = False
    avail_verify_spd: bool = False
    has_fw_base_scale: bool = False


@dataclass(frozen=True)
class SessionCapabilities:
    """五源统一全局会话策略快照（同时驱动 L1 内部硬守卫与 L3 全部视图）。"""

    links: LinkSnapshot
    identity: bc.SysIdentity | None
    engine: EngineCapabilities
    ui: UiCapabilities
    ext: ExtensionPolicy = field(default_factory=ExtensionPolicy)
    modes: tuple[ModeAccess, ...] = ()
    trust_header: TrustHeaderSummary = field(default_factory=TrustHeaderSummary)
    pipeline: ResolvedPipelineView | None = None
    bench_presets: dict[str, BenchPresetAccess] = field(default_factory=dict)
    ident_policy: IdentControlsPolicy = field(default_factory=IdentControlsPolicy)
    experiments: dict[str, ExperimentAccess] = field(default_factory=dict)
    ordered_exp_ids: tuple[str, ...] = ()

    def mode_access(self, mode_id: int) -> ModeAccess | None:
        for m in self.modes:
            if m.mode_id == mode_id:
                return m
        return None

    def check_bench_groups(self, groups: Sequence[str]) -> tuple[bool, str]:
        """校验任意自定义台架分组是否违反当前全局硬门禁（供 custom 分组输入框校验）。"""
        if not self.links.cmd_connected:
            return False, "请先连接顶部 CMD (Modbus) 串口"
        gl = [g.strip().lower() for g in groups if g.strip()]
        has_cl = any(g in ("torque", "closedloop") for g in gl)
        has_ol = "openloop" in gl
        if self.trust_header.needs_reflash_1u and (has_cl or has_ol):
            return False, "当前固件为 0U 未标定态 (Align=NONE)，禁止执行含闭环/有角电压的分组；请先运行 commission 标定并重烧 1U"
        if self.identity is not None and self.identity.sensor_type == mt.SENSOR_NONE and has_cl:
            return False, "当前固件无位置传感器 (SENSOR_NONE)，不支持 torque / closedloop 闭环分组"
        return True, ""


WorkbenchPolicySnapshot = SessionCapabilities


def _resolve_extension_policy(
    eff_ident: bc.SysIdentity | None,
    board_profile: op.OdProfile | None,
    profile_status_kind: str,
) -> ExtensionPolicy:
    """结合 0xFE2C/0xFE2E 扩展令牌与本地加载的扩展包计算扩展域策略。"""
    if eff_ident is None:
        return ExtensionPolicy(
            profile_loaded=(board_profile is not None),
            profile_status_kind=profile_status_kind,
            od_hash_mismatch=(profile_status_kind == "hash_mismatch"),
        )
    has_man = eff_ident.has_ext_manifest
    if has_man:
        allow_od = eff_ident.has_ext_od_profile
        allow_telem = eff_ident.has_ext_telem_groups
        allow_exp = eff_ident.has_ext_experiments
        allow_cal = eff_ident.has_ext_calibration
        allow_diag = eff_ident.has_ext_diag_view
    else:
        # 早期未填充 0xFE2C/0xFE2E 的固件：平滑兼容回退
        allow_od = True
        allow_telem = True
        allow_exp = True
        allow_cal = False
        allow_diag = False

    rec_codes: tuple[str, ...] = ()
    if board_profile is not None and board_profile.recommended_experiments:
        rec_codes = tuple(str(c).strip().upper() for c in board_profile.recommended_experiments if str(c).strip())

    return ExtensionPolicy(
        has_ext_manifest=has_man,
        ext_profile_id=eff_ident.effective_ext_id,
        ext_cap_mask=int(eff_ident.ext_cap_mask),
        allow_ext_od=allow_od,
        allow_ext_telem=allow_telem,
        allow_ext_experiments=allow_exp,
        allow_ext_calibration=allow_cal,
        allow_ext_diag_view=allow_diag,
        profile_loaded=(board_profile is not None),
        profile_status_kind=profile_status_kind,
        od_hash_mismatch=(profile_status_kind == "hash_mismatch"),
        recommended_exp_codes=rec_codes,
    )


def _compute_trust_metrics(
    eff_ident: bc.SysIdentity | None,
    trust_cache: DeviceTrustCache | None,
    supported_modes: tuple[int, ...],
    ext: ExtensionPolicy,
) -> tuple[bool, bool, bool, int, bool, TrustHeaderSummary]:
    """提取全局对齐态、0U 硬锁、硬件实证状态及顶栏信任胶囊摘要。"""
    if eff_ident is None:
        return False, False, False, ALIGN_NONE, False, TrustHeaderSummary(visible=False)

    rec = trust_cache.active_record if (trust_cache is not None and trust_cache.is_connected) else None
    is_abs_sensor = eff_ident.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW)
    has_sensor = eff_ident.sensor_type != mt.SENSOR_NONE
    has_cur = bool(eff_ident.caps == 0 or (eff_ident.caps & bc.CAP_HW_PHASE_CUR))
    s1_cur_app = has_cur and (mt.CTRL_MODE_LOCK_AXIS in supported_modes)
    s2_wir_app = (mt.CTRL_MODE_OPEN_VOLT in supported_modes) or (mt.CTRL_MODE_OPEN_CURR in supported_modes)

    if rec is not None:
        align_level = rec.align_level
        align_known = rec.align_known
        align_bits_ok = rec.align_bits_supported
        hw_trusted_override = rec.hw_trusted_override
        s1_ok = (not s1_cur_app) or (rec.steps["s1_cur_polarity"].trust == TRUST_VERIFIED)
        s2_wir_ok = (not s2_wir_app) or (rec.steps["s2_sensor_wiring"].trust == TRUST_VERIFIED)
        s2_comm_ok = (
            (not has_sensor)
            or (rec.steps["s2_commutation_sym"].trust == TRUST_VERIFIED)
            or (rec.steps["s2_sensor_calib"].trust in (TRUST_VERIFIED, TRUST_DECLARED))
            or (is_abs_sensor and align_level == ALIGN_ABSOLUTE)
        )
        hw_certified = bool(s1_ok and s2_wir_ok and s2_comm_ok)
        needs_reflash_1u = bool(is_abs_sensor and align_bits_ok and align_known and align_level == ALIGN_NONE)
    else:
        align_level = ALIGN_NONE
        align_known = False
        hw_trusted_override = False
        hw_certified = False
        needs_reflash_1u = False

    s_name = mt.SENSOR_TYPE_NAMES.get(eff_ident.sensor_type, str(eff_ident.sensor_type))
    if needs_reflash_1u:
        hdr = TrustHeaderSummary(
            visible=True,
            badge_text="🔒 0U 未标定",
            badge_kind="warn",
            tooltip=(
                f"当前 {eff_ident.board_tag_str} ({s_name}) 对齐态为 NONE (0U)：\n"
                "全上位机已硬锁闭环与有角旋转模式，仅开放静止/开环标定；\n"
                "点击跳转「标定与验收向导」生成 C 宏并重烧 1U 后自动解锁。"
            ),
            target_tab="bench",
            needs_reflash_1u=True,
            hw_certified=False,
            hw_trusted_override=hw_trusted_override,
            od_hash_mismatch=ext.od_hash_mismatch,
        )
    elif ext.od_hash_mismatch:
        hdr = TrustHeaderSummary(
            visible=True,
            badge_text="⚠ OD 指纹只读",
            badge_kind="warn",
            tooltip=(
                f"本地 od_profile.json 与固件 0xFE22 ({eff_ident.od_schema_hash_hex}) 不一致：\n"
                "L1 已禁止写入域 2/3 业务参数与写参型自动化实验；点击跳转「参数配置」更换匹配描述文件。"
            ),
            target_tab="od",
            needs_reflash_1u=False,
            hw_certified=hw_certified,
            hw_trusted_override=hw_trusted_override,
            od_hash_mismatch=True,
        )
    elif hw_certified:
        hdr = TrustHeaderSummary(
            visible=True,
            badge_text="✓ 硬件已实证",
            badge_kind="ok",
            tooltip="本会话已完成电流极性与开环传感认证，全上位机闭环与实验功能已开放（点击查看向导进度）。",
            target_tab="bench",
            needs_reflash_1u=False,
            hw_certified=True,
            hw_trusted_override=hw_trusted_override,
            od_hash_mismatch=False,
        )
    elif hw_trusted_override:
        hdr = TrustHeaderSummary(
            visible=True,
            badge_text="✓ 已信任硬件",
            badge_kind="info",
            tooltip="已开启「信任已标定硬件」快捷放行（熟台架模式）；点击跳转「标定与验收向导」可随时关闭。",
            target_tab="bench",
            needs_reflash_1u=False,
            hw_certified=False,
            hw_trusted_override=True,
            od_hash_mismatch=False,
        )
    else:
        if is_abs_sensor and align_level == ALIGN_ABSOLUTE:
            btxt = f"◆ 1U 未验极性 ({s_name})"
        elif eff_ident.sensor_type == mt.SENSOR_ABZ:
            btxt = "◆ ABZ 未验极性"
        elif eff_ident.sensor_type == mt.SENSOR_NONE:
            btxt = "◆ 无感未验极性"
        else:
            btxt = f"◆ 未验硬件 ({s_name})"
        hdr = TrustHeaderSummary(
            visible=True,
            badge_text=btxt,
            badge_kind="info",
            tooltip=(
                "尚未在本会话执行极性/开环验证：\n"
                "· Tab 1 手动控台保持开放（分层门禁）；\n"
                "· Tab 3 自动化实验与 Tab 4 闭环/辨识需先完成向导认证或开启「信任已标定硬件」。\n"
                "点击跳转「标定与验收向导」。"
            ),
            target_tab="bench",
            needs_reflash_1u=False,
            hw_certified=False,
            hw_trusted_override=False,
            od_hash_mismatch=False,
        )

    return needs_reflash_1u, hw_certified, hw_trusted_override, align_level, align_known, hdr


def _resolve_bench_presets(
    cmd_ok: bool,
    eff_ident: bc.SysIdentity | None,
    needs_reflash_1u: bool,
) -> dict[str, BenchPresetAccess]:
    """计算 Tab 4 子页「验收用例与日志」中全部预设的可用性。"""
    if not cmd_ok or eff_ident is None:
        return {
            k: BenchPresetAccess(k, False, "请先连接顶部 CMD (Modbus) 串口")
            for k in ("static", "dryrun", "commission", "full", "drive", "fault", "custom")
        }
    is_none_sensor = eff_ident.sensor_type == mt.SENSOR_NONE
    out: dict[str, BenchPresetAccess] = {
        "static": BenchPresetAccess("static", True),
        "dryrun": BenchPresetAccess("dryrun", True),
        "fault": BenchPresetAccess("fault", True),
        "custom": BenchPresetAccess("custom", True),
        "commission": BenchPresetAccess(
            "commission",
            True,
            "无传感器板将仅执行极性与开环拖转检查" if is_none_sensor else "",
        ),
    }
    if needs_reflash_1u:
        r0 = "当前固件 Align=NONE (0U)：禁止运行含闭环预设，请先执行 commission 标定并重烧 1U"
        out["full"] = BenchPresetAccess("full", False, r0)
        out["drive"] = BenchPresetAccess("drive", False, r0)
    elif is_none_sensor:
        out["full"] = BenchPresetAccess("full", True, "无传感器板将自动跳过闭环用例")
        out["drive"] = BenchPresetAccess("drive", False, "无位置传感器 (SENSOR_NONE) 不支持闭环驱动验收")
    else:
        out["full"] = BenchPresetAccess("full", True)
        out["drive"] = BenchPresetAccess("drive", True)
    return out


def _resolve_ident_controls(
    links: LinkSnapshot,
    ui: UiCapabilities,
    pipeline: ResolvedPipelineView | None,
    *,
    needs_reflash_1u: bool,
    hw_certified: bool,
    hw_trusted_override: bool,
) -> IdentControlsPolicy:
    """将统一策略与信任缓存投影为 Tab 4 子页「辨识曲线与对比」按钮门控。"""
    cmd_ok = links.cmd_connected
    data_ok = links.data_connected
    if not cmd_ok or not data_ok:
        miss = []
        if not cmd_ok:
            miss.append("CMD (Modbus)")
        if not data_ok:
            miss.append("DATA (高速遥测)")
        hint = f"需同时连接 {' + '.join(miss)} 通道以采集 32 B 二进制高速波形"
        return IdentControlsPolicy(
            reason_all=hint,
            reason_stage1=hint,
            reason_stage2=hint,
            reason_stage3=hint,
            reason_verify=hint,
        )

    # 若未接入 trust_cache（兼容早期纯 capabilities 调用），回退到静态硬件能力
    if pipeline is None:
        can_e = ui.avail_ident_elec
        can_r = ui.avail_ident_rot
        can_vc = ui.avail_verify_cur
        can_vs = ui.avail_verify_spd
        return IdentControlsPolicy(
            can_run_all=(can_e and can_r),
            can_stage1=can_e,
            can_stage2=can_e,
            can_stage3=can_r,
            can_verify_cur=can_vc,
            can_verify_spd=can_vs,
        )

    s1b = pipeline.step_by_id("s1_elec_ident")
    s3 = pipeline.step_by_id("s3_mech_ident")
    s4c = pipeline.step_by_id("s4_cl_verify_compare")

    can_s12 = bool(ui.avail_ident_elec and (s1b is None or s1b.can_run))
    reason_s12 = "" if can_s12 else (s1b.reason_text if (s1b is not None and s1b.reason_text) else "当前固件不支持静止电气参数辨识")

    # Stage 3 需要 Rs（或全流程自动先跑 Stage 1/2），但 0U 下全流程与 Stage 3 均硬禁！
    s3_hw_ok = bool(ui.avail_ident_rot and (not needs_reflash_1u))
    can_s3 = bool(s3_hw_ok and (s3 is None or s3.can_run))
    reason_s3 = "" if can_s3 else (s3.reason_text if (s3 is not None and s3.reason_text) else "当前固件不支持旋转参数辨识")

    can_all = bool(can_s12 and s3_hw_ok)
    if can_all:
        reason_all = ""
    elif needs_reflash_1u:
        reason_all = "当前固件 Align=NONE (0U)：全流程含旋转阶段已被硬锁，请先单跑 ①/② 静止辨识或先在向导标定重烧 1U"
    elif not can_s12:
        reason_all = reason_s12
    else:
        reason_all = reason_s3

    can_vc = bool(ui.avail_verify_cur and (s4c is None or s4c.can_run))
    can_vs = bool(ui.avail_verify_spd and (s4c is None or s4c.can_run))
    reason_v = "" if (can_vc or can_vs) else (
        s4c.reason_text if (s4c is not None and s4c.reason_text) else "当前固件不支持闭环动态测试"
    )

    banner_text = ""
    banner_kind = ""
    needs_trust_flag = False
    if needs_reflash_1u:
        banner_text = "🔒 当前固件处于 0U 未标定态 (Align=NONE)：仅开放静止辨识 ①/②（通过 Stage 1a 极性核验后解锁）；③ 旋转与 ④ 闭环已硬锁，待重烧 1U 后自动开放。"
        banner_kind = "warn"
    elif not (hw_certified or hw_trusted_override) and (not can_s12 or not (can_vc or can_vs)):
        banner_text = "🔒 受设备信任缓存门控：尚未在本会话验证电流极性/开环硬件，请先在「标定与验收向导」通过 Stage 1a，或点击「✓ 信任已标定硬件」快捷解锁。"
        banner_kind = "info"
        needs_trust_flag = True

    return IdentControlsPolicy(
        can_run_all=can_all,
        reason_all=reason_all,
        can_stage1=can_s12,
        reason_stage1=reason_s12,
        can_stage2=can_s12,
        reason_stage2=reason_s12,
        can_stage3=can_s3,
        reason_stage3=reason_s3,
        can_verify_cur=can_vc,
        can_verify_spd=can_vs,
        reason_verify=reason_v,
        banner_text=banner_text,
        banner_kind=banner_kind,
        needs_hw_trust=needs_trust_flag,
        needs_reflash_1u=needs_reflash_1u,
    )


def _resolve_experiments_policy(
    caps_partial: SessionCapabilities,
    experiments: Sequence[Any],
    board_profile: op.OdProfile | None,
    *,
    needs_reflash_1u: bool,
    hw_certified: bool,
    hw_trusted_override: bool,
) -> tuple[dict[str, ExperimentAccess], tuple[str, ...]]:
    """五源联合裁决每个自动化实验工况插件的适配等级、可执行性与展示排序。"""
    ext = caps_partial.ext
    links = caps_partial.links
    cmd_ok = links.cmd_connected
    data_ok = links.data_connected
    supported_modes = set(caps_partial.ui.supported_ctrl_modes)
    rec_set = set(ext.recommended_exp_codes)

    result: dict[str, ExperimentAccess] = {}
    sort_keys: list[tuple[int, int, str, str]] = []  # (tier_rank, order, exp_id, exp_id)

    for exp in experiments:
        exp_id = str(getattr(exp, "exp_id", ""))
        exp_code = str(exp.canonical_exp_code() if hasattr(exp, "canonical_exp_code") else getattr(exp, "exp_code", "")).upper()
        exp_order = int(getattr(exp, "order", 100))
        req_motion = bool(getattr(exp, "requires_motion", True))
        req_modes = tuple(getattr(exp, "required_modes", ()) or ())
        writes_od = bool(getattr(exp, "writes_od_params", False))
        req_align_raw = getattr(exp, "requires_aligned_sensor", None)
        req_align = req_motion if req_align_raw is None else bool(req_align_raw)
        is_recommended = exp_code in rec_set
        is_std_generic = exp_code.startswith("STD_")

        if not cmd_ok or caps_partial.identity is None:
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="compatible",
                can_run=False,
                can_recommend=False,
                badge_text="未连接",
                reason="需先连接 CMD 与 DATA 通道",
            )
            result[exp_id] = acc
            sort_keys.append((1, exp_order, exp_id, exp_id))
            continue

        # 1. 固件扩展令牌 0xFE2E bit2 (EXT_CAP_EXPERIMENTS) 裁剪非通用扩展脚本
        if (not ext.allow_ext_experiments) and (not is_std_generic):
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="unsupported",
                can_run=False,
                can_recommend=False,
                badge_text="未声明扩展",
                reason="当前固件未声明实验扩展能力 (0xFE2E EXT_CAP_EXPERIMENTS=0)",
            )
            result[exp_id] = acc
            sort_keys.append((3, exp_order, exp_id, exp_id))
            continue

        # 2. 声明式模式需求 + 插件自定义 check_support() 硬件能力核验
        missing_modes = [mt.CTRL_MODE_NAMES.get(m, str(m)) for m in req_modes if m not in supported_modes]
        if missing_modes:
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="unsupported",
                can_run=False,
                can_recommend=False,
                badge_text="不支持",
                reason=f"当前固件未启用所需控制模式: {', '.join(missing_modes)}",
            )
            result[exp_id] = acc
            sort_keys.append((3, exp_order, exp_id, exp_id))
            continue

        sup_ok = True
        sup_reason = ""
        if hasattr(exp, "check_support"):
            try:
                sup_ok, sup_reason = exp.check_support(caps_partial, board_profile, None)
            except Exception as exc:
                sup_ok, sup_reason = False, f"插件能力校验异常: {exc}"
        if not sup_ok:
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="unsupported",
                can_run=False,
                can_recommend=False,
                badge_text="不支持",
                reason=sup_reason or "当前固件不支持本工况",
            )
            result[exp_id] = acc
            sort_keys.append((3, exp_order, exp_id, exp_id))
            continue

        # 3. 全局硬红线：0U 未标定阻断一切有角/闭环运动工况
        if needs_reflash_1u and (req_align or any(m in _ANGLE_COMMUTATED_MODES for m in req_modes)):
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="blocked",
                can_run=False,
                can_recommend=True,
                badge_text="🔒 待重烧 1U",
                reason="当前固件为 0U 未标定态 (Align=NONE)：禁止执行闭环运动实验，请先在「标定与验收向导」标定并重烧 1U",
                needs_reflash_1u=True,
            )
            result[exp_id] = acc
            sort_keys.append((2, exp_order, exp_id, exp_id))
            continue

        # 4. 全局硬红线：OD_SCHEMA_HASH 不匹配阻断写域 2/3 参数型实验
        if ext.od_hash_mismatch and writes_od:
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="blocked",
                can_run=False,
                can_recommend=False,
                badge_text="🔒 OD只读",
                reason="本地 od_profile.json 与固件 0xFE22 契约指纹不匹配，禁止运行会写入业务参数区的实验脚本",
            )
            result[exp_id] = acc
            sort_keys.append((2, exp_order, exp_id, exp_id))
            continue

        # 5. 实证信任门禁（熟台架可 1 键「信任已标定硬件」放行）
        if req_motion and (not hw_certified) and (not hw_trusted_override):
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="blocked",
                can_run=False,
                can_recommend=True,
                badge_text="🔒 待验硬件",
                reason="尚未通过本会话硬件实证认证：请先在 Tab 4「标定与验收向导」完成极性与开环验证，或点击「✓ 信任已标定硬件」",
                needs_hw_trust=True,
            )
            result[exp_id] = acc
            sort_keys.append((0 if is_recommended else 2, exp_order, exp_id, exp_id))
            continue

        # 6. DATA 链路检查
        if not data_ok:
            acc = ExperimentAccess(
                exp_id=exp_id,
                exp_code=exp_code,
                tier="recommended" if is_recommended else "compatible",
                can_run=False,
                can_recommend=True,
                badge_text="🔌 缺 DATA",
                reason="需同时连接顶栏 DATA 高速遥测通道才可启动录波实验",
            )
            result[exp_id] = acc
            sort_keys.append((0 if is_recommended else 1, exp_order, exp_id, exp_id))
            continue

        # 7. 完全放行
        acc = ExperimentAccess(
            exp_id=exp_id,
            exp_code=exp_code,
            tier="recommended" if is_recommended else "compatible",
            can_run=True,
            can_recommend=True,
            badge_text="★ 板卡适配" if is_recommended else "通用兼容",
            reason="",
        )
        result[exp_id] = acc
        sort_keys.append((0 if is_recommended else 1, exp_order, exp_id, exp_id))

    sort_keys.sort(key=lambda x: (x[0], x[1], x[2]))
    return result, tuple(x[3] for x in sort_keys)


def resolve_session_capabilities(
    links: LinkSnapshot,
    ident: bc.SysIdentity | None,
    board_profile: op.OdProfile | None = None,
    *,
    profile_status_kind: str = "none",
    trust_cache: DeviceTrustCache | None = None,
    experiments: Sequence[Any] = (),
    live_state: int | None = None,
    live_quiescent: int | None = None,
    live_fault: int | None = None,
) -> SessionCapabilities:
    """五源统一纯函数策略解析器：汇聚连接态、0xFE00 硬件/令牌、信任缓存、扩展包与工况插件。"""
    _ = (live_state, live_quiescent, live_fault)
    cmd_ok = bool(links.cmd_connected)
    eff_ident = ident if cmd_ok else None

    eff_prof_kind = profile_status_kind
    if eff_prof_kind == "none" and board_profile is not None:
        eff_prof_kind = "ok"
    ext = _resolve_extension_policy(eff_ident, board_profile, eff_prof_kind)

    # 1. 解析 0xFE0A 通道与维护服务位掩码
    has_chan_caps = eff_ident is not None and eff_ident.chan_caps != 0
    if has_chan_caps and eff_ident is not None:
        fw_has_data_telem = eff_ident.has_data_telem
        fw_has_log_uart = eff_ident.has_log_uart
        fw_has_nvm = eff_ident.has_sys_nvm
        fw_has_reset = eff_ident.has_sys_reset
        fw_has_abs_mtp = eff_ident.has_sys_abs_mtp
        has_bin32 = eff_ident.has_telem_bin32
        has_jf4 = eff_ident.has_telem_jf4
        if fw_has_data_telem and (not has_bin32) and (not has_jf4):
            has_bin32 = True
            has_jf4 = True
    else:
        fw_has_data_telem = True
        fw_has_log_uart = True
        fw_has_nvm = True
        fw_has_reset = True
        fw_has_abs_mtp = False
        has_bin32 = True
        has_jf4 = True

    # 2. 解析 0xFE0C 电机硬件与控制模式位掩码
    has_motor_caps = eff_ident is not None and eff_ident.caps != 0
    all_modes = tuple(mt.CTRL_MODE_NAMES.keys())
    if has_motor_caps and eff_ident is not None:
        fw_has_phase_cur = bool(eff_ident.caps & bc.CAP_HW_PHASE_CUR)
        fw_has_temp = bool(eff_ident.caps & bc.CAP_HW_TEMP)
        fw_has_brake = bool(eff_ident.caps & bc.CAP_HW_BRAKE)
        fw_has_fbk_angle = bool(eff_ident.caps & bc.CAP_FBK_ANGLE)
        supported_modes = tuple(
            k for k in all_modes if bool(eff_ident.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + k)))
        )
        fw_has_vel_mode = mt.CTRL_MODE_VELOCITY in supported_modes
        fw_has_open_drag = (
            mt.CTRL_MODE_OPEN_VOLT in supported_modes or mt.CTRL_MODE_OPEN_CURR in supported_modes
        )
        fw_has_vector_ctrl = any(
            m in supported_modes
            for m in (
                mt.CTRL_MODE_LOCK_AXIS,
                mt.CTRL_MODE_OPEN_VOLT,
                mt.CTRL_MODE_OPEN_CURR,
                mt.CTRL_MODE_VOLTAGE,
                mt.CTRL_MODE_TORQUE,
            )
        )
    else:
        fw_has_phase_cur = True
        fw_has_temp = True
        fw_has_brake = True
        fw_has_fbk_angle = True
        supported_modes = all_modes
        fw_has_vel_mode = True
        fw_has_open_drag = True
        fw_has_vector_ctrl = True

    # 3. 提取全局信任缓存与 0U/1U 对齐硬门禁
    needs_reflash_1u, hw_certified, hw_trusted_override, _align_lvl, _align_known, trust_header = _compute_trust_metrics(
        eff_ident, trust_cache, supported_modes, ext
    )

    blocked_modes: frozenset[int] = _ANGLE_COMMUTATED_MODES if needs_reflash_1u else frozenset()
    blocked_mode_reason = (
        "当前固件为 0U 未标定态 (Align=NONE)，禁止切入闭环/有角模式；请先在 Tab 4 完成标定并重烧 1U"
        if needs_reflash_1u
        else ""
    )

    mode_access_list: list[ModeAccess] = []
    for mid, mname in mt.CTRL_MODE_NAMES.items():
        sup = mid in supported_modes
        if not sup:
            mode_access_list.append(ModeAccess(mid, mname, False, False, "当前固件未启用此控制模式"))
        elif mid in blocked_modes:
            mode_access_list.append(ModeAccess(mid, mname, True, False, blocked_mode_reason))
        else:
            mode_access_list.append(ModeAccess(mid, mname, True, True, ""))

    # 4. 解析传感器、速度环调节器、同步核地址及受 0xFE2E bit1 约束的遥测组
    eff_profile_for_od = board_profile if (board_profile is not None and ext.allow_ext_od) else None
    eff_profile_for_telem = board_profile if (board_profile is not None and ext.allow_ext_telem) else None

    if eff_ident is not None:
        sensor_type: int | None = eff_ident.sensor_type
        spd_reg_type: int | None = eff_ident.spd_reg_type
        pos_reg_type: int | None = eff_ident.pos_reg_type
        fw_has_adrc = eff_ident.spd_reg_type == 4
        foc_freq_hz = eff_ident.foc_freq_hz or 20000
        pole_pairs = int(eff_ident.pole_pairs)
        has_sensor = eff_ident.sensor_type != mt.SENSOR_NONE
        if eff_profile_for_od is not None:
            sync_ev = next(
                (
                    ev
                    for ev in eff_profile_for_od.evaluate(
                        sensor_type=eff_ident.sensor_type,
                        spd_reg_type=eff_ident.spd_reg_type,
                        pos_reg_type=eff_ident.pos_reg_type,
                    )
                    if ev.obj.role == "spd_sync_mode" and ev.active
                ),
                None,
            )
            sync_mode_addr: int | None = sync_ev.addr if (has_sensor and sync_ev is not None) else None
        else:
            sync_mode_addr = mt.REG_SPD_SYNC_MODE if (has_sensor and fw_has_adrc and ext.allow_ext_od) else None
    else:
        sensor_type = None
        spd_reg_type = None
        pos_reg_type = None
        fw_has_adrc = True
        foc_freq_hz = 20000
        pole_pairs = 0
        sync_mode_addr = None

    telem_groups = tuple(
        tp.list_telem_schemas(
            profile=eff_profile_for_telem,
            has_bin32=has_bin32,
            has_jf4=has_jf4,
            sensor_type=sensor_type,
            has_adrc=fw_has_adrc,
            spd_reg_type=spd_reg_type,
            pos_reg_type=pos_reg_type,
        )
    )
    default_telem_group = tp.resolve_telem_role("default_scope", profile=eff_profile_for_telem, default=16)

    fw_has_sync_mode = sync_mode_addr is not None
    show_ctrl_mode_row = len(supported_modes) > 0

    # 5. 动态拼装 L1 监控轮询与建链同步寄存器表
    fast_regs: list[tuple[str, int]] = []
    if show_ctrl_mode_row:
        fast_regs.append(("ctrl_mode", mt.REG_CTRL_MODE))
    if fw_has_data_telem:
        fast_regs.append(("telem_group", mt.REG_TELEM_GROUP))
    if fw_has_vel_mode:
        fast_regs.append(("spd_target", mt.REG_SPD_TARGET))

    slow_regs: list[tuple[str, int]] = []
    if fw_has_brake:
        slow_regs.append(("stop_mode", mt.REG_STOP_MODE))
    if fw_has_data_telem:
        slow_regs.append(("telem_div", mt.REG_TELEM_DIV))
    if sync_mode_addr is not None:
        slow_regs.append(("sync_mode", sync_mode_addr))
    if fw_has_open_drag:
        slow_regs.append(("open_step", mt.REG_OPEN_STEP))

    sync_regs = tuple(fast_regs + slow_regs)

    engine = EngineCapabilities(
        cmd_connected=cmd_ok,
        fw_has_data_telem=fw_has_data_telem,
        fw_has_log_uart=fw_has_log_uart,
        fw_has_nvm=fw_has_nvm,
        fw_has_reset=fw_has_reset,
        fw_has_abs_mtp=fw_has_abs_mtp,
        fw_has_brake=fw_has_brake,
        fw_has_vel_mode=fw_has_vel_mode,
        fw_has_vector_ctrl=fw_has_vector_ctrl,
        fw_has_open_drag=fw_has_open_drag,
        sync_mode_addr=sync_mode_addr,
        poll_nvm_state=cmd_ok and fw_has_nvm,
        allow_nvm_save=cmd_ok and fw_has_nvm and (not ext.od_hash_mismatch),
        allow_soft_reset=cmd_ok and fw_has_reset,
        allow_vector_write=cmd_ok and fw_has_vector_ctrl,
        allow_telem_write=cmd_ok and fw_has_data_telem,
        poll_vectors_allowed=cmd_ok and fw_has_vector_ctrl,
        monitor_fast_regs=tuple(fast_regs),
        monitor_slow_regs=tuple(slow_regs),
        board_sync_regs=sync_regs,
        od_hash_mismatch=ext.od_hash_mismatch,
        allow_od_write=cmd_ok and (not ext.od_hash_mismatch),
        blocked_ctrl_modes=blocked_modes,
        blocked_ctrl_mode_reason=blocked_mode_reason,
        allow_ext_telem=ext.allow_ext_telem,
    )

    ui = UiCapabilities(
        show_data_channel=(not cmd_ok) or fw_has_data_telem or links.data_connected or links.data_connecting,
        show_log_channel=(not cmd_ok) or fw_has_log_uart or links.log_connected or links.log_connecting,
        show_status_row=cmd_ok or links.data_connected,
        show_pill_cmd_core=cmd_ok,
        show_pill_iq=cmd_ok and fw_has_phase_cur,
        show_pill_temp=cmd_ok and fw_has_temp,
        show_pill_telem=links.data_connected,
        show_tab_od=cmd_ok,
        show_tab_studio=(cmd_ok and links.data_connected and fw_has_data_telem and links.has_experiments) or links.studio_running,
        show_tab_bench=cmd_ok or links.bench_running,
        avail_scope=links.data_connected or links.offline_scope,
        avail_quick=cmd_ok,
        avail_cli=cmd_ok,
        avail_log=links.log_connected,
        supported_ctrl_modes=supported_modes,
        show_ctrl_mode_row=show_ctrl_mode_row,
        show_stop_mode_row=fw_has_brake,
        show_sync_mode_row=fw_has_sync_mode,
        show_speed_box=fw_has_vel_mode,
        show_vector_fold=fw_has_vector_ctrl,
        show_open_step=fw_has_open_drag,
        pole_pairs=pole_pairs,
        sync_mode_addr=sync_mode_addr,
        show_nvm_save_btn=fw_has_nvm,
        show_nvm_status=fw_has_nvm,
        show_soft_reset_btn=fw_has_reset,
        foc_freq_hz=foc_freq_hz,
        has_bin32=has_bin32,
        has_jf4=has_jf4,
        sensor_type=sensor_type,
        has_adrc=fw_has_adrc,
        telem_cmd_allowed=cmd_ok and fw_has_data_telem,
        board_profile=eff_profile_for_od,
        telem_groups=telem_groups,
        default_telem_group=default_telem_group,
        avail_ident_elec=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and (mt.CTRL_MODE_LOCK_AXIS in supported_modes)
        ),
        avail_ident_rot=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and fw_has_fbk_angle
            and (mt.CTRL_MODE_VOLTAGE in supported_modes)
        ),
        avail_verify_cur=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and (mt.CTRL_MODE_TORQUE in supported_modes)
        ),
        avail_verify_spd=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and fw_has_fbk_angle
            and (mt.CTRL_MODE_VELOCITY in supported_modes)
        ),
        has_fw_base_scale=bool(eff_ident is not None and eff_ident.has_base_scale),
    )

    # 6. 组装中间快照并求值 Tab 4 流水线 + 预设 + 辨识门控 + Tab 3 实验矩阵
    partial = SessionCapabilities(
        links=links,
        identity=eff_ident,
        engine=engine,
        ui=ui,
        ext=ext,
        modes=tuple(mode_access_list),
        trust_header=trust_header,
    )
    pipeline = trust_cache.resolve_pipeline(partial) if trust_cache is not None else None
    bench_presets = _resolve_bench_presets(cmd_ok, eff_ident, needs_reflash_1u)
    ident_policy = _resolve_ident_controls(
        links,
        ui,
        pipeline,
        needs_reflash_1u=needs_reflash_1u,
        hw_certified=hw_certified,
        hw_trusted_override=hw_trusted_override,
    )
    exp_map, exp_order = _resolve_experiments_policy(
        partial,
        experiments,
        eff_profile_for_od,
        needs_reflash_1u=needs_reflash_1u,
        hw_certified=hw_certified,
        hw_trusted_override=hw_trusted_override,
    )

    # 若传入了真实插件清单且所有插件均为 unsupported（例如极简/无扩展板且无通用适配项），自动隐藏 Tab 3
    final_ui = ui
    if experiments and cmd_ok and (not links.studio_running):
        any_applicable_exp = any(a.tier != "unsupported" for a in exp_map.values())
        if not any_applicable_exp and ui.show_tab_studio:
            from dataclasses import replace

            final_ui = replace(ui, show_tab_studio=False)

    return SessionCapabilities(
        links=links,
        identity=eff_ident,
        engine=engine,
        ui=final_ui,
        ext=ext,
        modes=tuple(mode_access_list),
        trust_header=trust_header,
        pipeline=pipeline,
        bench_presets=bench_presets,
        ident_policy=ident_policy,
        experiments=exp_map,
        ordered_exp_ids=exp_order,
    )


def default_offline_capabilities() -> SessionCapabilities:
    """全断线初始默认能力快照。"""
    return resolve_session_capabilities(LinkSnapshot(), None, None)


def run_self_test() -> str:
    """五源统一全局策略中枢离线矩阵单测（8 场景 + L1 ModbusService 硬拦截验证）。"""
    from dataclasses import dataclass as _dc
    from workbench.comm_hub import ModbusService

    @_dc
    class _FakeExp:
        exp_id: str
        exp_code: str
        order: int = 10
        requires_motion: bool = True
        required_modes: tuple[int, ...] = (mt.CTRL_MODE_VELOCITY,)
        writes_od_params: bool = False
        requires_aligned_sensor: bool | None = None
        need_hall: bool = False

        def canonical_exp_code(self) -> str:
            return self.exp_code

        def check_support(self, caps: Any, profile: Any = None, params: Any = None) -> tuple[bool, str]:
            _ = (profile, params)
            if self.need_hall and getattr(caps.ui, "sensor_type", None) != mt.SENSOR_HALL:
                return False, "仅支持霍尔传感器"
            return True, ""

    all_modes_mask = sum(1 << (bc.CAP_MODE_BASE_SHIFT + m) for m in mt.CTRL_MODE_NAMES)
    full_caps = bc.CAP_HW_PHASE_CUR | bc.CAP_HW_TEMP | bc.CAP_HW_BRAKE | bc.CAP_FBK_ANGLE | all_modes_mask
    full_chan = (
        mt.CHAN_CAP_CMD_MODBUS
        | mt.CHAN_CAP_DATA_TELEM
        | mt.CHAN_CAP_TELEM_BIN32
        | mt.CHAN_CAP_SYS_NVM
        | mt.CHAN_CAP_SYS_RESET
    )
    full_ext = mt.EXT_CAP_OD_PROFILE | mt.EXT_CAP_TELEM_GROUPS | mt.EXT_CAP_EXPERIMENTS

    def _mk_id(
        *,
        tag: str = "C562",
        uid: int = 0xCAFE0001,
        sensor: int = mt.SENSOR_HALL,
        caps: int = full_caps,
        chan: int = full_chan,
        core_ver: int = 0x040000,
        ext_id: str = "C562",
        ext_mask: int = full_ext,
    ) -> bc.SysIdentity:
        raw_t = int.from_bytes(tag.encode("ascii").ljust(4, b"\x00")[:4], "little")
        raw_e = int.from_bytes(ext_id.encode("ascii").ljust(4, b"\x00")[:4], "little") if ext_id else 0
        return bc.SysIdentity(
            fw_ver=0x040000,
            board_tag=raw_t,
            caps=caps,
            sensor_type=sensor,
            sensor_mask=1 << sensor,
            foc_freq_hz=20000,
            pole_pairs=7,
            spd_base_rpm=1000,
            spd_min_pu=0.0,
            spd_max_pu=1.0,
            reg_types_raw=0x00040101,
            uid32=uid,
            chan_caps=chan,
            od_epoch=1,
            od_schema_hash=0x12345678,
            core_ver=core_ver,
            vbase_mv=27712,
            ibase_ma=20000,
            ext_profile_id=raw_e,
            ext_cap_mask=ext_mask,
        )

    # 构造带自定义 BIN32 遥测组 32 与推荐实验列表的最小 OdProfile
    custom_schema = tp.TelemSchema(
        group_id=32,
        code="bin_custom_test",
        mode="bin32",
        desc="自定义测试组",
        label="32: 自定义测试组",
        payload_fmt="<6i",
        fields=(
            tp.FieldSpec("a", "PU", "i32", "q16"),
            tp.FieldSpec("b", "PU", "i32", "q16"),
            tp.FieldSpec("c", "PU", "i32", "q16"),
            tp.FieldSpec("d", "PU", "i32", "q16"),
            tp.FieldSpec("e", "PU", "i32", "q16"),
            tp.FieldSpec("f", "PU", "i32", "q16"),
        ),
        flags_layout="obs_v2",
    )
    fake_prof = op.OdProfile(
        schema_version=1,
        board_tag="C562",
        board_name="C562 Test",
        fw_ver="4.0.0",
        description="",
        zones=(),
        enums={},
        objects=(),
        schema_hash=0x12345678,
        has_telem_spec=True,
        telem_custom_defs=(op.OdTelemCustomDef(schema=custom_schema, when=None),),
        ext_profile_id="C562",
        recommended_experiments=("HALL_001", "STD_001"),
    )

    exps = (
        _FakeExp("std_step", "STD_001", order=5, writes_od_params=False),
        _FakeExp("hall_sync", "HALL_001", order=10, writes_od_params=True, need_hall=True),
    )
    links = LinkSnapshot(cmd_connected=True, data_connected=True, has_experiments=True)

    # 1. 0U Hall 板：全上位机闭环硬红线（L1 + Tab 1 + Tab 3 + Tab 4 三子页）
    tc_obj = DeviceTrustCache()
    id_0u = _mk_id()
    tc_obj.on_connected(id_0u, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    p_0u = resolve_session_capabilities(links, id_0u, fake_prof, profile_status_kind="ok", trust_cache=tc_obj, experiments=exps)
    assert p_0u.trust_header.needs_reflash_1u is True
    assert p_0u.trust_header.badge_text == "🔒 0U 未标定"
    assert p_0u.engine.blocked_ctrl_modes == _ANGLE_COMMUTATED_MODES
    assert p_0u.mode_access(mt.CTRL_MODE_OPEN_CURR).allowed is True  # type: ignore[union-attr]
    assert p_0u.mode_access(mt.CTRL_MODE_VELOCITY).allowed is False  # type: ignore[union-attr]
    assert p_0u.bench_presets["commission"].allowed is True
    assert p_0u.bench_presets["full"].allowed is False
    assert p_0u.bench_presets["drive"].allowed is False
    assert p_0u.ident_policy.can_run_all is False and p_0u.ident_policy.can_stage3 is False
    assert p_0u.experiments["std_step"].tier == "blocked" and p_0u.experiments["std_step"].needs_reflash_1u is True

    # L1 ModbusService 硬门禁：0U 拦截 CTRL_MODE=VELOCITY，但急停 RUN_CMD=0 豁免
    svc = ModbusService()
    svc.apply_capabilities(p_0u)
    ok_m, exc_m, _ = svc._check_write_policy(mt.REG_CTRL_MODE, mt.CTRL_MODE_VELOCITY)
    assert (not ok_m) and exc_m == 0x06
    ok_open, _, _ = svc._check_write_policy(mt.REG_CTRL_MODE, mt.CTRL_MODE_OPEN_CURR)
    assert ok_open
    ok_stop, _, _ = svc._check_write_policy(mt.REG_RUN_CMD, 0)
    assert ok_stop

    # 2. 1U Hall 新连（未实测极性）：分层门禁——Tab 1 开放手调，Tab 3/4 实证锁定，1 键信任立即解锁
    tc_1u = DeviceTrustCache()
    tc_1u.on_connected(id_0u, status_flags=bc.STAT_QUIESCENT | bc.STAT_ALIGN_ABS, od_epoch=1)
    p_1u = resolve_session_capabilities(links, id_0u, fake_prof, profile_status_kind="ok", trust_cache=tc_1u, experiments=exps)
    assert p_1u.trust_header.needs_reflash_1u is False
    assert p_1u.mode_access(mt.CTRL_MODE_VELOCITY).allowed is True  # type: ignore[union-attr]
    assert p_1u.experiments["hall_sync"].needs_hw_trust is True and p_1u.experiments["hall_sync"].can_run is False
    assert p_1u.ident_policy.can_stage1 is False and p_1u.ident_policy.needs_hw_trust is True
    assert p_1u.ordered_exp_ids[0] == "std_step" or p_1u.ordered_exp_ids[0] == "hall_sync"
    tc_1u.set_hw_trusted_override(True)
    p_1u_tr = resolve_session_capabilities(links, id_0u, fake_prof, profile_status_kind="ok", trust_cache=tc_1u, experiments=exps)
    assert p_1u_tr.experiments["hall_sync"].can_run is True and p_1u_tr.experiments["hall_sync"].badge_text == "★ 板卡适配"
    assert p_1u_tr.ident_policy.can_stage1 is True and p_1u_tr.ident_policy.can_run_all is True

    # 3. OD_SCHEMA_HASH 不匹配：L1 禁写域 2/3，写参实验 HALL_001 锁死，纯域 1 实验 STD_001 仍可跑
    p_hm = resolve_session_capabilities(links, id_0u, fake_prof, profile_status_kind="hash_mismatch", trust_cache=tc_1u, experiments=exps)
    assert p_hm.engine.od_hash_mismatch is True and p_hm.engine.allow_od_write is False
    assert p_hm.trust_header.badge_text == "⚠ OD 指纹只读" and p_hm.trust_header.target_tab == "od"
    assert p_hm.experiments["hall_sync"].can_run is False and p_hm.experiments["hall_sync"].badge_text == "🔒 OD只读"
    assert p_hm.experiments["std_step"].can_run is True
    svc.apply_capabilities(p_hm)
    ok_od, exc_od, _ = svc._check_write_policy(0x0204, 123)
    assert (not ok_od) and exc_od == 0x04
    ok_clr, _, _ = svc._check_write_policy(mt.REG_FAULT_CLR, 1)
    assert ok_clr

    # 4. 0xFE2E EXT_CAP_MASK 严格裁剪：无 TELEM_GROUPS 与无 EXPERIMENTS 时，自定义组 32 与 HALL_001 均被裁掉
    id_noext = _mk_id(ext_id="NOEX", ext_mask=mt.EXT_CAP_OD_PROFILE)
    tc_ne = DeviceTrustCache()
    tc_ne.on_connected(id_noext, status_flags=bc.STAT_QUIESCENT | bc.STAT_ALIGN_ABS, od_epoch=1)
    tc_ne.set_hw_trusted_override(True)
    p_ne = resolve_session_capabilities(links, id_noext, fake_prof, profile_status_kind="ok", trust_cache=tc_ne, experiments=exps)
    assert p_ne.ext.allow_ext_telem is False and p_ne.ext.allow_ext_experiments is False
    assert all(g.group_id != 32 for g in p_ne.ui.telem_groups)
    assert p_ne.experiments["hall_sync"].tier == "unsupported"
    assert p_ne.experiments["std_step"].can_run is True

    # 5. 早期/第三方固件 (core_ver=0, 未报 bit9..10)：绝不误判为 0U 锁死
    id_leg = _mk_id(tag="LEG0", uid=0x9900, core_ver=0, ext_id="", ext_mask=0)
    tc_leg = DeviceTrustCache()
    tc_leg.on_connected(id_leg, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    p_leg = resolve_session_capabilities(links, id_leg, None, trust_cache=tc_leg, experiments=exps)
    assert p_leg.trust_header.needs_reflash_1u is False and len(p_leg.engine.blocked_ctrl_modes) == 0

    # 6. ABZ 板 Align=NONE 与 SENSOR_NONE 板
    id_abz = _mk_id(tag="CBEV", uid=0xAB01, sensor=mt.SENSOR_ABZ)
    tc_abz = DeviceTrustCache()
    tc_abz.on_connected(id_abz, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    p_abz = resolve_session_capabilities(links, id_abz, None, trust_cache=tc_abz, experiments=exps)
    assert p_abz.trust_header.needs_reflash_1u is False and p_abz.bench_presets["full"].allowed is True

    id_none = _mk_id(tag="OPEN", uid=0x0009, sensor=mt.SENSOR_NONE)
    tc_none = DeviceTrustCache()
    tc_none.on_connected(id_none, status_flags=bc.STAT_QUIESCENT, od_epoch=1)
    p_none = resolve_session_capabilities(links, id_none, None, trust_cache=tc_none, experiments=exps)
    assert p_none.bench_presets["drive"].allowed is False and p_none.bench_presets["commission"].allowed is True

    return "[PASS] 五源统一全局策略中枢与 L1 门禁离线自检通过 (8/8 场景)"
