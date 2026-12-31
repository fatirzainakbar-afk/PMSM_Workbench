#!/usr/bin/env python3
"""
PMSM Workbench — 统一能力与连接态单源解析模型 (L1, 零 Qt 依赖)
================================================================
将三路正交输入汇聚为唯一的不可变 `SessionCapabilities` 快照：
  1. 物理通道连接态 (`LinkSnapshot`: CMD / DATA / LOG / 离线 .npz 复盘 / 运行中任务)
  2. 固件自描述能力 (`SysIdentity`: 0xFE0A 通道服务位 / 0xFE0C 电机能力位 / 0xFE0E 传感 / 0xFE1C 调节器)
  3. 外部业务描述文件 (`OdProfile`: 角色寄存器地址解析，如 Hall 同步核)

下游单向消费，彻底消除 UI 隐出与底层总线通信脱节：
  - `caps.engine` → 注入 L1 `ModbusService`、200/600 ms 后台轮询与 `_SafeExitWorker`，
                    对固件未声明的能力**在发出 Modbus 帧之前彻底静默断链**；
  - `caps.ui`     → 投影给 L3 `MainWindow` / `ChannelBarController` / `QuickControlRail` /
                    `OdParamsWidget` / `ScopeWidget`，实现「能力缺失即隐出、状态受限即锁定」。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Any

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402


@dataclass(frozen=True)
class LinkSnapshot:
    """当前物理通道连接态与会话活跃状态快照。"""

    cmd_connected: bool = False
    data_connected: bool = False
    log_connected: bool = False
    data_connecting: bool = False
    log_connecting: bool = False
    offline_scope: bool = False
    has_experiments: bool = False
    studio_running: bool = False
    bench_running: bool = False


@dataclass(frozen=True)
class EngineCapabilities:
    """L1 通信引擎与后台轮询/退出链路的能力门控表。"""

    cmd_connected: bool
    fw_has_data_telem: bool
    fw_has_log_uart: bool
    fw_has_nvm: bool
    fw_has_reset: bool
    fw_has_abs_mtp: bool
    fw_has_brake: bool
    fw_has_vel_mode: bool
    fw_has_vector_ctrl: bool
    sync_mode_addr: int | None

    # 精确链路开关
    poll_nvm_state: bool
    allow_nvm_save: bool
    allow_soft_reset: bool
    allow_vector_write: bool
    allow_telem_write: bool
    poll_vectors_allowed: bool

    # 动态组装的监控轮询与建链同步寄存器表（仅含当前固件确实支持的寄存器）
    monitor_fast_regs: tuple[tuple[str, int], ...]
    monitor_slow_regs: tuple[tuple[str, int], ...]
    board_sync_regs: tuple[tuple[str, int], ...]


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

    # Tab 4 子页2：离线电机本体参数辨识与闭环参数合理性核验能力
    avail_ident_elec: bool = False
    avail_ident_rot: bool = False
    avail_verify_cur: bool = False
    avail_verify_spd: bool = False
    has_fw_base_scale: bool = False


@dataclass(frozen=True)
class SessionCapabilities:
    """单源会话能力快照（同时驱动 L1 内部链路与 L3 外部 UI）。"""

    links: LinkSnapshot
    identity: bc.SysIdentity | None
    engine: EngineCapabilities
    ui: UiCapabilities


def resolve_session_capabilities(
    links: LinkSnapshot,
    ident: bc.SysIdentity | None,
    board_profile: op.OdProfile | None = None,
) -> SessionCapabilities:
    """纯函数能力解析器：按物理连接态、0xFE00 固件自描述与外部描述文件生成统一能力快照。"""
    cmd_ok = bool(links.cmd_connected)
    eff_ident = ident if cmd_ok else None

    # 1. 解析 0xFE0A 通道与维护服务位掩码（若 chan_caps == 0 则按旧原型固件宽松兜底全开）
    has_chan_caps = eff_ident is not None and eff_ident.chan_caps != 0
    if has_chan_caps and eff_ident is not None:
        fw_has_data_telem = eff_ident.has_data_telem
        fw_has_log_uart = eff_ident.has_log_uart
        fw_has_nvm = eff_ident.has_sys_nvm
        fw_has_reset = eff_ident.has_sys_reset
        fw_has_abs_mtp = eff_ident.has_sys_abs_mtp
        has_bin32 = eff_ident.has_telem_bin32
        has_jf4 = eff_ident.has_telem_jf4
        # 兼容仅声明 DATA_TELEM 尚未细分 BIN32/JF4 位段的固件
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

    # 2. 解析 0xFE0C 电机硬件与控制模式位掩码（若 caps == 0 则宽松兜底全开）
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
        fw_has_vector_ctrl = True

    # 3. 解析传感器、速度环调节器与观测输入同步核寄存器地址（支持全部有感模式）
    if eff_ident is not None:
        sensor_type: int | None = eff_ident.sensor_type
        spd_reg_type: int | None = eff_ident.spd_reg_type
        pos_reg_type: int | None = eff_ident.pos_reg_type
        fw_has_adrc = eff_ident.spd_reg_type == 4
        foc_freq_hz = eff_ident.foc_freq_hz or 20000
        has_sensor = eff_ident.sensor_type != mt.SENSOR_NONE
        if board_profile is not None:
            sync_ev = next(
                (
                    ev
                    for ev in board_profile.evaluate(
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
            sync_mode_addr = mt.REG_SPD_SYNC_MODE if (has_sensor and fw_has_adrc) else None
    else:
        sensor_type = None
        spd_reg_type = None
        pos_reg_type = None
        fw_has_adrc = True
        foc_freq_hz = 20000
        sync_mode_addr = None

    telem_groups = tuple(
        tp.list_telem_schemas(
            profile=board_profile,
            has_bin32=has_bin32,
            has_jf4=has_jf4,
            sensor_type=sensor_type,
            has_adrc=fw_has_adrc,
            spd_reg_type=spd_reg_type,
            pos_reg_type=pos_reg_type,
        )
    )
    default_telem_group = tp.resolve_telem_role("default_scope", profile=board_profile, default=16)

    fw_has_sync_mode = sync_mode_addr is not None
    show_ctrl_mode_row = len(supported_modes) > 0

    # 4. 动态拼装 L1 监控轮询与建链同步寄存器表（严禁触碰固件未声明的寄存器）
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
        sync_mode_addr=sync_mode_addr,
        poll_nvm_state=cmd_ok and fw_has_nvm,
        allow_nvm_save=cmd_ok and fw_has_nvm,
        allow_soft_reset=cmd_ok and fw_has_reset,
        allow_vector_write=cmd_ok and fw_has_vector_ctrl,
        allow_telem_write=cmd_ok and fw_has_data_telem,
        poll_vectors_allowed=cmd_ok and fw_has_vector_ctrl,
        monitor_fast_regs=tuple(fast_regs),
        monitor_slow_regs=tuple(slow_regs),
        board_sync_regs=sync_regs,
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
        board_profile=board_profile,
        telem_groups=telem_groups,
        default_telem_group=default_telem_group,
        avail_ident_elec=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and (6 in supported_modes)
        ),
        avail_ident_rot=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and fw_has_fbk_angle
            and (4 in supported_modes)
        ),
        avail_verify_cur=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and (1 in supported_modes)
        ),
        avail_verify_spd=(
            cmd_ok
            and bool(links.data_connected)
            and fw_has_data_telem
            and has_bin32
            and fw_has_phase_cur
            and fw_has_fbk_angle
            and (2 in supported_modes)
        ),
        has_fw_base_scale=bool(eff_ident is not None and eff_ident.has_base_scale),
    )

    return SessionCapabilities(links=links, identity=eff_ident, engine=engine, ui=ui)


def default_offline_capabilities() -> SessionCapabilities:
    """全断线初始默认能力快照。"""
    return resolve_session_capabilities(LinkSnapshot(), None, None)
