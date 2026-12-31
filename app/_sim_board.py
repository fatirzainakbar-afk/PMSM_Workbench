#!/usr/bin/env python3
"""
PMSM Workbench — 离线虚拟三通道固件仿真器 (L0, 零 Qt 依赖, macOS / Linux POSIX PTY)
====================================================================================
无需真实硬件板卡，直接通过标准库 `pty.openpty()` 创建真实可用的虚拟串口对（CMD / DATA / LOG），
完整模拟 Modbus RTU (FC03/FC06/FC10)、0xFE00 系统自描述、一阶电机动力学模型、
32 B 二进制 / JustFloat 高速遥测流与 LOG 身份握手，用于脱离硬件平台直接验收全部 UI 与通信链路。

用法 (经统一入口 pmsm_cli.py):
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py sim --profile full --gui
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py sim --profile release --gui
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py sim --profile minimal --gui
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py sim --profile legacy --gui
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import errno
import fcntl
import math
import os
from pathlib import Path
import random
import select
import signal
import struct
import subprocess
import sys
import threading
import time
from typing import Any

_APP_DIR = str(Path(__file__).resolve().parent)
if _APP_DIR not in sys.path:
    sys.path.insert(0, _APP_DIR)

import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402

# macOS TIOCPTYGNAME ioctl 常量（用于在沙箱或无 /dev 扫描权限下可靠获取伪终端从端路径）
_MACOS_TIOCPTYGNAME = 0x40807453

# 协议位掩码常量（与 _bench_comm.py / protocol_spec.md 严格一致）
_CAP_HW_PHASE_CUR = 1 << 0
_CAP_HW_IBUS = 1 << 1
_CAP_HW_TEMP = 1 << 2
_CAP_HW_BRAKE = 1 << 5
_CAP_FBK_ANGLE = 1 << 8
_CAP_MODE_BASE_SHIFT = 16

_SYSCMD_NVM_SAVE = 0xA55A0001
_SYSCMD_SOFT_RESET = 0xA55A0002

_EXC_OK = 0x00
_EXC_ILLEGAL_FUNC = 0x01
_EXC_ILLEGAL_ADDR = 0x02
_EXC_ILLEGAL_VAL = 0x03
_EXC_SLAVE_FAIL = 0x04
_EXC_BUSY_OR_STATE = 0x06


@dataclass(frozen=True)
class SimProfileSpec:
    """虚拟固件画像定义。"""

    key: str
    desc: str
    board_tag: str
    fw_ver: int
    core_ver: int
    uid32: int
    chan_caps: int
    motor_caps: int
    sensor_type: int
    foc_freq_hz: int
    pole_pairs: int
    spd_base_rpm: int
    reg_types_raw: int
    spawn_data_pty: bool
    spawn_log_pty: bool
    vbase_mv: int = 0
    ibase_ma: int = 0
    pwm_scale: int = 0
    ext_profile_id: str = ""
    ext_cap_mask: int = 0
    outer_freq_hz: int = 0


def _pack_tag4(tag: str) -> int:
    raw = tag.encode("ascii", errors="replace")[:4].ljust(4, b" ")
    return int.from_bytes(raw, "big")


def _all_modes_mask() -> int:
    m = 0
    for mode_id in (
        mt.CTRL_MODE_IDLE,
        mt.CTRL_MODE_LOCK_AXIS,
        mt.CTRL_MODE_OPEN_VOLT,
        mt.CTRL_MODE_OPEN_CURR,
        mt.CTRL_MODE_VOLTAGE,
        mt.CTRL_MODE_TORQUE,
        mt.CTRL_MODE_VELOCITY,
    ):
        m |= 1 << (_CAP_MODE_BASE_SHIFT + mode_id)
    return m


def build_profile_spec(name: str, board_tag_override: str | None = None) -> SimProfileSpec:
    """构造 4 种标准仿真固件画像，与 SessionCapabilities 能力矩阵一一对应。"""
    key = name.strip().lower()
    full_chan = (
        mt.CHAN_CAP_CMD_MODBUS
        | mt.CHAN_CAP_DATA_TELEM
        | mt.CHAN_CAP_LOG_STREAM
        | mt.CHAN_CAP_SYS_NVM
        | mt.CHAN_CAP_SYS_RESET
        | mt.CHAN_CAP_TELEM_BIN32
        | mt.CHAN_CAP_TELEM_JF4
    )
    full_motor = _CAP_HW_PHASE_CUR | _CAP_HW_IBUS | _CAP_HW_TEMP | _CAP_HW_BRAKE | _CAP_FBK_ANGLE | _all_modes_mask()

    if key == "full":
        # 优先匹配本地 C562 描述文件，若无则回落公开 DEMO 描述文件
        tag = board_tag_override or ("C562" if op.auto_discover_profile("C562", 0) is not None else "DEMO")
        return SimProfileSpec(
            key="full",
            desc="全功能官方评估板 (CMD + DATA + LOG, ADRC + Hall, NVM + 软复位, 2 kHz 实时仿真波形)",
            board_tag=tag,
            fw_ver=0x00030100,
            core_ver=0x00030100,
            uid32=0x51A00001,
            chan_caps=full_chan,
            motor_caps=full_motor,
            sensor_type=mt.SENSOR_HALL,
            foc_freq_hz=2000,
            pole_pairs=7,
            spd_base_rpm=3000,
            reg_types_raw=(4 << 16) | (1 << 8) | 1,  # Spd=LSEF(ADRC), Iq/Id=PI
            spawn_data_pty=True,
            spawn_log_pty=True,
            vbase_mv=27713,
            ibase_ma=20000,
            pwm_scale=(500 << 16) | 4250,
            ext_profile_id=tag,
            ext_cap_mask=(
                mt.EXT_CAP_OD_PROFILE
                | mt.EXT_CAP_TELEM_GROUPS
                | mt.EXT_CAP_EXPERIMENTS
            ),
        )

    if key == "release":
        tag = board_tag_override or ("R485" if op.auto_discover_profile("R485", 0) is not None else "DEMO")
        return SimProfileSpec(
            key="release",
            desc="裁剪产品发行板 (仅 CMD + NVM + 软复位，无 DATA/LOG 物理通道)",
            board_tag=tag,
            fw_ver=0x00010000,
            core_ver=0x00030100,
            uid32=0x51A00002,
            chan_caps=mt.CHAN_CAP_CMD_MODBUS | mt.CHAN_CAP_SYS_NVM | mt.CHAN_CAP_SYS_RESET,
            motor_caps=full_motor,
            sensor_type=mt.SENSOR_HALL,
            foc_freq_hz=2000,
            pole_pairs=7,
            spd_base_rpm=3000,
            reg_types_raw=(1 << 16) | (1 << 8) | 1,  # PI
            spawn_data_pty=False,
            spawn_log_pty=False,
            vbase_mv=27713,
            ibase_ma=20000,
            pwm_scale=(500 << 16) | 4250,
            ext_profile_id=tag,
            ext_cap_mask=(
                mt.EXT_CAP_OD_PROFILE
                | mt.EXT_CAP_TELEM_GROUPS
                | mt.EXT_CAP_EXPERIMENTS
            ),
        )

    if key == "minimal":
        tag = board_tag_override or "DEMO"
        return SimProfileSpec(
            key="minimal",
            desc="极简纯 RAM 第三方固件 (仅 CMD + 速度模式，无 NVM/软复位/相电流/温度/刹车/矢量/同步核)",
            board_tag=tag,
            fw_ver=0x00010000,
            core_ver=0x00000000,
            uid32=0x51A00003,
            chan_caps=mt.CHAN_CAP_CMD_MODBUS,
            motor_caps=(1 << (_CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_VELOCITY)),  # 仅 MODE_VELOCITY
            sensor_type=mt.SENSOR_HALL,
            foc_freq_hz=2000,
            pole_pairs=7,
            spd_base_rpm=3000,
            reg_types_raw=(1 << 16) | (1 << 8) | 1,
            spawn_data_pty=False,
            spawn_log_pty=False,
        )

    if key == "legacy":
        tag = board_tag_override or "DEMO"
        return SimProfileSpec(
            key="legacy",
            desc="旧原型兜底固件 (0xFE0A=0, 0xFE0C=0 宽松兼容模式，三通道全开)",
            board_tag=tag,
            fw_ver=0x00010000,
            core_ver=0x00010000,
            uid32=0x51A00004,
            chan_caps=0,
            motor_caps=0,
            sensor_type=mt.SENSOR_HALL,
            foc_freq_hz=2000,
            pole_pairs=7,
            spd_base_rpm=3000,
            reg_types_raw=(4 << 16) | (1 << 8) | 1,
            spawn_data_pty=True,
            spawn_log_pty=True,
        )

    raise ValueError(f"未知仿真画像: {name}（可选: full / release / minimal / legacy）")


def _open_raw_pty() -> tuple[int, int, str]:
    """创建 POSIX 伪终端并切至 raw 模式，返回 (master_fd, slave_fd, slave_path)。"""
    import pty
    import tty

    master_fd, slave_fd = pty.openpty()
    try:
        slave_path = os.ttyname(slave_fd)
    except OSError:
        if sys.platform == "darwin":
            buf = bytearray(128)
            fcntl.ioctl(master_fd, _MACOS_TIOCPTYGNAME, buf)
            slave_path = buf.split(b"\x00", 1)[0].decode("utf-8")
        else:
            os.close(master_fd)
            os.close(slave_fd)
            raise
    tty.setraw(master_fd)
    tty.setraw(slave_fd)
    os.set_blocking(master_fd, False)
    return master_fd, slave_fd, slave_path


def _write_all_pty(fd: int, data: bytes, timeout_s: float = 0.05) -> None:
    """在非阻塞 PTY 上完整写出全部字节（避免内核 1 KB 缓冲造成半帧截断导致 CRC 错帧）。"""
    view = memoryview(data)
    sent = 0
    total = len(view)
    deadline = time.monotonic() + timeout_s
    while sent < total:
        try:
            n = os.write(fd, view[sent:])
            if n > 0:
                sent += n
                continue
        except OSError as e:
            if e.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                return
        rem = deadline - time.monotonic()
        if rem <= 0.0:
            return
        try:
            _, wlist, _ = select.select([], [fd], [], min(0.01, rem))
        except (OSError, ValueError):
            return
        if not wlist:
            return


def _clamp_i16(val: float) -> int:
    iv = int(round(val))
    return -32768 if iv < -32768 else (32767 if iv > 32767 else iv)


def _clamp_u16(val: float) -> int:
    iv = int(round(val))
    return 0 if iv < 0 else (65535 if iv > 65535 else iv)


class VirtualPMSMBoard:
    """纯软件三通道 PMSM 虚拟固件板卡（POSIX PTY + Modbus RTU + 动力学模型 + 实时遥测流）。"""

    def __init__(self, spec: SimProfileSpec, *, slave_id: int = 1) -> None:
        self.spec = spec
        self.slave_id = int(slave_id)
        self._lock = threading.RLock()
        self._stop_evt = threading.Event()

        # 自动加载匹配的外部业务描述文件以生成真实业务区寄存器表与 0xFE22 契约指纹
        self.od_profile: op.OdProfile | None = op.auto_discover_profile(spec.board_tag, 0)
        if self.od_profile is None:
            self.od_profile = op.auto_discover_profile("DEMO", 0)
        self.od_entries: dict[int, op.EvaluatedOdObject] = {}
        self.od_schema_hash: int = 0
        self.user_regs: dict[int, int] = {}
        self._init_user_od()

        # 控制与动力学状态
        self.state: int = 4          # READY
        self.quiescent: int = 1
        self.fault_code: int = 0
        self.fault_snap: dict[int, int] = {
            mt.REG_SYS_FAULT_META: 0,
            mt.REG_SYS_FAULT_FIRST: 0,
            mt.REG_SYS_FAULT_SPD_FBK: 0,
            mt.REG_SYS_FAULT_SPD_REF: 0,
            mt.REG_SYS_FAULT_IQ_FBK: 0,
            mt.REG_SYS_FAULT_IQ_REF: 0,
            mt.REG_SYS_FAULT_VBUS: 0,
            mt.REG_SYS_FAULT_AUX: 0,
        }
        self.run_cmd: int = 0
        self.ctrl_mode: int = mt.CTRL_MODE_VELOCITY
        self.telem_group: int = 0
        self.telem_div: int = 1
        self.stop_mode: int = 0      # FREE
        self.spd_target_pu: float = 0.0
        self.pos_target_ticks: int = 0
        self.id_shadow_pu: float = 0.0
        self.iq_shadow_pu: float = 0.0
        self.ud_shadow_pu: float = 0.0
        self.uq_shadow_pu: float = 0.0
        self.id_ref_pu: float = 0.0
        self.iq_ref_pu: float = 0.0
        self.ud_ref_pu: float = 0.0
        self.uq_ref_pu: float = 0.0
        self.open_step_pu: float = 0.002

        # 物理量反馈
        self.spd_pu: float = 0.0
        self.spd_obs_pu: float = 0.0
        self.dist_obs_pu: float = 0.0
        self.iq_fbk_pu: float = 0.0
        self.id_fbk_pu: float = 0.0
        self.vbus_pu: float = 1.000
        self.elec_angle_ticks: float = 0.0
        self.mech_angle_ticks: float = 0.0
        self.pos_fbk_ticks: int = 0
        self.temp_c: float = 27.5
        self.od_epoch: int = 1
        self.nvm_state: int = 1 if self._has_nvm() else 0  # 1=IDLE, 0=UNINIT
        self.lock_state: int = 0  # 0=UNLOCK

        # 伪终端句柄与工作线程
        self._ptys: dict[str, tuple[int, int, str]] = {}
        self._threads: list[threading.Thread] = []
        self._log_queue: list[str] = []
        self._seq: int = 0
        self._sim_t: float = 0.0

    # ------------------------------------------------------------------
    # 能力判定辅助
    # ------------------------------------------------------------------
    def _has_data_telem(self) -> bool:
        return self.spec.chan_caps == 0 or bool(self.spec.chan_caps & mt.CHAN_CAP_DATA_TELEM)

    def _has_nvm(self) -> bool:
        return self.spec.chan_caps == 0 or bool(self.spec.chan_caps & mt.CHAN_CAP_SYS_NVM)

    def _has_reset(self) -> bool:
        return self.spec.chan_caps == 0 or bool(self.spec.chan_caps & mt.CHAN_CAP_SYS_RESET)

    def _has_brake(self) -> bool:
        return self.spec.motor_caps == 0 or bool(self.spec.motor_caps & _CAP_HW_BRAKE)

    def _has_vector(self) -> bool:
        if self.spec.motor_caps == 0:
            return True
        vec_mask = (
            (1 << (_CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_LOCK_AXIS))
            | (1 << (_CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_VOLT))
            | (1 << (_CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_OPEN_CURR))
            | (1 << (_CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_VOLTAGE))
            | (1 << (_CAP_MODE_BASE_SHIFT + mt.CTRL_MODE_TORQUE))
        )
        return bool(self.spec.motor_caps & vec_mask)

    def _init_user_od(self) -> None:
        if self.od_profile is None:
            return
        if self.od_profile.board_tag == self.spec.board_tag:
            self.od_schema_hash = self.od_profile.schema_hash
        spd_reg = (self.spec.reg_types_raw >> 16) & 0xFF
        pos_reg = (self.spec.reg_types_raw >> 24) & 0xFF
        ev_list = self.od_profile.evaluate(
            sensor_type=self.spec.sensor_type,
            spd_reg_type=spd_reg,
            pos_reg_type=pos_reg,
        )
        defaults: dict[int, int] = {
            mt.REG_LD_PU: int(0.15 * 65536),
            mt.REG_LQ_PU: int(0.18 * 65536),
            mt.REG_FLUX_PU: int(0.08 * 65536),
            mt.REG_VQ_RAMP_STEP: int(0.50 * 65536),
            mt.REG_SPD_ACC_STEP: int(1.50 * 65536),
            mt.REG_SPD_DEC_STEP: int(2.00 * 65536),
            mt.REG_IQ_PULL_LIM: int(0.60 * 65536),
            mt.REG_IQ_REGEN_LIM: int(0.50 * 65536),
            mt.REG_ZERO_SPD_THD: int(0.01 * 65536),
            mt.REG_OPEN_ACC: int(0.50 * 65536),
            mt.REG_HALL_CW_SEQ: 0x00132645,
            mt.REG_SPD_PI_KP: int(10.0 * 65536),
            mt.REG_SPD_PI_KI: int(1.5 * 65536),
            mt.REG_IQ_PI_KP: int(8.0 * 65536),
            mt.REG_IQ_PI_KI: int(0.8 * 65536),
            mt.REG_ID_PI_KP: int(8.0 * 65536),
            mt.REG_ID_PI_KI: int(0.8 * 65536),
            mt.REG_SPD_LSEF_KP: int(18.0 * 65536),
            mt.REG_SPD_SYNC_MODE: 2,
        }
        for ev in ev_list:
            self.od_entries[ev.addr] = ev
            if not ev.active:
                continue
            vr = ev.obj.val_range
            if ev.addr in defaults:
                self.user_regs[ev.addr] = defaults[ev.addr] & 0xFFFFFFFF
            elif ev.dtype == "Q16":
                lo, hi = vr if vr is not None else (0.0, 1.0)
                mid = max(lo, min(hi, 0.25 if lo <= 0.25 <= hi else lo))
                self.user_regs[ev.addr] = int(round(mid * 65536.0)) & 0xFFFFFFFF
            else:
                lo_i = int(vr[0]) if vr is not None else 0
                self.user_regs[ev.addr] = max(0, lo_i) & 0xFFFFFFFF

        # 测试专用故障注入钩子（默认全关，供无响应重试、静默不支持与链路失联回归测试使用）
        self.fault_drop_next_frames: int = 0
        self.fault_silent_addrs: set[int] = set()
        self.fault_mute_all: bool = False

    # ------------------------------------------------------------------
    # 启动 / 停止与虚拟串口列表
    # ------------------------------------------------------------------
    def start(self) -> dict[str, str]:
        """创建虚拟串口并启动全部后台服务线程，返回 {role: slave_path}。"""
        self._stop_evt.clear()
        self._ptys["CMD"] = _open_raw_pty()
        if self.spec.spawn_data_pty:
            self._ptys["DATA"] = _open_raw_pty()
        if self.spec.spawn_log_pty:
            self._ptys["LOG"] = _open_raw_pty()

        self._threads = [
            threading.Thread(target=self._physics_loop, name="sim-physics", daemon=True),
            threading.Thread(target=self._cmd_loop, name="sim-cmd", daemon=True),
        ]
        if "DATA" in self._ptys:
            self._threads.append(threading.Thread(target=self._data_loop, name="sim-data", daemon=True))
        if "LOG" in self._ptys:
            self._threads.append(threading.Thread(target=self._log_loop, name="sim-log", daemon=True))
        for th in self._threads:
            th.start()

        self._emit_log(
            f"[I][BOOT] PMSM Virtual Board READY: profile={self.spec.key} "
            f"TAG={self.spec.board_tag} UID=0x{self.spec.uid32:08X}"
        )
        return self.port_paths()

    def port_paths(self) -> dict[str, str]:
        return {role: info[2] for role, info in self._ptys.items()}

    def virtual_ports_env_value(self) -> str:
        """生成可直接注入 `PMSM_VIRTUAL_PORTS` 环境变量的串口描述串。"""
        parts: list[str] = []
        for role in ("CMD", "DATA", "LOG"):
            if role in self._ptys:
                parts.append(f"{self._ptys[role][2]}=Virtual {self.spec.board_tag} {role}")
        return ",".join(parts)

    def stop(self) -> None:
        self._stop_evt.set()
        for th in self._threads:
            th.join(timeout=0.5)
        self._threads.clear()
        for mfd, sfd, _ in self._ptys.values():
            for fd in (mfd, sfd):
                try:
                    os.close(fd)
                except OSError:
                    pass
        self._ptys.clear()

    def _emit_log(self, line: str) -> None:
        if "LOG" not in self._ptys:
            return
        with self._lock:
            self._log_queue.append(line.rstrip("\r\n") + "\r\n")
            if len(self._log_queue) > 256:
                self._log_queue = self._log_queue[-128:]

    def inject_fault(self, mask: int = 0x0004) -> None:
        with self._lock:
            if self.fault_code == 0 and mask != 0:
                align = 2 if self.spec.sensor_type != 0 else 0
                meta = 1 | ((self.state & 0xFF) << 8) | ((self.ctrl_mode & 0xFF) << 16) | ((align & 0xFF) << 24)
                temp_dc = int(round(self.temp_c * 10.0)) & 0xFFFF
                elec_u16 = int(self.elec_angle_ticks) & 0xFFFF
                self.fault_snap = {
                    mt.REG_SYS_FAULT_META: meta,
                    mt.REG_SYS_FAULT_FIRST: mask & 0xFFFFFFFF,
                    mt.REG_SYS_FAULT_SPD_FBK: mt.float_to_q16(self.spd_pu) & 0xFFFFFFFF,
                    mt.REG_SYS_FAULT_SPD_REF: mt.float_to_q16(self.spd_target_pu) & 0xFFFFFFFF,
                    mt.REG_SYS_FAULT_IQ_FBK: mt.float_to_q16(self.iq_fbk_pu) & 0xFFFFFFFF,
                    mt.REG_SYS_FAULT_IQ_REF: mt.float_to_q16(self.iq_ref_pu) & 0xFFFFFFFF,
                    mt.REG_SYS_FAULT_VBUS: mt.float_to_q16(self.vbus_pu) & 0xFFFFFFFF,
                    mt.REG_SYS_FAULT_AUX: temp_dc | (elec_u16 << 16),
                }
            self.fault_code |= mask
            self.run_cmd = 0
            self.state = 7  # FAULT
            self._emit_log(f"[E][FAULT] Fault latched: code=0x{self.fault_code:08X}")

    def clear_fault(self) -> bool:
        with self._lock:
            if self.state != 7:
                return False
            self.fault_code = 0
            self.fault_snap[mt.REG_SYS_FAULT_META] = 0
            self.fault_snap[mt.REG_SYS_FAULT_FIRST] = 0
            self.state = 4 if self.quiescent else 6
            self._emit_log("[I][FSM] Fault cleared -> READY")
            return True

    # ------------------------------------------------------------------
    # 锁步单拍电机动力学模型（遥测在线时随每一发波拍严格锁步推进，空闲时按墙钟子步推进）
    # ------------------------------------------------------------------
    def _step_physics(self, dt: float) -> None:
        self._sim_t += dt
        # 平滑更新母线电压微小纹波
        self.vbus_pu = 1.000 + 0.004 * math.sin(2.0 * math.pi * 1.2 * self._sim_t)

        if self.state == 7:  # FAULT
            self.spd_pu *= math.exp(-dt / 0.08)
            self.iq_ref_pu = 0.0
            self.iq_fbk_pu *= math.exp(-dt / 0.02)
            self.id_fbk_pu *= math.exp(-dt / 0.02)
            if abs(self.spd_pu) < 0.003:
                self.spd_pu = 0.0
                self.quiescent = 1
        elif self.run_cmd == 1:
            if self.state != 5:
                self.state = 5  # RUN
                self.quiescent = 0
                self._emit_log(f"[I][FSM] READY -> RUN (mode={mt.CTRL_MODE_NAMES.get(self.ctrl_mode, self.ctrl_mode)})")
            self.quiescent = 0
            if self.ctrl_mode == mt.CTRL_MODE_VELOCITY:
                acc_pu_s = max(0.2, self.user_regs.get(mt.REG_SPD_ACC_STEP, int(1.5 * 65536)) / 65536.0)
                dec_pu_s = max(0.2, self.user_regs.get(mt.REG_SPD_DEC_STEP, int(2.0 * 65536)) / 65536.0)
                err = self.spd_target_pu - self.spd_pu
                rate = acc_pu_s if (err * self.spd_pu >= 0.0) else dec_pu_s
                max_step = rate * dt
                if abs(err) <= max_step:
                    self.spd_pu = self.spd_target_pu
                else:
                    self.spd_pu += math.copysign(max_step, err)
                # 一阶惯性 + 轻微周期负载扰动（方便观察示波器与 FFT 峰值）
                ripple = 0.0035 * math.sin(2.0 * math.pi * 18.0 * self._sim_t)
                self.spd_obs_pu = self.spd_pu + ripple
                self.dist_obs_pu = 0.04 * math.sin(2.0 * math.pi * 3.0 * self._sim_t)
                iq_cmd = max(-0.6, min(0.6, 1.35 * err + 0.08 * self.spd_pu + 0.02 * math.sin(2.0 * math.pi * 6.0 * self._sim_t)))
                self.iq_ref_pu = iq_cmd
                alpha_c = 1.0 - math.exp(-dt / 0.004)
                self.iq_fbk_pu += alpha_c * (iq_cmd - self.iq_fbk_pu)
                self.id_fbk_pu += alpha_c * (self.id_ref_pu - self.id_fbk_pu)
                self.uq_ref_pu = max(-0.95, min(0.95, 0.72 * self.spd_pu + 0.25 * self.iq_fbk_pu))
                self.ud_ref_pu = -0.05 * self.spd_pu * self.iq_fbk_pu
            elif self.ctrl_mode == mt.CTRL_MODE_TORQUE:
                alpha_c = 1.0 - math.exp(-dt / 0.004)
                self.iq_fbk_pu += alpha_c * (self.iq_ref_pu - self.iq_fbk_pu)
                self.id_fbk_pu += alpha_c * (self.id_ref_pu - self.id_fbk_pu)
                self.spd_pu = max(-1.8, min(1.8, self.spd_pu + (self.iq_fbk_pu - 0.15 * self.spd_pu) * dt * 2.0))
                self.spd_obs_pu = self.spd_pu
                self.uq_ref_pu = max(-0.95, min(0.95, 0.7 * self.spd_pu + 0.25 * self.iq_fbk_pu))
            elif self.ctrl_mode == mt.CTRL_MODE_VOLTAGE:
                rs_sim, flux_sim, vd_sim = 1.45, 0.60, 0.020
                tm_sim, b_sim, tc_sim = 0.085, 0.055, 0.008
                alpha_d = math.exp(-dt / 0.012)
                alpha_q = math.exp(-dt / 0.015)
                u_eff_d = max(0.0, self.ud_ref_pu - vd_sim) if self.ud_ref_pu > 0 else min(0.0, self.ud_ref_pu + vd_sim)
                self.id_fbk_pu = alpha_d * self.id_fbk_pu + (1.0 - alpha_d) * (u_eff_d / rs_sim)
                vd_q = vd_sim if self.iq_fbk_pu >= 0.0 else -vd_sim
                iq_ss = (self.uq_ref_pu - vd_q - flux_sim * self.spd_pu) / rs_sim
                self.iq_fbk_pu = alpha_q * self.iq_fbk_pu + (1.0 - alpha_q) * iq_ss
                te_pu = flux_sim * self.iq_fbk_pu
                tf_pu = b_sim * self.spd_pu + (math.copysign(tc_sim, self.spd_pu) if abs(self.spd_pu) > 1e-4 else 0.0)
                self.spd_pu = max(-1.8, min(1.8, self.spd_pu + ((te_pu - tf_pu) / tm_sim) * dt))
                self.spd_obs_pu = self.spd_pu
            elif self.ctrl_mode == mt.CTRL_MODE_OPEN_CURR:
                alpha_c = 1.0 - math.exp(-dt / 0.004)
                self.id_fbk_pu += alpha_c * (self.id_ref_pu - self.id_fbk_pu)
                self.iq_fbk_pu += alpha_c * (self.iq_ref_pu - self.iq_fbk_pu)
                tgt_spd = max(-1.8, min(1.8, self.open_step_pu * 25.0))
                open_acc = max(0.0, self.user_regs.get(mt.REG_OPEN_ACC, int(0.5 * 65536)) / 65536.0)
                if open_acc > 0.0:
                    err_s = tgt_spd - self.spd_pu
                    step_s = open_acc * dt
                    self.spd_pu = tgt_spd if abs(err_s) <= step_s else (self.spd_pu + math.copysign(step_s, err_s))
                else:
                    self.spd_pu = tgt_spd
                self.spd_obs_pu = self.spd_pu
                self.ud_ref_pu = max(-0.95, min(0.95, 1.45 * self.id_fbk_pu))
                self.uq_ref_pu = max(-0.95, min(0.95, 0.60 * self.spd_pu + 1.45 * self.iq_fbk_pu))
            elif self.ctrl_mode == mt.CTRL_MODE_OPEN_VOLT:
                self.spd_pu = max(-1.8, min(1.8, self.open_step_pu * 25.0))
                self.spd_obs_pu = self.spd_pu
                self.iq_fbk_pu = 0.12
                self.id_fbk_pu = 0.04
            elif self.ctrl_mode == mt.CTRL_MODE_LOCK_AXIS:
                self.spd_pu = 0.0
                self.spd_obs_pu = 0.0
                self.elec_angle_ticks = 0.0
                rs_sim, vd_sim = 1.45, 0.020
                u_eff_d = max(0.0, self.ud_ref_pu - vd_sim) if self.ud_ref_pu > 0 else min(0.0, self.ud_ref_pu + vd_sim)
                u_eff_q = max(0.0, self.uq_ref_pu - vd_sim) if self.uq_ref_pu > 0 else min(0.0, self.uq_ref_pu + vd_sim)
                alpha_d = math.exp(-dt / 0.012)
                alpha_q = math.exp(-dt / 0.015)
                self.id_fbk_pu = alpha_d * self.id_fbk_pu + (1.0 - alpha_d) * (u_eff_d / rs_sim)
                self.iq_fbk_pu = alpha_q * self.iq_fbk_pu + (1.0 - alpha_q) * (u_eff_q / rs_sim)
            else:  # IDLE
                self.spd_pu *= math.exp(-dt / 0.12)
                self.spd_obs_pu = self.spd_pu
                self.iq_fbk_pu *= math.exp(-dt / 0.02)
        else:
            # 停机减速
            if self.state == 5:
                self.state = 6  # RAMPDN
                self._emit_log("[I][FSM] RUN -> RAMPDN")
            dec_rate = 3.5 if (self.stop_mode == 1 and self._has_brake()) else 1.8
            if abs(self.spd_pu) <= dec_rate * dt:
                self.spd_pu = 0.0
            else:
                self.spd_pu -= math.copysign(dec_rate * dt, self.spd_pu)
            self.spd_obs_pu = self.spd_pu
            self.iq_ref_pu = 0.0
            decay_c = math.exp(-dt / 0.015)
            self.iq_fbk_pu *= decay_c
            self.id_fbk_pu *= decay_c
            self.uq_ref_pu *= decay_c
            self.ud_ref_pu *= decay_c
            if abs(self.spd_pu) < 0.002 and abs(self.iq_fbk_pu) < 0.005:
                self.spd_pu = 0.0
                self.spd_obs_pu = 0.0
                self.iq_fbk_pu = 0.0
                self.id_fbk_pu = 0.0
                if self.state != 4:
                    self.state = 4  # READY
                    self._emit_log("[I][FSM] RAMPDN -> READY (QUIESCENT=1)")
                self.quiescent = 1

        # 角度与温度更新
        mech_rps = self.spd_pu * (self.spec.spd_base_rpm / 60.0)
        d_mech_ticks = mech_rps * 65536.0 * dt
        self.mech_angle_ticks = (self.mech_angle_ticks + d_mech_ticks) % 65536.0
        self.elec_angle_ticks = (self.mech_angle_ticks * self.spec.pole_pairs) % 65536.0
        self.pos_fbk_ticks += int(round(d_mech_ticks))
        target_temp = 27.5 + 18.0 * (self.iq_fbk_pu ** 2 + self.id_fbk_pu ** 2)
        self.temp_c += (target_temp - self.temp_c) * (dt * 0.25)

    def _physics_loop(self) -> None:
        last_t = time.monotonic()
        while not self._stop_evt.is_set():
            time.sleep(0.005)
            now = time.monotonic()
            elapsed = min(0.05, max(0.0, now - last_t))
            last_t = now
            with self._lock:
                # 若 DATA 高速流正在激活，由 _data_loop 逐采样帧精确锁步推进物理时间，避免双线程重复推进
                if self.telem_group != 0 and self._has_data_telem() and ("DATA" in self._ptys):
                    continue
                rem = elapsed
                while rem > 1e-6:
                    sub = min(0.002, rem)
                    self._step_physics(sub)
                    rem -= sub

    # ------------------------------------------------------------------
    # Modbus RTU 寄存器读写映射 (CMD 通道)
    # ------------------------------------------------------------------
    def _read_u32(self, addr: int) -> tuple[int, int]:
        """返回 (exception_code, u32_val)。"""
        if (addr & 1) != 0:
            return _EXC_ILLEGAL_ADDR, 0

        # 0xFE00..0xFE2E 系统自描述区 (38 regs 基础块 + 6/10 regs 物理刻度与扩展包自描述块)
        if mt.REG_SYS_BASE <= addr <= mt.REG_SYS_EXT_CAP_MASK:
            sys_map: dict[int, int] = {
                mt.REG_SYS_MAGIC: mt.SYS_MAGIC_VAL,
                mt.REG_SYS_PROTO_VER: mt.SYS_PROTO_VER_MIN,
                mt.REG_SYS_BOARD_TAG: _pack_tag4(self.spec.board_tag),
                mt.REG_SYS_FW_VER: self.spec.fw_ver,
                mt.REG_SYS_UID32: self.spec.uid32,
                mt.REG_SYS_CHAN_CAPS: self.spec.chan_caps,
                mt.REG_SYS_MOTOR_CAPS: self.spec.motor_caps,
                mt.REG_SYS_SENSOR_TYPE: self.spec.sensor_type,
                mt.REG_SYS_SENSOR_MASK: (1 << self.spec.sensor_type),
                mt.REG_SYS_FOC_FREQ_HZ: self.spec.foc_freq_hz,
                mt.REG_SYS_POLE_PAIRS: self.spec.pole_pairs,
                mt.REG_SYS_SPD_BASE_RPM: self.spec.spd_base_rpm,
                mt.REG_SYS_SPD_MIN_PU: 0,
                mt.REG_SYS_SPD_MAX_PU: 65536,
                mt.REG_SYS_REG_TYPES: self.spec.reg_types_raw,
                mt.REG_SYS_OD_EPOCH: self.od_epoch,
                mt.REG_SYS_NVM_STATE: self.nvm_state,
                mt.REG_SYS_OD_SCHEMA_HASH: self.od_schema_hash,
                mt.REG_SYS_CORE_VER: self.spec.core_ver,
            }
            if self.spec.vbase_mv > 0 and self.spec.ibase_ma > 0:
                sys_map[mt.REG_SYS_VBASE_MV] = self.spec.vbase_mv
                sys_map[mt.REG_SYS_IBASE_MA] = self.spec.ibase_ma
                sys_map[mt.REG_SYS_PWM_SCALE] = self.spec.pwm_scale
            if self.spec.ext_profile_id or self.spec.ext_cap_mask:
                sys_map[mt.REG_SYS_EXT_PROFILE_ID] = (
                    _pack_tag4(self.spec.ext_profile_id) if self.spec.ext_profile_id else 0
                )
                sys_map[mt.REG_SYS_EXT_CAP_MASK] = self.spec.ext_cap_mask
            if addr in sys_map:
                return _EXC_OK, sys_map[addr] & 0xFFFFFFFF
            return _EXC_ILLEGAL_ADDR, 0

        # 0xFE40 外环执行频率扩展自描述区 (1 × U32 = 2 regs, RO；legacy 画像模拟旧固件未实现回退)
        if addr == mt.REG_SYS_OUTER_FREQ_HZ:
            if self.spec.key == "legacy":
                return _EXC_ILLEGAL_ADDR, 0
            eff_outer = self.spec.outer_freq_hz if self.spec.outer_freq_hz > 0 else self.spec.foc_freq_hz
            return _EXC_OK, eff_outer & 0xFFFFFFFF

        # 0xFE30..0xFE3E 首因故障冻结黑匣子快照区 (8 × U32 = 16 regs, RO)
        if mt.REG_SYS_FAULT_BASE <= addr <= mt.REG_SYS_FAULT_AUX:
            return _EXC_OK, self.fault_snap.get(addr, 0) & 0xFFFFFFFF

        # 0xFF00 协议锁
        if addr == mt.REG_LOCK_CTRL:
            return _EXC_OK, self.lock_state

        # 域 0 固定状态区 (0x0000..0x001E)
        if 0x0000 <= addr <= 0x001E:
            brake_on = self.state == 4 and self.stop_mode == 1 and self._has_brake()
            align_abs = self.spec.key != "legacy" and self.spec.sensor_type in (mt.SENSOR_HALL, mt.SENSOR_ABS_RAW)
            flags = (
                0x01
                | (0x02 if self.state == 5 else 0)
                | (0x04 if brake_on else 0)
                | (0x08 if self.state in (4, 5) else 0)
                | (0x80 if self.quiescent else 0)
                | (0x400 if align_abs else 0)
            )
            z0_map: dict[int, int] = {
                mt.REG_FAULT_CODE: self.fault_code,
                mt.REG_MAIN_STATE: self.state,
                mt.REG_SPD_OBS: int(round(self.spd_obs_pu * 65536.0)),
                mt.REG_IQ_FBK: int(round(self.iq_fbk_pu * 65536.0)),
                mt.REG_ID_FBK: int(round(self.id_fbk_pu * 65536.0)),
                mt.REG_VBUS_FBK: int(round(self.vbus_pu * 65536.0)),
                mt.REG_ELEC_ANGLE: int(self.elec_angle_ticks) & 0xFFFF,
                mt.REG_MECH_ANGLE: int(self.mech_angle_ticks) & 0xFFFF,
                mt.REG_QUIESCENT: self.quiescent,
                mt.REG_CAPS: self.spec.motor_caps,
                mt.REG_STATUS_FLAGS: flags,
                mt.REG_TEMP_DC: int(round(self.temp_c * 10.0)),
                mt.REG_POS_FBK: self.pos_fbk_ticks,
                mt.REG_IBUS_MEAS: int(round(abs(self.iq_fbk_pu * self.uq_ref_pu) * 65536.0)),
                mt.REG_SENSOR_TYPE: self.spec.sensor_type,
                mt.REG_SENSOR_CAP_MASK: (1 << self.spec.sensor_type),
            }
            if addr in z0_map:
                return _EXC_OK, z0_map[addr] & 0xFFFFFFFF
            return _EXC_ILLEGAL_ADDR, 0

        # 域 1 控制命令区 (0x0100..0x011E)
        if 0x0100 <= addr <= 0x011E:
            if addr in (mt.REG_FAULT_CLR, mt.REG_SYNC_TOKEN, mt.REG_SYS_CMD):
                return _EXC_ILLEGAL_ADDR, 0  # 只写
            if addr in (mt.REG_TELEM_GROUP, mt.REG_TELEM_DIV) and not self._has_data_telem():
                return _EXC_ILLEGAL_ADDR, 0
            if addr == mt.REG_STOP_MODE and not self._has_brake():
                return _EXC_ILLEGAL_ADDR, 0
            if addr in (mt.REG_ID_SHADOW, mt.REG_IQ_SHADOW, mt.REG_UD_SHADOW, mt.REG_UQ_SHADOW) and not self._has_vector():
                return _EXC_ILLEGAL_ADDR, 0
            z1_map: dict[int, int] = {
                mt.REG_RUN_CMD: self.run_cmd,
                mt.REG_CTRL_MODE: self.ctrl_mode,
                mt.REG_TELEM_GROUP: self.telem_group,
                mt.REG_SPD_TARGET: int(round(self.spd_target_pu * 65536.0)),
                mt.REG_POS_TARGET: self.pos_target_ticks,
                mt.REG_ID_SHADOW: int(round(self.id_shadow_pu * 65536.0)),
                mt.REG_IQ_SHADOW: int(round(self.iq_shadow_pu * 65536.0)),
                mt.REG_UD_SHADOW: int(round(self.ud_shadow_pu * 65536.0)),
                mt.REG_UQ_SHADOW: int(round(self.uq_shadow_pu * 65536.0)),
                mt.REG_OPEN_STEP: int(round(self.open_step_pu * 65536.0)),
                mt.REG_STOP_MODE: self.stop_mode,
                mt.REG_TELEM_DIV: self.telem_div,
            }
            if addr in z1_map:
                return _EXC_OK, z1_map[addr] & 0xFFFFFFFF
            return _EXC_ILLEGAL_ADDR, 0

        # 开放业务区 (由匹配到的 od_profile.json 动态提供)
        if addr in self.user_regs:
            return _EXC_OK, self.user_regs[addr] & 0xFFFFFFFF
        return _EXC_ILLEGAL_ADDR, 0

    def _write_u32(self, addr: int, val: int) -> int:
        if (addr & 1) != 0:
            return _EXC_ILLEGAL_ADDR
        if addr == mt.REG_LOCK_CTRL:
            if val not in (0, 1, 2):
                return _EXC_ILLEGAL_VAL
            self.lock_state = val
            return _EXC_OK
        if self.lock_state != 0 and addr != mt.REG_RUN_CMD:
            return _EXC_SLAVE_FAIL

        stopped = self.state in (3, 4, 7) and self.quiescent == 1
        sval = mt.u32_to_s32(val)

        if 0x0100 <= addr <= 0x011E:
            if addr == mt.REG_RUN_CMD:
                if val not in (0, 1):
                    return _EXC_ILLEGAL_VAL
                if val == 1 and self.state == 7:
                    return _EXC_BUSY_OR_STATE
                self.run_cmd = val
                return _EXC_OK
            if addr == mt.REG_FAULT_CLR:
                if val != 1:
                    return _EXC_ILLEGAL_VAL
                return _EXC_OK if self.clear_fault() else _EXC_BUSY_OR_STATE
            if addr == mt.REG_CTRL_MODE:
                if val not in mt.CTRL_MODE_NAMES:
                    return _EXC_ILLEGAL_VAL
                if self.spec.motor_caps != 0 and not (self.spec.motor_caps & (1 << (_CAP_MODE_BASE_SHIFT + val))):
                    return _EXC_ILLEGAL_ADDR
                if not stopped:
                    return _EXC_BUSY_OR_STATE
                self.ctrl_mode = val
                self._emit_log(f"[I][CTRL] CTRL_MODE -> {mt.CTRL_MODE_NAMES[val]} ({val})")
                return _EXC_OK
            if addr == mt.REG_TELEM_GROUP:
                if not self._has_data_telem():
                    return _EXC_ILLEGAL_ADDR
                if val != 0 and tp.resolve_telem_schema(val, profile=self.od_profile) is None:
                    return _EXC_ILLEGAL_VAL
                self.telem_group = val
                self._emit_log(f"[I][TELEM] TELEM_GROUP -> {val}")
                return _EXC_OK
            if addr == mt.REG_SPD_TARGET:
                pu = sval / 65536.0
                if abs(pu) > 1.0:
                    return _EXC_ILLEGAL_VAL
                self.spd_target_pu = pu
                return _EXC_OK
            if addr == mt.REG_POS_TARGET:
                self.pos_target_ticks = sval
                return _EXC_OK
            if addr in (mt.REG_ID_SHADOW, mt.REG_IQ_SHADOW, mt.REG_UD_SHADOW, mt.REG_UQ_SHADOW):
                if not self._has_vector():
                    return _EXC_ILLEGAL_ADDR
                pu = sval / 65536.0
                if abs(pu) > 1.0:
                    return _EXC_ILLEGAL_VAL
                if addr == mt.REG_ID_SHADOW:
                    self.id_shadow_pu = pu
                elif addr == mt.REG_IQ_SHADOW:
                    self.iq_shadow_pu = pu
                elif addr == mt.REG_UD_SHADOW:
                    self.ud_shadow_pu = pu
                else:
                    self.uq_shadow_pu = pu
                return _EXC_OK
            if addr == mt.REG_SYNC_TOKEN:
                if not self._has_vector():
                    return _EXC_ILLEGAL_ADDR
                if val not in (0, 1):
                    return _EXC_ILLEGAL_VAL
                if val == 1:
                    self.id_ref_pu = self.id_shadow_pu
                    self.iq_ref_pu = self.iq_shadow_pu
                    self.ud_ref_pu = self.ud_shadow_pu
                    self.uq_ref_pu = self.uq_shadow_pu
                return _EXC_OK
            if addr == mt.REG_OPEN_STEP:
                self.open_step_pu = sval / 65536.0
                return _EXC_OK
            if addr == mt.REG_STOP_MODE:
                if not self._has_brake():
                    return _EXC_ILLEGAL_ADDR
                if val not in (0, 1):
                    return _EXC_ILLEGAL_VAL
                self.stop_mode = val
                return _EXC_OK
            if addr == mt.REG_TELEM_DIV:
                if not self._has_data_telem():
                    return _EXC_ILLEGAL_ADDR
                if not (1 <= val <= 20):
                    return _EXC_ILLEGAL_VAL
                self.telem_div = val
                return _EXC_OK
            if addr == mt.REG_SYS_CMD:
                if val not in (_SYSCMD_NVM_SAVE, _SYSCMD_SOFT_RESET):
                    return _EXC_ILLEGAL_VAL
                if val == _SYSCMD_NVM_SAVE and not self._has_nvm():
                    return _EXC_ILLEGAL_ADDR
                if val == _SYSCMD_SOFT_RESET and not self._has_reset():
                    return _EXC_ILLEGAL_ADDR
                if not stopped:
                    return _EXC_BUSY_OR_STATE
                if val == _SYSCMD_NVM_SAVE:
                    self.nvm_state = 1  # IDLE, Dirty=0, LastRes=0 (OK)
                    self._emit_log("[I][NVM] Flash save OK (dual-slot ping-pong)")
                else:
                    self.run_cmd = 0
                    self.telem_group = 0
                    self.spd_target_pu = 0.0
                    self.spd_pu = 0.0
                    self.spd_obs_pu = 0.0
                    self.state = 4
                    self.quiescent = 1
                    self.fault_code = 0
                    self.od_epoch = 1
                    self._emit_log("[I][SYS] Soft reset completed -> READY")
                return _EXC_OK
            return _EXC_ILLEGAL_ADDR

        # 开放业务区写入
        if addr in self.user_regs:
            ev = self.od_entries.get(addr)
            if ev is not None:
                if not ev.writable:
                    return _EXC_ILLEGAL_ADDR
                if ev.stop_only and not stopped:
                    return _EXC_BUSY_OR_STATE
                fval = (sval / 65536.0) if ev.dtype == "Q16" else float(sval if ev.dtype in ("S32", "TEMP10") else val)
                if ev.dtype == "HALLSEQ" and mt.unpack_hall_seq(val) is None:
                    return _EXC_ILLEGAL_VAL
                vr = ev.obj.val_range
                if vr is not None:
                    if fval < vr[0] - 1e-6 or fval > vr[1] + 1e-6:
                        return _EXC_ILLEGAL_VAL
                if ev.obj.max_step is not None and addr in self.user_regs:
                    cur_raw = self.user_regs[addr]
                    cur_sval = mt.u32_to_s32(cur_raw)
                    cur_f = (cur_sval / 65536.0) if ev.dtype == "Q16" else float(cur_sval if ev.dtype in ("S32", "TEMP10") else cur_raw)
                    if abs(fval - cur_f) > ev.obj.max_step + 1e-6:
                        return _EXC_ILLEGAL_VAL
            self.user_regs[addr] = val & 0xFFFFFFFF
            self.od_epoch += 1
            if self._has_nvm() and (ev is None or ev.nvm):
                self.nvm_state = 1 | 0x100  # IDLE + Dirty=1
            self._emit_log(f"[I][OD] Write 0x{addr:04X}=0x{val & 0xFFFFFFFF:08X} (Epoch={self.od_epoch})")
            return _EXC_OK

        return _EXC_ILLEGAL_ADDR

    def _handle_modbus_frame(self, frame: bytes) -> bytes | None:
        if len(frame) < 4:
            return None
        sid = frame[0]
        if sid != self.slave_id:
            return None
        rx_crc = frame[-2] | (frame[-1] << 8)
        if mt.crc16(frame[:-2]) != rx_crc:
            return None

        fc = frame[1]

        def _err(code: int) -> bytes:
            body = bytes([sid, fc | 0x80, code])
            return body + struct.pack("<H", mt.crc16(body))

        with self._lock:
            if self.fault_mute_all:
                return None
            if self.fault_drop_next_frames > 0:
                self.fault_drop_next_frames -= 1
                return None
            if len(frame) >= 4 and self.fault_silent_addrs:
                req_addr = (frame[2] << 8) | frame[3]
                if req_addr in self.fault_silent_addrs:
                    return None

            if fc == 0x03 and len(frame) == 8:
                start = (frame[2] << 8) | frame[3]
                count = (frame[4] << 8) | frame[5]
                if count == 0 or count > 125:
                    return _err(_EXC_ILLEGAL_VAL)
                if count == 1 and start == mt.REG_LOCK_CTRL:
                    body = bytes([sid, 0x03, 2, (self.lock_state >> 8) & 0xFF, self.lock_state & 0xFF])
                    return body + struct.pack("<H", mt.crc16(body))
                if (start & 1) != 0 or (count & 1) != 0:
                    return _err(_EXC_ILLEGAL_ADDR)
                out = bytearray([sid, 0x03, count * 2])
                for off in range(0, count, 2):
                    exc, v32 = self._read_u32(start + off)
                    if exc != _EXC_OK:
                        return _err(exc)
                    lo16 = v32 & 0xFFFF
                    hi16 = (v32 >> 16) & 0xFFFF
                    out.extend([(lo16 >> 8) & 0xFF, lo16 & 0xFF, (hi16 >> 8) & 0xFF, hi16 & 0xFF])
                return bytes(out) + struct.pack("<H", mt.crc16(out))

            if fc == 0x06 and len(frame) == 8:
                addr = (frame[2] << 8) | frame[3]
                val16 = (frame[4] << 8) | frame[5]
                exc = self._write_u32(addr, val16)
                if exc != _EXC_OK:
                    return _err(exc)
                return frame  # FC06 成功原帧回显

            if fc == 0x10 and len(frame) >= 9:
                start = (frame[2] << 8) | frame[3]
                count = (frame[4] << 8) | frame[5]
                nbytes = frame[6]
                if nbytes != count * 2 or len(frame) != 9 + nbytes:
                    return _err(_EXC_ILLEGAL_VAL)
                if (start & 1) != 0 or (count & 1) != 0 or count == 0:
                    return _err(_EXC_ILLEGAL_ADDR)
                for off in range(0, count, 2):
                    idx = 7 + off * 2
                    lo16 = (frame[idx] << 8) | frame[idx + 1]
                    hi16 = (frame[idx + 2] << 8) | frame[idx + 3]
                    v32 = ((hi16 << 16) | lo16) & 0xFFFFFFFF
                    exc = self._write_u32(start + off, v32)
                    if exc != _EXC_OK:
                        return _err(exc)
                body = bytes([sid, 0x10, frame[2], frame[3], frame[4], frame[5]])
                return body + struct.pack("<H", mt.crc16(body))

            return _err(_EXC_ILLEGAL_FUNC)

    # ------------------------------------------------------------------
    # 三通道 PTY 后台循环
    # ------------------------------------------------------------------
    def _cmd_loop(self) -> None:
        mfd = self._ptys["CMD"][0]
        rx_buf = bytearray()
        while not self._stop_evt.is_set():
            try:
                rlist, _, _ = select.select([mfd], [], [], 0.02)
            except (OSError, ValueError):
                break
            if not rlist:
                if rx_buf:
                    # 帧间隔超时后丢弃残留噪声字节
                    rx_buf.clear()
                continue
            try:
                chunk = os.read(mfd, 512)
            except OSError as e:
                if e.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.EIO):
                    time.sleep(0.01)
                    continue
                break
            if not chunk:
                continue
            rx_buf.extend(chunk)
            # 尝试提取完整 Modbus RTU 帧（容忍前导 ?PMSM:ID\n 探针噪声）
            while len(rx_buf) >= 8:
                # 跳过非本从机地址字节（如 DATA/LOG 探测发出的 '?PMSM:ID\n'）
                if rx_buf[0] != self.slave_id:
                    del rx_buf[0]
                    continue
                fc = rx_buf[1]
                if fc in (0x03, 0x06):
                    frame_len = 8
                elif fc == 0x10:
                    if len(rx_buf) < 9:
                        break
                    frame_len = 9 + rx_buf[6]
                    if frame_len > 256:
                        del rx_buf[0]
                        continue
                else:
                    del rx_buf[0]
                    continue
                if len(rx_buf) < frame_len:
                    break
                cand = bytes(rx_buf[:frame_len])
                resp = self._handle_modbus_frame(cand)
                if resp is not None:
                    del rx_buf[:frame_len]
                    _write_all_pty(mfd, resp, timeout_s=0.1)
                else:
                    del rx_buf[0]

    def _build_data_id_frame(self) -> bytes:
        body = struct.pack(
            "<2BHBB6I",
            0xAA,
            0x55,
            0,
            tp.BIN_SCHEMA_CHAN_ID,
            tp.CHAN_ROLE_DATA,
            mt.SYS_MAGIC_VAL,
            mt.SYS_PROTO_VER_MIN,
            _pack_tag4(self.spec.board_tag),
            self.spec.fw_ver,
            self.spec.uid32,
            self.spec.chan_caps,
        )
        crc = tp.crc16_modbus(body)
        return body + struct.pack("<H", crc)

    def _build_telem_frame(self, group_id: int) -> bytes:
        div = max(1, self.telem_div)
        self._step_physics(float(div) / float(max(1, self.spec.foc_freq_hz)))
        seq = self._seq & 0xFFFF
        self._seq = (self._seq + div) & 0xFFFF
        n = random.gauss(0.0, 0.0012)
        e_deg_rad = (self.elec_angle_ticks / 65536.0) * 2.0 * math.pi
        ia = self.iq_fbk_pu * math.cos(e_deg_rad)
        ib = self.iq_fbk_pu * math.cos(e_deg_rad - 2.0 * math.pi / 3.0)
        ic = -(ia + ib)

        obs_mode = 1 if abs(self.spd_pu) > 0.01 else 0
        obs_flags = (self.state & 0x0F) | ((obs_mode & 0x03) << 4) | (0x80 if obs_mode == 1 else 0x00)
        sc = tp.resolve_telem_schema(group_id, profile=self.od_profile)
        code = sc.code if sc is not None else ""

        if group_id == 16:  # BIN_ADRC / BIN_CTRL (12ch 32B, 统一 obs_v2 flags)
            payload = struct.pack(
                "<11hH",
                _clamp_i16(self.spd_target_pu * tp.Q14_SCALE),
                _clamp_i16((self.spd_pu + n) * tp.Q14_SCALE),
                _clamp_i16((self.spd_pu + n * 0.3) * tp.Q14_SCALE),
                _clamp_i16((self.spd_obs_pu + n * 0.5) * tp.Q14_SCALE),
                _clamp_i16(self.dist_obs_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_ref_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_fbk_pu * tp.Q14_SCALE),
                _clamp_i16((self.iq_fbk_pu + n) * tp.Q14_SCALE),
                _clamp_i16((self.id_fbk_pu + n) * tp.Q14_SCALE),
                _clamp_i16(self.uq_ref_pu * tp.Q14_SCALE),
                _clamp_i16(self.ud_ref_pu * tp.Q14_SCALE),
                _clamp_u16(self.elec_angle_ticks),
            )
            body = struct.pack("<2BHBB", 0xAA, 0x55, seq, 16, obs_flags) + payload
            return body + struct.pack("<H", tp.crc16_modbus(body))

        if group_id == 17:  # BIN_INNER (12ch 32B, 统一 obs_v2 flags)
            pwm_a = _clamp_u16(2000.0 + 1500.0 * math.sin(e_deg_rad))
            pwm_b = _clamp_u16(2000.0 + 1500.0 * math.sin(e_deg_rad - 2.0 * math.pi / 3.0))
            pwm_c = _clamp_u16(2000.0 + 1500.0 * math.sin(e_deg_rad + 2.0 * math.pi / 3.0))
            payload = struct.pack(
                "<9h3H",
                _clamp_i16(ia * tp.Q14_SCALE),
                _clamp_i16(ib * tp.Q14_SCALE),
                _clamp_i16(ic * tp.Q14_SCALE),
                _clamp_i16(self.id_ref_pu * tp.Q14_SCALE),
                _clamp_i16(self.id_fbk_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_ref_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_fbk_pu * tp.Q14_SCALE),
                _clamp_i16(self.ud_ref_pu * tp.Q14_SCALE),
                _clamp_i16(self.uq_ref_pu * tp.Q14_SCALE),
                pwm_a,
                pwm_b,
                pwm_c,
            )
            body = struct.pack("<2BHBB", 0xAA, 0x55, seq, 17, obs_flags) + payload
            return body + struct.pack("<H", tp.crc16_modbus(body))

        if code == "bin_hall_geo":  # 板级自定义 BIN_HALL_GEO (hall_v2 4-bit MainState，兼容旧 hall_v1)
            sector = int((self.elec_angle_ticks % 65536.0) // (65536.0 / 6.0)) % 6
            fl_layout = sc.flags_layout if sc is not None else "hall_v2"
            if fl_layout == "hall_v1":
                hall_flags = (self.state & 0x07) | (((sector + 1) & 0x07) << 3) | (0x80 if obs_mode == 1 else 0x00)
            else:
                new_edge_bit = 0x80 if (obs_mode == 1 and (seq % 8) == 0) else 0x00
                hall_flags = (self.state & 0x0F) | (((sector + 1) & 0x07) << 4) | new_edge_bit
            step_foc_ticks = float(self.spec.foc_freq_hz) / max(1.0, abs(self.spd_pu) * (self.spec.spd_base_rpm / 60.0) * 6.0 * self.spec.pole_pairs)
            step_per_q8 = int(max(256, min(0x7FFFFFFF, round(step_foc_ticks * 256.0))))
            step_el_q8 = int((self.elec_angle_ticks % (65536.0 / 6.0)) / (65536.0 / 6.0) * step_per_q8)
            hdir = 1 if self.spd_pu >= 0.0 else -1
            payload = struct.pack(
                "<2I2H5hBb",
                step_per_q8,
                step_el_q8,
                _clamp_u16(self.elec_angle_ticks),
                _clamp_u16(self.mech_angle_ticks),
                _clamp_i16(self.spd_pu * tp.Q14_SCALE),
                _clamp_i16(self.spd_obs_pu * tp.Q14_SCALE),
                _clamp_i16(self.dist_obs_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_ref_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_fbk_pu * tp.Q14_SCALE),
                sector,
                hdir,
            )
            body = struct.pack("<2BHBB", 0xAA, 0x55, seq, group_id, hall_flags) + payload
            return body + struct.pack("<H", tp.crc16_modbus(body))

        if code == "bin_cb_adrc":
            payload = struct.pack(
                "<10h2H",
                _clamp_i16(self.spd_target_pu * tp.Q14_SCALE),
                _clamp_i16((self.spd_pu + n) * tp.Q14_SCALE),
                _clamp_i16((self.spd_pu + n * 0.3) * tp.Q14_SCALE),
                _clamp_i16((self.spd_obs_pu + n * 0.5) * tp.Q14_SCALE),
                _clamp_i16(self.dist_obs_pu * tp.Q14_SCALE),
                _clamp_i16(self.spd_pu * tp.Q14_SCALE),
                _clamp_i16(self.iq_ref_pu * tp.Q14_SCALE),
                _clamp_i16((self.iq_fbk_pu + n) * tp.Q14_SCALE),
                _clamp_i16((self.id_fbk_pu + n) * tp.Q14_SCALE),
                _clamp_i16(self.uq_ref_pu * tp.Q14_SCALE),
                _clamp_u16(self.elec_angle_ticks),
                _clamp_u16(self.elec_angle_ticks),
            )
            body = struct.pack("<2BHBB", 0xAA, 0x55, seq, group_id, obs_flags) + payload
            return body + struct.pack("<H", tp.crc16_modbus(body))

        if code == "bin_cb_enc_cal":
            payload = struct.pack(
                "<2I4H3h2B",
                5120,
                2560,
                _clamp_u16(self.elec_angle_ticks),
                _clamp_u16(self.elec_angle_ticks),
                _clamp_u16(self.mech_angle_ticks),
                _clamp_u16(self.mech_angle_ticks),
                _clamp_i16((self.spd_pu + n) * tp.Q14_SCALE),
                _clamp_i16((self.spd_pu + n * 0.3) * tp.Q14_SCALE),
                _clamp_i16(self.spd_pu * tp.Q14_SCALE),
                0,
                2,
            )
            body = struct.pack("<2BHBB", 0xAA, 0x55, seq, group_id, obs_flags) + payload
            return body + struct.pack("<H", tp.crc16_modbus(body))

        # JustFloat 4ch (1..5 标准组 + 8..15 板级自定义组)
        if group_id == 1:
            vals = (self.spd_target_pu * 65536.0, (self.spd_pu + n) * 65536.0, self.spd_obs_pu * 65536.0, self.dist_obs_pu * 65536.0)
        elif group_id == 2:
            vals = (self.spd_obs_pu * 65536.0, self.dist_obs_pu * 65536.0, self.iq_ref_pu * 65536.0, self.iq_fbk_pu * 65536.0)
        elif group_id == 3:
            vals = (self.iq_ref_pu * 65536.0, (self.iq_fbk_pu + n) * 65536.0, self.id_fbk_pu * 65536.0, self.uq_ref_pu * 65536.0)
        elif group_id == 4:
            vals = (ia * 65536.0, ib * 65536.0, ic * 65536.0, self.elec_angle_ticks)
        elif group_id == 5:
            vals = (
                2000.0 + 1500.0 * math.sin(e_deg_rad),
                2000.0 + 1500.0 * math.sin(e_deg_rad - 2.0 * math.pi / 3.0),
                2000.0 + 1500.0 * math.sin(e_deg_rad + 2.0 * math.pi / 3.0),
                self.vbus_pu * 65536.0,
            )
        elif code == "jf_cb_spd_gt":
            vals = (self.spd_target_pu * 65536.0, (self.spd_pu + n) * 65536.0, self.spd_obs_pu * 65536.0, self.spd_pu * 65536.0)
        elif code == "jf_cb_enc_gt":
            vals = (self.elec_angle_ticks, self.elec_angle_ticks, 0.0, 5120.0)
        else:
            sector = float(int((self.elec_angle_ticks % 65536.0) // (65536.0 / 6.0)) % 6)
            vals = (sector, 5120.0, self.elec_angle_ticks, self.mech_angle_ticks)
        return struct.pack("<4f", *vals) + tp.JUSTFLOAT_TAIL

    def _data_loop(self) -> None:
        mfd = self._ptys["DATA"][0]
        probe_buf = bytearray()
        next_batch_t = time.monotonic()
        frame_accum = 0.0
        while not self._stop_evt.is_set():
            # 1. 处理 ?PMSM:ID\n 只读探针握手
            try:
                rlist, _, _ = select.select([mfd], [], [], 0.008)
            except (OSError, ValueError):
                break
            if rlist:
                try:
                    chunk = os.read(mfd, 256)
                except OSError:
                    chunk = b""
                if chunk:
                    probe_buf.extend(chunk)
                    if b"?PMSM:ID" in probe_buf:
                        probe_buf.clear()
                        _write_all_pty(mfd, self._build_data_id_frame(), timeout_s=0.1)
                    elif len(probe_buf) > 128:
                        del probe_buf[:-32]

            # 2. 按 foc_freq_hz / div 实时分批推送遥测帧（每 8 ms 合批 ≤24 帧，避免超过 PTY 1 KB 缓冲）
            now = time.monotonic()
            if now >= next_batch_t:
                dt_batch = min(0.03, now - next_batch_t + 0.008)
                next_batch_t = now + 0.008
                with self._lock:
                    gid = self.telem_group
                    div = max(1, self.telem_div)
                    if gid != 0 and self._has_data_telem():
                        eff_hz = float(self.spec.foc_freq_hz) / float(div)
                        frame_accum += eff_hz * dt_batch
                        n_frames = min(24, int(frame_accum))
                        frame_accum -= n_frames
                        out = bytearray()
                        for _ in range(n_frames):
                            out.extend(self._build_telem_frame(gid))
                    else:
                        frame_accum = 0.0
                        out = bytearray()
                if out:
                    _write_all_pty(mfd, bytes(out), timeout_s=0.05)

    def _log_loop(self) -> None:
        mfd = self._ptys["LOG"][0]
        probe_buf = bytearray()
        ver_s = mt.decode_fw_ver(self.spec.fw_ver).lstrip("v")
        id_line = f"[I][ID] PMSM3 CH=LOG TAG={self.spec.board_tag} VER={ver_s} UID={self.spec.uid32:08X}\r\n".encode("ascii")
        while not self._stop_evt.is_set():
            try:
                rlist, _, _ = select.select([mfd], [], [], 0.04)
            except (OSError, ValueError):
                break
            if rlist:
                try:
                    chunk = os.read(mfd, 256)
                except OSError:
                    chunk = b""
                if chunk:
                    probe_buf.extend(chunk)
                    if b"?PMSM:ID" in probe_buf:
                        probe_buf.clear()
                        _write_all_pty(mfd, id_line, timeout_s=0.1)
                    elif len(probe_buf) > 128:
                        del probe_buf[:-32]

            lines_to_send: list[str] = []
            with self._lock:
                if self._log_queue:
                    lines_to_send = self._log_queue
                    self._log_queue = []
            if lines_to_send:
                payload = "".join(lines_to_send).encode("utf-8", errors="replace")
                _write_all_pty(mfd, payload, timeout_s=0.05)


def _prompt_profile_interactive() -> str | None:
    """在终端交互式选择虚拟固件画像模式，返回 profile 键名或 None（退出）。"""
    menu = (
        ("1", "full", "全功能官方评估板 (CMD+DATA+LOG, ADRC+Hall, NVM+软复位, 2 kHz 波形)"),
        ("2", "release", "裁剪产品发行板   (仅 CMD + NVM + 软复位，无 DATA/LOG)"),
        ("3", "minimal", "极简纯 RAM 固件  (仅 CMD + 速度模式，无 NVM/软复位/相电流/温度/刹车/矢量)"),
        ("4", "legacy", "旧原型兜底固件   (0xFE0A=0, 0xFE0C=0 宽松兼容)"),
    )
    key_map = {num: name for num, name, _ in menu}
    name_set = {name for _, name, _ in menu}

    print("=" * 72)
    print("  PMSM 虚拟固件板卡仿真 — 请选择固件画像模式")
    print("=" * 72)
    for num, name, desc in menu:
        print(f"  [{num}] {name:<8s} {desc}")
    print("  [q] 退出")
    print("=" * 72)

    while True:
        try:
            raw = input("请选择模式 [1~4, 回车默认 1 | q=退出]: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return None
        if raw == "":
            return "full"
        if raw in ("q", "quit", "exit"):
            return None
        if raw in key_map:
            return key_map[raw]
        if raw in name_set:
            return raw
        print("  无效输入，请输入 1~4（或 full / release / minimal / legacy），输入 q 退出。")


def main(argv: list[str] | None = None) -> int:
    if os.name == "nt":
        print("虚拟串口板卡仿真器依赖 POSIX 伪终端 (pty.openpty)，当前仅支持 macOS / Linux。")
        return 1

    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py sim",
        description="PMSM Workbench 离线虚拟三通道固件仿真器（免硬件验收 UI、能力裁剪与实时波形）",
    )
    parser.add_argument(
        "-p",
        "--profile",
        choices=("full", "release", "minimal", "legacy"),
        default="full",
        help="选择虚拟固件画像 (默认 full): full=全功能评估板, release=无DATA/LOG产品板, minimal=极简纯RAM无软复位, legacy=0xFE0A=0兼容兜底",
    )
    parser.add_argument("--select", action="store_true", help="启动前先在终端交互式选择固件画像模式")
    parser.add_argument("--tag", type=str, default=None, help="覆盖 4 字节 BOARD_TAG (如 C562 / R485 / DEMO)")
    parser.add_argument("--id", type=int, default=1, help="Modbus 从机站号 (默认 1)")
    parser.add_argument("--gui", action="store_true", help="自动注入 PMSM_VIRTUAL_PORTS 并拉起 PMSM Workbench 桌面端，关窗自动退出")
    args = parser.parse_args(argv)

    profile_name = args.profile
    if args.select:
        chosen = _prompt_profile_interactive()
        if chosen is None:
            print("已取消启动。")
            return 0
        profile_name = chosen

    spec = build_profile_spec(profile_name, board_tag_override=args.tag)
    board = VirtualPMSMBoard(spec, slave_id=args.id)
    ports = board.start()
    env_val = board.virtual_ports_env_value()

    print("=" * 70)
    print(f"  PMSM 虚拟固件板卡已就绪  [画像: {spec.key}]")
    print(f"  说明: {spec.desc}")
    print(f"  铭牌: TAG={spec.board_tag}  UID=0x{spec.uid32:08X}  FOC={spec.foc_freq_hz} Hz  SlaveID={args.id}")
    print(f"  通道能力 (0xFE0A): {mt.format_chan_caps(spec.chan_caps)}")
    for role in ("CMD", "DATA", "LOG"):
        if role in ports:
            print(f"  虚拟 {role:<4s} 串口 : {ports[role]}")
    print("=" * 70)

    def _handle_sig(_sig: int, _frame: Any) -> None:
        board.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    try:
        if args.gui:
            print("正在拉起 PMSM Workbench（打开后直接点击顶栏「自动连接」即可）...")
            env = dict(os.environ)
            env["PMSM_VIRTUAL_PORTS"] = env_val
            wb_script = str(Path(__file__).resolve().parent / "pmsm_workbench.py")
            rc = subprocess.call([sys.executable, wb_script], env=env)
            return rc

        print("提示：可在另一终端执行以下命令直接拉起上位机连接本虚拟板卡：")
        print(f'  PMSM_VIRTUAL_PORTS="{env_val}" {sys.executable} {Path(__file__).resolve().parent / "pmsm_workbench.py"}')
        print("\n交互命令: fault (注入故障) | clear (清故障) | status (看状态) | q (退出)")
        while True:
            try:
                cmd = input("sim> ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "fault":
                board.inject_fault(0x0004)
                print("  已注入故障 FAULT=0x0004 (过流模拟)")
            elif cmd == "clear":
                ok = board.clear_fault()
                print("  已清除故障 -> READY" if ok else "  当前未处于 FAULT 态")
            elif cmd in ("status", "st", "s"):
                with board._lock:
                    print(
                        f"  STATE={tp.MAIN_STATE_NAMES.get(board.state, board.state)} "
                        f"Spd={board.spd_obs_pu:+.3f} PU (Ref={board.spd_target_pu:+.3f}) "
                        f"Iq={board.iq_fbk_pu:+.3f} PU Temp={board.temp_c:.1f}C "
                        f"Telem={board.telem_group}/div={board.telem_div} Epoch={board.od_epoch}"
                    )
            elif cmd:
                print("  支持命令: fault | clear | status | q")
    finally:
        board.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
