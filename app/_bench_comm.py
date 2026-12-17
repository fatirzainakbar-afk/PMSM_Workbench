#!/usr/bin/env python3
"""
PMSM SDK V3 台架公共双口通信、状态模型与安全急停底座
===================================================================
仅供 `app/pmsm_cli.py` 及其内部功能模块复用：
  - SDK V3 能力位、状态位、故障掩码、域 0 采样模型与入口快照模型
  - POSIX/Windows 终端非阻塞单键急停监听器 (`KeyWatcher`)
  - 双口通道封装 (`ModbusDriver` + `DebugPort`)，均兼容 TTL / RS-485 / USB-CDC 断链重连
  - 交互式双口显式串口选择器 (`select_port`)
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import os
from pathlib import Path
import re
import sys
import threading
import time
from typing import Any

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _modbus_core as mt  # noqa: E402
import _telem_proto as tp  # noqa: E402
import _transport as tr  # noqa: E402

# ============================================================
# 协议常量与 SDK V3 位定义 (mtr_core_types.h / app_dict.h)
# ============================================================
JUSTFLOAT_TAIL = tp.JUSTFLOAT_TAIL
DEBUG_RAW_BUF_MAX = 4096
SERIAL_REOPEN_SETTLE_S = 0.15

_IO_DISCONNECT_TOKENS = (
    "device not configured",
    "disconnected",
    "no such file",
    "input/output error",
    "not connected",
    "bad file descriptor",
    "port is closed",
    "returned no data",
    "broken pipe",
    "connection reset",
    "connection refused",
    "(eof)",
)

# V3 能力位 (0x0012 CAPS)
CAP_HW_PHASE_CUR = 1 << 0
CAP_HW_TEMP = 1 << 2
CAP_HW_BRAKE = 1 << 5
CAP_FBK_ANGLE = 1 << 8
CAP_FBK_SPD_DIRECT = 1 << 10
CAP_MODE_BASE_SHIFT = 16
CAP_FEAT_OFFSET_CALIB = 1 << 24

# V3 运行状态位 (0x0014 STATUS_FLAGS)
STAT_BRAKE_ACTIVE = 1 << 2
STAT_DRIVE_ALLOWED = 1 << 3
STAT_FAULT_RESETTABLE = 1 << 5
STAT_QUIESCENT = 1 << 7
STAT_OFFSET_VALID = 1 << 8

# 故障位 (0x0000 FAULT_CODE)
FAULT_BIT_SENSOR = 1 << 8

# 状态机枚举 (0x0002 MAIN_STATE)
STATE_IDLE = 3
STATE_READY = 4
STATE_RUN = 5
STATE_RAMPDN = 6
STATE_FAULT = 7

# 写入后会触发传感器重组态/短时退出 QUIESCENT 的寄存器
SENSOR_MUTATING_REGS: tuple[int, ...] = (
    mt.REG_SENSOR_OFFSET,
    mt.REG_SENSOR_INVERT,
    mt.REG_HALL_CW_SEQ,
)


# ============================================================
# 异常与数据模型
# ============================================================
class UserQuitError(Exception):
    """用户在交互提示中选择安全退出。"""


class BenchAbort(Exception):
    """致命安全或硬件异常，立即阻断后续高风险阶段。"""


@dataclass
class CaseResult:
    case_id: str
    group: str
    title: str
    status: str  # PASS | WARN | FAIL | SKIP | ABORT | BLOCKED
    detail: str
    elapsed_s: float


@dataclass
class Zone0Sample:
    ts: float
    fault: int
    state: int
    spd_pu: float
    iq_pu: float
    id_pu: float
    vbus_pu: float
    elec_ticks: int
    mech_ticks: int
    quiescent: int
    caps: int
    status_flags: int
    temp_c: float
    pos_fbk: int
    ibus_pu: float = 0.0
    sensor_type: int = 0
    sensor_cap_mask: int = 0
    od_epoch: int = 0
    nvm_state: int = 0


@dataclass
class SysIdentity:
    """SDK 统一高地址系统自描述块 (`0xFE00..0xFE24`, 19 × U32 = 38 regs)。"""
    fw_ver: int
    board_tag: int
    caps: int
    sensor_type: int
    sensor_mask: int
    foc_freq_hz: int
    pole_pairs: int
    spd_base_rpm: int
    spd_min_pu: float
    spd_max_pu: float
    reg_types_raw: int
    magic: int = mt.SYS_MAGIC_VAL
    proto_ver: int = mt.SYS_PROTO_VER_MIN
    uid32: int = 0
    chan_caps: int = 0
    od_epoch: int = 1
    nvm_state: int = 0
    od_schema_hash: int = 0
    core_ver: int = 0

    @property
    def od_schema_hash_hex(self) -> str:
        return f"0x{self.od_schema_hash & 0xFFFFFFFF:08X}"

    @property
    def pos_reg_type(self) -> int:
        return (self.reg_types_raw >> 24) & 0xFF

    @property
    def fw_ver_str(self) -> str:
        return mt.decode_fw_ver(self.fw_ver)

    @property
    def core_ver_str(self) -> str:
        return mt.decode_fw_ver(self.core_ver) if self.core_ver else "—"

    @property
    def proto_ver_str(self) -> str:
        return mt.decode_fw_ver(self.proto_ver)

    @property
    def board_tag_str(self) -> str:
        return mt.decode_board_tag(self.board_tag)

    @property
    def uid32_hex(self) -> str:
        return f"0x{self.uid32 & 0xFFFFFFFF:08X}"

    @property
    def spd_reg_type(self) -> int:
        return (self.reg_types_raw >> 16) & 0xFF

    @property
    def spd_algo_key(self) -> str:
        t = self.spd_reg_type
        if t == 4:
            return "lsef"
        if t == 1:
            return "pi"
        return "unknown"

    @property
    def has_data_telem(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_DATA_TELEM)

    @property
    def has_log_uart(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_LOG_STREAM)

    @property
    def has_sys_nvm(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_SYS_NVM)

    @property
    def has_sys_reset(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_SYS_RESET)

    @property
    def has_sys_abs_mtp(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_SYS_ABS_MTP)

    @property
    def has_telem_bin32(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_TELEM_BIN32)

    @property
    def has_telem_jf4(self) -> bool:
        return bool(self.chan_caps & mt.CHAN_CAP_TELEM_JF4)


Zone4Identity = SysIdentity


@dataclass(frozen=True)
class PortProbeResult:
    """单串口只读身份探测结果（用于 CLI probe 与 Workbench 启动自动发现配对）。"""
    device: str
    port_label: str
    role: str  # "CMD" | "DATA" | "LOG" | "UNKNOWN"
    board_tag: str = ""
    fw_ver_str: str = ""
    uid32: int = 0
    baudrate: int = 115200
    slave_id: int = 1
    sys_ident: SysIdentity | None = None
    chan_info: tp.ChanIdInfo | None = None
    od_schema_hash: int = 0
    detail: str = ""

    @property
    def uid32_hex(self) -> str:
        return f"0x{self.uid32 & 0xFFFFFFFF:08X}" if self.uid32 else "0x00000000"


@dataclass
class BoardSnapshot:
    caps: int
    sensor_type: int
    sensor_cap_mask: int
    ctrl_mode: int
    stop_mode: int | None
    telem_group: int | None
    vf_step: int | None
    pos_target: int | None
    domain2: dict[int, int]
    domain3: dict[int, int]
    has_temp: bool = False


# ============================================================
# 整数环绕辅助
# ============================================================
def wrap_delta_u16(cur: int, prev: int) -> int:
    diff = (cur - prev) & 0xFFFF
    return diff - 0x10000 if diff >= 0x8000 else diff


def wrap_delta_s32(cur: int, prev: int) -> int:
    return mt.u32_to_s32((cur - prev) & 0xFFFFFFFF)


# ============================================================
# 终端非阻塞单键监听（用于运行期即时急停）
# ============================================================
class KeyWatcher:
    """在 POSIX/Windows 终端中以非阻塞逐字符方式检测急停按键。"""

    def __init__(self) -> None:
        self._fd: int | None = None
        self._old_attrs: Any = None

    def __enter__(self) -> KeyWatcher:
        if os.name != "nt" and sys.stdin.isatty():
            import termios

            self._fd = sys.stdin.fileno()
            self._old_attrs = termios.tcgetattr(self._fd)
            attrs = termios.tcgetattr(self._fd)
            # 关闭规范模式与回显，保留 ISIG 使 Ctrl+C 仍立即生效
            attrs[3] &= ~(termios.ICANON | termios.ECHO)
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self._fd is not None and self._old_attrs is not None:
            import termios

            termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_attrs)
        self._fd = None
        self._old_attrs = None

    def poll_key(self) -> str | None:
        if os.name == "nt":
            import msvcrt  # type: ignore[import-not-found]

            if msvcrt.kbhit():
                return msvcrt.getwch()
            return None
        if self._fd is None:
            return None
        import select

        ready, _, _ = select.select([self._fd], [], [], 0.0)
        if not ready:
            return None
        data = os.read(self._fd, 1)
        return data.decode("utf-8", errors="ignore") if data else None

    def drain(self) -> None:
        while self.poll_key() is not None:
            pass

    def check_estop(self) -> str | None:
        ch = self.poll_key()
        if ch in (" ", "x", "X", "\r", "\n", "\x03"):
            return "SPACE" if ch == " " else ("ENTER" if ch in ("\r", "\n") else ch)
        return None


# ============================================================
# 调试串口封装（纯只读异步 ASCII 日志采集，自动剥离二进制残片与断链重连）
# ============================================================
def _is_printable_ascii_byte(val: int) -> bool:
    return val == 0x09 or 0x20 <= val <= 0x7E


def _find_line_break(buf: bytearray) -> int:
    for idx, val in enumerate(buf):
        if val in (0x0A, 0x0D):
            return idx
    return -1


def _decode_clean_ascii_line(raw_line: bytes) -> str:
    """提取干净 ASCII 文本行；含二进制/换向脏字节时仅挽救末次脏字节后的 `[...` 日志正文。"""
    if not raw_line:
        return ""
    last_bad = -1
    for idx, val in enumerate(raw_line):
        if not _is_printable_ascii_byte(val):
            last_bad = idx
    if last_bad < 0:
        return raw_line.decode("ascii")
    bracket = raw_line.find(b"[", last_bad + 1)
    if bracket < 0:
        return ""
    return raw_line[bracket:].decode("ascii")


def _looks_like_io_disconnect(msg: str) -> bool:
    low = msg.lower()
    return any(tok in low for tok in _IO_DISCONNECT_TOKENS)


class DebugPort:
    """后台纯只读采集调试口 ASCII 文本日志（自动剥离二进制帧，不向固件发送任何命令）。"""

    def __init__(self, device: str, baudrate: int, node_addr: int, echo: bool = True) -> None:
        self.device = device
        self.baudrate = baudrate
        self.node_addr = node_addr & 0xFF
        self.echo = echo
        self._ser: Any = None
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._io_lock = threading.Lock()
        self._lines: deque[tuple[int, str]] = deque(maxlen=1000)
        self._seq = 0
        self._raw_buf = bytearray()
        self.telem_frames_dropped = 0
        self.had_io_error = False
        self.disconnect_count = 0

    @property
    def is_open(self) -> bool:
        return self._ser is not None and bool(getattr(self._ser, "is_open", False))

    def _mark_io_error(self) -> None:
        with self._lock:
            if not self.had_io_error:
                self.had_io_error = True
                self.disconnect_count += 1

    def open(self, *, settle_s: float = 0.0) -> tuple[bool, str]:
        try:
            ser = tr.open_byte_stream(self.device, baudrate=self.baudrate, timeout=0.05)
        except Exception as exc:
            self._ser = None
            return False, str(exc)

        if settle_s > 0.0:
            time.sleep(settle_s)
        try:
            ser.reset_input_buffer()
        except Exception:
            pass

        with self._lock:
            self._ser = ser
            self._raw_buf.clear()
            self.had_io_error = False
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._reader_loop, name="debug-port-reader", daemon=True)
        self._thread.start()
        return True, ""

    def close(self) -> None:
        self._stop_evt.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=0.4)
            self._thread = None
        ser = self._ser
        self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def reconnect(self, timeout_s: float = 4.0, settle_s: float = SERIAL_REOPEN_SETTLE_S) -> bool:
        with self._io_lock:
            self.close()
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                ok, _ = self.open(settle_s=settle_s)
                if ok:
                    return True
                time.sleep(0.2)
            return False

    def ensure_connected(self, timeout_s: float = 3.0) -> bool:
        if self.is_open and not self.had_io_error:
            return True
        return self.reconnect(timeout_s=timeout_s)

    def _push_line(self, text: str) -> None:
        line = text.rstrip("\r\n")
        if not line:
            return
        with self._lock:
            self._seq += 1
            self._lines.append((self._seq, line))
        if self.echo:
            print(f"\r\033[K    [DBG] {line}")

    def _feed_raw_bytes(self, chunk: bytes) -> None:
        """按出现顺序从原始字节流中剥离 VOFA+ JustFloat 二进制帧并切出纯净 ASCII 日志行。"""
        buf = self._raw_buf
        buf.extend(chunk)
        while buf:
            jf_idx = buf.find(JUSTFLOAT_TAIL)
            nl_idx = _find_line_break(buf)
            if jf_idx >= 0 and (nl_idx < 0 or jf_idx < nl_idx):
                del buf[: jf_idx + len(JUSTFLOAT_TAIL)]
                self.telem_frames_dropped += 1
                continue
            if nl_idx >= 0:
                raw_line = bytes(buf[:nl_idx])
                end_idx = nl_idx + 1
                if end_idx < len(buf) and buf[nl_idx] == 0x0D and buf[end_idx] == 0x0A:
                    end_idx += 1
                del buf[:end_idx]
                line = _decode_clean_ascii_line(raw_line)
                if line:
                    self._push_line(line)
                continue
            if len(buf) > DEBUG_RAW_BUF_MAX:
                del buf[: -(len(JUSTFLOAT_TAIL) - 1)]
            break

    def _reader_loop(self) -> None:
        while not self._stop_evt.is_set():
            ser = self._ser
            if ser is None:
                break
            try:
                chunk = ser.read(256)
            except Exception:
                self._mark_io_error()
                break
            if not chunk:
                continue
            self._feed_raw_bytes(chunk)

    def mark(self) -> int:
        with self._lock:
            return self._seq

    def lines_since(self, mark_seq: int) -> list[str]:
        with self._lock:
            return [line for seq, line in self._lines if seq > mark_seq]

    def wait_pattern(self, pattern: str, after_mark: int, timeout_s: float) -> re.Match[str] | None:
        regex = re.compile(pattern)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for line in self.lines_since(after_mark):
                m = regex.search(line)
                if m is not None:
                    return m
            if self.had_io_error:
                return None
            time.sleep(0.02)
        return None


# ============================================================
# Modbus RTU 事务包装
# ============================================================
class ModbusDriver:
    """对 pymodbus 串口客户端的精简事务封装，统一区分 Modbus 协议异常码与传输层断联。"""

    def __init__(
        self,
        port: str,
        baudrate: int,
        slave_id: int,
        timeout_s: float = 0.6,
        inter_frame_s: float = 0.0,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.slave_id = slave_id
        self.timeout_s = timeout_s
        self.inter_frame_s = max(0.0, inter_frame_s)
        self.client: Any = None
        self.had_io_error = False
        self.disconnect_count = 0
        self._last_tx_end = 0.0
        self._lock: threading.RLock = threading.RLock()

    def attach_lock(self, lock: threading.RLock) -> None:
        """绑定外部可重入总线锁（供 ModbusService 与 BenchRunner 共享同一串口临界区，消除并发交错发帧）。"""
        self._lock = lock

    def lock(self) -> threading.RLock:
        return self._lock

    def _mark_io_error(self) -> None:
        if not self.had_io_error:
            self.had_io_error = True
            self.disconnect_count += 1

    def _wait_inter_frame(self) -> None:
        if self.inter_frame_s > 0.0 and self._last_tx_end > 0.0:
            rem = (self._last_tx_end + self.inter_frame_s) - time.monotonic()
            if rem > 0.0:
                time.sleep(rem)

    def connect(self, *, settle_s: float = 0.0) -> bool:
        with self._lock:
            try:
                self.client = tr.create_modbus_client(
                    self.port,
                    baudrate=self.baudrate,
                    timeout_s=self.timeout_s,
                )
            except Exception:
                self.client = None
                return False
            ok = bool(self.client.connect())
            if ok:
                if settle_s > 0.0:
                    time.sleep(settle_s)
                sock = getattr(self.client, "socket", None)
                if sock is not None:
                    try:
                        if hasattr(sock, "reset_input_buffer"):
                            sock.reset_input_buffer()
                        else:
                            import socket as _sock
                            import select as _sel

                            try:
                                sock.setsockopt(_sock.IPPROTO_TCP, _sock.TCP_NODELAY, 1)
                            except OSError:
                                pass
                            prev_to = sock.gettimeout()
                            sock.setblocking(False)
                            try:
                                for _ in range(16):
                                    r, _, _ = _sel.select([sock], [], [], 0.0)
                                    if not r:
                                        break
                                    if not sock.recv(4096):
                                        break
                            except OSError:
                                pass
                            finally:
                                sock.settimeout(prev_to)
                    except Exception:
                        pass
                self.had_io_error = False
            return ok

    def close(self) -> None:
        with self._lock:
            if self.client is not None:
                try:
                    self.client.close()
                except Exception:
                    pass
                self.client = None

    def reconnect(self, timeout_s: float = 5.0, settle_s: float = SERIAL_REOPEN_SETTLE_S) -> bool:
        with self._lock:
            self.close()
            deadline = time.monotonic() + timeout_s
            while time.monotonic() < deadline:
                if self.connect(settle_s=settle_s):
                    return True
                time.sleep(0.2)
            return False

    def ensure_connected(self, timeout_s: float = 3.0) -> bool:
        with self._lock:
            if self.client is not None and not self.had_io_error:
                return True
            return self.reconnect(timeout_s=timeout_s)

    def _parse_err(self, resp: Any) -> tuple[int | None, str]:
        if mt.is_modbus_exception(resp):
            self.had_io_error = False
            code = int(resp.exception_code)
            return code, f"Modbus 异常 0x{code:02X}"
        msg = str(resp)
        if _looks_like_io_disconnect(msg):
            self._mark_io_error()
        return None, msg

    def read_regs(self, addr: int, count: int) -> tuple[bool, list[int] | None, int | None, str]:
        with self._lock:
            if self.client is None:
                return False, None, None, "未连接"
            self._wait_inter_frame()
            try:
                rr = self.client.read_holding_registers(address=addr, count=count, device_id=self.slave_id)
            except Exception as exc:
                self._mark_io_error()
                return False, None, None, str(exc)
            finally:
                self._last_tx_end = time.monotonic()
            if rr.isError():
                exc_code, msg = self._parse_err(rr)
                return False, None, exc_code, msg
            self.had_io_error = False
            regs = list(getattr(rr, "registers", []))
            if len(regs) != count:
                return False, None, None, f"返回字数不符: 期望 {count}, 实际 {len(regs)}"
            return True, regs, None, ""

    def read_u32(self, addr: int) -> tuple[bool, int | None, int | None, str]:
        ok, regs, exc_code, msg = self.read_regs(addr, 2)
        if not ok or regs is None:
            return False, None, exc_code, msg
        return True, mt.regs_to_u32(regs[0], regs[1]), None, ""

    def read_u32_batch(
        self,
        addrs: list[int],
        *,
        max_regs_per_req: int = 120,
    ) -> dict[int, tuple[bool, int | None, int | None, str]]:
        """合并连续偶地址 32-bit 寄存器执行批量 FC03 读取；若单段含未激活/异常地址则自动降级逐项回读。"""
        out: dict[int, tuple[bool, int | None, int | None, str]] = {}
        uniq = sorted({int(a) for a in addrs})
        if not uniq:
            return out

        max_words = max(2, min(int(max_regs_per_req), 124) & ~1)
        chunks: list[list[int]] = []
        for a in uniq:
            if (
                chunks
                and (a & 1) == 0
                and (chunks[-1][-1] & 1) == 0
                and a == chunks[-1][-1] + 2
                and (len(chunks[-1]) + 1) * 2 <= max_words
            ):
                chunks[-1].append(a)
            else:
                chunks.append([a])

        with self._lock:
            for ch in chunks:
                if len(ch) == 1:
                    out[ch[0]] = self.read_u32(ch[0])
                    continue
                ok, regs, exc, msg = self.read_regs(ch[0], len(ch) * 2)
                if ok and regs is not None and len(regs) == len(ch) * 2:
                    for idx, a in enumerate(ch):
                        out[a] = (True, mt.regs_to_u32(regs[2 * idx], regs[2 * idx + 1]), None, "")
                elif self.had_io_error:
                    for a in ch:
                        out[a] = (False, None, exc, msg)
                    break
                else:
                    # 段内若混有条件未激活寄存器（如返回 0x02），回退逐项读取确保其余对象正常刷新
                    for a in ch:
                        out[a] = self.read_u32(a)
                        if self.had_io_error:
                            break
        return out

    def write_u16(self, addr: int, val16: int) -> tuple[bool, int | None, str]:
        with self._lock:
            if self.client is None:
                return False, None, "未连接"
            self._wait_inter_frame()
            try:
                wr = self.client.write_register(address=addr, value=val16 & 0xFFFF, device_id=self.slave_id)
            except Exception as exc:
                self._mark_io_error()
                return False, None, str(exc)
            finally:
                self._last_tx_end = time.monotonic()
            if wr.isError():
                exc_code, msg = self._parse_err(wr)
                return False, exc_code, msg
            self.had_io_error = False
            return True, None, ""

    def write_multi(self, addr: int, regs: list[int]) -> tuple[bool, int | None, str]:
        with self._lock:
            if self.client is None:
                return False, None, "未连接"
            self._wait_inter_frame()
            try:
                wr = self.client.write_registers(address=addr, values=[r & 0xFFFF for r in regs], device_id=self.slave_id)
            except Exception as exc:
                self._mark_io_error()
                return False, None, str(exc)
            finally:
                self._last_tx_end = time.monotonic()
            if wr.isError():
                exc_code, msg = self._parse_err(wr)
                return False, exc_code, msg
            self.had_io_error = False
            return True, None, ""

    def write_u32(self, addr: int, val32: int) -> tuple[bool, int | None, str]:
        lo, hi = mt.s32_to_regs(val32)
        return self.write_multi(addr, [lo, hi])

    def write_vectors(self, id_pu: float, iq_pu: float, ud_pu: float, uq_pu: float) -> tuple[bool, str]:
        id_lo, id_hi = mt.s32_to_regs(mt.float_to_q16(id_pu))
        iq_lo, iq_hi = mt.s32_to_regs(mt.float_to_q16(iq_pu))
        ud_lo, ud_hi = mt.s32_to_regs(mt.float_to_q16(ud_pu))
        uq_lo, uq_hi = mt.s32_to_regs(mt.float_to_q16(uq_pu))
        with self._lock:
            ok1, _, msg1 = self.write_multi(mt.REG_ID_SHADOW, [id_lo, id_hi, iq_lo, iq_hi])
            if not ok1:
                return False, f"写 Id/Iq 影子失败: {msg1}"
            ok2, _, msg2 = self.write_multi(mt.REG_UD_SHADOW, [ud_lo, ud_hi, uq_lo, uq_hi, 1, 0])
            if not ok2:
                return False, f"写 Ud/Uq 与 SyncToken 失败: {msg2}"
            return True, ""

    def read_zone0(self, *, read_nvm_state: bool = True) -> tuple[bool, Zone0Sample | None, str]:
        """批量读取全平台通用域 0 核心遥测 (0x0000..0x0018, 固定 count=26 = 13 × U32) + 0xFE1E (按需含 NVM_STATE)。"""
        with self._lock:
            ok, regs, _, msg = self.read_regs(mt.REG_FAULT_CODE, 26)
            if not ok or regs is None:
                return False, None, msg

            def u32(idx: int) -> int:
                return mt.regs_to_u32(regs[2 * idx], regs[2 * idx + 1])

            od_epoch = 0
            nvm_state = 0
            if read_nvm_state:
                ok_m, m_regs, _, _ = self.read_regs(mt.REG_SYS_OD_EPOCH, 4)
                if ok_m and m_regs is not None and len(m_regs) == 4:
                    od_epoch = mt.regs_to_u32(m_regs[0], m_regs[1])
                    nvm_state = mt.regs_to_u32(m_regs[2], m_regs[3])
                else:
                    ok_e, e_regs, _, _ = self.read_regs(mt.REG_SYS_OD_EPOCH, 2)
                    if ok_e and e_regs is not None and len(e_regs) == 2:
                        od_epoch = mt.regs_to_u32(e_regs[0], e_regs[1])
            else:
                ok_e, e_regs, _, _ = self.read_regs(mt.REG_SYS_OD_EPOCH, 2)
                if ok_e and e_regs is not None and len(e_regs) == 2:
                    od_epoch = mt.regs_to_u32(e_regs[0], e_regs[1])

            sample = Zone0Sample(
                ts=time.monotonic(),
                fault=u32(0),
                state=u32(1),
                spd_pu=mt.u32_to_s32(u32(2)) / 65536.0,
                iq_pu=mt.u32_to_s32(u32(3)) / 65536.0,
                id_pu=mt.u32_to_s32(u32(4)) / 65536.0,
                vbus_pu=mt.u32_to_s32(u32(5)) / 65536.0,
                elec_ticks=u32(6),
                mech_ticks=u32(7),
                quiescent=u32(8),
                caps=u32(9),
                status_flags=u32(10),
                temp_c=mt.u32_to_s32(u32(11)) / 10.0,
                pos_fbk=mt.u32_to_s32(u32(12)),
                od_epoch=od_epoch,
                nvm_state=nvm_state,
            )
            return True, sample, ""

    def read_sys_identity(self) -> tuple[bool, SysIdentity | None, str]:
        """单帧读取 SDK 统一高地址系统自描述区 (0xFE00..0xFE24，共 38 寄存器 = 19 × U32)。"""
        ok, regs, _, msg = self.read_regs(mt.REG_SYS_BASE, mt.SYS_REG_COUNT)
        if not ok or regs is None:
            return False, None, msg

        def u32(idx: int) -> int:
            return mt.regs_to_u32(regs[2 * idx], regs[2 * idx + 1])

        magic = u32(0)
        if magic != mt.SYS_MAGIC_VAL:
            return False, None, f"非 PMSM SDK V3 设备 (0xFE00 Magic=0x{magic:08X} != 0x{mt.SYS_MAGIC_VAL:08X})"

        proto_ver = u32(1)
        if proto_ver < mt.SYS_PROTO_VER_MIN:
            return False, None, f"自描述协议版本过低 ({mt.decode_fw_ver(proto_ver)} < {mt.decode_fw_ver(mt.SYS_PROTO_VER_MIN)})"

        ident = SysIdentity(
            magic=magic,
            proto_ver=proto_ver,
            board_tag=u32(2),
            fw_ver=u32(3),
            uid32=u32(4),
            chan_caps=u32(5),
            caps=u32(6),
            sensor_type=u32(7),
            sensor_mask=u32(8),
            foc_freq_hz=u32(9),
            pole_pairs=u32(10),
            spd_base_rpm=u32(11),
            spd_min_pu=mt.u32_to_s32(u32(12)) / 65536.0,
            spd_max_pu=mt.u32_to_s32(u32(13)) / 65536.0,
            reg_types_raw=u32(14),
            od_epoch=u32(15),
            nvm_state=u32(16),
            od_schema_hash=u32(17),
            core_ver=u32(18),
        )
        return True, ident, ""

    def read_zone4(self) -> tuple[bool, SysIdentity | None, str]:
        """兼容别名：统一指向 0xFE00 高地址系统自描述区读取。"""
        return self.read_sys_identity()

    def nvm_save(self, timeout_s: float = 2.5) -> tuple[bool, int | None, str]:
        """经 Modbus SYS_CMD (0x011E) 发起异步 NVM 存盘并轮询 0xFE20 确认落盘完成。"""
        ok, exc, msg = self.write_u32(mt.REG_SYS_CMD, mt.SYSCMD_NVM_SAVE)
        if not ok:
            return False, exc, msg

        deadline = time.monotonic() + timeout_s
        saw_done = False
        last_word: int | None = None
        while time.monotonic() < deadline:
            time.sleep(0.04)
            ok_r, word, _, _ = self.read_u32(mt.REG_NVM_STATE)
            if not ok_r or word is None:
                continue
            last_word = word
            st, dirty, res = mt.decode_nvm_state(word)
            if st == 1 and not dirty and res == 0:  # IDLE & clean & KIT_OK
                saw_done = True
                break
            if st == 4:  # ERROR
                return False, 0x04, f"NVM 写盘失败 (state=ERROR, last_res={res})"
        if saw_done:
            return True, None, "Modbus SYS_CMD -> NVM Save OK"
        st_txt = mt.format_nvm_state(last_word) if last_word is not None else "无应答"
        return False, None, f"等待 NVM Save 完成超时 ({st_txt})"

    def soft_reset(self) -> tuple[bool, int | None, str]:
        """经 Modbus SYS_CMD (0x011E) 触发延迟安全软复位（先收 ACK 后重启）。"""
        return self.write_u32(mt.REG_SYS_CMD, mt.SYSCMD_SOFT_RESET)

    def abs_mtp_zero(self, zero_val: int) -> tuple[bool, int | None, str]:
        """经 Modbus SYS_CMD (0x011E) 执行 ABS 磁编码器 MTP 硬件零点固化。"""
        return self.write_u32(mt.REG_SYS_CMD, mt.SYSCMD_ABS_MTP_PREFIX | (zero_val & 0xFFFF))


# ============================================================
# 三通道只读身份握手与并发自动发现 (CMD 0xFE00 / DATA 0xFE / LOG ASCII)
# ============================================================
def probe_cmd_port(
    device: str,
    *,
    baudrate: int = 115200,
    slave_id: int = 1,
    timeout_s: float = 0.22,
) -> tuple[bool, SysIdentity | None, str]:
    """向疑似 CMD (Modbus RTU) 口发送单帧只读 FC03(0xFE00, 36)，校验 Magic=='PMS3'。"""
    drv = ModbusDriver(device, baudrate, slave_id, timeout_s=timeout_s)
    try:
        if not drv.connect(settle_s=0.04):
            return False, None, f"无法打开串口 {device}"
        ok, ident, msg = drv.read_sys_identity()
        if ok and ident is not None:
            return True, ident, ""
        return False, None, msg or "无有效 0xFE00 应答"
    except Exception as exc:
        return False, None, str(exc)
    finally:
        drv.close()


def probe_chan_id_port(
    device: str,
    *,
    baudrate: int = 115200,
    timeout_s: float = 0.26,
    expected_role: int | None = None,
) -> tuple[bool, tp.ChanIdInfo | None, str]:
    """向疑似 DATA/LOG 口（串口或 RTT）发送只读身份探针 `?PMSM:ID\\n`，解析 32 B schema=0xFE 或 ASCII [I][ID]。"""
    ser: Any = None
    try:
        ser = tr.open_byte_stream(device, baudrate=baudrate, timeout=0.04)
        time.sleep(0.03)
        try:
            ser.reset_input_buffer()
        except Exception:
            pass

        ser.write(tp.CHAN_ID_PROBE_BYTES)
        try:
            ser.flush()
        except Exception:
            pass

        buf = bytearray()
        t0 = time.monotonic()
        deadline = t0 + max(0.10, timeout_s)
        retried = False
        while time.monotonic() < deadline:
            waiting = int(getattr(ser, "in_waiting", 0) or 0)
            chunk = ser.read(max(waiting, 64))
            if chunk:
                buf.extend(chunk)
                info = tp.parse_chan_id_bin32(buf)
                if info is None:
                    info = tp.parse_chan_id_ascii(buf)
                if info is not None:
                    if expected_role is not None and info.role != expected_role:
                        exp_name = tp.CHAN_ROLE_NAMES.get(expected_role, str(expected_role))
                        return (
                            False,
                            info,
                            f"端口角色不匹配: 实测为 {info.role_name} ({info.board_tag} {info.fw_ver_str}, UID={info.uid32_hex})，而非期望 {exp_name}",
                        )
                    return True, info, ""
                if len(buf) > 16384:
                    del buf[:-128]
            elif (not retried) and (time.monotonic() - t0 >= timeout_s * 0.45):
                retried = True
                ser.write(tp.CHAN_ID_PROBE_BYTES)
                try:
                    ser.flush()
                except Exception:
                    pass
        return False, None, "通道身份握手无有效应答"
    except Exception as exc:
        return False, None, str(exc)
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
            if not tr.is_rtt_endpoint(device):
                # 等待主机 USB-CDC 驱动完成关闭态 DTR=0 控制传输，避免紧接着重开端口时与 DTR=1 乱序竞态
                time.sleep(0.05)


def probe_single_port(
    info: mt.SerialPortInfo,
    *,
    cmd_baudrates: tuple[int, ...] = (115200,),
    log_baudrate: int = 115200,
    slave_id: int = 1,
    timeout_s: float = 0.24,
) -> PortProbeResult:
    """对单个空闲串口或 RTT 通道依次执行只读身份探针 (DATA/LOG) 与 Modbus 0xFE00 探测 (CMD)。"""
    label = info.label_detail()
    is_rtt = tr.is_rtt_endpoint(info.device)
    prefer_cmd_first = False
    if is_rtt:
        try:
            kind, _arg, num = tr.parse_rtt_endpoint(info.device)
            prefer_cmd_first = (kind == "backend" and num == 0)
        except ValueError:
            prefer_cmd_first = False

    def _try_chan_id() -> tuple[PortProbeResult | None, str]:
        ok_ch, ch_info, msg_ch = probe_chan_id_port(info.device, baudrate=log_baudrate, timeout_s=timeout_s)
        if ok_ch and ch_info is not None:
            return (
                PortProbeResult(
                    device=info.device,
                    port_label=label,
                    role=ch_info.role_name,
                    board_tag=ch_info.board_tag,
                    fw_ver_str=ch_info.fw_ver_str,
                    uid32=ch_info.uid32,
                    baudrate=log_baudrate,
                    chan_info=ch_info,
                    detail=f"CH={ch_info.role_name} {ch_info.board_tag} {ch_info.fw_ver_str} UID={ch_info.uid32_hex}",
                ),
                "",
            )
        return None, msg_ch

    def _try_cmd() -> tuple[PortProbeResult | None, str]:
        last_cmd_err = ""
        eff_bauds = (cmd_baudrates[0],) if (is_rtt and cmd_baudrates) else cmd_baudrates
        for baud in eff_bauds:
            ok_cmd, ident, msg_cmd = probe_cmd_port(info.device, baudrate=baud, slave_id=slave_id, timeout_s=timeout_s)
            if ok_cmd and ident is not None:
                return (
                    PortProbeResult(
                        device=info.device,
                        port_label=label,
                        role="CMD",
                        board_tag=ident.board_tag_str,
                        fw_ver_str=ident.fw_ver_str,
                        uid32=ident.uid32,
                        baudrate=baud,
                        slave_id=slave_id,
                        sys_ident=ident,
                        od_schema_hash=ident.od_schema_hash,
                        detail=(
                            f"CMD {ident.board_tag_str} {ident.fw_ver_str} UID={ident.uid32_hex} "
                            f"({ident.foc_freq_hz // 1000}kHz, Hash={ident.od_schema_hash_hex})"
                        ),
                    ),
                    "",
                )
            last_cmd_err = msg_cmd
        return None, last_cmd_err

    # RTT Ch0 约定为 CMD 优先，直接探测 0xFE00 可省去一次完整超时并避免向 Modbus 通道发送 ASCII 探针；
    # 其余端口仍先探 DATA/LOG（仅发 9 B `?PMSM:ID\n`，对串口 Modbus 无副作用），失败后再回退 CMD。
    first_fn, second_fn = (_try_cmd, _try_chan_id) if prefer_cmd_first else (_try_chan_id, _try_cmd)
    res1, err1 = first_fn()
    if res1 is not None:
        return res1
    res2, err2 = second_fn()
    if res2 is not None:
        return res2

    return PortProbeResult(
        device=info.device,
        port_label=label,
        role="UNKNOWN",
        detail=err2 or err1 or "未识别为 PMSM SDK 设备",
    )


def discover_sdk_ports(
    *,
    cmd_baudrates: tuple[int, ...] = (115200,),
    log_baudrate: int = 115200,
    slave_id: int = 1,
    include_non_usb: bool = False,
    timeout_s: float = 0.24,
    include_rtt: bool = True,
    keep_rtt_bridge: bool = False,
) -> tuple[list[PortProbeResult], list[mt.SerialPortInfo]]:
    """并发探测所有空闲 USB 串口与 SWD RTT 通道（绝不触碰已被占用的串口），返回 (探测结果列表, 已占用串口列表)。"""
    free_ports, busy_ports = mt.scan_serial_ports(include_non_usb=include_non_usb)
    rtt_endpoints: list[mt.SerialPortInfo] = []
    rtt_started_here = False
    if include_rtt:
        try:
            rtt_endpoints, rtt_started_here, _ = tr.get_rtt_manager().ensure_discover_endpoints(
                force_probe=(len(free_ports) == 0),
                timeout_s=2.8,
            )
        except Exception:
            rtt_endpoints, rtt_started_here = [], False

    # SWD RTT 桥接处于在线状态时，跳过调试探针自带的伴生 CDC 串口（如 DAPLink 0x0D28:0x0204），
    # 避免同一探针上并发操作 CMSIS-DAPv2 SWD 与 CDC-ACM 造成 USB 复合冲突或目标复位；
    # 若目标板未启用 RTT（0U 串口模式），桥接已自动停机且 rtt_endpoints 为空，所有串口仍完整探测。
    if rtt_endpoints:
        serial_candidates = [p for p in free_ports if not tr.is_debug_probe_serial_port(p)]
    else:
        serial_candidates = list(free_ports)
    candidates = serial_candidates + list(rtt_endpoints)
    if not candidates:
        return [], busy_ports

    results: list[PortProbeResult] = []
    max_workers = min(8, len(candidates))
    with ThreadPoolExecutor(max_workers=max_workers, thread_name_prefix="pmsm-probe") as pool:
        futs = [
            pool.submit(
                probe_single_port,
                p,
                cmd_baudrates=cmd_baudrates,
                log_baudrate=log_baudrate,
                slave_id=slave_id,
                timeout_s=timeout_s,
            )
            for p in candidates
        ]
        for fut in futs:
            results.append(fut.result())

    has_valid_rtt = any(
        tr.is_rtt_endpoint(r.device) and r.role in ("CMD", "DATA", "LOG")
        for r in results
    )
    if rtt_started_here and ((not keep_rtt_bridge) or (not has_valid_rtt)):
        tr.release_rtt_if_unused([])

    role_ord = {"CMD": 0, "DATA": 1, "LOG": 2, "UNKNOWN": 3}
    results.sort(key=lambda r: (role_ord.get(r.role, 9), r.device))
    return results, busy_ports


# ============================================================
# 交互式串口选择（强制显式输入，无默认自动选择）
# ============================================================
def select_port(title: str, *, exclude: str | None = None) -> str:
    include_non_usb = False
    while True:
        free_ports, busy_ports = mt.scan_serial_ports(include_non_usb=include_non_usb)
        if exclude:
            free_ports = [p for p in free_ports if p.device != exclude]
        print(f"\n  ── {title} ──")
        if free_ports:
            for idx, info in enumerate(free_ports, start=1):
                print(f"    [{idx}] {info.device:<30s}  {info.label_detail()}")
        else:
            print("    (当前无其他空闲串口)")
        if busy_ports:
            print("  已占用串口:")
            for info in busy_ports:
                print(f"    [×] {info.device:<30s}  {info.label_detail()}  ← {info.busy_by}")

        raw = input("  请手动输入串口序号或路径 [r=刷新 | a=全部/USB | q=返回/退出]: ").strip()
        low = raw.lower()
        if low in ("q", "quit"):
            raise UserQuitError()
        if low in ("r", "rescan"):
            continue
        if low in ("a", "all"):
            include_non_usb = not include_non_usb
            continue
        if not raw:
            print("  请显式输入串口序号或路径，不自动默认选择。")
            continue
        if raw.startswith("/") or low.startswith("com"):
            return raw
        if raw.isdigit() and 1 <= int(raw) <= len(free_ports):
            return free_ports[int(raw) - 1].device
        print("  无效输入，请重新选择。")
