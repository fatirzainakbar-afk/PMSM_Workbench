#!/usr/bin/env python3
"""
PMSM Workbench — 统一物理传输中间件 (Serial / USB-CDC / SWD RTT)
==================================================================
将物理串口 (`/dev/cu.*`, `COMx`) 与三线 SWD RTT 通道 (`rtt://<backend>/ch<n>` 或
`rtt://tcp/<host>:<port>`) 抽象为同一套字节流 (`open_byte_stream`) 与 Modbus RTU 客户端
(`create_modbus_client`)，使上层握手 (`0xFE00` / `?PMSM:ID\n`)、UID32 自动配对、
遥测解码与三通道 UI (`CMD / DATA / LOG`) 完全无感底层传输介质。

RTT 桥接后端采用可插拔 `RttBridgeBackend` 抽象：
  - 内置 Rust 原生高速桥 `ProbeRsRttBackend`（`pmsm-rtt-bridge`，CMSIS-DAP v2 USB-HS 流水线直读 +
    `probe-rs` 通用 ARM MEM-AP 兜底，免芯片 YAML 表，支持 20 kHz 全速零丢包与 stdin-EOF 毫秒级释放）；
  - 同时支持 `rtt://tcp/<host>:<port>` 外部桥接直连，上层 UI 与协议层完全零改动。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from abc import ABC, abstractmethod
import atexit
import os
from pathlib import Path
import re
import select
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Any

_APP_DIR = str(Path(__file__).resolve().parent)
if _APP_DIR not in sys.path:
    sys.path.insert(0, _APP_DIR)

import _app_paths as ap  # noqa: E402
import _modbus_core as mt  # noqa: E402

try:
    import fcntl as _fcntl
    import termios as _termios
except ImportError:  # Windows
    _fcntl = None
    _termios = None


# ============================================================
# 统一端点 URI 工具
# ============================================================
RTT_SCHEME = "rtt://"
DEFAULT_RTT_CHANNELS: tuple[int, ...] = (0, 1, 2)
DEFAULT_RTT_BASE_PORT = 19090
DEFAULT_PROBE_RS_SWD_KHZ = 24000
DEFAULT_PROBE_RS_POLL_US = 300
DEFAULT_RTT_RAM_ADDR = 0x20000000
DEFAULT_RTT_RAM_SIZE = 0x20000

_RTT_CH_RE = re.compile(r"^rtt://([a-zA-Z0-9_-]+)/ch([0-9]+)$")
_RTT_TCP_RE = re.compile(r"^rtt://tcp/([^:/]+):([0-9]+)$")

_PROBE_USB_TOKENS: tuple[str, ...] = (
    "cmsis-dap",
    "daplink",
    "fanx",
    "st-link",
    "stlink",
    "j-link",
    "jlink",
    "picoprobe",
    "debugprobe",
)
_PROBE_USB_VIDS: frozenset[int] = frozenset({0x0D28, 0x1366, 0xC251})
_STLINK_PIDS: frozenset[int] = frozenset({0x3748, 0x374B, 0x374E, 0x374F, 0x3752, 0x3753, 0x3754})


def is_rtt_endpoint(endpoint: str | None) -> bool:
    return bool(endpoint) and str(endpoint).startswith(RTT_SCHEME)


def parse_rtt_endpoint(endpoint: str) -> tuple[str, str, int]:
    """解析 RTT URI：
    - `rtt://probe-rs/ch0`        -> ("backend", "probe-rs", 0)
    - `rtt://tcp/127.0.0.1:19090` -> ("tcp", "127.0.0.1", 19090)
    """
    m = _RTT_CH_RE.match(endpoint.strip())
    if m is not None:
        return ("backend", m.group(1).lower(), int(m.group(2)))
    mtcp = _RTT_TCP_RE.match(endpoint.strip())
    if mtcp is not None:
        port = int(mtcp.group(2))
        if not (1 <= port <= 65535):
            raise ValueError(f"非法 RTT TCP 端口: {endpoint}")
        return ("tcp", mtcp.group(1), port)
    raise ValueError(f"无法识别的 RTT 端点 URI: {endpoint}")


def endpoint_short_name(endpoint: str) -> str:
    """生成顶栏下拉框与状态栏用的简短端点显示名。"""
    if not endpoint:
        return ""
    if is_rtt_endpoint(endpoint):
        try:
            kind, arg, num = parse_rtt_endpoint(endpoint)
            if kind == "backend":
                return f"RTT-Ch{num}"
            return f"RTT-{num}"
        except ValueError:
            return endpoint
    return Path(endpoint).name or endpoint


# ============================================================
# 与 pyserial.Serial 同构的原始 TCP 字节流包装器
# ============================================================
class TcpByteStream:
    """面向 RTT 本地 TCP 端口的 `pyserial.Serial` 兼容字节流包装器。"""

    def __init__(self, host: str, port: int, *, timeout: float = 0.05) -> None:
        self.host = host
        self.port = int(port)
        self.timeout = max(0.0, float(timeout))
        self._sock: socket.socket | None = None
        self._closed = False
        self._lock = threading.Lock()
        self._connect()

    def _connect(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            sock.settimeout(max(0.5, self.timeout))
            sock.connect((self.host, self.port))
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            except OSError:
                pass
            sock.setblocking(False)
        except Exception:
            try:
                sock.close()
            except OSError:
                pass
            raise
        self._sock = sock

    @property
    def is_open(self) -> bool:
        return (self._sock is not None) and (not self._closed)

    @property
    def in_waiting(self) -> int:
        sock = self._sock
        if sock is None or self._closed:
            return 0
        if _fcntl is not None and _termios is not None and hasattr(_termios, "FIONREAD"):
            try:
                import struct

                raw = _fcntl.ioctl(sock.fileno(), _termios.FIONREAD, b"\x00\x00\x00\x00")
                return int(struct.unpack("I", raw)[0])
            except OSError:
                return 0
        try:
            r, _, _ = select.select([sock], [], [], 0.0)
            return 4096 if r else 0
        except OSError:
            return 0

    def read(self, size: int = 1) -> bytes:
        sock = self._sock
        if sock is None or self._closed:
            raise OSError("RTT TCP port is closed")
        want = max(1, int(size))
        try:
            r, _, _ = select.select([sock], [], [], self.timeout)
        except OSError as exc:
            raise OSError(f"RTT TCP disconnected: {exc}") from exc
        if not r:
            return b""
        try:
            data = sock.recv(want)
        except BlockingIOError:
            return b""
        except OSError as exc:
            raise OSError(f"RTT TCP disconnected: {exc}") from exc
        if data == b"":
            self.close()
            raise OSError("RTT TCP stream disconnected (EOF)")
        return data

    def write(self, data: bytes) -> int:
        sock = self._sock
        if sock is None or self._closed:
            raise OSError("RTT TCP port is closed")
        if not data:
            return 0
        view = memoryview(data)
        sent = 0
        deadline = time.monotonic() + max(0.5, self.timeout * 4.0)
        while sent < len(view):
            try:
                _, w, _ = select.select([], [sock], [], max(0.02, deadline - time.monotonic()))
            except OSError as exc:
                raise OSError(f"RTT TCP write disconnected: {exc}") from exc
            if not w:
                if time.monotonic() >= deadline:
                    raise TimeoutError("RTT TCP write timeout")
                continue
            try:
                n = sock.send(view[sent:])
            except BlockingIOError:
                continue
            except OSError as exc:
                raise OSError(f"RTT TCP write disconnected: {exc}") from exc
            if n <= 0:
                self.close()
                raise OSError("RTT TCP write disconnected (EOF)")
            sent += n
        return sent

    def flush(self) -> None:
        return None

    def reset_input_buffer(self) -> None:
        sock = self._sock
        if sock is None or self._closed:
            return
        for _ in range(32):
            try:
                r, _, _ = select.select([sock], [], [], 0.0)
                if not r:
                    break
                chunk = sock.recv(65536)
                if not chunk:
                    break
            except OSError:
                break

    def close(self) -> None:
        with self._lock:
            self._closed = True
            sock = self._sock
            self._sock = None
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass


# ============================================================
# 调试探针快检与可插拔 RTT 桥接后端抽象
# ============================================================
def _pick_free_tcp_ports(count: int, preferred_base: int = DEFAULT_RTT_BASE_PORT) -> list[int]:
    """优先申请连续首选端口 (19090..19092)，冲突时自动回退系统临时端口。"""
    socks: list[socket.socket] = []
    ports: list[int] = []
    try:
        all_pref_ok = True
        for i in range(count):
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                s.bind(("127.0.0.1", preferred_base + i))
                socks.append(s)
                ports.append(preferred_base + i)
            except OSError:
                s.close()
                all_pref_ok = False
                break
        if all_pref_ok:
            return ports
    finally:
        for s in socks:
            try:
                s.close()
            except OSError:
                pass

    socks = []
    ports = []
    try:
        for _ in range(count):
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.bind(("127.0.0.1", 0))
            socks.append(s)
            ports.append(int(s.getsockname()[1]))
        return ports
    finally:
        for s in socks:
            try:
                s.close()
            except OSError:
                pass


def is_debug_probe_serial_port(info: Any) -> bool:
    """判断串口条目是否属于调试探针（DAPLink / CMSIS-DAP / ST-Link / J-Link）自带的伴生 CDC 虚拟串口。

    当 SWD RTT 桥接已拉起时，并发打开/收发同一探针的伴生 CDC 串口会导致 USB 复合设备冲突并引发 SWD 异常。
    """
    vid = getattr(info, "vid", None)
    pid = getattr(info, "pid", None)
    if vid in _PROBE_USB_VIDS or (vid == 0x0483 and pid in _STLINK_PIDS):
        return True
    blob = " ".join(
        str(x or "")
        for x in (
            getattr(info, "description", ""),
            getattr(info, "product", ""),
            getattr(info, "manufacturer", ""),
            getattr(info, "chip_tag", ""),
        )
    ).lower()
    return any(tok in blob for tok in _PROBE_USB_TOKENS)


def detect_debug_probe_hint() -> tuple[bool, str]:
    """轻量只读检测本机是否插入了 ARM SWD 调试探针 (DAPLink / CMSIS-DAP / ST-Link / J-Link)。

    绝不启动桥接进程或占用 SWD 总线，适用于自动连接前快速判断是否尝试 RTT 发现。
    """
    # 1. 先查串口 USB 描述符（毫秒级，跨平台）
    try:
        from serial.tools import list_ports  # type: ignore[import-untyped]

        for p in list_ports.comports():
            vid = getattr(p, "vid", None)
            pid = getattr(p, "pid", None)
            blob = " ".join(
                str(x or "")
                for x in (
                    getattr(p, "description", ""),
                    getattr(p, "product", ""),
                    getattr(p, "manufacturer", ""),
                )
            ).lower()
            if vid in _PROBE_USB_VIDS or (vid == 0x0483 and pid in _STLINK_PIDS):
                return True, getattr(p, "product", None) or getattr(p, "description", "SWD Probe")
            if any(tok in blob for tok in _PROBE_USB_TOKENS):
                return True, getattr(p, "product", None) or getattr(p, "description", "SWD Probe")
    except Exception:
        pass

    # 2. macOS 补充查 IOKit USB 树（覆盖无 CDC 串口的纯 CMSIS-DAP v2 / ST-Link 探针）
    if sys.platform == "darwin":
        ioreg = shutil.which("ioreg") or ("/usr/sbin/ioreg" if os.path.exists("/usr/sbin/ioreg") else None)
        if ioreg:
            try:
                res = subprocess.run(
                    [ioreg, "-p", "IOUSB", "-w", "0"],
                    capture_output=True,
                    text=True,
                    timeout=1.0,
                    check=False,
                )
                for line in res.stdout.splitlines():
                    low = line.lower()
                    if any(tok in low for tok in _PROBE_USB_TOKENS):
                        name = line.split("+-o", 1)[-1].split("<", 1)[0].strip()
                        return True, name or "USB SWD Probe"
            except (OSError, subprocess.SubprocessError):
                pass

    # 3. 跨平台补充查内置 pmsm-rtt-bridge --list-probes（覆盖 Windows/Linux 下无 CDC COM 口的纯 CMSIS-DAP v2 / ST-Link）
    bridge_bin = _find_probe_rs_bridge_binary()
    if bridge_bin:
        try:
            popen_kwargs: dict[str, Any] = {}
            if os.name == "nt":
                popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            res = subprocess.run(
                [bridge_bin, "--list-probes"],
                capture_output=True,
                text=True,
                timeout=1.2,
                check=False,
                **popen_kwargs,
            )
            for line in res.stdout.splitlines():
                if line.startswith("PROBE "):
                    name = line.split("name=", 1)[-1].strip() if "name=" in line else "SWD Probe"
                    return True, name or "SWD Probe"
        except (OSError, subprocess.SubprocessError):
            pass

    return False, ""


class RttBridgeBackend(ABC):
    """可插拔 PC 侧 SWD RTT 桥接后端抽象。"""

    name: str = "base"

    @abstractmethod
    def is_available(self) -> bool:
        """返回本机是否存在该后端可执行依赖。"""

    @abstractmethod
    def is_running(self) -> bool:
        """返回桥接进程当前是否存活且 RTT 端口可用。"""

    @abstractmethod
    def ensure_started(
        self,
        *,
        channels: tuple[int, ...] = DEFAULT_RTT_CHANNELS,
        timeout_s: float = 3.2,
    ) -> tuple[bool, dict[int, tuple[str, int]], str]:
        """幂等启动桥接并定位目标 RTT 控制块，返回 `(ok, {ch: (host, port)}, detail)`。"""

    @abstractmethod
    def stop(self) -> None:
        """停止桥接并立即释放 SWD 调试器，便于 IDE 烧录固件。"""

    @abstractmethod
    def active_endpoints(self) -> list[mt.SerialPortInfo]:
        """返回当前存活的 RTT 通道端点列表（采用统一 `SerialPortInfo` 结构供 UI 透明展示）。"""


def _attach_win32_kill_on_close_job(proc: subprocess.Popen[Any]) -> int | None:
    """Windows 下将 RTT 桥接子进程绑定至 KILL_ON_JOB_CLOSE 作业对象，保证强退时内核自动关闭。"""
    if os.name != "nt":
        return None
    try:
        import ctypes
        from ctypes import wintypes

        kernel32 = ctypes.windll.kernel32
        job = kernel32.CreateJobObjectW(None, None)
        if not job:
            return None

        class _IO_COUNTERS(ctypes.Structure):
            _fields_ = [(k, ctypes.c_uint64) for k in ("r", "w", "o", "rt", "wt", "ot")]

        class _JOBOBJECT_BASIC_LIMIT_INFORMATION(ctypes.Structure):
            _fields_ = [
                ("PerProcessUserTimeLimit", ctypes.c_int64),
                ("PerJobUserTimeLimit", ctypes.c_int64),
                ("LimitFlags", wintypes.DWORD),
                ("MinimumWorkingSetSize", ctypes.c_size_t),
                ("MaximumWorkingSetSize", ctypes.c_size_t),
                ("ActiveProcessLimit", wintypes.DWORD),
                ("Affinity", ctypes.c_size_t),
                ("PriorityClass", wintypes.DWORD),
                ("SchedulingClass", wintypes.DWORD),
            ]

        class _JOBOBJECT_EXTENDED_LIMIT_INFORMATION(ctypes.Structure):
            _fields_ = [
                ("BasicLimitInformation", _JOBOBJECT_BASIC_LIMIT_INFORMATION),
                ("IoInfo", _IO_COUNTERS),
                ("ProcessMemoryLimit", ctypes.c_size_t),
                ("JobMemoryLimit", ctypes.c_size_t),
                ("PeakProcessMemoryUsed", ctypes.c_size_t),
                ("PeakJobMemoryUsed", ctypes.c_size_t),
            ]

        info = _JOBOBJECT_EXTENDED_LIMIT_INFORMATION()
        info.BasicLimitInformation.LimitFlags = 0x2000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        ok = kernel32.SetInformationJobObject(job, 9, ctypes.byref(info), ctypes.sizeof(info))
        if not ok or not kernel32.AssignProcessToJobObject(job, int(proc._handle)):
            kernel32.CloseHandle(job)
            return None
        return int(job)
    except Exception:
        return None


def _close_win32_job(job_handle: int | None) -> None:
    if os.name == "nt" and job_handle:
        try:
            import ctypes

            ctypes.windll.kernel32.CloseHandle(int(job_handle))
        except Exception:
            pass


def _find_probe_rs_bridge_binary() -> str | None:
    """查找随软件内置、环境变量指定或 PATH 中的高速 Rust RTT 桥 (`pmsm-rtt-bridge`)。"""
    env_bin = os.environ.get("PMSM_RTT_BRIDGE_BIN", "").strip()
    if env_bin and os.path.isfile(env_bin):
        return env_bin
    bundled = ap.bundled_rtt_bridge_path()
    if bundled is not None and bundled.is_file():
        return str(bundled)
    exe_name = "pmsm-rtt-bridge.exe" if os.name == "nt" else "pmsm-rtt-bridge"
    found = shutil.which(exe_name) or shutil.which("pmsm-rtt-bridge")
    if found and os.path.isfile(found):
        return found
    return None


class ProbeRsRttBackend(RttBridgeBackend):
    """基于内置 Rust `probe-rs` 二进制 (`pmsm-rtt-bridge`) 的高速 SWD RTT 三通道 TCP 桥接后端。

    - 免芯片 YAML 表通用 ARM MEM-AP 32-bit 突发读写，支持 STM32C562 等新芯片与 20 kHz 全速零丢包；
    - 保持 stdin 管道打开；父进程任何方式退出（含强杀）均由内核立即关闭管道，毫秒级释放 DAPLink。
    """

    name = "probe-rs"

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._proc: subprocess.Popen[str] | None = None
        self._win_job: int | None = None
        self._reader: threading.Thread | None = None
        self._port_map: dict[int, tuple[str, int]] = {}
        self._cb_addr: str = ""
        self._swd_khz: int = 0
        self._last_error: str = ""
        self._log_tail: list[str] = []
        self._cb_found_evt = threading.Event()
        self._cb_missing_evt = threading.Event()
        self._ready_ports: set[int] = set()
        self._ready_evt = threading.Event()
        self._expected_ports: set[int] = set()

    def is_available(self) -> bool:
        return _find_probe_rs_bridge_binary() is not None

    def is_running(self) -> bool:
        with self._lock:
            return (
                self._proc is not None
                and self._proc.poll() is None
                and self._cb_found_evt.is_set()
                and self._ready_evt.is_set()
                and bool(self._port_map)
            )

    @staticmethod
    def build_cli_args(
        port_map: dict[int, int],
        *,
        swd_khz: int | None = None,
        ram_addr: int | None = None,
        ram_size: int | None = None,
        poll_us: int | None = None,
        probe_filter: str | None = None,
    ) -> list[str]:
        """构造 `pmsm-rtt-bridge` CLI 参数列表（纯函数，便于离线单测）。"""
        khz = int(swd_khz if swd_khz is not None else os.environ.get("PMSM_RTT_SWD_KHZ", DEFAULT_PROBE_RS_SWD_KHZ))
        r_addr = int(
            str(ram_addr) if ram_addr is not None else os.environ.get("PMSM_RTT_RAM_ADDR", hex(DEFAULT_RTT_RAM_ADDR)),
            0,
        )
        r_size = int(
            str(ram_size) if ram_size is not None else os.environ.get("PMSM_RTT_RAM_SIZE", hex(DEFAULT_RTT_RAM_SIZE)),
            0,
        )
        p_us = max(
            50,
            int(poll_us if poll_us is not None else os.environ.get("PMSM_RTT_POLL_US", DEFAULT_PROBE_RS_POLL_US)),
        )
        flt = (probe_filter if probe_filter is not None else os.environ.get("PMSM_RTT_PROBE", "")).strip()

        args = [
            "--speed",
            str(khz),
            "--ram-addr",
            f"0x{r_addr:08X}",
            "--ram-size",
            f"0x{r_size:X}",
            "--poll-us",
            str(p_us),
        ]
        if flt:
            args.extend(["--probe", flt])
        for ch, tcp_port in sorted(port_map.items()):
            args.extend(["--channel", f"{int(ch)}:{int(tcp_port)}"])
        return args

    def _log_reader_loop(self, proc: subprocess.Popen[str]) -> None:
        stream = proc.stdout
        if stream is None:
            return
        try:
            for raw_line in stream:
                line = raw_line.strip()
                if not line:
                    continue
                with self._lock:
                    self._log_tail.append(line)
                    if len(self._log_tail) > 40:
                        del self._log_tail[:-40]
                    if line.startswith("SWD_SPEED "):
                        m = re.search(r"khz=(\d+)", line)
                        if m:
                            self._swd_khz = int(m.group(1))
                    elif line.startswith("RTT_CB "):
                        m = re.search(r"addr=(0x[0-9a-fA-F]+)", line)
                        self._cb_addr = m.group(1) if m else "SRAM"
                        self._cb_found_evt.set()
                    elif line == "RTT_NO_CB":
                        self._last_error = "未在目标 SRAM 中找到 SEGGER RTT 控制块（固件未启用 RTT 或未运行）"
                        self._cb_missing_evt.set()
                    elif line.startswith("LISTENING "):
                        m = re.search(r"port=(\d+)", line)
                        if m:
                            self._ready_ports.add(int(m.group(1)))
                    elif line == "READY":
                        if not self._expected_ports or self._expected_ports.issubset(self._ready_ports):
                            self._ready_evt.set()
                    elif line.startswith("ERROR "):
                        self._last_error = line[6:].strip()
        except Exception:
            pass
        finally:
            self._ready_evt.set()

    def ensure_started(
        self,
        *,
        channels: tuple[int, ...] = DEFAULT_RTT_CHANNELS,
        timeout_s: float = 3.2,
    ) -> tuple[bool, dict[int, tuple[str, int]], str]:
        with self._lock:
            if self.is_running() and all(ch in self._port_map for ch in channels):
                spd = f" {self._swd_khz}kHz" if self._swd_khz else ""
                return True, dict(self._port_map), f"RTT CB@{self._cb_addr or 'SRAM'}{spd}"
            self.stop()

            bridge_bin = _find_probe_rs_bridge_binary()
            if not bridge_bin:
                return False, {}, "未找到内置 pmsm-rtt-bridge 可执行文件"

            base_port = int(os.environ.get("PMSM_RTT_BASE_PORT", DEFAULT_RTT_BASE_PORT))
            tcp_ports = _pick_free_tcp_ports(len(channels), preferred_base=base_port)
            ch_ports = {ch: tcp_ports[i] for i, ch in enumerate(channels)}
            argv = [bridge_bin, *self.build_cli_args(ch_ports)]

            self._cb_found_evt.clear()
            self._cb_missing_evt.clear()
            self._ready_evt.clear()
            self._ready_ports = set()
            self._expected_ports = set(ch_ports.values())
            self._cb_addr = ""
            self._swd_khz = 0
            self._last_error = ""
            self._log_tail = []

            popen_kwargs: dict[str, Any] = {
                "stdin": subprocess.PIPE,
                "stdout": subprocess.PIPE,
                "stderr": subprocess.STDOUT,
                "text": True,
                "bufsize": 1,
            }
            if os.name == "nt":
                popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NO_WINDOW", 0)

            try:
                proc = subprocess.Popen(argv, **popen_kwargs)
            except OSError as exc:
                return False, {}, f"启动 pmsm-rtt-bridge 失败: {exc}"

            self._proc = proc
            self._win_job = _attach_win32_kill_on_close_job(proc)
            self._port_map = {ch: ("127.0.0.1", port) for ch, port in ch_ports.items()}
            self._reader = threading.Thread(
                target=self._log_reader_loop,
                args=(proc,),
                name="wb-probe-rs-rtt",
                daemon=True,
            )
            self._reader.start()

        deadline = time.monotonic() + max(0.8, timeout_s)
        while time.monotonic() < deadline:
            if self._cb_missing_evt.is_set():
                err = self._last_error or "未在目标 SRAM 找到 SEGGER RTT 控制块"
                self.stop()
                return False, {}, err
            if self._cb_found_evt.is_set() and self._ready_evt.is_set():
                with self._lock:
                    if self._proc is not None and self._proc.poll() is None:
                        spd = f" {self._swd_khz}kHz" if self._swd_khz else ""
                        return True, dict(self._port_map), f"RTT CB@{self._cb_addr}{spd}"
            with self._lock:
                proc_now = self._proc
            if proc_now is None or proc_now.poll() is not None:
                with self._lock:
                    err = self._last_error or (
                        " | ".join(self._log_tail[-3:]) if self._log_tail else "pmsm-rtt-bridge 提前退出"
                    )
                self.stop()
                return False, {}, err
            time.sleep(0.02)

        with self._lock:
            err = self._last_error or (" | ".join(self._log_tail[-3:]) if self._log_tail else "等待 RTT 就绪超时")
        self.stop()
        return False, {}, err

    def stop(self) -> None:
        with self._lock:
            proc = self._proc
            win_job = self._win_job
            self._proc = None
            self._win_job = None
            self._port_map = {}
            self._cb_addr = ""
            self._swd_khz = 0
            self._cb_found_evt.clear()
            self._cb_missing_evt.clear()
            self._ready_evt.clear()
            self._ready_ports = set()
            self._expected_ports = set()
        if proc is not None:
            # 先关闭 stdin 管道，触发 Rust stdin-eof 监听线程毫秒级干净退出并释放 USB SWD 接口
            if proc.stdin is not None:
                try:
                    proc.stdin.close()
                except Exception:
                    pass
            try:
                if proc.poll() is None:
                    try:
                        proc.wait(timeout=0.6)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
                        try:
                            proc.wait(timeout=0.4)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait(timeout=0.3)
            except Exception:
                pass
            if proc.stdout is not None:
                try:
                    proc.stdout.close()
                except Exception:
                    pass
        _close_win32_job(win_job)

    def active_endpoints(self) -> list[mt.SerialPortInfo]:
        with self._lock:
            if not self.is_running():
                return []
            items: list[mt.SerialPortInfo] = []
            for ch, (_host, port) in sorted(self._port_map.items()):
                items.append(
                    mt.SerialPortInfo(
                        device=f"rtt://{self.name}/ch{ch}",
                        description=f"SWD RTT Ch{ch} (probe-rs:{port})",
                        vid=None,
                        pid=None,
                        chip_tag="SWD-RTT",
                        is_usb=True,
                        busy_by=None,
                        priority=0,
                    )
                )
            return items


# ============================================================
# 全局可插拔桥接管理器
# ============================================================
class RttBridgeManager:
    """统一托管 RTT 桥接后端注册表、按需拉起与空载自动释放。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._backends: dict[str, RttBridgeBackend] = {}
        self._preferred_order: list[str] = []
        self._default_backend: str | None = None
        self.last_discover_detail: str = ""
        self.register(ProbeRsRttBackend())

    def register(self, backend: RttBridgeBackend, *, make_default: bool = False) -> None:
        with self._lock:
            key = backend.name.lower()
            self._backends[key] = backend
            if key not in self._preferred_order:
                self._preferred_order.append(key)
            if make_default:
                self._default_backend = key

    def get_backend(self, name: str | None = None) -> RttBridgeBackend | None:
        with self._lock:
            if name:
                return self._backends.get(name.strip().lower())
            env_key = os.environ.get("PMSM_RTT_BACKEND", "").strip().lower()
            if env_key:
                return self._backends.get(env_key)
            if self._default_backend:
                return self._backends.get(self._default_backend)
            for key in self._preferred_order:
                be = self._backends.get(key)
                if be is not None and be.is_available():
                    return be
            for key in self._preferred_order:
                be = self._backends.get(key)
                if be is not None:
                    return be
            return None

    def ensure_discover_endpoints(
        self,
        *,
        force_probe: bool = False,
        timeout_s: float = 2.8,
    ) -> tuple[list[mt.SerialPortInfo], bool, str]:
        """自动发现阶段按需拉起默认 RTT 桥接并返回可探测端点列表。

        Returns:
            `(endpoints, started_by_this_call, detail)`
        """
        be = self.get_backend()
        if be is None or not be.is_available():
            self.last_discover_detail = "未安装可用 RTT 桥接后端"
            return [], False, self.last_discover_detail

        if be.is_running():
            self.last_discover_detail = "RTT 桥接已在线"
            return be.active_endpoints(), False, self.last_discover_detail

        has_probe, probe_name = detect_debug_probe_hint()
        if (not has_probe) and (not force_probe):
            self.last_discover_detail = ""
            return [], False, "未检测到 SWD 调试探针"

        ok, _pmap, detail = be.ensure_started(channels=DEFAULT_RTT_CHANNELS, timeout_s=timeout_s)
        if not ok:
            self.last_discover_detail = detail
            return [], False, detail
        self.last_discover_detail = f"{probe_name or be.name} ({detail})"
        return be.active_endpoints(), True, self.last_discover_detail

    def active_endpoints(self) -> list[mt.SerialPortInfo]:
        out: list[mt.SerialPortInfo] = []
        with self._lock:
            backends = list(self._backends.values())
        for be in backends:
            out.extend(be.active_endpoints())
        return out

    def resolve_endpoint(self, endpoint: str) -> tuple[str, int]:
        kind, arg, num = parse_rtt_endpoint(endpoint)
        if kind == "tcp":
            return arg, num
        be = self.get_backend(arg)
        if be is None:
            raise RuntimeError(f"未注册的 RTT 桥接后端: {arg}")
        ok, pmap, detail = be.ensure_started(channels=DEFAULT_RTT_CHANNELS)
        if not ok or num not in pmap:
            raise RuntimeError(f"无法打开 RTT 通道 {endpoint}: {detail}")
        return pmap[num]

    def release_if_unused(self, active_devices: tuple[str, ...] | list[str]) -> None:
        """若当前无任何已连接通道依赖某 RTT 后端，立即停掉桥接以释放 SWD 调试器。"""
        used_backends: set[str] = set()
        for dev in active_devices:
            if is_rtt_endpoint(dev):
                try:
                    kind, arg, _ = parse_rtt_endpoint(dev)
                    if kind == "backend":
                        used_backends.add(arg)
                except ValueError:
                    pass
        with self._lock:
            items = list(self._backends.items())
        for name, be in items:
            if name not in used_backends and be.is_running():
                be.stop()

    def stop_all(self) -> None:
        with self._lock:
            backends = list(self._backends.values())
        for be in backends:
            try:
                be.stop()
            except Exception:
                pass


_MANAGER = RttBridgeManager()
atexit.register(_MANAGER.stop_all)


def get_rtt_manager() -> RttBridgeManager:
    return _MANAGER


def list_active_rtt_endpoints() -> list[mt.SerialPortInfo]:
    return _MANAGER.active_endpoints()


def release_rtt_if_unused(active_devices: tuple[str, ...] | list[str]) -> None:
    _MANAGER.release_if_unused(active_devices)


def stop_all_rtt_bridges() -> None:
    _MANAGER.stop_all()


_EXIT_SIGNALS_INSTALLED = False


def install_exit_signal_handlers() -> None:
    """在主线程注册 SIGINT/SIGTERM/SIGHUP 清理钩子，确保进程受信号退出时立即释放 SWD 调试探针。"""
    global _EXIT_SIGNALS_INSTALLED
    if _EXIT_SIGNALS_INSTALLED or threading.current_thread() is not threading.main_thread():
        return
    _EXIT_SIGNALS_INSTALLED = True

    sigs: list[int] = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, "SIGHUP"):
        sigs.append(signal.SIGHUP)

    for sig_num in sigs:
        try:
            prev = signal.getsignal(sig_num)

            def _handler(signum: int, frame: Any, _prev: Any = prev) -> None:
                stop_all_rtt_bridges()
                if callable(_prev) and _prev not in (signal.SIG_DFL, signal.SIG_IGN):
                    _prev(signum, frame)
                    return
                if signum == signal.SIGINT:
                    raise KeyboardInterrupt
                raise SystemExit(128 + signum)

            signal.signal(sig_num, _handler)
        except Exception:
            pass


# ============================================================
# 统一对外传输打开工厂 (Serial / RTT 透明切换)
# ============================================================
def open_byte_stream(
    endpoint: str,
    *,
    baudrate: int = 115200,
    timeout: float = 0.05,
) -> Any:
    """按端点 URI 打开统一字节流对象（`serial.Serial` 或 `TcpByteStream`）。"""
    if is_rtt_endpoint(endpoint):
        host, port = _MANAGER.resolve_endpoint(endpoint)
        return TcpByteStream(host, port, timeout=timeout)

    import serial  # type: ignore[import-untyped]

    ser = serial.Serial(
        port=endpoint,
        baudrate=baudrate,
        bytesize=8,
        parity="N",
        stopbits=1,
        timeout=timeout,
    )
    try:
        ser.dtr = True
    except Exception:
        pass
    return ser


def create_modbus_client(
    endpoint: str,
    *,
    baudrate: int = 115200,
    timeout_s: float = 0.35,
    retries: int = 0,
) -> Any:
    """按端点 URI 构造统一 Modbus RTU 客户端（默认关闭 pymodbus 黑盒重试，交由 ModbusDriver 显式清缓冲可控重试）。"""
    eff_retries = max(0, int(retries))
    if is_rtt_endpoint(endpoint):
        from pymodbus.client import ModbusTcpClient
        from pymodbus.framer import FramerType

        host, port = _MANAGER.resolve_endpoint(endpoint)
        cli = ModbusTcpClient(
            host=host,
            port=port,
            framer=FramerType.RTU,
            timeout=timeout_s,
            retries=eff_retries,
        )
        # pymodbus>=3.17 将 ModbusTcpClient 默认切为内部异步事件循环，会使 cli.socket 为 None
        # 从而失效 TCP_NODELAY 与重试前残帧排空；显式保持同步 socket 语义以兼容全版本。
        if hasattr(cli, "_run_async"):
            setattr(cli, "_run_async", False)
        return cli

    from pymodbus.client import ModbusSerialClient

    return ModbusSerialClient(
        port=endpoint,
        baudrate=baudrate,
        parity="N",
        stopbits=1,
        bytesize=8,
        timeout=timeout_s,
        retries=eff_retries,
    )


# ============================================================
# 零硬件离线自检（供 pmsm_cli.py self-test 调用）
# ============================================================
def run_self_test() -> str:
    # 1. URI 解析与短名格式化
    assert not is_rtt_endpoint("/dev/cu.usbmodem1234")
    assert not is_rtt_endpoint("COM3")
    assert is_rtt_endpoint("rtt://probe-rs/ch0")
    assert is_rtt_endpoint("rtt://tcp/127.0.0.1:19090")
    assert parse_rtt_endpoint("rtt://probe-rs/ch1") == ("backend", "probe-rs", 1)
    assert parse_rtt_endpoint("rtt://tcp/127.0.0.1:19091") == ("tcp", "127.0.0.1", 19091)
    assert endpoint_short_name("rtt://probe-rs/ch0") == "RTT-Ch0"
    assert endpoint_short_name("/dev/cu.usbmodem1234") == "cu.usbmodem1234"
    assert endpoint_short_name("COM5") == "COM5"

    # 2. pmsm-rtt-bridge 启动参数生成核对（免芯片表通用 ARM SWD + 3 通道 RTT）
    pr_args = ProbeRsRttBackend.build_cli_args(
        {0: 19090, 1: 19091, 2: 19092},
        swd_khz=24000,
        ram_addr=0x20000000,
        ram_size=0x20000,
        poll_us=300,
        probe_filter="0d28:0204",
    )
    assert pr_args == [
        "--speed",
        "24000",
        "--ram-addr",
        "0x20000000",
        "--ram-size",
        "0x20000",
        "--poll-us",
        "300",
        "--probe",
        "0d28:0204",
        "--channel",
        "0:19090",
        "--channel",
        "1:19091",
        "--channel",
        "2:19092",
    ]

    # 3. 可插拔后端注册与空载自动释放状态机核对
    class _MockBackend(RttBridgeBackend):
        name = "mockrtt"

        def __init__(self) -> None:
            self.running = False
            self.stop_count = 0

        def is_available(self) -> bool:
            return True

        def is_running(self) -> bool:
            return self.running

        def ensure_started(
            self,
            *,
            channels: tuple[int, ...] = DEFAULT_RTT_CHANNELS,
            timeout_s: float = 3.2,
        ) -> tuple[bool, dict[int, tuple[str, int]], str]:
            self.running = True
            return True, {c: ("127.0.0.1", 29090 + c) for c in channels}, "MOCK_CB"

        def stop(self) -> None:
            self.running = False
            self.stop_count += 1

        def active_endpoints(self) -> list[mt.SerialPortInfo]:
            if not self.running:
                return []
            return [
                mt.SerialPortInfo(
                    device=f"rtt://mockrtt/ch{c}",
                    description=f"Mock RTT Ch{c}",
                    vid=None,
                    pid=None,
                    chip_tag="SWD-RTT",
                    is_usb=True,
                    busy_by=None,
                    priority=0,
                )
                for c in (0, 1, 2)
            ]

    mgr = RttBridgeManager()
    assert mgr.get_backend("probe-rs") is not None
    assert mgr.get_backend() is mgr.get_backend("probe-rs")
    # 后端注册表按优先级自动跳过不可用项，回退至首个可用后端
    class _UnavailBackend(_MockBackend):
        name = "unavail"

        def is_available(self) -> bool:
            return False

    fb_mgr = RttBridgeManager()
    fb_mgr._backends.clear()
    fb_mgr._preferred_order.clear()
    fb_mgr.register(_UnavailBackend())
    fb_mock = _MockBackend()
    fb_mgr.register(fb_mock)
    assert fb_mgr.get_backend() is fb_mock

    mock = _MockBackend()
    mgr.register(mock, make_default=True)
    assert mgr.resolve_endpoint("rtt://mockrtt/ch1") == ("127.0.0.1", 29091)
    assert len(mgr.active_endpoints()) == 3
    # 只要还有 1 路在使用，不释放
    mgr.release_if_unused(["rtt://mockrtt/ch0"])
    assert mock.is_running()
    # 全部断开或仅剩串口，立即释放 SWD
    mgr.release_if_unused(["/dev/cu.usbmodem1"])
    assert not mock.is_running() and mock.stop_count == 1

    # 4. Modbus TCP-RTU Framer 校验（裸 RTU 帧无 MBAP 头；兼容 pymodbus <3.17 与 >=3.17 PDU 类名）
    from pymodbus.framer import FramerType

    cli = create_modbus_client("rtt://tcp/127.0.0.1:19090", timeout_s=0.3)
    assert not getattr(cli, "_run_async", False)
    try:
        from pymodbus.pdu.register_message import ReadHoldingRegistersRequest

        req_pdu = ReadHoldingRegistersRequest(address=0xFE00, count=2, dev_id=1)
    except ImportError:
        from pymodbus.pdu.data_message import PDUreadHoldingRegisters

        req_pdu = PDUreadHoldingRegisters(True, 1, address=0xFE00, count=2)
    raw = cli.framer.buildFrame(req_pdu)
    assert len(raw) == 8 and raw[:6] == bytes([1, 3, 0xFE, 0x00, 0x00, 0x02])
    assert FramerType.RTU is not None

    # 5. 调试探针伴生 CDC 串口识别（防止 RTT 在线时并发探测 DAPLink CDC 引发 USB 复合冲突）
    assert is_debug_probe_serial_port(mt.SerialPortInfo("/dev/cu.usbmodem1", "DAPLink CMSIS-DAP", 0x0D28, 0x0204, "", True, None, 0))
    assert is_debug_probe_serial_port(mt.SerialPortInfo("COM6", "STLink Virtual COM Port", 0x0483, 0x374E, "", True, None, 0))
    assert is_debug_probe_serial_port(mt.SerialPortInfo("COM7", "J-Link CDC UART", 0x1366, 0x0105, "", True, None, 0))
    assert not is_debug_probe_serial_port(mt.SerialPortInfo("/dev/cu.usbserial-10", "USB-SERIAL CH340", 0x1A86, 0x7523, "CH340", True, None, 0))
    assert not is_debug_probe_serial_port(mt.SerialPortInfo("/dev/cu.usbmodem2", "STM32 Virtual ComPort", 0x0483, 0x5740, "STM32", True, None, 0))

    return "[PASS] _transport: 统一端点解析 / pmsm-rtt-bridge 参数 / 后端注册回退 / 探针伴生串口隔离 / 空载释放 / TCP-RTU Framer 全部通过"


if __name__ == "__main__":
    print(run_self_test())
