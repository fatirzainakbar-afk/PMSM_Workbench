#!/usr/bin/env python3
"""
PMSM Workbench — 三通道通信底座 (CMD Modbus RTU + LOG 只读串口 + 端口扫描)
================================================================================
通道职责正交解耦：
  - CMD (Modbus RTU) : 唯一双向主控通道（轮询、快捷控台、完备 CLI、调参、科研实验）
  - DATA (USB-CDC)   : 纯单向高速遥测数据通道（见 live_engine.py）
  - LOG (Debug UART) : 纯只读日志通道（仅接收打印，不向板卡发任何命令）
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from pathlib import Path
import sys
import threading
from typing import Any, Callable

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402


def list_serial_ports(
    include_non_usb: bool = False,
    *,
    probe_busy: bool = True,
) -> tuple[list[mt.SerialPortInfo], list[mt.SerialPortInfo]]:
    """扫描空闲与已被外部占用的串口列表（建议在后台线程中调用）。"""
    return mt.scan_serial_ports(include_non_usb=include_non_usb, probe_busy=probe_busy)


class ModbusService:
    """线程安全 Modbus RTU 驱动封装：供控制台、CLI、后台轮询、调参台与实验台共享。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._drv: bc.ModbusDriver | None = None
        self._caps: Any = None  # SessionCapabilities | None (由 L1 统一能力解析器注入)
        self.device = ""
        self.baudrate = 115200
        self.slave_id = 1
        self.experiment_active = False

    def apply_capabilities(self, caps: Any) -> None:
        """注入当前会话统一能力快照，对未声明的固件服务在 L1 出口前置静默拦截。"""
        with self._lock:
            self._caps = caps

    def capabilities(self) -> Any:
        with self._lock:
            return self._caps

    def connect(self, device: str, baudrate: int = 115200, slave_id: int = 1) -> tuple[bool, str]:
        self.disconnect()
        drv = bc.ModbusDriver(device, baudrate, slave_id, timeout_s=0.5)
        drv.attach_lock(self._lock)
        if not drv.connect(settle_s=0.08):
            return False, f"无法打开 Modbus 串口 {device}"
        with self._lock:
            self._drv = drv
            self._caps = None
            self.device = device
            self.baudrate = baudrate
            self.slave_id = slave_id
        return True, ""

    def disconnect(self) -> None:
        with self._lock:
            drv = self._drv
            self._drv = None
            self._caps = None
            self.device = ""
        if drv is not None:
            drv.close()

    def is_connected(self) -> bool:
        with self._lock:
            return self._drv is not None and not self._drv.had_io_error

    def driver(self) -> bc.ModbusDriver | None:
        with self._lock:
            return self._drv

    def lock(self) -> threading.RLock:
        return self._lock

    def read_zone0(self) -> tuple[bool, bc.Zone0Sample | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            read_nvm = True if self._caps is None else bool(self._caps.engine.fw_has_nvm)
            return self._drv.read_zone0(read_nvm_state=read_nvm)

    def read_sys_identity(self) -> tuple[bool, bc.SysIdentity | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            return self._drv.read_sys_identity()

    def read_zone4(self) -> tuple[bool, bc.SysIdentity | None, str]:
        return self.read_sys_identity()

    def nvm_save(self, timeout_s: float = 2.5) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            if self._caps is not None and not self._caps.engine.fw_has_nvm:
                return False, 0x02, "当前固件未启用片上 NVM 存盘（纯 RAM 调参模式），未向总线发送存盘指令"
            return self._drv.nvm_save(timeout_s=timeout_s)

    def soft_reset(self) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            if self._caps is not None and not self._caps.engine.fw_has_reset:
                return False, 0x02, "当前固件未启用软件复位服务，未向总线发送复位指令"
            return self._drv.soft_reset()

    def abs_mtp_zero(self, zero_val: int) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            if (
                self._caps is not None
                and self._caps.identity is not None
                and self._caps.identity.chan_caps != 0
                and not self._caps.engine.fw_has_abs_mtp
            ):
                return False, 0x02, "当前固件未启用 ABS 磁编码器 MTP 零点固化服务"
            return self._drv.abs_mtp_zero(zero_val)

    def read_u32(self, addr: int) -> tuple[bool, int | None, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, None, "未连接"
            return self._drv.read_u32(addr)

    def read_u32_batch(
        self,
        addrs: list[int],
        *,
        max_regs_per_req: int = 120,
    ) -> dict[int, tuple[bool, int | None, int | None, str]]:
        with self._lock:
            if self._drv is None:
                return {int(a): (False, None, None, "未连接") for a in addrs}
            return self._drv.read_u32_batch(addrs, max_regs_per_req=max_regs_per_req)

    def read_regs(self, addr: int, count: int) -> tuple[bool, list[int] | None, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, None, "未连接"
            return self._drv.read_regs(addr, count)

    def write_u16(self, addr: int, val16: int) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            return self._drv.write_u16(addr, val16)

    def write_u32(self, addr: int, val32: int) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            return self._drv.write_u32(addr, val32)

    def write_multi_u16(self, addr: int, values: list[int]) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            return self._drv.write_multi(addr, values)

    def write_vectors(self, id_pu: float, iq_pu: float, ud_pu: float, uq_pu: float) -> tuple[bool, str]:
        with self._lock:
            if self._drv is None:
                return False, "未连接"
            if self._caps is not None and not self._caps.engine.fw_has_vector_ctrl:
                return False, "当前固件未启用转矩/电压矢量模式，未向总线发送矢量指令"
            return self._drv.write_vectors(id_pu, iq_pu, ud_pu, uq_pu)

    def emergency_stop(self) -> tuple[bool, str]:
        """最高优先级安全急停：立即下发 RUN_CMD=0 触发固件减速/关波停机。"""
        with self._lock:
            if self._drv is None:
                return False, "Modbus 未连接"
            ok1, _, msg1 = self._drv.write_u32(mt.REG_RUN_CMD, 0)
            if ok1:
                return True, "已下发急停 (RUN_CMD=0)"
            return False, f"急停异常: {msg1}"

    def safe_detach(self) -> None:
        """退出上位机时的安全脱离序列：仅下发当前固件已声明能力对应的停机/清零/关波命令。"""
        with self._lock:
            if self._drv is None or self._drv.had_io_error:
                return
            self._drv.write_u32(mt.REG_RUN_CMD, 0)
            allow_vec = True if self._caps is None else bool(self._caps.engine.fw_has_vector_ctrl)
            allow_telem = True if self._caps is None else bool(self._caps.engine.fw_has_data_telem)
            if allow_vec:
                self._drv.write_vectors(0.0, 0.0, 0.0, 0.0)
            if allow_telem:
                self._drv.write_u32(mt.REG_TELEM_GROUP, 0)


class ReadOnlyLogService:
    """只读 Debug UART 日志接收服务：仅单向接收并推送至日志面板，不发任何命令。"""

    def __init__(
        self,
        on_rx: Callable[[bytes], None],
        on_error: Callable[[str], None] | None = None,
        on_disconnected: Callable[[str], None] | None = None,
    ) -> None:
        self._on_rx = on_rx
        self._on_error = on_error
        self._on_disconnected = on_disconnected
        self._lock = threading.Lock()
        self._ser: Any = None
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self.device = ""
        self.baudrate = 115200

    def connect(self, device: str, baudrate: int = 115200) -> tuple[bool, str]:
        self.disconnect()
        import serial  # type: ignore[import-untyped]

        try:
            ser = serial.Serial(
                port=device,
                baudrate=baudrate,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.05,
            )
            try:
                ser.dtr = True
            except Exception:
                pass
        except Exception as exc:
            return False, str(exc)

        with self._lock:
            self._ser = ser
            self.device = device
            self.baudrate = baudrate
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._loop, name="wb-log-rx", daemon=True)
        self._thread.start()
        return True, ""

    def disconnect(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and threading.current_thread() is not self._thread:
            self._thread.join(timeout=0.5)
        self._thread = None
        with self._lock:
            ser = self._ser
            self._ser = None
            self.device = ""
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def is_connected(self) -> bool:
        with self._lock:
            return self._ser is not None and not self._stop_evt.is_set()

    def _loop(self) -> None:
        err_msg = ""
        while not self._stop_evt.is_set():
            with self._lock:
                ser = self._ser
            if ser is None:
                break
            try:
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                chunk = ser.read(max(waiting, 256))
            except Exception as exc:
                err_msg = str(exc)
                if self._on_error is not None:
                    self._on_error(err_msg)
                break
            if chunk:
                self._on_rx(chunk)

        if err_msg and not self._stop_evt.is_set():
            with self._lock:
                ser = self._ser
                self._ser = None
                self.device = ""
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            if self._on_disconnected is not None:
                self._on_disconnected(err_msg)
