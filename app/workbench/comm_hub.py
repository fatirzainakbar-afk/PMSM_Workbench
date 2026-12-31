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

from dataclasses import dataclass
from pathlib import Path
import sys
import threading
from typing import Any, Callable

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _transport as tr  # noqa: E402


def list_serial_ports(
    include_non_usb: bool = False,
    *,
    probe_busy: bool = True,
) -> tuple[list[mt.SerialPortInfo], list[mt.SerialPortInfo]]:
    """扫描空闲与已被外部占用的串口列表（建议在后台线程中调用）。"""
    return mt.scan_serial_ports(include_non_usb=include_non_usb, probe_busy=probe_busy)


@dataclass(frozen=True)
class FailureRecoveryReport:
    """Modbus 通信失败或固件能力不匹配后的统一安全善后收口报告（零 GUI 依赖）。"""

    failure_kind: str      # "capability_unsupported" | "state_rejected" | "link_lost" | "runtime_abort"
    link_alive: bool       # True=固件通信仍在线；False=连续重试及停机/心跳均无响应（已判定失联）
    stop_confirmed: bool   # True=已收到板卡 RUN_CMD=0 停机应答（或任务未涉及发波）
    restored_regs: bool    # True=已按固件能力恢复入口控制模式与遥测配置
    user_title: str        # 面向用户的分类诊断标题
    user_message: str      # 面向用户的根因说明与善后状态结论


class ModbusService:
    """线程安全 Modbus RTU 驱动封装：供控制台、CLI、后台轮询、调参台与实验台共享。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._drv: bc.ModbusDriver | None = None
        self._caps: Any = None  # SessionCapabilities | None (由 L1 统一能力解析器注入)
        self._on_link_lost: Callable[[str], None] | None = None
        self._link_lost_notified = False
        self._consec_poll_losses = 0
        self.device = ""
        self.baudrate = 115200
        self.slave_id = 1
        self.experiment_active = False

    def set_link_lost_handler(self, fn: Callable[[str], None] | None) -> None:
        """注册底层通信确认失联后的异步回调（由主界面桥接至 Qt 信号强制断开顶栏 CMD）。"""
        self._on_link_lost = fn

    def _emit_link_lost_once(self, reason: str) -> None:
        cb: Callable[[str], None] | None = None
        with self._lock:
            if self._drv is None or self._link_lost_notified:
                return
            self._link_lost_notified = True
            cb = self._on_link_lost
        if cb is not None:
            try:
                cb(reason)
            except Exception:
                pass

    def apply_capabilities(self, caps: Any) -> None:
        """注入当前会话统一能力快照，对未声明的固件服务在 L1 出口前置静默拦截。"""
        with self._lock:
            self._caps = caps

    def capabilities(self) -> Any:
        with self._lock:
            return self._caps

    def connect(
        self,
        device: str,
        baudrate: int = 115200,
        slave_id: int = 1,
        *,
        timeout_s: float = 0.32,
        max_retries: int = 2,
    ) -> tuple[bool, str]:
        self.disconnect()
        drv = bc.ModbusDriver(device, baudrate, slave_id, timeout_s=timeout_s, max_retries=max_retries)
        drv.attach_lock(self._lock)
        if not drv.connect(settle_s=0.08):
            return False, f"无法打开 Modbus 通道 {device}"
        with self._lock:
            self._drv = drv
            self._caps = None
            self._link_lost_notified = False
            self._consec_poll_losses = 0
            self.device = device
            self.baudrate = baudrate
            self.slave_id = slave_id
        return True, ""

    def disconnect(self) -> None:
        with self._lock:
            drv = self._drv
            self._drv = None
            self._caps = None
            self._link_lost_notified = False
            self._consec_poll_losses = 0
            self.device = ""
        if drv is not None:
            drv.close()

    def is_connected(self) -> bool:
        with self._lock:
            return self._drv is not None and not self._drv.had_io_error

    def last_error_meta(self) -> tuple[str, int | None]:
        """返回最近一次底层事务的 `(error_kind, modbus_exception_code)`。"""
        with self._lock:
            if self._drv is None:
                return bc.ERR_LINK_LOST, None
            return self._drv.last_error_kind, self._drv.last_exc_code

    def driver(self) -> bc.ModbusDriver | None:
        with self._lock:
            return self._drv

    def lock(self) -> threading.RLock:
        return self._lock

    def read_zone0(self) -> tuple[bool, bc.Zone0Sample | None, str]:
        lost_reason = ""
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            read_nvm = True if self._caps is None else bool(self._caps.engine.fw_has_nvm)
            ok, sample, msg = self._drv.read_zone0(read_nvm_state=read_nvm)
            if ok:
                self._consec_poll_losses = 0
            elif self._drv.last_error_kind == bc.ERR_LINK_LOST:
                self._consec_poll_losses += 1
                if self._consec_poll_losses >= 2:
                    lost_reason = f"CMD (Modbus) 连续轮询无响应，连接已断开 ({msg})"
        if lost_reason:
            self._emit_link_lost_once(lost_reason)
        return ok, sample, msg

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

    def read_u32(
        self,
        addr: int,
        *,
        retries: int | None = None,
        probe_alive: bool = True,
    ) -> tuple[bool, int | None, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, None, "未连接"
            return self._drv.read_u32(addr, retries=retries, probe_alive=probe_alive)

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

    def read_regs(
        self,
        addr: int,
        count: int,
        *,
        retries: int | None = None,
        probe_alive: bool = True,
    ) -> tuple[bool, list[int] | None, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, None, "未连接"
            return self._drv.read_regs(addr, count, retries=retries, probe_alive=probe_alive)

    def _check_write_policy(self, addr: int, val32: int | None = None) -> tuple[bool, int | None, str]:
        """L1 全局硬门禁（发帧前拦截）：急停、清故障与协议锁始终豁免。"""
        caps = self._caps
        if caps is None:
            return True, None, ""
        eng = caps.engine
        if addr in (mt.REG_RUN_CMD, mt.REG_FAULT_CLR, mt.REG_LOCK_CTRL):
            return True, None, ""
        if addr == mt.REG_CTRL_MODE and val32 is not None:
            if int(val32) in eng.blocked_ctrl_modes:
                return False, 0x06, eng.blocked_ctrl_mode_reason or "当前状态禁止切入该控制模式"
        if 0x0200 <= addr < 0xFE00 and eng.od_hash_mismatch:
            return False, 0x04, "本地 od_profile.json 与固件 0xFE22 契约指纹不匹配，L1 已启用只读保护，禁止写入业务参数区"
        if addr in (mt.REG_TELEM_GROUP, mt.REG_TELEM_DIV) and not eng.fw_has_data_telem:
            return False, 0x02, "当前固件未声明高速遥测服务，未向总线发送遥测写指令"
        if addr == mt.REG_STOP_MODE and not eng.fw_has_brake:
            return False, 0x02, "当前固件未声明电子刹车能力，未向总线发送停机策略写指令"
        return True, None, ""

    def write_u16(
        self,
        addr: int,
        val16: int,
        *,
        retries: int | None = None,
        probe_alive: bool = True,
    ) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            ok_p, exc_p, msg_p = self._check_write_policy(addr, int(val16) & 0xFFFF)
            if not ok_p:
                return False, exc_p, msg_p
            return self._drv.write_u16(addr, val16, retries=retries, probe_alive=probe_alive)

    def write_u32(
        self,
        addr: int,
        val32: int,
        *,
        retries: int | None = None,
        probe_alive: bool = True,
    ) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            ok_p, exc_p, msg_p = self._check_write_policy(addr, int(val32) & 0xFFFFFFFF)
            if not ok_p:
                return False, exc_p, msg_p
            return self._drv.write_u32(addr, val32, retries=retries, probe_alive=probe_alive)

    def write_multi_u16(
        self,
        addr: int,
        values: list[int],
        *,
        retries: int | None = None,
        probe_alive: bool = True,
    ) -> tuple[bool, int | None, str]:
        with self._lock:
            if self._drv is None:
                return False, None, "未连接"
            val0 = mt.regs_to_u32(values[0], values[1]) if len(values) >= 2 else (values[0] if values else None)
            ok_p, exc_p, msg_p = self._check_write_policy(addr, val0)
            if not ok_p:
                return False, exc_p, msg_p
            return self._drv.write_multi(addr, values, retries=retries, probe_alive=probe_alive)

    def write_vectors(self, id_pu: float, iq_pu: float, ud_pu: float, uq_pu: float) -> tuple[bool, str]:
        with self._lock:
            if self._drv is None:
                return False, "未连接"
            if self._caps is not None and not self._caps.engine.fw_has_vector_ctrl:
                return False, "当前固件未启用转矩/电压矢量模式，未向总线发送矢量指令"
            return self._drv.write_vectors(id_pu, iq_pu, ud_pu, uq_pu)

    def emergency_stop(self) -> tuple[bool, str]:
        """最高优先级安全急停：无视此前软错误标志，只要串口句柄仍打开即强制重试下发 `RUN_CMD=0` 并清零目标给定。"""
        lost_reason = ""
        with self._lock:
            if self._drv is None or self._drv.client is None:
                return False, "Modbus 未连接"
            allow_vec = True if self._caps is None else bool(self._caps.engine.fw_has_vector_ctrl)
            ok, msg = self._drv.force_emergency_stop(clear_targets=True, allow_vectors=allow_vec)
            if not ok:
                lost_reason = f"急停通信无响应，CMD 连接已失联 ({msg})"
        if lost_reason:
            self._emit_link_lost_once(lost_reason)
        return ok, msg

    def safe_detach(self) -> None:
        """退出上位机时的安全脱离序列：强制尝试下发停机/清零/关波命令（不受 `had_io_error` 软标志阻断）。"""
        with self._lock:
            if self._drv is None or self._drv.client is None:
                return
            allow_vec = True if self._caps is None else bool(self._caps.engine.fw_has_vector_ctrl)
            allow_telem = True if self._caps is None else bool(self._caps.engine.fw_has_data_telem)
            ok_stop, _ = self._drv.force_emergency_stop(clear_targets=True, allow_vectors=allow_vec)
            if ok_stop and allow_telem:
                self._drv.write_u32(mt.REG_TELEM_GROUP, 0, retries=1, probe_alive=False)

    def recover_after_failure(
        self,
        error_msg: str,
        *,
        exc_code: int | None = None,
        err_kind: str = "",
        telem: Any = None,
        requires_motion: bool = True,
        restore_entry: dict[str, int | None] | None = None,
    ) -> FailureRecoveryReport:
        """
        跨实验台、参数辨识与台架验收共用的统一通信失败 / 能力不匹配善后收口状态机：
          1. 本地遥测引擎无条件退出切流静默期与录波态，杜绝 0 Hz 假死；
          2. 绕过 `had_io_error` 强制清缓冲重试下发 `RUN_CMD=0` 并清零给定；
          3. 按「能力不支持 (链路在线) / 状态拒绝 (链路在线) / 链路彻底失联」三路收口，失联时主动通知顶栏断开 CMD。
        """
        # 1. 本地遥测状态机无条件复位
        if telem is not None:
            try:
                if hasattr(telem, "cancel_reconfig"):
                    telem.cancel_reconfig()
            except Exception:
                pass
            try:
                if getattr(telem, "_recording", False) and hasattr(telem, "stop_recording"):
                    telem.stop_recording()
            except Exception:
                pass

        stop_ok = not requires_motion
        restored = False
        link_alive = False
        restored_tg: int | None = None
        restored_td: int | None = None
        eff_kind = err_kind
        eff_exc = exc_code

        with self._lock:
            drv = self._drv
            caps = self._caps
            allow_vec = True if caps is None else bool(caps.engine.fw_has_vector_ctrl)
            allow_telem = True if caps is None else bool(caps.engine.fw_has_data_telem)
            allow_brake = True if caps is None else bool(caps.engine.fw_has_brake)
            sync_addr = None if caps is None else caps.engine.sync_mode_addr

            if drv is not None and drv.client is not None:
                if not eff_kind:
                    eff_kind = drv.last_error_kind
                if eff_exc is None:
                    eff_exc = drv.last_exc_code

                # 2. 最高优先级强制停机与给定清零（同时作为链路存活的最终确认）
                s_ok, _s_msg = drv.force_emergency_stop(clear_targets=requires_motion, allow_vectors=allow_vec)
                if requires_motion:
                    stop_ok = s_ok
                link_alive = s_ok

                # 3. 若链路仍在线，按固件已声明能力安全回滚入口模式与遥测输出
                if link_alive:
                    restored_any = False
                    if restore_entry:
                        cm = restore_entry.get("ctrl_mode")
                        if cm is not None:
                            ok_c, _, _ = drv.write_u32(mt.REG_CTRL_MODE, int(cm), retries=1, probe_alive=False)
                            restored_any = restored_any or ok_c
                        sm_stop = restore_entry.get("stop_mode")
                        if sm_stop is not None and allow_brake:
                            ok_b, _, _ = drv.write_u32(mt.REG_STOP_MODE, int(sm_stop), retries=1, probe_alive=False)
                            restored_any = restored_any or ok_b
                        sm_sync = restore_entry.get("sync_mode")
                        if sm_sync is not None and sync_addr is not None:
                            ok_s, _, _ = drv.write_u32(int(sync_addr), int(sm_sync), retries=1, probe_alive=False)
                            restored_any = restored_any or ok_s
                        td = restore_entry.get("telem_div")
                        if td is not None and allow_telem:
                            ok_d, _, _ = drv.write_u32(mt.REG_TELEM_DIV, int(td), retries=1, probe_alive=False)
                            if ok_d:
                                restored_td = int(td)
                        tg = restore_entry.get("telem_group", 0)
                        if tg is not None and allow_telem:
                            ok_g, _, _ = drv.write_u32(mt.REG_TELEM_GROUP, int(tg), retries=1, probe_alive=False)
                            restored_any = restored_any or ok_g
                            if ok_g:
                                restored_tg = int(tg)
                    elif allow_telem:
                        ok_g, _, _ = drv.write_u32(mt.REG_TELEM_GROUP, 0, retries=1, probe_alive=False)
                        restored_any = restored_any or ok_g
                        if ok_g:
                            restored_tg = 0
                    restored = restored_any
            self.experiment_active = False

        # 3b. 同步本地遥测引擎协议与板卡回滚结果，杜绝 0x0106=0 后残留 bin32 导致顶栏绿色 0 Hz
        if telem is not None and restored_tg is not None:
            try:
                if restored_tg == 0:
                    if hasattr(telem, "flush_rx"):
                        telem.flush_rx()
                    if hasattr(telem, "configure_stream"):
                        telem.configure_stream(
                            protocol="off",
                            schema_id=0,
                            div=(int(restored_td) if (restored_td is not None and restored_td >= 1) else None),
                            clear_ring=False,
                        )
                elif restored_tg > 0:
                    if hasattr(telem, "configure_stream"):
                        telem.configure_stream(
                            schema_id=int(restored_tg),
                            div=(int(restored_td) if (restored_td is not None and restored_td >= 1) else None),
                            clear_ring=False,
                        )
            except Exception:
                pass

        # 4. 精确分类诊断并触发失联断口联动
        low_msg = error_msg.lower()
        if not link_alive or eff_kind == bc.ERR_LINK_LOST:
            f_kind = "link_lost"
            self._emit_link_lost_once(f"Modbus 通信连续重试无响应，已自动断开 CMD ({error_msg})")
            title = "Modbus 通信无响应（已自动断开连接）"
            if requires_motion and (not stop_ok):
                safety_line = (
                    "⚠️ 安全警示：上位机连续重试下发停机指令 (RUN_CMD=0) 亦未收到回应，"
                    "未能确认板卡已停机！若电机正在旋转或通流，请立即按下物理急停或切断驱动电源！"
                )
            else:
                safety_line = "善后状态：已重置上位机采集状态并断开失效的 CMD 通道。"
            body = f"连续重试通信仍无有效回应：\n{error_msg}\n\n{safety_line}"
        elif (
            eff_kind == bc.ERR_UNSUPPORTED_SILENT
            or eff_exc in (0x01, 0x02, 0x03)
            or "不具备该功能" in error_msg
            or "不支持" in error_msg
            or "0x01" in low_msg
            or "0x02" in low_msg
            or "0x03" in low_msg
        ):
            f_kind = "capability_unsupported"
            title = "当前固件不支持所选功能"
            body = (
                f"所连接的固件不具备执行该功能所需的寄存器、控制模式或遥测组能力：\n"
                f"{error_msg}\n\n"
                f"善后处理：已自动确认安全停机 (RUN_CMD=0)、清零目标给定并恢复板卡状态，CMD 通信保持在线。"
            )
        elif eff_exc in (0x04, 0x06) or "0x04" in low_msg or "0x06" in low_msg:
            f_kind = "state_rejected"
            title = "固件当前状态拒绝执行"
            body = (
                f"固件安全门控拒绝了本次操作：\n{error_msg}\n\n"
                f"善后处理：已自动下发安全停机并恢复板卡状态，请核查驱动器故障或运行状态锁。"
            )
        else:
            f_kind = "runtime_abort"
            title = "任务已安全中止"
            body = f"{error_msg}\n\n善后处理：已自动确认安全停机并恢复板卡状态。"

        return FailureRecoveryReport(
            failure_kind=f_kind,
            link_alive=link_alive,
            stop_confirmed=stop_ok,
            restored_regs=restored,
            user_title=title,
            user_message=body,
        )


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
        try:
            ser = tr.open_byte_stream(device, baudrate=baudrate, timeout=0.05)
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
