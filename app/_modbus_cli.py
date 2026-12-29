#!/usr/bin/env python3
"""
PMSM SDK V3 — Modbus RTU 逐帧诊断、链路压测与交互控制台引擎
=============================================================================
承接原 `_modbus_core.py` 的 CLI/诊断/压测逻辑，单向依赖 `_modbus_core` 与 `_bench_comm`，
彻底消除模块循环导入，并为桌面端 `ModbusCliWidget` 提供无 `redirect_stdout` 的显式 `emit` 输出注入。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import argparse
import logging
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Callable

try:
    import readline  # noqa: F401  # 启用交互模式下方向键历史记录与行编辑
except ImportError:
    pass

_APP_DIR = str(Path(__file__).resolve().parent)
if _APP_DIR not in sys.path:
    sys.path.insert(0, _APP_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
from _modbus_core import *  # noqa: F401, F403, E402


# ============================================================
# 统一收发帧打印（事务框包围，安全处理超时与异常）
# ============================================================
_BOX_W   = 56
_BOX_TOP = "╔" + "═" * _BOX_W + "╗"
_BOX_BOT = "╚" + "═" * _BOX_W + "╝"

EmitFn = Callable[[str], None]


def _sid(slave_id: int | None) -> int:
    return mt.SLAVE_ID if slave_id is None else int(slave_id)


def _print_tx_read(addr: int, count: int, *, slave_id: int | None = None, emit: EmitFn = print) -> bytes:
    sid = _sid(slave_id)
    req_data = bytes([addr >> 8, addr & 0xFF, count >> 8, count & 0xFF])
    raw = build_modbus_frame(sid, 0x03, req_data)
    meta = REG_BY_ADDR.get(addr)
    tag = f" ({meta.name})" if meta else ""
    emit(_BOX_TOP)
    emit(f"║  [发送] {fmt_hex(raw)}")
    emit(f"║         Addr={sid:02X} FC=03 StartReg=0x{addr:04X}{tag} Count={count}")
    return raw


def _print_tx_write(addr: int, val16: int, *, slave_id: int | None = None, emit: EmitFn = print) -> bytes:
    sid = _sid(slave_id)
    val16 &= 0xFFFF
    req_data = bytes([addr >> 8, addr & 0xFF, val16 >> 8, val16 & 0xFF])
    raw = build_modbus_frame(sid, 0x06, req_data)
    meta = REG_BY_ADDR.get(addr)
    tag = f" ({meta.name})" if meta else (" (LOCK_CTRL)" if addr == REG_LOCK_CTRL else "")
    emit(_BOX_TOP)
    emit(f"║  [发送] {fmt_hex(raw)}")
    emit(f"║         Addr={sid:02X} FC=06 Reg=0x{addr:04X}{tag} Val=0x{val16:04X} ({val16})")
    return raw


def _print_tx_write_multi(addr: int, regs: list[int], *, slave_id: int | None = None, emit: EmitFn = print) -> bytes:
    sid = _sid(slave_id)
    cnt = len(regs)
    payload = bytearray([addr >> 8, addr & 0xFF, cnt >> 8, cnt & 0xFF, (cnt * 2) & 0xFF])
    for r in regs:
        payload.extend([(r >> 8) & 0xFF, r & 0xFF])
    raw = build_modbus_frame(sid, 0x10, bytes(payload))
    meta = REG_BY_ADDR.get(addr)
    tag = f" ({meta.name})" if meta else ""
    reg_list = ", ".join(f"0x{r & 0xFFFF:04X}" for r in regs)
    emit(_BOX_TOP)
    emit(f"║  [发送] {fmt_hex(raw)}")
    emit(f"║         Addr={sid:02X} FC=10 StartReg=0x{addr:04X}{tag} Count={cnt} [{reg_list}]")
    return raw


def _print_rx_error(resp: Any, *, slave_id: int | None = None, emit: EmitFn = print) -> None:
    """安全打印从机异常响应或串口超时/IO 错误（绝不因缺字段崩溃）"""
    sid = _sid(slave_id)
    if is_modbus_exception(resp):
        fc = getattr(resp, "function_code", 0x80)
        exc = resp.exception_code
        raw = build_modbus_frame(sid, fc, bytes([exc]))
        emit(f"║  [接收] {fmt_hex(raw)}")
        emit(f"║         Addr={sid:02X} Err=0x{fc:02X} Code=0x{exc:02X} ({EXCEPTION_NAMES.get(exc, '未知')})")
    else:
        emit(f"║  [错误] 无有效应答/通信超时: {resp}")
    emit(_BOX_BOT)


def _print_rx_read(addr: int, registers: list[int], *, slave_id: int | None = None, emit: EmitFn = print) -> None:
    """统一打印 0x03 响应帧，支持单字、双字 32-bit 与任意多参数连续展开"""
    sid = _sid(slave_id)
    byte_cnt = len(registers) * 2
    resp_data = bytearray([byte_cnt])
    for v in registers:
        resp_data.extend([(v >> 8) & 0xFF, v & 0xFF])
    raw = build_modbus_frame(sid, 0x03, bytes(resp_data))
    emit(f"║  [接收] {fmt_hex(raw)}")
    emit(f"║         Addr={sid:02X} FC=03 ByteCnt={byte_cnt} Regs={len(registers)}")

    # 偶数起始且长度 >= 2 时按 32-bit 步进成对展开；尾部单字或奇数起点逐字打印
    idx = 0
    cur = addr
    while idx < len(registers):
        if (cur & 1) == 0 and (idx + 1) < len(registers):
            lo, hi = registers[idx], registers[idx + 1]
            v32 = regs_to_u32(lo, hi)
            meta = REG_BY_ADDR.get(cur)
            label = meta.name if meta else f"0x{cur:04X}"
            if len(registers) == 2:
                emit(f"║         低16=0x{lo:04X}  高16=0x{hi:04X}  32-bit=0x{v32:08X}")
            emit(f"║         [0x{cur:04X}] {label:<12s} = {format_od_value(cur, v32)}")
            idx += 2
            cur += 2
        else:
            v16 = registers[idx]
            emit(f"║         [0x{cur:04X}] Reg16 = 0x{v16:04X} ({v16})")
            idx += 1
            cur += 1
    emit(_BOX_BOT)


def _print_rx_write_single(addr: int, val16: int, *, slave_id: int | None = None, emit: EmitFn = print) -> None:
    sid = _sid(slave_id)
    val16 &= 0xFFFF
    raw = build_modbus_frame(sid, 0x06, bytes([addr >> 8, addr & 0xFF, val16 >> 8, val16 & 0xFF]))
    emit(f"║  [接收] {fmt_hex(raw)}")
    emit(f"║         Addr={sid:02X} FC=06 Reg=0x{addr:04X} Val=0x{val16:04X} → 写入成功")
    emit(_BOX_BOT)


def _print_rx_write_multi(addr: int, count: int, *, slave_id: int | None = None, emit: EmitFn = print) -> None:
    """打印真正的 8 字节 0x10 应答帧（不再误打请求帧）"""
    sid = _sid(slave_id)
    raw = build_modbus_frame(sid, 0x10, bytes([addr >> 8, addr & 0xFF, count >> 8, count & 0xFF]))
    emit(f"║  [接收] {fmt_hex(raw)}")
    emit(f"║         Addr={sid:02X} FC=10 StartReg=0x{addr:04X} Count={count} → 写入成功")
    emit(_BOX_BOT)


# ============================================================
# 底层事务封装（供逐帧解析与交互控制台共用）
# ============================================================
def tx_read_regs(
    client: Any,
    addr: int,
    count: int,
    show_raw: bool = True,
    *,
    slave_id: int | None = None,
    emit: EmitFn = print,
) -> tuple[bool, list[int] | None, Any]:
    sid = _sid(slave_id)
    if show_raw:
        _print_tx_read(addr, count, slave_id=sid, emit=emit)
    rr = client.read_holding_registers(address=addr, count=count, device_id=sid)
    if rr.isError():
        if show_raw:
            _print_rx_error(rr, slave_id=sid, emit=emit)
        return False, None, rr
    regs = list(getattr(rr, "registers", []))
    if len(regs) != count:
        if show_raw:
            emit(f"║  [错误] 返回寄存器数不符: 期望 {count}, 实际 {len(regs)}")
            emit(_BOX_BOT)
        return False, None, rr
    if show_raw:
        _print_rx_read(addr, regs, slave_id=sid, emit=emit)
    return True, regs, rr


def tx_write_u16(
    client: Any,
    addr: int,
    val16: int,
    show_raw: bool = True,
    *,
    slave_id: int | None = None,
    emit: EmitFn = print,
) -> tuple[bool, Any]:
    sid = _sid(slave_id)
    val16 &= 0xFFFF
    if show_raw:
        _print_tx_write(addr, val16, slave_id=sid, emit=emit)
    wr = client.write_register(address=addr, value=val16, device_id=sid)
    if wr.isError():
        if show_raw:
            _print_rx_error(wr, slave_id=sid, emit=emit)
        return False, wr
    if show_raw:
        _print_rx_write_single(addr, val16, slave_id=sid, emit=emit)
    return True, wr


def tx_write_multi(
    client: Any,
    addr: int,
    regs: list[int],
    show_raw: bool = True,
    *,
    slave_id: int | None = None,
    emit: EmitFn = print,
) -> tuple[bool, Any]:
    sid = _sid(slave_id)
    if show_raw:
        _print_tx_write_multi(addr, regs, slave_id=sid, emit=emit)
    wr = client.write_registers(address=addr, values=regs, device_id=sid)
    if wr.isError():
        if show_raw:
            _print_rx_error(wr, slave_id=sid, emit=emit)
        return False, wr
    if show_raw:
        _print_rx_write_multi(addr, len(regs), slave_id=sid, emit=emit)
    return True, wr


def tx_write_u32(
    client: Any,
    addr: int,
    val32: int,
    show_raw: bool = True,
    *,
    slave_id: int | None = None,
    emit: EmitFn = print,
) -> tuple[bool, Any]:
    lo, hi = s32_to_regs(val32)
    return tx_write_multi(client, addr, [lo, hi], show_raw=show_raw, slave_id=slave_id, emit=emit)


# ============================================================
# 模式 1：逐帧解析与 SDK V3 协议自检
# ============================================================
def run_detailed_test(client: Any) -> bool:
    """逐帧解析 + SDK V3 协议与对象字典关键回归验收（返回全部通过与否）"""
    passed = 0
    failed = 0

    def check(label: str, cond: bool, detail: str = "") -> None:
        nonlocal passed, failed
        if cond:
            passed += 1
            print(f"  [PASS] {label}{f' ({detail})' if detail else ''}")
        else:
            failed += 1
            print(f"  [FAIL] {label}{f' ({detail})' if detail else ''}")

    # 1. 状态与整型 32-bit 读（count=2）
    print("═══ 1. 整型/状态条目 (count=2, 32-bit) ═══")
    for reg in (REG_FAULT_CODE, REG_MAIN_STATE, REG_QUIESCENT, REG_CTRL_MODE):
        meta = REG_BY_ADDR[reg]
        print(f"\n{'─' * 60}\n【读】{meta.name} (0x{reg:04X})")
        ok, regs, _ = tx_read_regs(client, reg, 2, show_raw=True)
        check(f"读 {meta.name}", ok and regs is not None)
        time.sleep(0.03)

    # 2. Q16 物理量与掉电配置/增益抽检（count=2）
    print("\n\n═══ 2. Q16 遥测与配置/增益抽检 (count=2, 32-bit) ═══")
    for reg in (REG_SPD_OBS, REG_IQ_FBK, REG_ID_FBK, REG_VBUS_FBK, REG_LD_PU, REG_IQ_PI_KP, REG_SPD_LSEF_KP):
        meta = REG_BY_ADDR[reg]
        print(f"\n{'─' * 60}\n【读】{meta.name} (0x{reg:04X})")
        ok, regs, _ = tx_read_regs(client, reg, 2, show_raw=True)
        check(f"读 {meta.name}", ok and regs is not None)
        time.sleep(0.03)

    # 3. 域 0 全平台通用核心批量读 (0x0000..0x0018, count=18 与 count=26)
    print(f"\n{'─' * 60}\n【批量读】域 0 基础遥测 (0x0000, count=18, 9 项 32-bit)")
    ok, burst_regs, _ = tx_read_regs(client, REG_FAULT_CODE, 18, show_raw=True)
    check("域 0 单帧 18 寄存器连续批量读", ok and burst_regs is not None and len(burst_regs) == 18)
    time.sleep(0.03)

    print(f"\n{'─' * 60}\n【探测】域 0 通用核心全量批量读 (0x0000..0x0018, count=26, 含 CAPS 0x{REG_CAPS:04X})")
    ok_caps, caps_regs, _ = tx_read_regs(client, REG_CAPS, 2, show_raw=True)
    if ok_caps and caps_regs is not None:
        caps_val = regs_to_u32(caps_regs[0], caps_regs[1])
        check("读 CAPS (0x0012)", True)
        time.sleep(0.03)
        ok_b26, b26_regs, _ = tx_read_regs(client, REG_FAULT_CODE, 26, show_raw=True)
        check("域 0 通用核心 26 寄存器连续批量读 (0x0000..0x0018)", ok_b26 and b26_regs is not None and len(b26_regs) == 26)
        time.sleep(0.03)
        if (caps_val & (1 << 8)) != 0:
            ok_off, off_regs, _ = tx_read_regs(client, REG_SENSOR_OFFSET, 2, show_raw=True)
            check("读 SENSOR_OFFSET (0x0216)", ok_off and off_regs is not None)
            time.sleep(0.03)
    else:
        check("探测 SDK V3 CAPS (0x0012)", False)
    time.sleep(0.03)

    # 3.2 高地址系统自描述区 (0xFE00..0xFE24, count=38)
    print(f"\n{'─' * 60}\n【自描述】系统身份块 (0xFE00, count={SYS_REG_COUNT})")
    ok_sys, sys_regs, _ = tx_read_regs(client, REG_SYS_BASE, SYS_REG_COUNT, show_raw=True)
    sys_ok = ok_sys and sys_regs is not None and len(sys_regs) == SYS_REG_COUNT
    if sys_ok:
        magic = regs_to_u32(sys_regs[0], sys_regs[1])
        schema_hash = regs_to_u32(sys_regs[34], sys_regs[35])
        check("0xFE00 系统自描述区 Magic=='PMS3'", magic == SYS_MAGIC_VAL, f"0x{magic:08X}")
        check("0xFE22 外部业务字典指纹 OD_SCHEMA_HASH 可读", True, f"0x{schema_hash:08X}")
    else:
        check(f"0xFE00 系统自描述区单帧读 (count={SYS_REG_COUNT})", False)
    time.sleep(0.03)

    # 4. 32-bit 写回环测试 (FC=0x10 写回原 CtrlMode，不改变运行配置)
    print(f"\n{'─' * 60}\n【写回环】CtrlMode (0x{REG_CTRL_MODE:04X}, FC=0x10 count=2)")
    ok_rd, cm_regs, _ = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=False)
    if ok_rd and cm_regs is not None:
        ok_wr, _ = tx_write_multi(client, REG_CTRL_MODE, cm_regs, show_raw=True)
        check("FC=0x10 写 32-bit 保持寄存器", ok_wr)
    else:
        check("FC=0x10 写 32-bit 保持寄存器 (前置读失败)", False)
    time.sleep(0.03)

    # 5. SDK V3 负向安全门禁检查
    print("\n\n═══ 3. SDK V3 负向安全校验与协议锁闭环 ═══")

    # 5.1 未映射地址读应返回 0x02
    print(f"\n{'─' * 60}\n【负向】读未映射寄存器 (0x00FE, count=2, 期望异常 0x02)")
    ok_bad_rd, _, resp_bad_rd = tx_read_regs(client, 0x00FE, 2, show_raw=True)
    check(
        "未映射寄存器读拒绝 (0x02)",
        (not ok_bad_rd) and is_modbus_exception(resp_bad_rd) and resp_bad_rd.exception_code == 0x02,
    )
    time.sleep(0.03)

    # 5.2 奇数地址写应返回 0x02
    print(f"\n{'─' * 60}\n【负向】奇数地址写拒绝 (0x0105, FC=0x06, 期望异常 0x02)")
    ok_odd_wr, resp_odd_wr = tx_write_u16(client, 0x0105, 0, show_raw=True)
    check(
        "奇数地址写拒绝 (0x02)",
        (not ok_odd_wr) and is_modbus_exception(resp_odd_wr) and resp_odd_wr.exception_code == 0x02,
    )
    time.sleep(0.03)

    # 5.3 速度环 PI 分支激活守卫探测 (LSEF 固件下 0x0300 应返回 0x02)
    print(f"\n{'─' * 60}\n【分支守卫】读 SPD_PI_KP (0x0300, LSEF 激活时应返回异常 0x02)")
    ok_pi, _, resp_pi = tx_read_regs(client, REG_SPD_PI_KP, 2, show_raw=True)
    if (not ok_pi) and is_modbus_exception(resp_pi) and resp_pi.exception_code == 0x02:
        check("SpdCtrl union 分支守卫生效 (LSEF 激活, PI 拒绝 0x02)", True)
    elif ok_pi:
        check("SpdCtrl 当前激活分支为 PI (0x0300 可读)", True)
    else:
        check("SpdCtrl 分支守卫探测超时/异常", False)
    time.sleep(0.03)

    # 5.4 协议安全锁 0xFF00 (FC=0x06) 锁定 -> 允许读 -> 拦截写(0x04) -> 解锁
    print(f"\n{'─' * 60}\n【协议锁】0xFF00 (FC=0x06) 锁定 → 读放行 → 写拦截(0x04) → 解锁")
    locked = False
    try:
        ok_lk, _ = tx_write_u16(client, REG_LOCK_CTRL, 0x0001, show_raw=True)
        locked = ok_lk
        check("0xFF00 写入 LOCK (0x0001)", ok_lk)
        time.sleep(0.03)

        ok_rd_lk, _, _ = tx_read_regs(client, REG_MAIN_STATE, 2, show_raw=True)
        check("LOCKED 态读保持寄存器放行", ok_rd_lk)
        time.sleep(0.03)

        ok_wr_lk, resp_wr_lk = tx_write_u16(client, REG_CTRL_MODE, cm_regs[0] if cm_regs else 0, show_raw=True)
        check(
            "LOCKED 态写寄存器被拦截 (0x04)",
            (not ok_wr_lk) and is_modbus_exception(resp_wr_lk) and resp_wr_lk.exception_code == 0x04,
        )
        time.sleep(0.03)
    finally:
        if locked:
            ok_unlk, _ = tx_write_u16(client, REG_LOCK_CTRL, 0x0000, show_raw=True)
            check("0xFF00 写入 UNLOCK (0x0000)", ok_unlk)

    print(f"\n{'=' * 60}")
    print(f"  自检汇总: 通过 {passed} 项 / 失败 {failed} 项")
    print("=" * 60)
    return failed == 0


# ============================================================
# 模式 2~4：高频轮询压测（覆盖 count=2、count=18、0x06、0x10）
# ============================================================
def _start_macos_caffeinate() -> subprocess.Popen[bytes] | None:
    """macOS 压测期间启动 caffeinate -i -w <pid>，抑制系统空闲休眠与定时合并导致的假超时"""
    if sys.platform != "darwin":
        return None
    caffeinate_bin = shutil.which("caffeinate")
    if not caffeinate_bin:
        return None
    try:
        return subprocess.Popen(
            [caffeinate_bin, "-i", "-w", str(os.getpid())],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except OSError:
        return None


def _stop_macos_caffeinate(proc: subprocess.Popen[bytes] | None) -> None:
    if proc is None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=1.0)
    except Exception:
        pass


def run_stress_test(client: Any, sleep_ms: int, rw_mode: bool) -> bool:
    """高频轮询压测：随机 32-bit 读 + 18 寄存器长帧批量读 + (可选) 0x06/0x10 混合写"""
    from pymodbus.exceptions import ModbusIOException

    ctrl_regs: list[int] | None = None
    if rw_mode:
        ok_init, ctrl_regs, resp_init = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=False)
        if not ok_init or ctrl_regs is None:
            print(f"\n❌ 读写压测启动失败: 无法读取初始 CtrlMode (0x{REG_CTRL_MODE:04X}): {resp_init}")
            return False
        print(f"  初始 CtrlMode 快照: {regs_to_u32(ctrl_regs[0], ctrl_regs[1])} "
              f"({CTRL_MODE_NAMES.get(ctrl_regs[0], '?')})，将原值安全回写")

    # 压测读任务池: (addr, count, label)
    read_pool: list[tuple[int, int, str]] = [
        (REG_FAULT_CODE, 2,  "FaultCode"),
        (REG_MAIN_STATE, 2,  "MainState"),
        (REG_QUIESCENT,  2,  "Quiescent"),
        (REG_FAULT_CODE, 18, "Zone0Burst18"),
    ]

    stats = {
        "total":        0,
        "success":      0,
        "drive_fault":  0,
        "data_corrupt": 0,
        "timeout":      0,
        "exception":    0,
        "crash":        0,
        "total_rw":     0,
        "rw_success":   0,
        "rw_fail":      0,
    }

    import _bench_comm as bc

    caffeinate_proc = _start_macos_caffeinate()
    last_fault_mask = 0
    start = time.time()
    print(f"🚀 压测开始 | 间隔={sleep_ms}ms | "
          f"{'随机32位+18字批量读' if not rw_mode else '读写混合(0x03/0x06/0x10)'} | 按 q 或 Ctrl+C 停止\n")

    pending = False
    try:
        with bc.KeyWatcher() as kw:
            kw.drain()
            while True:
                ch = kw.poll_key()
                if ch in ("q", "Q", "\x03"):
                    print("\n\n🛑 手动终止")
                    break
                reg_addr, cnt, label = random.choice(read_pool)
                stats["total"] += 1
                pending = True

                try:
                    rr = client.read_holding_registers(address=reg_addr, count=cnt, device_id=SLAVE_ID)
                    if rr.isError():
                        if is_modbus_exception(rr):
                            stats["exception"] += 1
                        else:
                            stats["timeout"] += 1
                    elif hasattr(rr, "registers") and len(rr.registers) == cnt:
                        regs = rr.registers
                        valid = False
                        obs_fault: int | None = None
                        if cnt == 18:
                            fault = regs_to_u32(regs[0], regs[1])
                            state = regs_to_u32(regs[2], regs[3])
                            elec  = regs_to_u32(regs[12], regs[13])
                            mech  = regs_to_u32(regs[14], regs[15])
                            quies = regs_to_u32(regs[16], regs[17])
                            valid = (
                                (fault & ~VALID_FAULT_MASK) == 0
                                and 0 <= state <= 7
                                and elec <= 65535
                                and mech <= 65535
                                and quies in (0, 1)
                            )
                            if valid:
                                obs_fault = fault
                        else:
                            v32 = regs_to_u32(regs[0], regs[1])
                            if label == "FaultCode":
                                valid = ((v32 & ~VALID_FAULT_MASK) == 0)
                                if valid:
                                    obs_fault = v32
                            elif label == "MainState":
                                valid = (0 <= v32 <= 7)
                            elif label == "Quiescent":
                                valid = (v32 in (0, 1))

                        if valid:
                            stats["success"] += 1
                            if obs_fault is not None:
                                if obs_fault != 0:
                                    stats["drive_fault"] += 1
                                if obs_fault != last_fault_mask:
                                    elapsed_evt = time.time() - start
                                    if obs_fault != 0:
                                        print(f"[{elapsed_evt:7.1f}s] ⚠️ 驱动器故障上报: {decode_fault_bits(obs_fault)}")
                                    else:
                                        print(f"[{elapsed_evt:7.1f}s] ✅ 驱动器故障清除: {decode_fault_bits(obs_fault)}")
                                    last_fault_mask = obs_fault
                        else:
                            stats["data_corrupt"] += 1
                    else:
                        stats["data_corrupt"] += 1
                except ModbusIOException:
                    stats["timeout"] += 1
                except Exception:
                    stats["crash"] += 1
                pending = False

                if rw_mode and ctrl_regs is not None:
                    stats["total_rw"] += 1
                    try:
                        # 交替压测 0x06 单字写与 0x10 双字 32-bit 写
                        if (stats["total_rw"] & 1) == 1:
                            wr = client.write_register(address=REG_CTRL_MODE, value=ctrl_regs[0], device_id=SLAVE_ID)
                        else:
                            wr = client.write_registers(address=REG_CTRL_MODE, values=ctrl_regs, device_id=SLAVE_ID)
                        if wr.isError():
                            stats["rw_fail"] += 1
                            if is_modbus_exception(wr):
                                stats["exception"] += 1
                            else:
                                stats["timeout"] += 1
                        else:
                            stats["rw_success"] += 1
                    except ModbusIOException:
                        stats["rw_fail"] += 1
                        stats["timeout"] += 1
                    except Exception:
                        stats["rw_fail"] += 1
                        stats["crash"] += 1

                if stats["total"] % 500 == 0:
                    elapsed = time.time() - start
                    qps = stats["total"] / elapsed if elapsed > 0 else 0.0
                    line = (
                        f"[{elapsed:7.1f}s] 读帧={stats['total']:>8} | "
                        f"✅={stats['success']:>7} | "
                        f"⏱️={stats['timeout']:>4} | "
                        f"❗={stats['exception']:>4} | "
                        f"💥={stats['data_corrupt']:>3} | "
                        f"💀={stats['crash']:>3} | "
                        f"⚠️={stats['drive_fault']:>4} | "
                        f"{qps:.1f} fps"
                    )
                    if rw_mode:
                        line += f" | 写 {stats['rw_success']}/{stats['total_rw']}"
                    print(line)

                if sleep_ms > 0:
                    time.sleep(sleep_ms / 1000.0)

    except KeyboardInterrupt:
        print("\n\n🛑 手动终止")
    finally:
        _stop_macos_caffeinate(caffeinate_proc)
        if pending:
            stats["total"] -= 1

        elapsed = time.time() - start
        total = max(stats["total"], 1)
        print()
        print("=" * 60)
        print(f"  持续时间    : {elapsed:.1f}s")
        print(f"  总读帧数    : {stats['total']}")
        print(f"  读成功      : {stats['success']} ({stats['success'] * 100.0 / total:.2f}%)")
        print(f"  超时/丢包   : {stats['timeout']}")
        print(f"  异常响应    : {stats['exception']}")
        print(f"  数据错乱    : {stats['data_corrupt']}")
        print(f"  客户端崩溃  : {stats['crash']}")
        print(f"  驱动器故障帧: {stats['drive_fault']} (合法非零 FaultCode，不计入数据错乱)")
        if rw_mode:
            rw_total = max(stats["total_rw"], 1)
            print(f"  写操作      : {stats['rw_success']}/{stats['total_rw']} "
                  f"({stats['rw_success'] * 100.0 / rw_total:.2f}%, 失败={stats['rw_fail']})")
        print("=" * 60)
        all_ok = (
            stats["total"] > 0
            and stats["timeout"] == 0
            and stats["data_corrupt"] == 0
            and stats["exception"] == 0
            and stats["crash"] == 0
            and stats["rw_fail"] == 0
        )
        if all_ok:
            if stats["drive_fault"] > 0:
                print(f"  结论: ✅ 通信全部通过，无丢帧/无异常/无数据错乱/无崩溃（期间观测到 {stats['drive_fault']} 帧驱动器合法故障上报）")
            else:
                print("  结论: ✅ 全部通过，无丢帧/无异常/无数据错乱/无崩溃")
        else:
            print("  结论: ❌ 存在异常或未完成有效帧，请检查上述统计")

    return all_ok


# ============================================================
# 模式 5：交互式上位机控制台
# ============================================================
def _print_regs_table(zone_filter: int | None = None) -> None:
    zone_titles = {
        0: "域 0：只读遥测区 (RO, 核心 0x0000..0x0018 count=26; Eval 全量 ..0x001E count=32)",
        1: "域 1：实时控制与系统维护区 (RW/WO, 0x0100..0x011E)",
        2: "域 2：电机物理、限幅与传感器在线标定区 (RW, 0x0200..0x021A)",
        3: "域 3：控制环路增益与观测器同步区 (RW, 0x0300..0x030E)",
        0xFE: "系统自描述区 (RO, 0xFE00..0xFE24, count=38; 业务字典由外部 od_profile.json 描述)",
    }
    print()
    for z in (0, 1, 2, 3, 0xFE):
        if zone_filter is not None and z != zone_filter:
            continue
        print(f"  ── {zone_titles[z]} ──")
        for r in OD_REGS:
            if r.zone == z:
                print(f"    0x{r.addr:04X}  {r.name:<16s} [{r.access:<2s}][{r.dtype:<8s}]  {r.desc}")
    if zone_filter is None:
        print("  ── 协议保留 ──")
        print(f"    0x{REG_LOCK_CTRL:04X}  {'LOCK_CTRL':<16s} [WO][U16     ]  协议安全锁 (仅 FC=0x06: 0=解锁, 1=锁, 2=冻结)")
    print()


def _cmd_stat(client: Any, show_raw: bool, *, slave_id: int | None = None, emit: EmitFn = print) -> None:
    """全景状态快照：全平台通用域 0 核心 (0x0000..0x0018, count=26) + 0xFE1E (OD_EPOCH/NVM_STATE) + CtrlMode"""
    ok_z0, z0_regs, resp_z0 = tx_read_regs(client, REG_FAULT_CODE, 26, show_raw=show_raw, slave_id=slave_id, emit=emit)
    ok_meta, meta_regs, _ = tx_read_regs(client, REG_SYS_OD_EPOCH, 4, show_raw=show_raw, slave_id=slave_id, emit=emit)
    ok_cm, cm_regs, resp_cm = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=show_raw, slave_id=slave_id, emit=emit)

    emit("\n  ┌──────────────────────── 驱动器实时快照 ────────────────────────┐")
    if ok_z0 and z0_regs is not None:
        z0_items = [r for r in OD_REGS if r.zone == 0][: len(z0_regs) // 2]
        for k, meta in enumerate(z0_items):
            v32 = regs_to_u32(z0_regs[2 * k], z0_regs[2 * k + 1])
            emit(f"  │  0x{meta.addr:04X} {meta.name:<16s} : {format_od_value(meta.addr, v32)}")
    else:
        emit(f"  │  域 0 批量读失败: {resp_z0}")

    if ok_meta and meta_regs is not None and len(meta_regs) == 4:
        ep = regs_to_u32(meta_regs[0], meta_regs[1])
        nvm = regs_to_u32(meta_regs[2], meta_regs[3])
        emit(f"  │  0x{REG_OD_EPOCH:04X} {'OD_EPOCH':<16s} : {format_od_value(REG_OD_EPOCH, ep)}")
        emit(f"  │  0x{REG_NVM_STATE:04X} {'NVM_STATE':<16s} : {format_od_value(REG_NVM_STATE, nvm)}")

    if ok_cm and cm_regs is not None:
        cm_val = regs_to_u32(cm_regs[0], cm_regs[1])
        emit(f"  │  0x{REG_CTRL_MODE:04X} {'CTRL_MODE':<16s} : {format_od_value(REG_CTRL_MODE, cm_val)}")
    else:
        emit(f"  │  CtrlMode 读失败: {resp_cm}")

    if ok_z0 and z0_regs is not None and len(z0_regs) >= 2 and regs_to_u32(z0_regs[0], z0_regs[1]) != 0:
        ok_fs, fs_regs, _ = tx_read_regs(
            client, REG_SYS_FAULT_BASE, SYS_FAULT_REG_COUNT, show_raw=show_raw, slave_id=slave_id, emit=emit
        )
        if ok_fs and fs_regs is not None:
            snap = decode_fault_snapshot(fs_regs)
            if snap is not None and snap.valid:
                emit(f"  │  0x{REG_SYS_FAULT_BASE:04X} {'FAULT_SNAP':<16s} : {format_fault_snapshot(snap)}")
    emit("  └──────────────────────────────────────────────────────────────┘\n")


def _cmd_id(client: Any, show_raw: bool, *, slave_id: int | None = None, emit: EmitFn = print) -> None:
    """单帧读取高地址系统自描述区 (0xFE00..0xFE24, count=38)"""
    ok, regs, resp = tx_read_regs(client, REG_SYS_BASE, SYS_REG_COUNT, show_raw=show_raw, slave_id=slave_id, emit=emit)
    emit("\n  ┌──────────────────── SDK 系统自描述铭牌 (0xFE00) ──────────────────┐")
    if ok and regs is not None and len(regs) >= SYS_REG_COUNT:
        sys_items = [r for r in OD_REGS if r.zone == 0xFE][: len(regs) // 2]
        for k, meta in enumerate(sys_items):
            v32 = regs_to_u32(regs[2 * k], regs[2 * k + 1])
            emit(f"  │  0x{meta.addr:04X} {meta.name:<16s} : {format_od_value(meta.addr, v32)}")
    else:
        emit(f"  │  系统自描述区 (0xFE00) 读取失败: {resp}")
    emit("  └─────────────────────────────────────────────────────────────────┘\n")


def _cmd_dump_zone(
    client: Any,
    zone: int,
    title: str,
    show_raw: bool,
    *,
    slave_id: int | None = None,
    emit: EmitFn = print,
) -> None:
    emit(f"\n  ── {title} ──")
    sensor_cfg_regs = (
        REG_POS_BASE,
        REG_SENSOR_OFFSET,
        REG_SENSOR_INVERT,
        REG_HALL_CW_SEQ,
    )
    for r in OD_REGS:
        if r.zone != zone:
            continue
        ok, regs, resp = tx_read_regs(client, r.addr, 2, show_raw=show_raw, slave_id=slave_id, emit=emit)
        if ok and regs is not None:
            v32 = regs_to_u32(regs[0], regs[1])
            emit(f"    0x{r.addr:04X} {r.name:<15s} = {format_od_value(r.addr, v32)}")
        elif is_modbus_exception(resp) and resp.exception_code == 0x02 and zone == 3:
            emit(f"    0x{r.addr:04X} {r.name:<15s} = [INACTIVE / 未激活算法分支]")
        elif is_modbus_exception(resp) and resp.exception_code == 0x02 and r.addr in sensor_cfg_regs:
            emit(f"    0x{r.addr:04X} {r.name:<15s} = [INACTIVE / 非当前传感器或未映射]")
        else:
            emit(f"    0x{r.addr:04X} {r.name:<15s} = [ERROR: {resp}]")
    emit("")


def _print_interactive_help() -> None:
    print("""
  状态与观测:
    stat                           全景快照 (域 0 遥测 + 0xFE1E OD_EPOCH/NVM_STATE + CtrlMode)
    id | info                      单帧读取 0xFE00 系统自描述铭牌 (魔数/板型/UID32/通道能力/电机规格)
    r <addr|name> [count=2]        读保持寄存器 (支持寄存器名, 自动按类型解码)
    spd [float_pu]                 无参读转速; 带参写速度给定 (如: spd 0.25 / spd -0.5)
    vbus                           读直流母线电压 (PU)
    params                         导出域 2 电机/限幅/传感配置
    gains                          导出域 3 全部控制增益与同步核 (自动标注未激活分支)
    regs [0|1|2|3|0xFE]            查看 OD 寄存器速查表

  运行控制与科研调试:
    en | dis                       电机使能 / 停机 (0x0100 = 1 / 0)
    clr                            故障复位 (0x0102 = 1)
    mode [0..6|idle|trq|vel|pos|volt|vf|lock]
                                   无参读模式; 带参切换控制模式 (0x0104)
    stopmode [0|1|free|brake]      无参读停机策略; 带参切换 FREE / BRAKE (0x011A)
    sync [0..3]                    无参读同步核; 带参切 Hall 同步核 (0x030E)
    telem [0..6|16..18]            无参读分组; 带参切 VOFA+(1..6) 或 32B二进制(16..18) (0x0106)
    div [1..20]                    无参读分频; 带参设置遥测分频 (0x011C)
    udq <ud_pu> <uq_pu>            单帧 0x10 原子写 Ud + Uq + SyncToken=1 (如: udq 0.2 0.05)
    idq <id_pu> <iq_pu>            写 Id + Iq (0x10) 并触发 SyncToken=1 (如: idq 0.2 0.05)
    pos <ticks> [abs|short|base]   写位置目标 (可选同时切定位模式)

  系统维护 (0x011E SYS_CMD, 魔数保护):
    save | nvm                     触发异步 NVM 存盘并轮询 0xFE20 确认落盘 (0xA55A0001)
    reset | reboot                 触发延迟安全软复位 (0xA55A0002)

  底层通用写:
    w <addr|name> <val16>          FC=0x06 写单寄存器低 16 位 (枚举/标志)
    w32 <addr|name> <val32>        FC=0x10 写 32-bit 整数 (支持负数与 0x)
    wq <addr|name> <float_pu>      FC=0x10 按 Q16 浮点 PU 写 32-bit 寄存器

  协议安全锁 (0xFF00, FC=0x06):
    lock | unlock | freeze         锁定(仅读) / 解锁 / 冻结

  其他:
    raw [on|off]                   开关收发帧 HEX 事务框打印
    h | help                       显示本帮助
    q | quit | exit                退出
""")


def run_interactive(client: Any) -> None:
    """交互式 Modbus RTU 上位机控制台"""
    show_raw = True

    print("""
  ╔══════════════════════════════════════════════════════╗
  ║   PMSM FOC — Modbus RTU 交互式上位机控制台           ║
  ║   支持寄存器名/0x地址/浮点PU直写 | ↑↓ 历史命令       ║
  ╚══════════════════════════════════════════════════════╝
""")
    print("  常用: stat | en | dis | clr | mode <vel|vf|lock> | spd <pu> | udq <d> <q> | telem <0..6>")
    print("  通用: r <addr|name> [cnt=2] | w / w32 / wq | params | gains | regs | lock/unlock | h | q")
    print()

    while True:
        try:
            line = input("modbus> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break

        if not line:
            continue

        parts = line.split()
        cmd = parts[0].lower()

        if cmd in ("q", "quit", "exit"):
            break
        if cmd in ("h", "help", "?"):
            _print_interactive_help()
            continue

        try:
            # ── 原始帧打印开关 ──
            if cmd == "raw":
                if len(parts) >= 2:
                    show_raw = parts[1].lower() in ("1", "on", "true", "yes")
                else:
                    show_raw = not show_raw
                print(f"  HEX 帧明细显示: {'ON' if show_raw else 'OFF'}")

            # ── 寄存器速查表 ──
            elif cmd == "regs":
                zf = int(parts[1], 0) if len(parts) >= 2 else None
                _print_regs_table(zf)

            # ── 全景快照 / 域导出 ──
            elif cmd == "stat":
                _cmd_stat(client, show_raw)
            elif cmd in ("id", "info"):
                _cmd_id(client, show_raw)
            elif cmd == "params":
                _cmd_dump_zone(client, 2, "域 2：电机物理与限幅配置 (NVM)", show_raw)
            elif cmd == "gains":
                _cmd_dump_zone(client, 3, "域 3：控制环路增益 (NVM)", show_raw)

            # ── 通用读 (默认 count=2) ──
            elif cmd in ("r", "read"):
                if len(parts) < 2:
                    print("  ❌ 用法: r <addr|name> [count=2]")
                    continue
                addr = parse_reg_ref(parts[1])
                count = parse_uint(parts[2]) if len(parts) >= 3 else 2
                if not (1 <= count <= 125):
                    print("  ❌ count 须在 1..125 之间")
                    continue
                ok, regs, resp = tx_read_regs(client, addr, count, show_raw=show_raw)
                if not show_raw:
                    if ok and regs is not None:
                        if count == 2 and (addr & 1) == 0:
                            v32 = regs_to_u32(regs[0], regs[1])
                            meta = REG_BY_ADDR.get(addr)
                            nm = meta.name if meta else f"0x{addr:04X}"
                            print(f"  {nm} = {format_od_value(addr, v32)}")
                        else:
                            print(f"  regs = {[f'0x{x:04X}' for x in regs]}")
                    else:
                        print(f"  ❌ 读失败: {resp}")

            # ── 通用写 16-bit (FC=0x06) ──
            elif cmd in ("w", "write"):
                if len(parts) < 3:
                    print("  ❌ 用法: w <addr|name> <val16>")
                    continue
                addr = parse_reg_ref(parts[1])
                val16 = parse_uint(parts[2])
                if not (0 <= val16 <= 0xFFFF):
                    print("  ❌ FC=0x06 仅支持 0..65535 (0x0000..0xFFFF)，写 32-bit 请用 w32 或 wq")
                    continue
                meta = REG_BY_ADDR.get(addr)
                if meta is not None and meta.dtype in ("Q16", "S32"):
                    print(f"  ⚠️ 提示: {meta.name} 为有符号 32-bit ({meta.dtype})，建议优先使用 w32 / wq 写满高 16 位")
                ok, resp = tx_write_u16(client, addr, val16, show_raw=show_raw)
                if not show_raw:
                    print("  ✅ 写入成功" if ok else f"  ❌ 写入失败: {resp}")

            # ── 通用写 32-bit 整数 (FC=0x10, count=2) ──
            elif cmd == "w32":
                if len(parts) < 3:
                    print("  ❌ 用法: w32 <addr|name> <val32>")
                    continue
                addr = parse_reg_ref(parts[1])
                val32 = int(parts[2], 0)
                ok, resp = tx_write_u32(client, addr, val32, show_raw=show_raw)
                if not show_raw:
                    print(f"  ✅ 写入 0x{addr:04X} = {val32}" if ok else f"  ❌ 写入失败: {resp}")

            # ── 通用写 Q16 标幺浮点 (FC=0x10, count=2) ──
            elif cmd == "wq":
                if len(parts) < 3:
                    print("  ❌ 用法: wq <addr|name> <float_pu>")
                    continue
                addr = parse_reg_ref(parts[1])
                val_pu = float(parts[2])
                q16 = float_to_q16(val_pu)
                ok, resp = tx_write_u32(client, addr, q16, show_raw=show_raw)
                if ok:
                    print(f"  ✅ 0x{addr:04X} ← {val_pu:+.6f} PU (Q16={q16}, 0x{q16 & 0xFFFFFFFF:08X})")
                elif not show_raw:
                    print(f"  ❌ 写入失败: {resp}")

            # ── 电机启停与故障复位 ──
            elif cmd in ("en", "enable", "start"):
                ok, resp = tx_write_u16(client, REG_RUN_CMD, 1, show_raw=show_raw)
                print("  ✅ 已发送电机使能 (RunCmd=1)" if ok else f"  ❌ 使能失败: {resp}")

            elif cmd in ("dis", "disable", "stop"):
                ok, resp = tx_write_u16(client, REG_RUN_CMD, 0, show_raw=show_raw)
                print("  ✅ 已发送电机停机 (RunCmd=0)" if ok else f"  ❌ 停机失败: {resp}")

            elif cmd in ("clr", "clear", "faultclr"):
                ok, resp = tx_write_u16(client, REG_FAULT_CLR, 1, show_raw=show_raw)
                print("  ✅ 已触发故障复位 (FaultClr=1)" if ok else f"  ❌ 故障复位被拒绝(仅 FAULT 态可写): {resp}")

            # ── 控制模式读/切 ──
            elif cmd == "mode":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        m = regs_to_u32(regs[0], regs[1])
                        print(f"  当前控制模式: {m} ({CTRL_MODE_NAMES.get(m, 'UNKNOWN')})")
                    elif not show_raw:
                        print(f"  ❌ 读取失败: {resp}")
                else:
                    tok = parts[1].lower()
                    m = CTRL_MODE_ALIASES[tok] if tok in CTRL_MODE_ALIASES else parse_uint(tok)
                    ok, resp = tx_write_u16(client, REG_CTRL_MODE, m, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ 控制模式已切换为 {m} ({CTRL_MODE_NAMES.get(m, 'UNKNOWN')})")
                    elif not show_raw:
                        print(f"  ❌ 模式切换失败: {resp}")

            # ── VOFA+ 遥测分组读/切 ──
            elif cmd == "telem":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_TELEM_GROUP, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        g = regs_to_u32(regs[0], regs[1])
                        print(f"  当前 VOFA+ 遥测分组: {g} ({TELEM_GROUP_NAMES.get(g, 'CUSTOM')})")
                    elif not show_raw:
                        print(f"  ❌ 读取失败: {resp}")
                else:
                    g = parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_TELEM_GROUP, g, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ VOFA+ 遥测分组已切换为 {g} ({TELEM_GROUP_NAMES.get(g, 'CUSTOM')})")
                    elif not show_raw:
                        print(f"  ❌ 切换失败: {resp}")

            # ── 转速读/写 ──
            elif cmd in ("spd", "speed"):
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_SPD_OBS, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        v32 = regs_to_u32(regs[0], regs[1])
                        print(f"  SPD_OBS = {format_od_value(REG_SPD_OBS, v32)}")
                    elif not show_raw:
                        print(f"  ❌ 读取失败: {resp}")
                else:
                    val_pu = float(parts[1])
                    q16 = float_to_q16(val_pu)
                    ok, resp = tx_write_u32(client, REG_SPD_TARGET, q16, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ SPD_TARGET ← {val_pu:+.4f} PU (Q16={q16})")
                    elif not show_raw:
                        print(f"  ❌ 写转速目标失败: {resp}")

            # ── 母线电压读 ──
            elif cmd == "vbus":
                ok, regs, resp = tx_read_regs(client, REG_VBUS_FBK, 2, show_raw=show_raw)
                if ok and regs is not None:
                    v32 = regs_to_u32(regs[0], regs[1])
                    print(f"  VBUS_FBK = {format_od_value(REG_VBUS_FBK, v32)}")
                elif not show_raw:
                    print(f"  ❌ 读取失败: {resp}")

            # ── Ud/Uq 单帧原子下发 + SyncToken=1 ──
            elif cmd == "udq":
                if len(parts) < 3:
                    print("  ❌ 用法: udq <ud_pu> <uq_pu>  (例如: udq 0.2 0.05)")
                    continue
                ud_pu, uq_pu = float(parts[1]), float(parts[2])
                ud_lo, ud_hi = s32_to_regs(float_to_q16(ud_pu))
                uq_lo, uq_hi = s32_to_regs(float_to_q16(uq_pu))
                # 0x0112 (UD) + 0x0114 (UQ) + 0x0116 (SYNC_TOKEN=1) 连续 6 寄存器一帧原子提交
                ok, resp = tx_write_multi(client, REG_UD_SHADOW, [ud_lo, ud_hi, uq_lo, uq_hi, 1, 0], show_raw=show_raw)
                if ok:
                    print(f"  ✅ 原子同步生效: Ud={ud_pu:+.4f} PU, Uq={uq_pu:+.4f} PU")
                elif not show_raw:
                    print(f"  ❌ 下发失败: {resp}")

            # ── Id/Iq 写入 + SyncToken=1（不覆盖 Ud/Uq 影子）──
            elif cmd == "idq":
                if len(parts) < 3:
                    print("  ❌ 用法: idq <id_pu> <iq_pu>  (例如: idq 0.2 0.05)")
                    continue
                id_pu, iq_pu = float(parts[1]), float(parts[2])
                id_lo, id_hi = s32_to_regs(float_to_q16(id_pu))
                iq_lo, iq_hi = s32_to_regs(float_to_q16(iq_pu))
                ok1, resp1 = tx_write_multi(client, REG_ID_SHADOW, [id_lo, id_hi, iq_lo, iq_hi], show_raw=show_raw)
                if not ok1:
                    if not show_raw:
                        print(f"  ❌ 写 Id/Iq 影子失败: {resp1}")
                    continue
                ok2, resp2 = tx_write_u16(client, REG_SYNC_TOKEN, 1, show_raw=show_raw)
                if ok2:
                    print(f"  ✅ 同步生效: Id={id_pu:+.4f} PU, Iq={iq_pu:+.4f} PU")
                elif not show_raw:
                    print(f"  ❌ 写 SyncToken 失败: {resp2}")

            # ── 位置目标与定位模式 ──
            elif cmd == "pos":
                if len(parts) < 2:
                    print("  ❌ 用法: pos <ticks> [abs|short|base|0|1|2]")
                    continue
                ticks = int(parts[1], 0)
                if len(parts) >= 3:
                    pm_tok = parts[2].lower()
                    pm = POS_MODE_ALIASES[pm_tok] if pm_tok in POS_MODE_ALIASES else parse_uint(pm_tok)
                    ok_m, resp_m = tx_write_u16(client, REG_POS_MODE, pm, show_raw=show_raw)
                    if not ok_m:
                        if not show_raw:
                            print(f"  ❌ 写定位模式失败: {resp_m}")
                        continue
                ok_p, resp_p = tx_write_u32(client, REG_POS_TARGET, ticks, show_raw=show_raw)
                if ok_p:
                    print(f"  ✅ POS_TARGET ← {ticks} Ticks ({(ticks & 0xFFFF) * 360.0 / 65536.0:.2f}°)")
                elif not show_raw:
                    print(f"  ❌ 写位置目标失败: {resp_p}")

            # ── 协议安全锁 (严格走 FC=0x06 写 0xFF00) ──
            elif cmd in ("lock", "unlock", "freeze"):
                lock_map = {
                    "unlock": (0x0000, "解锁"),
                    "lock":   (0x0001, "锁定"),
                    "freeze": (0x0002, "冻结"),
                }
                val16, cn = lock_map[cmd]
                ok, resp = tx_write_u16(client, REG_LOCK_CTRL, val16, show_raw=show_raw)
                if ok:
                    print(f"  ✅ 协议已{cn} (0xFF00 ← 0x{val16:04X})")
                elif not show_raw:
                    print(f"  ❌ 协议{cn}失败: {resp}")

            elif cmd == "stopmode":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_STOP_MODE, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        print(f"  ✅ STOP_MODE = {format_od_value(REG_STOP_MODE, regs_to_u32(regs[0], regs[1]))}")
                    elif not show_raw:
                        print(f"  ❌ 读停机策略失败: {resp}")
                else:
                    sm_alias = {"free": 0, "brake": 1}
                    sm_val = sm_alias[parts[1].lower()] if parts[1].lower() in sm_alias else parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_STOP_MODE, sm_val, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ STOP_MODE ← {format_od_value(REG_STOP_MODE, sm_val)}")
                    elif not show_raw:
                        print(f"  ❌ 切换停机策略失败: {resp}")

            elif cmd == "sync":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_SPD_SYNC_MODE, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        print(f"  ✅ SPD_SYNC_MODE = {format_od_value(REG_SPD_SYNC_MODE, regs_to_u32(regs[0], regs[1]))}")
                    elif not show_raw:
                        print(f"  ❌ 读同步核失败: {resp}")
                else:
                    sv = parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_SPD_SYNC_MODE, sv, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ SPD_SYNC_MODE ← {format_od_value(REG_SPD_SYNC_MODE, sv)}")
                    elif not show_raw:
                        print(f"  ❌ 切换同步核失败: {resp}")

            elif cmd == "div":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_TELEM_DIV, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        print(f"  ✅ TELEM_DIV = {regs_to_u32(regs[0], regs[1])}")
                    elif not show_raw:
                        print(f"  ❌ 读遥测分频失败: {resp}")
                else:
                    dv = parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_TELEM_DIV, dv, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ TELEM_DIV ← {dv}")
                    elif not show_raw:
                        print(f"  ❌ 设置分频失败: {resp}")

            elif cmd in ("save", "nvm"):
                ok, resp = tx_write_u32(client, REG_SYS_CMD, SYSCMD_NVM_SAVE, show_raw=show_raw)
                if not ok:
                    if not show_raw:
                        print(f"  ❌ NVM 存盘命令被拒: {resp}")
                else:
                    t_end = time.monotonic() + 2.5
                    done = False
                    while time.monotonic() < t_end:
                        time.sleep(0.05)
                        ok_s, r_s, _ = tx_read_regs(client, REG_NVM_STATE, 2, show_raw=False)
                        if ok_s and r_s is not None:
                            st, dirty, res = decode_nvm_state(regs_to_u32(r_s[0], r_s[1]))
                            if st == 1 and dirty == 0 and res == 0:
                                print("  ✅ NVM 存盘完成 (NVM_STATE=IDLE, Dirty=0)")
                                done = True
                                break
                            if st == 4:
                                print(f"  ❌ NVM 存盘出错 (res={res})")
                                done = True
                                break
                    if not done:
                        print("  ⚠ NVM 存盘请求已受理，等待完成超时")

            elif cmd in ("reset", "reboot"):
                ok, resp = tx_write_u32(client, REG_SYS_CMD, SYSCMD_SOFT_RESET, show_raw=show_raw)
                if ok:
                    print("  ✅ 已下发安全软复位指令 (SYS_CMD=0xA55A0002)，板卡将在应答排空后重启")
                elif not show_raw:
                    print(f"  ❌ 软复位被拒: {resp}")

            else:
                print(f"  ❌ 未知命令: {cmd} (输入 h 查看帮助)")

        except Exception as e:
            print(f"  💀 命令异常: {e}")

    print("\n  交互模式结束")



def _select_diag_mode_interactive() -> tuple[bool, bool, int]:
    """二级菜单：选择逐帧协议自检或链路压测模式，返回 (stress_mode, rw_mode, sleep_ms)。"""
    import _bench_comm as bc

    print("""
  ── Modbus RTU 帧诊断与链路压测 ──
    [1] 逐帧解析与 SDK V3 协议自检   (十六进制原始收发帧 + 负向门禁 + 协议锁)
    [2] 只读压测 (10 ms 间隔)        (含域 0 批量读)
    [3] 读写混合压测 (10 ms 间隔)    (0x03 + 0x06 + 0x10)
    [4] 全速只读压测 (0 ms 间隔)     (探测物理链路极限吞吐)""")
    while True:
        try:
            raw = input("  输入选项 [默认 1 | q=返回]: ").strip() or "1"
        except (EOFError, KeyboardInterrupt):
            raise bc.UserQuitError()
        low = raw.lower()
        if low in ("q", "quit", "b", "back"):
            raise bc.UserQuitError()
        if raw == "1":
            return False, False, 10
        if raw == "2":
            return True, False, 10
        if raw == "3":
            return True, True, 10
        if raw == "4":
            return True, False, 0
        print("  无效输入，请输入 1~4 或 q 返回。")


def _run_session(
    *,
    port: str | None,
    baud: int,
    slave_id: int,
    mode_label: str,
    timeout: float,
    debug: bool,
    propagate_cancel: bool,
    runner: Any,
) -> int:
    from pymodbus.client import ModbusSerialClient

    mt.BAUDRATE = baud
    mt.SLAVE_ID = slave_id

    if port:
        mt.SERIAL_PORT = port
    else:
        try:
            mt.SERIAL_PORT = bc.select_port("选择 Modbus RTU 串口 (TTL / RS-485 / USB-CDC)")
        except bc.UserQuitError:
            if propagate_cancel:
                raise
            print("  已取消启动。")
            return 0
        except (EOFError, KeyboardInterrupt):
            print("\n  已取消启动。")
            return 0

    logging.basicConfig(format="%(levelname)s:%(name)s:%(message)s")
    log = logging.getLogger("pymodbus")
    log.setLevel(logging.DEBUG if debug else logging.WARNING)

    print("=" * 60)
    print("  PMSM SDK V3 — Modbus RTU 协议栈测试与交互")
    print(f"  端口: {mt.SERIAL_PORT}  @ {mt.BAUDRATE}bps  从机号: {mt.SLAVE_ID}")
    print(f"  模式: {mode_label}")
    print("=" * 60)

    client = ModbusSerialClient(
        port=mt.SERIAL_PORT,
        baudrate=mt.BAUDRATE,
        parity="N",
        stopbits=1,
        bytesize=8,
        timeout=timeout,
    )

    if not client.connect():
        print(f"\n❌ 无法打开串口: {mt.SERIAL_PORT}")
        free_ports, busy_ports = scan_serial_ports(include_non_usb=False)
        if free_ports:
            print("   当前空闲 USB 串口:")
            for info in free_ports:
                print(f"     - {info.device}  {info.label_detail()}")
        if busy_ports:
            print("   当前已占用 USB 串口:")
            for info in busy_ports:
                print(f"     - {info.device}  {info.label_detail()} (被 {info.busy_by} 占用)")
        return 1

    ok = True
    try:
        ok = bool(runner(client))
    finally:
        client.close()
    return 0 if ok else 1


def run_console(argv: list[str] | None = None, *, propagate_cancel: bool = False) -> int:
    """单口 Modbus RTU 交互式上位机控制台入口。"""
    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py console",
        description="PMSM SDK V3 — 单口 Modbus RTU 交互控制台",
    )
    parser.add_argument("-p", "--port", default=None, help="串口设备路径 (不指定则扫描空闲串口供选择)")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUDRATE, help=f"波特率 (默认: {DEFAULT_BAUDRATE})")
    parser.add_argument("--id", type=int, default=DEFAULT_SLAVE_ID, help=f"Modbus 从机地址 (默认: {DEFAULT_SLAVE_ID})")
    parser.add_argument("--debug", action="store_true", help="开启 pymodbus 底层收发 DEBUG 日志")
    args = parser.parse_args(argv)

    def _run(client: Any) -> bool:
        run_interactive(client)
        return True

    return _run_session(
        port=args.port,
        baud=args.baud,
        slave_id=args.id,
        mode_label="交互式上位机控制台",
        timeout=1.0,
        debug=args.debug,
        propagate_cancel=propagate_cancel,
        runner=_run,
    )


def run_diag(argv: list[str] | None = None, *, propagate_cancel: bool = False) -> int:
    """单口 Modbus RTU 逐帧协议自检与链路压测入口。"""
    import _bench_comm as bc

    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py diag",
        description="PMSM SDK V3 — 单口 Modbus RTU 逐帧自检与链路压测",
    )
    parser.add_argument("-p", "--port", default=None, help="串口设备路径 (不指定则扫描空闲串口供选择)")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUDRATE, help=f"波特率 (默认: {DEFAULT_BAUDRATE})")
    parser.add_argument("--id", type=int, default=DEFAULT_SLAVE_ID, help=f"Modbus 从机地址 (默认: {DEFAULT_SLAVE_ID})")
    parser.add_argument("--detail", action="store_true", help="直接执行逐帧解析与 SDK V3 协议自检")
    parser.add_argument("--stress", action="store_true", help="直接进入高频压测模式")
    parser.add_argument("--rw", action="store_true", help="压测时启用读写混合 (0x03 + 0x06 + 0x10)")
    parser.add_argument("-s", "--sleep", type=int, default=10, help="压测帧间隔 ms (默认: 10, 0=全速)")
    parser.add_argument("--debug", action="store_true", help="开启 pymodbus 底层收发 DEBUG 日志")
    args = parser.parse_args(argv)

    stress_mode = args.stress
    detail_mode = args.detail
    rw_mode = args.rw
    sleep_ms = max(args.sleep, 0)

    if not (stress_mode or detail_mode):
        try:
            stress_mode, rw_mode, sleep_ms = _select_diag_mode_interactive()
            detail_mode = not stress_mode
        except bc.UserQuitError:
            if propagate_cancel:
                raise
            print("  已取消启动。")
            return 0

    if stress_mode:
        label = f"压测 ({'读写混合' if rw_mode else '只读'})  间隔: {sleep_ms}ms"

        def _run_stress(client: Any) -> bool:
            return run_stress_test(client, sleep_ms, rw_mode)

        return _run_session(
            port=args.port,
            baud=args.baud,
            slave_id=args.id,
            mode_label=label,
            timeout=0.5,
            debug=args.debug,
            propagate_cancel=propagate_cancel,
            runner=_run_stress,
        )

    def _run_detail(client: Any) -> bool:
        ok = run_detailed_test(client)
        print()
        if ok:
            print("  结果: Modbus RTU 协议栈与 SDK V3 自检全部通过 ✅")
        else:
            print("  结果: 存在未通过项，请检查上方 [FAIL] 明细 ❌")
        return ok

    return _run_session(
        port=args.port,
        baud=args.baud,
        slave_id=args.id,
        mode_label="逐帧解析与 SDK V3 协议自检",
        timeout=1.0,
        debug=args.debug,
        propagate_cancel=propagate_cancel,
        runner=_run_detail,
    )


if __name__ == "__main__":
    sys.exit(run_console())
