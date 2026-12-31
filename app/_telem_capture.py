#!/usr/bin/env python3
"""
PMSM FOC 半自动化高频波形采集脚本（双口：Modbus RTU + USB-CDC）
==========================================================================
基于统一协议模块 _telem_proto.py，同时支持：
  - 32 B 定点二进制科研帧 (0x0106 = 16..18)：一次采集 12 路连续量 + FOC 拍号 seq
    + ISR 主状态/Hall 原始扇区/边沿事件标志 + CRC16，自动输出 .npz + .csv + 科研总览图。
  - VOFA+ 4 通道 JustFloat (0x0106 = 1..6)：兼容快速目视调试。

安全机制:
  1. 每个涉及发波的工况开始前暂停并打印转速、时长、停机策略与护栏，须按 Enter 确认。
  2. 运行期间支持非阻塞单键急停（空格 / x / 回车 / Ctrl+C）。
  3. 触发驱动器故障、超速/过流护栏或通信异常/断开时立即下发停机。
  4. finally 中始终执行停机并恢复入口 CTRL_MODE / STOP_MODE / TELEM_GROUP / TELEM_DIV / SYNC_MODE。

用法 (通过统一入口 pmsm_cli.py 调用):
  python app/pmsm_cli.py telem --tag adrc_12ch
  python app/pmsm_cli.py telem --groups 16 --div 1 --scenarios stop_free,reverse
  python app/pmsm_cli.py telem --groups 17 --div 1 --scenarios stop_free --tag hall_geo
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import argparse
import csv
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
from typing import Any

import numpy as np

_SCRIPT_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _SCRIPT_DIR.parent
_DEFAULT_FOC_FREQ_HZ = 20000.0

if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import _app_paths as ap  # noqa: E402
import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _telem_proto as tp  # noqa: E402

# 对象字典地址（单一真源：复用 _modbus_core）
REG_FAULT_CODE = mt.REG_FAULT_CODE
REG_MAIN_STATE = mt.REG_MAIN_STATE
REG_CAPS = mt.REG_CAPS
REG_STATUS_FLAGS = mt.REG_STATUS_FLAGS
REG_RUN_CMD = mt.REG_RUN_CMD
REG_CTRL_MODE = mt.REG_CTRL_MODE
REG_TELEM_GROUP = mt.REG_TELEM_GROUP
REG_SPD_TARGET = mt.REG_SPD_TARGET
REG_STOP_MODE = mt.REG_STOP_MODE
REG_TELEM_DIV = mt.REG_TELEM_DIV
REG_SPD_SYNC_MODE = mt.REG_SPD_SYNC_MODE

SNAPSHOT_REGS: tuple[tuple[str, int, str], ...] = (
    ("fault_code", REG_FAULT_CODE, "u32"),
    ("main_state", REG_MAIN_STATE, "u32"),
    ("caps", REG_CAPS, "hex"),
    ("status_flags", REG_STATUS_FLAGS, "hex"),
    ("ctrl_mode", REG_CTRL_MODE, "u32"),
    ("telem_group", REG_TELEM_GROUP, "u32"),
    ("telem_div", REG_TELEM_DIV, "u32"),
    ("stop_mode", REG_STOP_MODE, "u32"),
    ("spd_acc_max_pu", 0x020A, "q16"),
    ("spd_dec_max_pu", 0x020C, "q16"),
    ("iq_pull_lim_pu", 0x020E, "q16"),
    ("iq_regen_lim_pu", 0x0210, "q16"),
    ("zero_spd_thd_pu", 0x0212, "q16"),
    ("sensor_offset_ticks", 0x0216, "u32"),
    ("spd_pi_kp_pu", 0x0300, "q16"),
    ("spd_pi_ki_pu", 0x0302, "q16"),
    ("spd_lsef_kp_pu", 0x030C, "q16"),
    ("spd_sync_mode", REG_SPD_SYNC_MODE, "u32"),
)

# 弹窗前时序预警/推荐时长只需读取相邻的加减速上限（单笔 4 寄存器块读，避免高频遥测期间连发 18 笔）
TIMING_PROBE_REGS: tuple[tuple[str, int, str], ...] = (
    ("spd_acc_max_pu", 0x020A, "q16"),
    ("spd_dec_max_pu", 0x020C, "q16"),
)

CTRL_MODE_VELOCITY = mt.CTRL_MODE_VELOCITY
STOP_MODE_FREE = 0
STOP_MODE_BRAKE = 1

SCENARIO_DESC: dict[str, str] = {
    "stop_free": "正转稳速 → 停机 (STOP_MODE=FREE)",
    "stop_brake": "正转稳速 → 停机 (STOP_MODE=BRAKE)",
    "reverse": "正转稳速 → 反转过零 → 停机",
    "step": "正转低速 → 正转二段速 → 停机",
    "passive": "零发波被动采集（用于手盘转子 / 静态噪声观察）",
}


@dataclass
class PhaseEvent:
    sample_idx: int
    t_foc_s: float
    rx_t_s: float
    phase: str
    detail: str


class AbortRunError(Exception):
    """单次工况因急停、护栏触发或通信/能力异常中止（可选携带底层 Modbus 异常码与错误分类）。"""

    def __init__(
        self,
        message: str,
        *,
        exc_code: int | None = None,
        err_kind: str = "",
        addr: int | None = None,
    ) -> None:
        super().__init__(message)
        self.exc_code = exc_code
        self.err_kind = err_kind
        self.addr = addr


def _format_snap_u32(u32: int, fmt: str) -> Any:
    if fmt == "hex":
        return f"0x{u32:08X}"
    if fmt == "q16":
        return round(mt.u32_to_s32(u32) / tp.Q16_SCALE, 6)
    return u32


def _read_snapshot(
    modbus: bc.ModbusDriver,
    regs: tuple[tuple[str, int, str], ...] = SNAPSHOT_REGS,
    *,
    pace_s: float = 0.0,
) -> dict[str, Any]:
    """读取板卡参数快照：自动将相邻 32-bit 寄存器合并为单笔块读以显著降低总线占用，块读异常时逐项回退。"""
    snap: dict[str, Any] = {}
    groups: list[list[tuple[str, int, str]]] = []
    for item in regs:
        if groups and item[1] == groups[-1][-1][1] + 2 and len(groups[-1]) < 16:
            groups[-1].append(item)
        else:
            groups.append([item])

    for gi, grp in enumerate(groups):
        if gi > 0 and pace_s > 0.0:
            time.sleep(pace_s)
        if len(grp) > 1:
            start_addr = grp[0][1]
            ok, raw_regs, _exc, _msg = modbus.read_regs(start_addr, len(grp) * 2)
            if ok and raw_regs is not None and len(raw_regs) >= len(grp) * 2:
                for idx, (name, _reg, fmt) in enumerate(grp):
                    u32 = mt.regs_to_u32(raw_regs[idx * 2], raw_regs[idx * 2 + 1])
                    snap[name] = _format_snap_u32(u32, fmt)
                continue
        for name, reg, fmt in grp:
            ok, u32, _exc, msg = modbus.read_u32(reg)
            if not ok or u32 is None:
                snap[name] = f"ERR:{msg}"
                continue
            snap[name] = _format_snap_u32(u32, fmt)
    return snap


def _read_sdk_git_meta() -> dict[str, Any]:
    import _app_paths as ap

    info: dict[str, Any] = {"app_version": ap.APP_VERSION, "packaged": ap.is_frozen()}
    if ap.is_frozen():
        return info
    try:
        head = subprocess.check_output(
            ["git", "-C", str(_REPO_ROOT), "rev-parse", "--short", "HEAD"],
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
        dirty = bool(
            subprocess.check_output(
                ["git", "-C", str(_REPO_ROOT), "status", "--porcelain"],
                text=True,
                stderr=subprocess.DEVNULL,
            ).strip()
        )
        info["workbench_commit"] = head
        info["workbench_dirty"] = dirty
    except Exception:
        info["workbench_commit"] = "unknown"
        info["workbench_dirty"] = None
    return info


def _read_default_foc_freq_hz() -> float:
    return _DEFAULT_FOC_FREQ_HZ


def _wait_with_guards(
    duration_s: float,
    phase: str,
    modbus: bc.ModbusDriver,
    usb: tp.TelemStreamReceiver,
    schema: tp.TelemSchema,
    watcher: bc.KeyWatcher,
    max_spd_pu: float,
    max_iq_pu: float,
    *,
    check_motion: bool,
    run_t0: float,
) -> None:
    deadline = time.monotonic() + duration_s
    last_poll = 0.0
    last_print = 0.0
    while True:
        now = time.monotonic()
        if now >= deadline:
            break
        key = watcher.poll_key()
        if key in (" ", "x", "X", "\r", "\n"):
            raise AbortRunError(f"用户按键急停 (phase={phase})")
        if usb.had_io_error:
            raise AbortRunError(f"USB-CDC 断开: {usb.last_error}")

        latest = usb.latest_phys()
        if check_motion and latest is not None:
            phys = latest[1]
            if schema.spd_field and schema.spd_field in phys:
                spd_live = abs(phys[schema.spd_field])
                if spd_live > max_spd_pu:
                    raise AbortRunError(f"遥测超速护栏触发: |{schema.spd_field}|={spd_live:.3f} > {max_spd_pu:.3f} PU")
            if schema.iq_field and schema.iq_field in phys:
                iq_live = abs(phys[schema.iq_field])
                if iq_live > max_iq_pu:
                    raise AbortRunError(f"遥测过流护栏触发: |{schema.iq_field}|={iq_live:.3f} > {max_iq_pu:.3f} PU")

        if (now - last_poll) >= 0.12:
            last_poll = now
            ok, regs, _exc, msg = modbus.read_regs(REG_FAULT_CODE, 8)
            if not ok or regs is None:
                raise AbortRunError(f"Modbus 轮询失败: {msg}")
            fault = mt.regs_to_u32(regs[0], regs[1])
            spd_pu = mt.u32_to_s32(mt.regs_to_u32(regs[4], regs[5])) / tp.Q16_SCALE
            iq_pu = mt.u32_to_s32(mt.regs_to_u32(regs[6], regs[7])) / tp.Q16_SCALE
            if fault != 0:
                raise AbortRunError(f"驱动器故障: 0x{fault:08X} ({mt.decode_fault_bits(fault)})")
            if check_motion and abs(spd_pu) > max_spd_pu:
                raise AbortRunError(f"Modbus 超速护栏触发: |Spd|={abs(spd_pu):.3f} > {max_spd_pu:.3f} PU")
            if check_motion and abs(iq_pu) > max_iq_pu:
                raise AbortRunError(f"Modbus 过流护栏触发: |Iq|={abs(iq_pu):.3f} > {max_iq_pu:.3f} PU")

        if (now - last_print) >= 0.10:
            last_print = now
            elapsed = now - run_t0
            cnt = usb.recorded_count()
            extra = ""
            if latest is not None:
                phys = latest[1]
                k0, k1 = schema.live_fields
                parts = []
                for k in (k0, k1):
                    if k and k in phys:
                        parts.append(f"{k}={phys[k]:+.3f}")
                if parts:
                    extra = "  " + "  ".join(parts)
            print(f"\r\033[K  [{elapsed:4.2f}s] {phase:<8s} frames={cnt:6d}{extra}  [空格/x/回车 急停]", end="", flush=True)

        time.sleep(min(0.015, max(0.0, deadline - time.monotonic())))


def _wait_telemetry_active(usb: tp.TelemStreamReceiver, timeout_s: float = 1.0) -> bool:
    base = usb.frame_counter()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if usb.frame_counter() > base:
            return True
        time.sleep(0.02)
    return False


def _extract_isr_state_transitions(cols: dict[str, np.ndarray]) -> list[dict[str, Any]]:
    """直接从 32 B 帧内 MainState 提取硬件 50 us 级状态迁移时刻。"""
    st = cols.get("main_state")
    ts = cols.get("t_foc_s")
    seqs = cols.get("seq")
    if st is None or ts is None or seqs is None or len(st) < 2:
        return []
    chg = np.where(st[1:] != st[:-1])[0] + 1
    out: list[dict[str, Any]] = []
    for idx in chg[:32]:
        i = int(idx)
        s0 = int(st[i - 1])
        s1 = int(st[i])
        out.append(
            {
                "sample_idx": i,
                "seq": int(seqs[i]),
                "t_foc_s": round(float(ts[i]), 6),
                "from": tp.MAIN_STATE_NAMES.get(s0, str(s0)),
                "to": tp.MAIN_STATE_NAMES.get(s1, str(s1)),
            }
        )
    return out


def _save_justfloat_csv(
    path: Path,
    schema: tp.TelemSchema,
    samples: list[tuple[float, str, float, float, float, float]],
    fs_eff_hz: float,
) -> None:
    c0, c1, c2, c3 = schema.fields
    dt_s = 1.0 / fs_eff_hz
    header = [
        "idx",
        "t_foc_s",
        "rx_t_s",
        "phase",
        "ch0_raw",
        "ch1_raw",
        "ch2_raw",
        "ch3_raw",
        c0.col_name,
        c1.col_name,
        c2.col_name,
        c3.col_name,
    ]
    with path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.writer(fp)
        writer.writerow(header)
        for idx, (rx_t, phase, v0, v1, v2, v3) in enumerate(samples):
            writer.writerow(
                [
                    idx,
                    f"{idx * dt_s:.6f}",
                    f"{rx_t:.6f}",
                    phase,
                    f"{v0:.0f}",
                    f"{v1:.0f}",
                    f"{v2:.0f}",
                    f"{v3:.0f}",
                    f"{c0.convert_scalar(v0):.6f}",
                    f"{c1.convert_scalar(v1):.6f}",
                    f"{c2.convert_scalar(v2):.6f}",
                    f"{c3.convert_scalar(v3):.6f}",
                ]
            )


def _save_bin32_npz_and_csv(
    npz_path: Path,
    csv_path: Path | None,
    schema: tp.TelemSchema,
    cols: dict[str, np.ndarray],
    rx_ts: list[float],
    phases: list[str],
) -> None:
    n = len(cols["t_foc_s"])
    rx_arr = np.asarray(rx_ts[:n], dtype=np.float64)
    ph_arr = np.asarray(phases[:n])
    save_dict: dict[str, Any] = {"rx_t_s": rx_arr, "phase": ph_arr}
    save_dict.update(cols)
    np.savez_compressed(npz_path, **save_dict)

    if csv_path is None:
        return
    field_cols = [f.col_name for f in schema.fields]
    aux_flag_key = "hall_raw" if schema.flags_layout in tp.HALL_FLAGS_LAYOUTS else "obs_mode"
    header = ["idx", "seq", "foc_tick", "t_foc_s", "rx_t_s", "phase", "main_state", aux_flag_key, "new_edge", "spd_valid", *field_cols]
    t_arr = cols["t_foc_s"]
    seq_arr = cols["seq"]
    tick_arr = cols["foc_tick"]
    st_arr = cols["main_state"]
    hr_arr = cols[aux_flag_key]
    ne_arr = cols["new_edge"]
    sv_arr = cols["spd_valid"]
    f_arrs = [cols[c] for c in field_cols]
    with csv_path.open("w", newline="", encoding="utf-8") as fp:
        writer = csv.writer(fp)
        writer.writerow(header)
        for i in range(n):
            row: list[Any] = [
                i,
                int(seq_arr[i]),
                int(tick_arr[i]),
                f"{t_arr[i]:.6f}",
                f"{rx_arr[i]:.6f}",
                phases[i],
                int(st_arr[i]),
                int(hr_arr[i]),
                int(ne_arr[i]),
                int(sv_arr[i]),
            ]
            for a in f_arrs:
                row.append(f"{a[i]:.6f}")
            writer.writerow(row)


def _prepare_mpl() -> Any | None:
    mpl_dir = Path(tempfile.gettempdir()) / "pmsm_mplconfig"
    mpl_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("MPLCONFIGDIR", str(mpl_dir))
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        return plt
    except Exception:
        return None


def _save_justfloat_plot(
    path: Path,
    title: str,
    schema: tp.TelemSchema,
    samples: list[tuple[float, str, float, float, float, float]],
    events: list[PhaseEvent],
    fs_eff_hz: float,
) -> tuple[bool, str]:
    if not samples:
        return False, "无样本"
    plt = _prepare_mpl()
    if plt is None:
        return False, "matplotlib 不可用"

    dt_s = 1.0 / fs_eff_hz
    ts = [idx * dt_s for idx in range(len(samples))]
    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 7.6), dpi=130)
    for ch_idx, spec in enumerate(schema.fields):
        ax = axes[ch_idx]
        ys = [spec.convert_scalar(row[2 + ch_idx]) for row in samples]
        ax.plot(ts, ys, linewidth=0.8)
        ax.set_ylabel(f"{spec.name}\n({spec.unit})", fontsize=9)
        ax.grid(True, linestyle=":", linewidth=0.5, alpha=0.7)
        for ev in events:
            ax.axvline(ev.t_foc_s, color="tab:red", linestyle="--", linewidth=0.7, alpha=0.7)
            if ch_idx == 0:
                ax.text(ev.t_foc_s, ax.get_ylim()[1], f" {ev.phase}", fontsize=7, color="tab:red", va="top")

    axes[0].set_title(title, fontsize=10)
    axes[-1].set_xlabel(f"FOC sample time t_foc_s (fs={fs_eff_hz:.0f} Hz, s)", fontsize=9)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
    return True, ""


def _save_bin32_plot(
    path: Path,
    title: str,
    schema: tp.TelemSchema,
    cols: dict[str, np.ndarray],
    events: list[PhaseEvent],
    isr_trans: list[dict[str, Any]],
) -> tuple[bool, str]:
    ts = cols["t_foc_s"]
    if len(ts) == 0:
        return False, "无样本"
    plt = _prepare_mpl()
    if plt is None:
        return False, "matplotlib 不可用"

    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(12, 8.6), dpi=135)

    if "gt_spd_PU" in cols and "spd_obs_PU" in cols:  # 带真值的控制/ADRC 帧 (如 bin_cb_adrc)
        axes[0].plot(ts, cols["gt_spd_PU"], linewidth=0.95, color="black", label="gt_spd")
        axes[0].plot(ts, cols["spd_meas_PU"], linewidth=0.55, alpha=0.45, color="tab:gray", label="spd_meas")
        if "spd_corr_PU" in cols:
            axes[0].plot(ts, cols["spd_corr_PU"], linewidth=0.75, color="tab:cyan", label="spd_corr")
        axes[0].plot(ts, cols["spd_obs_PU"], linewidth=0.90, color="tab:blue", label="spd_obs (z1)")
        if "spd_ref_PU" in cols:
            axes[0].plot(ts, cols["spd_ref_PU"], linewidth=0.85, linestyle="--", color="tab:red", label="spd_ref")
        axes[0].set_ylabel("Speed (PU)", fontsize=9)
        axes[0].legend(loc="upper right", fontsize=7.0, ncol=5)

        axes[1].plot(ts, cols["iq_ref_PU"], linewidth=0.85, color="tab:blue", label="iq_ref")
        axes[1].plot(ts, cols["iq_fbk_PU"], linewidth=0.60, alpha=0.55, color="tab:gray", label="iq_fbk")
        if "spd_dist_obs_PU" in cols:
            axes[1].plot(ts, cols["spd_dist_obs_PU"], linewidth=0.85, color="tab:green", label="z2 (dist)")
        axes[1].set_ylabel("Iq / Z2 (PU)", fontsize=9)
        axes[1].legend(loc="upper right", fontsize=7.5, ncol=3)

        axes[2].plot(ts, cols["elec_angle_deg"], linewidth=0.7, color="tab:blue", label="elec_angle")
        if "gt_elec_deg" in cols:
            axes[2].plot(ts, cols["gt_elec_deg"], linewidth=0.7, linestyle="--", color="tab:orange", label="gt_elec")
        axes[2].set_ylabel("ElecAngle (deg)", fontsize=9)
        axes[2].legend(loc="upper right", fontsize=7.5, ncol=2)

        axes[3].step(ts, cols["main_state"], where="post", linewidth=0.85, color="tab:red", label="MainState")
        axes[3].set_ylabel("MainState", fontsize=8.5, color="tab:red")
        axes[3].set_ylim(-0.5, 8.5)
        axes[3].legend(loc="upper left", fontsize=7.5)
        if "obs_mode" in cols:
            ax3r = axes[3].twinx()
            ax3r.step(ts, cols["obs_mode"], where="post", linewidth=0.85, color="tab:purple", label="ObsMode (0/1/2)")
            ax3r.set_ylabel("ObsMode", fontsize=8.5, color="tab:purple")
            ax3r.set_ylim(-0.5, 2.5)
            ax3r.legend(loc="upper right", fontsize=7.5)
    elif "gt_spd_PU" in cols and "step_period_ms" in cols:  # 编码器谐波标定与真值对齐 (如 bin_cb_enc_cal)
        axes[0].plot(ts, cols["gt_spd_PU"], linewidth=0.95, color="black", label="gt_spd")
        axes[0].plot(ts, cols["spd_meas_PU"], linewidth=0.60, alpha=0.55, color="tab:gray", label="spd_meas")
        if "spd_corr_PU" in cols:
            axes[0].plot(ts, cols["spd_corr_PU"], linewidth=0.85, color="tab:blue", label="spd_corr")
        axes[0].set_ylabel("Speed (PU)", fontsize=9)
        axes[0].legend(loc="upper right", fontsize=7.5, ncol=3)

        axes[1].plot(ts, cols["step_period_ms"], linewidth=0.85, color="tab:orange", label="step_period (ms)")
        axes[1].set_ylabel("Step Period\n(ms)", fontsize=9)
        axes[1].legend(loc="upper right", fontsize=7.5)

        axes[2].plot(ts, cols["elec_angle_deg"], linewidth=0.7, color="tab:blue", label="elec_angle")
        if "gt_elec_deg" in cols:
            axes[2].plot(ts, cols["gt_elec_deg"], linewidth=0.7, linestyle="--", color="tab:orange", label="gt_elec")
        axes[2].set_ylabel("ElecAngle (deg)", fontsize=9)
        axes[2].legend(loc="upper right", fontsize=7.5, ncol=2)

        axes[3].plot(ts, cols["mech_angle_deg"], linewidth=0.7, color="tab:green", label="mech_angle")
        if "gt_mech_deg" in cols:
            axes[3].plot(ts, cols["gt_mech_deg"], linewidth=0.7, linestyle="--", color="tab:red", label="gt_mech")
        axes[3].set_ylabel("MechAngle (deg)", fontsize=9)
        axes[3].legend(loc="upper right", fontsize=7.5, ncol=2)
    elif "step_period_ms" in cols and "spd_obs_PU" in cols:  # Hall 几何捕获 (如 bin_hall_geo)
        axes[0].plot(ts, cols["spd_meas_PU"], linewidth=0.6, alpha=0.5, color="tab:gray", label="spd_meas")
        axes[0].plot(ts, cols["spd_obs_PU"], linewidth=0.9, color="tab:blue", label="spd_obs")
        axes[0].set_ylabel("Speed (PU)", fontsize=9)
        axes[0].legend(loc="upper right", fontsize=7.5, ncol=2)

        axes[1].plot(ts, cols["step_period_ms"], linewidth=0.8, color="tab:orange", label="step_period")
        axes[1].set_ylabel("Step Period\n(ms)", fontsize=9)
        axes[1].legend(loc="upper right", fontsize=7.5)

        axes[2].plot(ts, cols["elec_angle_deg"], linewidth=0.7, color="tab:blue", label="elec_angle")
        axes[2].plot(ts, cols["mech_angle_deg"], linewidth=0.8, color="tab:green", label="mech_angle")
        axes[2].set_ylabel("Angle (deg)", fontsize=9)
        axes[2].legend(loc="upper right", fontsize=7.5, ncol=2)

        axes[3].plot(ts, cols["iq_ref_PU"], linewidth=0.8, color="tab:blue", label="iq_ref")
        axes[3].plot(ts, cols["iq_fbk_PU"], linewidth=0.6, alpha=0.6, color="tab:gray", label="iq_fbk")
        axes[3].plot(ts, cols["spd_dist_obs_PU"], linewidth=0.8, color="tab:green", label="z2")
        axes[3].set_ylabel("Iq / Z2 (PU)", fontsize=9)
        axes[3].legend(loc="upper right", fontsize=7.5, ncol=3)
    elif "ia_fbk_PU" in cols and "pwm_a_ticks" in cols:  # 17: BIN_INNER
        axes[0].plot(ts, cols["ia_fbk_PU"], linewidth=0.7, label="ia")
        axes[0].plot(ts, cols["ib_fbk_PU"], linewidth=0.7, label="ib")
        axes[0].plot(ts, cols["ic_fbk_PU"], linewidth=0.7, label="ic")
        axes[0].set_ylabel("Iabc (PU)", fontsize=9)
        axes[0].legend(loc="upper right", fontsize=7.5, ncol=3)

        axes[1].plot(ts, cols["iq_ref_PU"], linewidth=0.85, label="iq_ref")
        axes[1].plot(ts, cols["iq_fbk_PU"], linewidth=0.7, alpha=0.7, label="iq_fbk")
        axes[1].plot(ts, cols["id_ref_PU"], linewidth=0.8, linestyle="--", label="id_ref")
        axes[1].plot(ts, cols["id_fbk_PU"], linewidth=0.7, alpha=0.7, label="id_fbk")
        axes[1].set_ylabel("Idq (PU)", fontsize=9)
        axes[1].legend(loc="upper right", fontsize=7.5, ncol=4)

        axes[2].plot(ts, cols["uq_ref_PU"], linewidth=0.8, label="uq_ref")
        axes[2].plot(ts, cols["ud_ref_PU"], linewidth=0.8, label="ud_ref")
        axes[2].set_ylabel("Udq (PU)", fontsize=9)
        axes[2].legend(loc="upper right", fontsize=7.5, ncol=2)

        axes[3].plot(ts, cols["pwm_a_ticks"], linewidth=0.7, label="pwm_a")
        axes[3].plot(ts, cols["pwm_b_ticks"], linewidth=0.7, label="pwm_b")
        axes[3].plot(ts, cols["pwm_c_ticks"], linewidth=0.7, label="pwm_c")
        axes[3].set_ylabel("PWM (ticks)", fontsize=9)
        axes[3].legend(loc="upper right", fontsize=7.5, ncol=3)
    elif "spd_ref_PU" in cols and "uq_ref_PU" in cols:  # 16: BIN_ADRC / BIN_CTRL (12ch)
        axes[0].plot(ts, cols["spd_meas_PU"], linewidth=0.55, alpha=0.45, color="tab:gray", label="spd_meas")
        if "spd_corr_PU" in cols:
            axes[0].plot(ts, cols["spd_corr_PU"], linewidth=0.75, alpha=0.80, color="tab:cyan", label="spd_corr")
        if "spd_obs_PU" in cols:
            axes[0].plot(ts, cols["spd_obs_PU"], linewidth=0.95, color="tab:blue", label="spd_obs (z1)")
        elif "spd_filt_PU" in cols:
            axes[0].plot(ts, cols["spd_filt_PU"], linewidth=0.95, color="tab:blue", label="spd_filt")
        axes[0].plot(ts, cols["spd_ref_PU"], linewidth=0.95, linestyle="--", color="tab:red", label="spd_ref")
        axes[0].set_ylabel("Speed (PU)", fontsize=9)
        axes[0].legend(loc="upper right", fontsize=7.5, ncol=4)

        axes[1].plot(ts, cols["iq_fbk_PU"], linewidth=0.55, alpha=0.45, color="tab:gray", label="iq_fbk")
        axes[1].plot(ts, cols["iq_ref_PU"], linewidth=0.85, color="tab:blue", label="iq_ref")
        if "iq_sync_PU" in cols:
            axes[1].plot(ts, cols["iq_sync_PU"], linewidth=0.85, color="tab:orange", label="iq_sync (u_c)")
        elif "iq_obs_PU" in cols:
            axes[1].plot(ts, cols["iq_obs_PU"], linewidth=0.85, color="tab:orange", label="iq_sync (u_c)")
        if "spd_dist_obs_PU" in cols:
            axes[1].plot(ts, cols["spd_dist_obs_PU"], linewidth=0.85, color="tab:green", label="z2 (dist)")
        axes[1].set_ylabel("Current / Z2 (PU)", fontsize=9)
        axes[1].legend(loc="upper right", fontsize=7.5, ncol=4)

        axes[2].plot(ts, cols["uq_ref_PU"], linewidth=0.85, color="tab:purple", label="uq_ref")
        axes[2].plot(ts, cols["ud_ref_PU"], linewidth=0.80, color="tab:brown", label="ud_ref")
        axes[2].plot(ts, cols["id_fbk_PU"], linewidth=0.75, color="tab:cyan", label="id_fbk")
        axes[2].set_ylabel("Udq / Id (PU)", fontsize=9)
        axes[2].legend(loc="upper right", fontsize=7.5, ncol=3)

        if "vbus_PU" in cols:
            axes[3].plot(ts, cols["vbus_PU"], linewidth=0.85, color="tab:olive", label="vbus (PU)")
            axes[3].set_ylabel("Vbus (PU)", fontsize=9)
        else:
            axes[3].plot(ts, cols["elec_angle_deg"], linewidth=0.65, color="tab:olive", label="elec_angle (deg)")
            axes[3].set_ylabel("ElecAngle (deg)", fontsize=9)
        axes[3].legend(loc="upper left", fontsize=7.5)
        ax3r = axes[3].twinx()
        ax3r.step(ts, cols["main_state"], where="post", linewidth=0.8, color="tab:red", alpha=0.75, label="MainState")
        ax3r.set_ylabel("MainState", fontsize=8.5, color="tab:red")
        ax3r.set_ylim(-0.5, 8.5)
        ax3r.legend(loc="upper right", fontsize=7.5)
    else:  # 任意第三方自定义 BIN32 组：自动分组绘制前 4 组字段
        fcols = [f.col_name for f in schema.fields if f.col_name in cols]
        chunk = max(1, (len(fcols) + 3) // 4)
        for ax_i in range(4):
            seg = fcols[ax_i * chunk : (ax_i + 1) * chunk]
            for cname in seg:
                axes[ax_i].plot(ts, cols[cname], linewidth=0.8, label=cname)
            if seg:
                axes[ax_i].legend(loc="upper right", fontsize=7.5, ncol=min(3, len(seg)))

    for ax_i, ax in enumerate(axes):
        ax.grid(True, linestyle=":", linewidth=0.5, alpha=0.7)
        for ev in events:
            if ev.sample_idx > 0:
                ax.axvline(ev.t_foc_s, color="tab:red", linestyle="--", linewidth=0.65, alpha=0.6)
                if ax_i == 0:
                    ax.text(ev.t_foc_s, ax.get_ylim()[1], f" {ev.phase}", fontsize=7, color="tab:red", va="top")
        for tr in isr_trans:
            ax.axvline(tr["t_foc_s"], color="black", linestyle=":", linewidth=0.65, alpha=0.55)

    axes[0].set_title(title, fontsize=9.5)
    axes[-1].set_xlabel("Hardware FOC time t_foc_s = unwrap(seq) / fs_foc (s)", fontsize=9)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)
    return True, ""


def _run_single_capture(
    scenario: str,
    schema: tp.TelemSchema,
    modbus: bc.ModbusDriver,
    usb: tp.TelemStreamReceiver,
    out_dir: Path,
    args: argparse.Namespace,
) -> dict[str, Any]:
    is_motion = scenario != "passive"
    stop_mode = STOP_MODE_BRAKE if scenario == "stop_brake" else STOP_MODE_FREE
    stop_name = "BRAKE" if stop_mode == STOP_MODE_BRAKE else "FREE"
    max_spd_pu = args.max_spd if args.max_spd is not None else max(0.75, max(args.speed, args.speed2) + 0.30)
    max_iq_pu = args.max_iq
    div = args.div
    fs_foc_hz = args.fs_hz
    fs_eff_hz = fs_foc_hz / float(div)

    print("\n  ┌──────────────────────────────────────────────────────────")
    print(f"  │ 工况: {scenario} — {SCENARIO_DESC[scenario]}")
    print(f"  │ 遥测: 组 {schema.group_id} ({schema.code.upper()}) — {schema.desc}")
    print(f"  │ 速率: FOC={fs_foc_hz:.0f} Hz / div={div} → 采样={fs_eff_hz:.0f} Hz ({'32B 定点二进制' if schema.is_binary else '20B JustFloat'})")
    if is_motion:
        spd_desc = f"+{args.speed:.2f} PU"
        if scenario == "reverse":
            spd_desc = f"+{args.speed:.2f} → -{args.speed:.2f} PU"
        elif scenario == "step":
            spd_desc = f"+{args.speed:.2f} → +{args.speed2:.2f} PU"
        print(
            f"  │ [会启动电机发波] 给定: {spd_desc}, 停机策略: {stop_name}, "
            f"预采/稳态/二段/尾采: {args.pre:.2f}/{args.hold:.2f}/{args.rev:.2f}/{args.tail:.2f} s"
        )
        print(f"  │ 软护栏: |Spd| <= {max_spd_pu:.2f} PU, |Iq| <= {max_iq_pu:.2f} PU  |  急停: 空格 / x / 回车 / Ctrl+C")
    else:
        print(f"  │ [零发波] 被动采集时长: {args.passive_s:.2f} s")
    print("  └──────────────────────────────────────────────────────────")

    ans = input("  确认执行 [Enter 开始 | s 跳过 | q 退出]: ").strip().lower()
    if ans in ("q", "quit"):
        raise bc.UserQuitError()
    if ans in ("s", "skip"):
        print("  => [SKIP]")
        return {"scenario": scenario, "group": schema.group_id, "status": "SKIP"}

    pre_snap = _read_snapshot(modbus)
    fault_val = pre_snap.get("fault_code", 0)
    if is_motion and fault_val != 0:
        msg = f"入口存在故障码 fault_code={fault_val}，请先排查并清除故障"
        print(f"  => [FAIL] {msg}")
        return {"scenario": scenario, "group": schema.group_id, "status": "FAIL", "error": msg}

    if is_motion:
        for reg, val, label in (
            (REG_RUN_CMD, 0, "RUN_CMD=0"),
            (REG_CTRL_MODE, CTRL_MODE_VELOCITY, "CTRL_MODE=VELOCITY"),
            (REG_STOP_MODE, stop_mode, f"STOP_MODE={stop_name}"),
            (REG_SPD_TARGET, mt.float_to_q16(args.speed), f"SPD_TARGET=+{args.speed:.3f}"),
        ):
            ok, _exc, msg = modbus.write_u32(reg, val)
            if not ok:
                print(f"  => [FAIL] 下发 {label} 失败: {msg}")
                return {"scenario": scenario, "group": schema.group_id, "status": "FAIL", "error": f"{label}: {msg}"}

    ok, _exc, msg = modbus.write_u32(REG_TELEM_DIV, div)
    if not ok:
        print(f"  => [FAIL] 设置遥测分频 div={div} (0x011C) 失败: {msg}")
        return {"scenario": scenario, "group": schema.group_id, "status": "FAIL", "error": msg}

    usb.set_schema(schema)
    ok, _exc, msg = modbus.write_u32(REG_TELEM_GROUP, schema.group_id)
    if not ok:
        print(f"  => [FAIL] 切换遥测组 {schema.group_id} (0x0106) 失败: {msg}")
        return {"scenario": scenario, "group": schema.group_id, "status": "FAIL", "error": msg}

    time.sleep(0.03)
    usb.flush_rx()
    if not _wait_telemetry_active(usb, timeout_s=1.0):
        print("  => [FAIL] 未在 1.0 s 内收到有效遥测帧，请确认 USB-CDC 端口与固件版本")
        return {"scenario": scenario, "group": schema.group_id, "status": "FAIL", "error": "no telemetry frames"}

    dt_eff_s = 1.0 / fs_eff_hz
    events: list[PhaseEvent] = []
    status = "OK"
    err_msg = ""
    init_phase = "passive" if not is_motion else "pre"
    run_t0, resync0, bad_crc0 = usb.start_recording(init_phase)
    events.append(PhaseEvent(0, 0.0, 0.0, init_phase, "start recording"))

    def mark_phase(name: str, detail: str) -> None:
        s_idx, rx_t = usb.set_phase(name)
        events.append(PhaseEvent(s_idx, round(s_idx * dt_eff_s, 6), round(rx_t, 6), name, detail))

    try:
        with bc.KeyWatcher() as watcher:
            if not is_motion:
                _wait_with_guards(
                    args.passive_s, "passive", modbus, usb, schema, watcher, max_spd_pu, max_iq_pu, check_motion=False, run_t0=run_t0
                )
            else:
                if args.pre > 0.0:
                    _wait_with_guards(
                        args.pre, "pre", modbus, usb, schema, watcher, max_spd_pu, max_iq_pu, check_motion=False, run_t0=run_t0
                    )

                mark_phase("run_fwd", f"RUN_CMD=1 spd=+{args.speed:.3f}")
                ok, _exc, msg = modbus.write_u32(REG_RUN_CMD, 1)
                if not ok:
                    raise AbortRunError(f"使能失败: {msg}")
                _wait_with_guards(
                    args.hold, "run_fwd", modbus, usb, schema, watcher, max_spd_pu, max_iq_pu, check_motion=True, run_t0=run_t0
                )

                if scenario == "reverse":
                    mark_phase("run_rev", f"SPD_TARGET=-{args.speed:.3f}")
                    ok, _exc, msg = modbus.write_u32(REG_SPD_TARGET, mt.float_to_q16(-args.speed))
                    if not ok:
                        raise AbortRunError(f"反转目标下发失败: {msg}")
                    _wait_with_guards(
                        args.rev, "run_rev", modbus, usb, schema, watcher, max_spd_pu, max_iq_pu, check_motion=True, run_t0=run_t0
                    )
                elif scenario == "step":
                    mark_phase("run_step", f"SPD_TARGET=+{args.speed2:.3f}")
                    ok, _exc, msg = modbus.write_u32(REG_SPD_TARGET, mt.float_to_q16(args.speed2))
                    if not ok:
                        raise AbortRunError(f"二段速下发失败: {msg}")
                    _wait_with_guards(
                        args.rev, "run_step", modbus, usb, schema, watcher, max_spd_pu, max_iq_pu, check_motion=True, run_t0=run_t0
                    )

                mark_phase("rampdn", f"RUN_CMD=0 stop={stop_name}")
                ok, _exc, msg = modbus.write_u32(REG_RUN_CMD, 0)
                if not ok:
                    raise AbortRunError(f"停机命令失败: {msg}")
                _wait_with_guards(
                    args.tail, "rampdn", modbus, usb, schema, watcher, max_spd_pu, max_iq_pu, check_motion=False, run_t0=run_t0
                )
    except (AbortRunError, KeyboardInterrupt) as exc:
        status = "ABORT"
        err_msg = str(exc) or "KeyboardInterrupt"
        mark_phase("abort", err_msg)
        modbus.write_u32(REG_RUN_CMD, 0)
        time.sleep(0.25)
    finally:
        if is_motion:
            modbus.write_u32(REG_RUN_CMD, 0)
        rec = usb.stop_recording(resync0, bad_crc0)
        elapsed_s = time.monotonic() - run_t0
        print()

    post_snap = _read_snapshot(modbus)
    stem = f"{scenario}_g{schema.group_id}_{schema.code}"
    csv_path = None if (schema.is_binary and args.no_csv) else (out_dir / f"{stem}.csv")
    npz_path = (out_dir / f"{stem}.npz") if schema.is_binary else None
    png_path = out_dir / f"{stem}.png"

    resync_delta = rec["resync_bytes"]
    bad_crc_delta = rec["bad_crc_frames"]
    isr_trans: list[dict[str, Any]] = []
    seq_stats: dict[str, int] | None = None
    ch_stats: dict[str, dict[str, float]] = {}

    if schema.is_binary:
        cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, fs_foc_hz=fs_foc_hz, expected_div=div)
        n_frames = len(cols["t_foc_s"])
        # Rewrite host event t_foc_s using exact unwrapped hardware seq clock!
        for ev in events:
            if 0 <= ev.sample_idx < n_frames:
                ev.t_foc_s = round(float(cols["t_foc_s"][ev.sample_idx]), 6)
        isr_trans = _extract_isr_state_transitions(cols)
        assert npz_path is not None
        _save_bin32_npz_and_csv(npz_path, csv_path, schema, cols, rec["bin_rx_ts"], rec["bin_phases"])
        foc_span_s = float(cols["t_foc_s"][-1]) if n_frames > 0 else 0.0
        if n_frames > 0:
            for f in schema.fields:
                a = cols[f.col_name]
                ch_stats[f.col_name] = {"min": round(float(np.min(a)), 5), "max": round(float(np.max(a)), 5)}
        plot_ok, plot_note = False, "disabled"
        if not args.no_plot:
            title = (
                f"{stem} | {status} | n={n_frames} @ {fs_eff_hz:.0f} Hz (div={div}, "
                f"seq_drops={seq_stats['dropped_frames']}, crc_err={bad_crc_delta}, resync={resync_delta} B)"
            )
            plot_ok, plot_note = _save_bin32_plot(png_path, title, schema, cols, events, isr_trans)
    else:
        samples = rec["jf_samples"]
        n_frames = len(samples)
        assert csv_path is not None
        _save_justfloat_csv(csv_path, schema, samples, fs_eff_hz)
        foc_span_s = n_frames * dt_eff_s
        if n_frames > 0:
            for idx, f in enumerate(schema.fields):
                vals = [f.convert_scalar(r[2 + idx]) for r in samples]
                ch_stats[f.col_name] = {"min": round(min(vals), 5), "max": round(max(vals), 5)}
        plot_ok, plot_note = False, "disabled"
        if not args.no_plot:
            title = (
                f"{stem} | {status} | n={n_frames} @ {fs_eff_hz:.0f} Hz "
                f"(span={foc_span_s:.3f} s, wall={elapsed_s:.2f} s, resync={resync_delta} B)"
            )
            plot_ok, plot_note = _save_justfloat_plot(png_path, title, schema, samples, events, fs_eff_hz)

    eff_hz = (n_frames / elapsed_s) if elapsed_s > 0.0 else 0.0
    expected_frames = round(elapsed_s * fs_eff_hz)
    drop_ratio_est = (1.0 - (n_frames / expected_frames)) if expected_frames > 0 else 0.0

    seq_info = ""
    if seq_stats is not None:
        seq_info = f", seq_drops={seq_stats['dropped_frames']} (gaps={seq_stats['gap_events']}), crc_err={bad_crc_delta}"
    print(
        f"  => [{status}] frames={n_frames}, t_foc_span={foc_span_s:.3f} s (fs={fs_eff_hz:.0f} Hz), "
        f"wall={elapsed_s:.2f} s, eff_rate={eff_hz:.0f} Hz, resync={resync_delta} B{seq_info}"
        + (f" ({err_msg})" if err_msg else "")
    )
    if isr_trans:
        tr_str = " | ".join(f"{tr['t_foc_s']:.4f}s:{tr['from']}->{tr['to']}" for tr in isr_trans[:6])
        print(f"     ISR状态迁移: {tr_str}")
    if seq_stats is not None and seq_stats["dropped_frames"] > 0:
        print(
            f"     [WARN] 硬件拍号检测到 {seq_stats['dropped_frames']} 帧缺失（{seq_stats['gap_events']} 处断点），"
            "t_foc_s 已按硬件 seq 自动保持真实时间对齐；可尝试 --div 2 降低总线负载。"
        )
    elif drop_ratio_est > 0.02:
        print(
            f"     [WARN] 实收帧数低于 wall*fs ({n_frames}/{expected_frames}, 缺口≈{drop_ratio_est * 100:.1f}%)。"
        )
    if ch_stats:
        preview_keys = list(ch_stats.keys())[:6]
        parts = [f"{k}=[{ch_stats[k]['min']:+.3f}, {ch_stats[k]['max']:+.3f}]" for k in preview_keys]
        suffix = f" ... (+{len(ch_stats) - len(preview_keys)} ch)" if len(ch_stats) > len(preview_keys) else ""
        print(f"     范围: {' | '.join(parts)}{suffix}")
    if npz_path is not None:
        print(f"     NPZ : {npz_path}")
    if csv_path is not None:
        print(f"     CSV : {csv_path}")
    if plot_ok:
        print(f"     PNG : {png_path}")
    elif not args.no_plot:
        print(f"     PNG : 跳过 ({plot_note})")

    return {
        "scenario": scenario,
        "group": schema.group_id,
        "group_code": schema.code,
        "mode": schema.mode,
        "status": status,
        "error": err_msg,
        "stop_mode": stop_name if is_motion else None,
        "speed_pu": args.speed if is_motion else 0.0,
        "speed2_pu": args.speed2 if scenario == "step" else None,
        "foc_freq_hz": fs_foc_hz,
        "telem_div": div,
        "sample_freq_hz": fs_eff_hz,
        "foc_span_s": round(foc_span_s, 6),
        "wall_elapsed_s": round(elapsed_s, 4),
        "frames": n_frames,
        "expected_frames": expected_frames,
        "drop_ratio_est": round(drop_ratio_est, 4),
        "effective_hz": round(eff_hz, 1),
        "resync_bytes": resync_delta,
        "bad_crc_frames": bad_crc_delta,
        "seq_integrity": seq_stats,
        "isr_transitions": isr_trans,
        "npz": npz_path.name if npz_path is not None else None,
        "csv": csv_path.name if csv_path is not None else None,
        "png": png_path.name if plot_ok else None,
        "channel_stats": ch_stats,
        "events": [asdict(ev) for ev in events],
        "pre_snapshot": pre_snap,
        "post_snapshot": post_snap,
    }


def _select_scenarios_interactive() -> list[str]:
    print("\n  ── 选择采集工况 ──")
    print("    [1] stop_free,reverse             停机 (FREE) + 正反转过零（推荐）")
    print("    [2] stop_free,stop_brake          停机 FREE 与 BRAKE 对照")
    print("    [3] stop_free,stop_brake,reverse  完整启停与过零三项")
    print("    [4] passive                       零发波被动采集（手盘/静态）")
    print("    可选名称: " + ", ".join(SCENARIO_DESC.keys()))
    raw = input("  输入选项或逗号列表 [默认 1]: ").strip().lower()
    presets = {
        "": ["stop_free", "reverse"],
        "1": ["stop_free", "reverse"],
        "2": ["stop_free", "stop_brake"],
        "3": ["stop_free", "stop_brake", "reverse"],
        "4": ["passive"],
    }
    if raw in presets:
        return presets[raw]
    items = [tok.strip() for tok in raw.split(",") if tok.strip()]
    if not items or any(tok not in SCENARIO_DESC for tok in items):
        raise ValueError(f"包含未知工况: {raw}")
    return items


def _select_groups_interactive(profile: Any = None) -> list[int]:
    schemas = tp.list_telem_schemas(profile=profile)
    by_id = {sc.group_id: sc for sc in schemas}
    default_gid = tp.resolve_telem_role("default_scope", profile=profile, default=16)
    print("\n  ── 选择遥测通道组 (0x0106) ──")
    print("  [32 B 定点二进制科研帧 — 自带 seq 拍号 / MainState / ObsMode / CRC16]")
    for sc in (s for s in schemas if s.is_binary):
        tag = "（默认推荐）" if sc.group_id == default_gid else ""
        print(f"    [{sc.group_id:2d}] {sc.code.upper():<14s} {sc.desc}{tag}")
    print("  [VOFA+ 4 通道 JustFloat 目视组]")
    for sc in (s for s in schemas if not s.is_binary):
        print(f"    [{sc.group_id:2d}] {sc.code.upper():<14s} {sc.desc}")
    raw = input(f"  输入组号或逗号列表 [默认 {default_gid}]: ").strip()
    if not raw:
        return [default_gid]
    groups: list[int] = []
    for tok in raw.split(","):
        tok = tok.strip()
        if not tok.isdigit() or int(tok) not in by_id:
            raise ValueError(f"无效遥测组号: {tok}（当前板卡可选 {sorted(by_id)}）")
        gid = int(tok)
        if gid not in groups:
            groups.append(gid)
    return groups


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py telem",
        description="PMSM FOC 双口半自动化高频遥测采集工具 (Modbus RTU + USB-CDC 32B/JustFloat)",
    )
    parser.add_argument("-m", "--modbus", default=None, help="Modbus RTU 命令串口路径")
    parser.add_argument("-u", "--usb", default=None, help="USB-CDC 遥测串口路径")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Modbus 串口波特率 (默认 115200)")
    parser.add_argument("-a", "--addr", type=int, default=1, help="Modbus 从机地址 (默认 1)")
    default_fs = _read_default_foc_freq_hz()
    parser.add_argument(
        "--fs-hz",
        type=float,
        default=default_fs,
        help=f"FOC 控制频率 Hz (默认 BOARD_FOC_FREQ_HZ={default_fs:.0f})",
    )
    parser.add_argument("--div", type=int, default=1, help="采样分频 0x011C (1..20, 默认 1 = 20 kHz)")
    parser.add_argument("--scenarios", default=None, help="逗号分隔工况列表: stop_free,stop_brake,reverse,step,passive")
    parser.add_argument("--groups", default=None, help="逗号分隔遥测组号: 16..17/32..63(32B二进制) 或 1..5/8..15(VOFA+)")
    parser.add_argument("--sync-mode", type=int, default=None, choices=(0, 1, 2, 3), help="临时设置观测输入同步核 0x030E (0..3)")
    parser.add_argument("--speed", type=float, default=0.30, help="一段目标速度幅值 PU (默认 0.30)")
    parser.add_argument("--speed2", type=float, default=0.50, help="step 工况二段速度幅值 PU (默认 0.50)")
    parser.add_argument("--pre", type=float, default=0.20, help="启机前预采时长 s (默认 0.20)")
    parser.add_argument("--hold", type=float, default=1.50, help="正转稳速时长 s (默认 1.50)")
    parser.add_argument("--rev", type=float, default=2.00, help="反转/二段速时长 s (默认 2.00)")
    parser.add_argument("--tail", type=float, default=1.50, help="停机尾采时长 s (默认 1.50)")
    parser.add_argument("--passive-s", type=float, default=5.00, help="passive 零发波采集时长 s (默认 5.00)")
    parser.add_argument("--max-spd", type=float, default=None, help="超速软护栏 PU (默认 max(0.75, speed+0.30))")
    parser.add_argument("--max-iq", type=float, default=0.40, help="过流软护栏 PU (默认 0.40)")
    parser.add_argument("--tag", default="hall_diag", help="输出目录标签 (默认 hall_diag)")
    parser.add_argument("--out", default=None, help="自定义输出目录路径")
    parser.add_argument("--no-csv", action="store_true", help="32 B 二进制模式下仅存 .npz，跳过 .csv 导出以加快保存")
    parser.add_argument("--no-plot", action="store_true", help="仅保存数据与 meta.json，不生成 PNG")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None, *, propagate_cancel: bool = False) -> int:
    args = _parse_args(argv)
    if args.fs_hz <= 0.0:
        print("错误: --fs-hz 必须大于 0。")
        return 2
    if not (1 <= args.div <= 20):
        print("错误: --div 须在 [1, 20] 内。")
        return 2
    if not (0.05 <= args.speed <= 0.80) or not (0.05 <= args.speed2 <= 0.80):
        print("错误: --speed / --speed2 须在 [0.05, 0.80] PU 内。")
        return 2

    try:
        mb_dev = args.modbus or bc.select_port("步骤 1/2：选择 Modbus RTU 命令串口 (TTL / RS-485)")
        if not mb_dev:
            return 1
        usb_dev = args.usb or bc.select_port(
            "步骤 2/2：选择 USB-CDC 遥测串口 (CH32 / STM32 USB-CDC)",
            exclude=mb_dev,
        )
        if not usb_dev:
            return 1
        if mb_dev == usb_dev:
            print("错误: 双口模式下 Modbus 命令口与 USB-CDC 遥测口不能为同一设备。")
            return 2

        if args.scenarios is not None:
            scenarios = [s.strip() for s in args.scenarios.split(",") if s.strip()]
            bad = [s for s in scenarios if s not in SCENARIO_DESC]
            if not scenarios or bad:
                print(f"错误: 未知工况 {bad}，可选: {', '.join(SCENARIO_DESC.keys())}")
                return 2
        else:
            scenarios = _select_scenarios_interactive()

        if args.groups is not None:
            groups = [int(g.strip()) for g in args.groups.split(",") if g.strip()]
            if not groups:
                print("错误: --groups 不能为空。")
                return 2
        else:
            groups = None
    except bc.UserQuitError:
        if propagate_cancel:
            raise
        print("\n已取消采集。")
        return 0
    except (KeyboardInterrupt, ValueError) as exc:
        if str(exc):
            print(f"\n已退出: {exc}")
        return 1

    modbus = bc.ModbusDriver(mb_dev, args.baud, args.addr, timeout_s=0.6)
    if not modbus.connect(settle_s=0.10):
        print(f"错误: 无法打开 Modbus 串口 {mb_dev}")
        return 1

    import _od_profile as op

    board_profile: Any = None
    ok_id, ident, _ = modbus.read_sys_identity()
    if ok_id and ident is not None:
        board_profile = op.auto_discover_profile(
            ident.board_tag_str,
            ident.od_schema_hash,
            ext_profile_id=ident.ext_profile_id_str,
        )
        if ident.foc_freq_hz > 0 and args.fs_hz == _read_default_foc_freq_hz():
            args.fs_hz = float(ident.foc_freq_hz)
    else:
        ident = None

    try:
        if groups is None:
            groups = _select_groups_interactive(board_profile)
        resolved_schemas: dict[int, tp.TelemSchema] = {}
        for gid in groups:
            sc = tp.resolve_telem_schema(
                gid,
                sensor_type=(ident.sensor_type if ident is not None else None),
                has_adrc=(ident.spd_reg_type == 4 if ident is not None else True),
                profile=board_profile,
            )
            if sc is None:
                modbus.close()
                print(f"错误: 未知遥测组号 {gid}（当前板卡未声明该组 Schema）。")
                return 2
            resolved_schemas[gid] = sc
    except bc.UserQuitError:
        modbus.close()
        if propagate_cancel:
            raise
        print("\n已取消采集。")
        return 0
    except (KeyboardInterrupt, ValueError) as exc:
        modbus.close()
        if str(exc):
            print(f"\n已退出: {exc}")
        return 1

    usb = tp.TelemStreamReceiver(usb_dev, args.baud, fs_foc_hz=args.fs_hz)
    ok, err = usb.open()
    if not ok:
        modbus.close()
        print(f"错误: 无法打开 USB-CDC 串口 {usb_dev}: {err}")
        return 1

    orig_sigint = signal.getsignal(signal.SIGINT)
    entry_ctrl_mode: int | None = None
    entry_stop_mode: int | None = None
    entry_telem_group: int | None = None
    entry_telem_div: int | None = None
    entry_sync_mode: int | None = None

    safe_tag = re.sub(r"[^0-9A-Za-z._-]+", "_", args.tag.strip()) or "diag"
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    if args.out:
        out_dir = Path(args.out)
        out_dir.mkdir(parents=True, exist_ok=True)
    else:
        cli_board_tag = ident.board_tag_str if (ident is not None and ident.board_tag_str) else "GENERIC"
        _, out_dir, _ = ap.resolve_experiment_archive_dir(
            board_tag=cli_board_tag,
            exp_code="CLI_001",
            exp_id="cli_capture",
            batch_tag=safe_tag,
            stamp=stamp,
            create=True,
        )

    runs: list[dict[str, Any]] = []
    try:
        entry_snap = _read_snapshot(modbus)
        if isinstance(entry_snap.get("ctrl_mode"), int):
            entry_ctrl_mode = entry_snap["ctrl_mode"]
        if isinstance(entry_snap.get("stop_mode"), int):
            entry_stop_mode = entry_snap["stop_mode"]
        if isinstance(entry_snap.get("telem_group"), int):
            entry_telem_group = entry_snap["telem_group"]
        if isinstance(entry_snap.get("telem_div"), int):
            entry_telem_div = entry_snap["telem_div"]
        if isinstance(entry_snap.get("spd_sync_mode"), int):
            entry_sync_mode = entry_snap["spd_sync_mode"]

        if args.sync_mode is not None:
            ok_w, _, msg_w = modbus.write_u32(REG_SPD_SYNC_MODE, args.sync_mode)
            if not ok_w:
                raise AbortRunError(f"写 SPD_SYNC_MODE={args.sync_mode} 失败: {msg_w}")

        cur_sm = args.sync_mode if args.sync_mode is not None else entry_sync_mode

        print("\n==================================================================")
        print(f"  Modbus 口  : {mb_dev} @ {args.baud} bps (Addr={args.addr})")
        print(f"  USB 遥测口 : {usb_dev}")
        print(f"  目标工况   : {', '.join(scenarios)}")
        print(f"  遥测通道组 : {', '.join(f'{g}({resolved_schemas[g].code})' for g in groups)} | div={args.div}")
        if cur_sm is not None:
            sm_str = mt.SPD_SYNC_MODE_NAMES.get(cur_sm, str(cur_sm))
            print(f"  观测同步核 : sync={cur_sm}({sm_str})")
        print(f"  输出目录   : {out_dir}")
        print("==================================================================")

        for gid in groups:
            schema = resolved_schemas[gid]
            for scenario in scenarios:
                runs.append(_run_single_capture(scenario, schema, modbus, usb, out_dir, args))
    except (bc.UserQuitError, KeyboardInterrupt):
        print("\n已中止后续采集，正在安全停机并保存已完成记录...")
        modbus.write_u32(REG_RUN_CMD, 0)
    finally:
        signal.signal(signal.SIGINT, orig_sigint)
        modbus.write_u32(REG_RUN_CMD, 0)
        if entry_ctrl_mode is not None:
            modbus.write_u32(REG_CTRL_MODE, entry_ctrl_mode)
        if entry_stop_mode is not None:
            modbus.write_u32(REG_STOP_MODE, entry_stop_mode)
        if entry_telem_group is not None:
            modbus.write_u32(REG_TELEM_GROUP, entry_telem_group)
        if entry_telem_div is not None:
            modbus.write_u32(REG_TELEM_DIV, entry_telem_div)
        if args.sync_mode is not None and entry_sync_mode is not None:
            modbus.write_u32(REG_SPD_SYNC_MODE, entry_sync_mode)
        modbus.close()
        usb.close()

    meta = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "modbus_port": mb_dev,
        "usb_port": usb_dev,
        "baudrate": args.baud,
        "slave_addr": args.addr,
        "firmware": _read_sdk_git_meta(),
        "runs": runs,
    }
    meta_path = out_dir / "meta.json"
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"\n[DONE] 元信息已写入: {meta_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
