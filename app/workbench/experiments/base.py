#!/usr/bin/env python3
"""
PMSM Workbench — 可插拔科研工况插件基类与统一采集上下文
========================================================
添加新科研工况只需 1 步：
  在 `tools/workbench/experiments/` 目录下新建 `exp_<名称>.py`，
  定义继承自 `BaseExperiment` 的子类并实现：
    1. 类元信息 (exp_id, name, category, summary, requires_motion)
    2. param_specs()     -> 声明该工况专属可调参数（GUI 自动生成专属调试表单）
    3. metric_columns()  -> 声明结果表显示的专属定量指标列
    4. run(ctx, params)  -> 用 ctx 统一原语编排控制序列与归档分析
  保存后在「科研实验台」点击「↻ 重载插件」或重启即可自动出现在工况列表，零修改主窗口代码。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass, field
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable

import numpy as np

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _app_paths as ap  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _telem_capture as tc  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402


@dataclass(frozen=True)
class ParamSpec:
    """声明式工况参数描述项：科研实验台据此自动渲染专属调试台控件。"""

    key: str
    label: str
    kind: str  # "float" | "int" | "str" | "bool" | "choice" | "multi_choice" | "float_list"
    default: Any
    group: str = "实验参数"
    choices: tuple[tuple[Any, str], ...] = ()  # (value, display_label) for choice / multi_choice
    min_val: float = -1e6
    max_val: float = 1e6
    step: float = 0.05
    decimals: int = 2
    tooltip: str = ""


@dataclass(frozen=True)
class MetricColumn:
    """结果表专属指标列定义。"""

    key: str
    title: str


class ExperimentContext:
    """
    注入到每个工况插件 `run(ctx, params)` 的统一执行上下文。
    底层封装 Modbus 锁、32 B/JustFloat 无损后台录波、软护栏监护、急停中断与标准产物归档。
    """

    def __init__(
        self,
        *,
        modbus: ModbusService,
        telem: LiveTelemetryEngine,
        out_dir: Path,
        fs_foc_hz: float,
        abort_evt: threading.Event,
        on_log: Callable[[str], None],
        on_progress: Callable[[int, int, str], None],
        on_run_done: Callable[[dict[str, Any]], None],
    ) -> None:
        self.modbus = modbus
        self.telem = telem
        self.out_dir = out_dir
        self.fs_foc_hz = fs_foc_hz
        self._abort_evt = abort_evt
        self._on_log = on_log
        self._on_progress = on_progress
        self._on_run_done = on_run_done
        self.runs: list[dict[str, Any]] = []

        # 当前单次录波句柄状态与入口快照自动回滚记录
        self._rec_events: list[tc.PhaseEvent] = []
        self._rec_t0: float = 0.0
        self._rec_dt_eff: float = 1.0 / max(1.0, fs_foc_hz)
        self.entry_restore_map: dict[str, int | None] = {}
        self.last_abort_error: tc.AbortRunError | None = None

    @property
    def is_aborted(self) -> bool:
        return self._abort_evt.is_set()

    def check_abort(self, phase: str = "") -> None:
        if self._abort_evt.is_set():
            raise tc.AbortRunError(f"用户急停中止 ({phase})" if phase else "用户急停中止")

    def log(self, msg: str) -> None:
        self._on_log(msg)

    def progress(self, cur: int, total: int, text: str) -> None:
        self._on_progress(cur, total, text)

    def snapshot_od(self) -> dict[str, Any]:
        drv = self.modbus.driver()
        if drv is None or not self.modbus.is_connected():
            return {}
        # 20 kHz 高速流在线时插入轻微节流间隔，避免快照连续多笔读与 DATA 争抢共用 SWD 总线
        pace = 0.004 if (self.telem.is_connected() and self.telem.protocol != "off") else 0.0
        with self.modbus.lock():
            snap = tc._read_snapshot(drv, pace_s=pace)
        if not self.entry_restore_map and snap:
            self.entry_restore_map = {
                "ctrl_mode": snap.get("ctrl_mode") if isinstance(snap.get("ctrl_mode"), int) else None,
                "stop_mode": snap.get("stop_mode") if isinstance(snap.get("stop_mode"), int) else None,
                "telem_div": snap.get("telem_div") if isinstance(snap.get("telem_div"), int) else None,
                "telem_group": snap.get("telem_group") if isinstance(snap.get("telem_group"), int) else 0,
                "sync_mode": snap.get("spd_sync_mode") if isinstance(snap.get("spd_sync_mode"), int) else None,
            }
        return snap

    def write_reg(self, addr: int, val32: int, label: str = "") -> None:
        ok, exc, msg = self.modbus.write_u32(addr, val32)
        if not ok:
            tag = label or f"0x{addr:04X}"
            ek, _ = self.modbus.last_error_meta()
            err = tc.AbortRunError(f"写寄存器 {tag} 失败: {msg}", exc_code=exc, err_kind=ek, addr=addr)
            self.last_abort_error = err
            raise err

    def write_q16(self, addr: int, val_pu: float, label: str = "") -> None:
        self.write_reg(addr, mt.float_to_q16(val_pu), label=label)

    def safe_stop(self) -> None:
        self.modbus.emergency_stop()

    def prepare_stream(self, group_id: int, div: int, timeout_s: float = 1.2) -> tp.TelemSchema:
        schema = tp.resolve_telem_schema(
            group_id,
            sensor_type=self.telem.sensor_type,
            has_adrc=self.telem.has_adrc,
            profile=self.telem.board_profile,
        )
        if schema is None:
            raise tc.AbortRunError(f"当前板卡未声明遥测组 {group_id} 的解码 Schema")
        # 复用统一无损切流护栏：先进入静默期再下发 DIV/GROUP，避免固件 s_FocSeq 归零与在途旧帧碰撞制造假丢包
        self.telem.begin_reconfig()
        try:
            self.write_reg(tc.REG_TELEM_DIV, div, f"TELEM_DIV={div}")
            self.write_reg(tc.REG_TELEM_GROUP, group_id, f"TELEM_GROUP={group_id}")
        except Exception:
            self.telem.cancel_reconfig()
            raise
        self.telem.flush_rx()
        self.telem.configure_stream(
            schema_id=group_id,
            fs_foc_hz=self.fs_foc_hz,
            div=div,
            clear_ring=True,
        )
        base = self.telem.frame_counter()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.check_abort("wait_stream")
            if not self.telem.is_connected():
                raise tc.AbortRunError("USB-CDC 遥测串口已断开")
            if self.telem.frame_counter() > base:
                return schema
            time.sleep(0.015)
        raise tc.AbortRunError(f"{timeout_s:.1f} s 内未收到遥测帧 (group={group_id}, div={div})")

    def start_record(self, init_phase: str, div: int) -> None:
        fs_eff = self.fs_foc_hz / float(max(1, div))
        self._rec_dt_eff = 1.0 / fs_eff
        self._rec_t0 = self.telem.start_recording(init_phase)
        self._rec_events = [tc.PhaseEvent(0, 0.0, 0.0, init_phase, "start")]

    def mark(self, phase: str, detail: str = "") -> None:
        s_idx, rx_t = self.telem.set_recording_phase(phase)
        self._rec_events.append(tc.PhaseEvent(s_idx, round(s_idx * self._rec_dt_eff, 6), round(rx_t, 6), phase, detail))

    def wait(
        self,
        duration_s: float,
        phase: str,
        *,
        schema: tp.TelemSchema,
        check_motion: bool = True,
        max_spd_pu: float = 0.80,
        max_iq_pu: float = 0.40,
    ) -> None:
        """阻塞等待指定时长，同时以 ~15 ms 监护实时遥测超速/过流 + 120 ms 轮询驱动器故障。"""
        deadline = time.monotonic() + max(0.0, duration_s)
        last_poll = 0.0
        while time.monotonic() < deadline:
            self.check_abort(phase)
            if not self.telem.is_connected():
                raise tc.AbortRunError("USB-CDC 遥测串口已断开")

            latest = self.telem.ring.latest_values()
            if check_motion and latest:
                if schema.spd_field and schema.spd_field in latest:
                    if abs(latest[schema.spd_field]) > max_spd_pu:
                        raise tc.AbortRunError(f"超速护栏触发: |{schema.spd_field}|={abs(latest[schema.spd_field]):.3f} > {max_spd_pu:.2f}")
                if schema.iq_field and schema.iq_field in latest:
                    if abs(latest[schema.iq_field]) > max_iq_pu:
                        raise tc.AbortRunError(f"过流护栏触发: |{schema.iq_field}|={abs(latest[schema.iq_field]):.3f} > {max_iq_pu:.2f}")

            now = time.monotonic()
            if now - last_poll >= 0.12:
                last_poll = now
                ok, regs, exc, msg = self.modbus.read_regs(tc.REG_FAULT_CODE, 8)
                if not ok or regs is None:
                    ek, _ = self.modbus.last_error_meta()
                    err = tc.AbortRunError(f"Modbus 轮询失败: {msg}", exc_code=exc, err_kind=ek, addr=tc.REG_FAULT_CODE)
                    self.last_abort_error = err
                    raise err
                fault = mt.regs_to_u32(regs[0], regs[1])
                spd_pu = mt.u32_to_s32(mt.regs_to_u32(regs[4], regs[5])) / tp.Q16_SCALE
                iq_pu = mt.u32_to_s32(mt.regs_to_u32(regs[6], regs[7])) / tp.Q16_SCALE
                if fault != 0:
                    raise tc.AbortRunError(f"驱动器故障: 0x{fault:08X} ({mt.decode_fault_bits(fault)})")
                if check_motion and abs(spd_pu) > max_spd_pu:
                    raise tc.AbortRunError(f"Modbus 超速护栏触发: |Spd|={abs(spd_pu):.3f}")
                if check_motion and abs(iq_pu) > max_iq_pu:
                    raise tc.AbortRunError(f"Modbus 过流护栏触发: |Iq|={abs(iq_pu):.3f}")

            time.sleep(min(0.015, max(0.0, deadline - time.monotonic())))

    def stop_and_archive(
        self,
        *,
        label: str,
        schema: tp.TelemSchema,
        div: int,
        status: str,
        error: str,
        save_csv: bool,
        save_png: bool,
        pre_snap: dict[str, Any],
        post_snap: dict[str, Any] | None = None,
        analyzer: Callable[[dict[str, np.ndarray], list[str], list[tc.PhaseEvent]], dict[str, Any]] | None = None,
        extra: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """停止录波、采集停录后快照、解码 32 B/JustFloat、落盘 .npz/.csv/.png 并推送 GUI 结果表。"""
        rec = self.telem.stop_recording()
        elapsed_s = max(1e-6, time.monotonic() - self._rec_t0)
        if post_snap is None:
            post_snap = self.snapshot_od()
        fs_eff_hz = self.fs_foc_hz / float(max(1, div))
        events = list(self._rec_events)

        npz_path = self.out_dir / f"{label}.npz"
        csv_path = (self.out_dir / f"{label}.csv") if (save_csv or not schema.is_binary) else None
        png_path = (self.out_dir / f"{label}.png") if save_png else None

        isr_trans: list[dict[str, Any]] = []
        seq_stats: dict[str, int] | None = None
        metrics: dict[str, Any] = {}
        n_frames = 0
        foc_span_s = 0.0

        if schema.is_binary:
            cols, seq_stats = tp.decode_bin32_buffer(rec["bin_frames"], schema, fs_foc_hz=self.fs_foc_hz, expected_div=div)
            n_frames = len(cols["t_foc_s"])
            for ev in events:
                if 0 <= ev.sample_idx < n_frames:
                    ev.t_foc_s = round(float(cols["t_foc_s"][ev.sample_idx]), 6)
            isr_trans = tc._extract_isr_state_transitions(cols)
            if analyzer is not None and n_frames > 0:
                metrics = analyzer(cols, rec["phases"], events)
            tc._save_bin32_npz_and_csv(npz_path, csv_path, schema, cols, rec["rx_ts"], rec["phases"])
            foc_span_s = float(cols["t_foc_s"][-1]) if n_frames > 0 else 0.0
            if png_path is not None:
                title = f"{label} | {status} | n={n_frames} @ {fs_eff_hz:.0f} Hz (drops={seq_stats['dropped_frames']}, crc={rec['bad_crc_frames']})"
                tc._save_bin32_plot(png_path, title, schema, cols, events, isr_trans)
        else:
            jf_mat = rec.get("jf_matrix")
            rx_ts_jf = np.asarray(rec.get("rx_ts", ()), dtype=np.float64)
            phases_jf = list(rec.get("phases", ()))
            if jf_mat is not None and jf_mat.ndim == 2 and jf_mat.shape[1] >= 4:
                n_frames = int(jf_mat.shape[0])
            else:
                n_frames = 0
                jf_mat = np.empty((0, 4), dtype=np.float32)

            t_arr = np.arange(n_frames, dtype=np.float64) / fs_eff_hz
            cols_jf: dict[str, np.ndarray] = {"t_foc_s": t_arr}
            for ci, fspec in enumerate(schema.fields[:4]):
                cols_jf[fspec.col_name] = fspec.convert_array(jf_mat[:, ci].astype(np.float64))

            jf_rows: list[tuple[float, str, float, float, float, float]] = []
            if (csv_path is not None or png_path is not None) and n_frames > 0:
                if len(rx_ts_jf) < n_frames:
                    rx_ts_jf = np.resize(rx_ts_jf, n_frames)
                if len(phases_jf) < n_frames:
                    phases_jf.extend([""] * (n_frames - len(phases_jf)))
                jf_rows = [
                    (
                        float(rx_ts_jf[i]),
                        phases_jf[i],
                        float(jf_mat[i, 0]),
                        float(jf_mat[i, 1]),
                        float(jf_mat[i, 2]),
                        float(jf_mat[i, 3]),
                    )
                    for i in range(n_frames)
                ]
            assert csv_path is not None
            tc._save_justfloat_csv(csv_path, schema, jf_rows, fs_eff_hz)
            for ev in events:
                if 0 <= ev.sample_idx < n_frames:
                    ev.t_foc_s = round(float(t_arr[ev.sample_idx]), 6)
            if analyzer is not None and n_frames > 0:
                metrics = analyzer(cols_jf, phases_jf, events)
            if n_frames > 0:
                save_d: dict[str, Any] = dict(cols_jf)
                save_d["rx_t_s"] = rx_ts_jf[:n_frames]
                save_d["phase"] = np.asarray(phases_jf[:n_frames], dtype="<U32")
                np.savez_compressed(npz_path, **save_d)
            else:
                npz_path = None
            foc_span_s = n_frames / fs_eff_hz
            if png_path is not None:
                title = f"{label} | {status} | n={n_frames} @ {fs_eff_hz:.0f} Hz"
                tc._save_justfloat_plot(png_path, title, schema, jf_rows, events, fs_eff_hz)

        drops = seq_stats["dropped_frames"] if seq_stats is not None else 0
        eff_hz = n_frames / elapsed_s
        row: dict[str, Any] = {
            "label": label,
            "status": status,
            "error": error,
            "group": schema.group_id,
            "group_code": schema.code,
            "div": div,
            "sample_freq_hz": fs_eff_hz,
            "frames": n_frames,
            "foc_span_s": round(foc_span_s, 6),
            "effective_hz": round(eff_hz, 1),
            "seq_drops": drops,
            "bad_crc": rec["bad_crc_frames"],
            "resync_bytes": rec["resync_bytes"],
            "metrics": metrics,
            "isr_transitions": isr_trans,
            "npz_path": str(npz_path) if npz_path is not None else "",
            "csv_path": str(csv_path) if csv_path is not None else "",
            "png_path": str(png_path) if png_path is not None else "",
            "events": [asdict(ev) for ev in events],
            "pre_snapshot": pre_snap,
            "post_snapshot": post_snap,
        }
        if extra:
            row.update(extra)

        self.runs.append(row)
        self._on_run_done(row)
        return row


class BaseExperiment(ABC):
    """科研工况插件抽象基类：每个新工况文件继承本类即可自动接入实验台。"""

    exp_code: str = ""  # 面向归档的全局唯一命名空间编号，如 "STD_001" / "HALL_001" / "ABZ_001"
    exp_id: str = "base"
    name: str = "未命名工况"
    category: str = "通用"
    order: int = 100
    summary: str = ""
    requires_motion: bool = True
    required_modes: tuple[int, ...] = ()      # 声明所需控制模式 (mt.CTRL_MODE_*)；空元组表示按 check_support 判定
    writes_od_params: bool = False            # True 表示实验会写入域 2/3 业务对象字典，OD 指纹不匹配时强制拦截
    requires_aligned_sensor: bool | None = None  # None 时默认跟随 requires_motion
    default_tag: str = "exp"

    def canonical_exp_code(self) -> str:
        """返回规范化后的唯一工况归档编号（未显式声明 `exp_code` 的外部脚本自动回退 `EXT_<EXP_ID>`）。"""
        raw = (self.exp_code or "").strip()
        if raw:
            return ap.sanitize_path_token(raw.upper(), fallback="EXT")
        return ap.sanitize_path_token(f"EXT_{self.exp_id}".upper(), fallback="EXT")

    @abstractmethod
    def param_specs(self) -> list[ParamSpec]:
        """声明该工况的专属可调参数表，实验台自动渲染为右侧专属调试表单。"""

    @abstractmethod
    def metric_columns(self) -> list[MetricColumn]:
        """声明结果表附加的工况专属指标列（键名对应 row['metrics'][key]）。"""

    def validate_params(self, params: dict[str, Any]) -> tuple[bool, str]:
        """运行前参数合法性校验（可按需覆写）。"""
        return True, ""

    def check_support(
        self,
        caps: Any,
        profile: Any = None,
        params: dict[str, Any] | None = None,
    ) -> tuple[bool, str]:
        """
        可选固件能力前置核验钩子：根据当前已连接固件的 `SessionCapabilities` 与 `OdProfile`
        判断本工况是否可在所连固件平台上执行；不支持时返回 `(False, 明确中文原因)`。
        默认返回 `(True, "")` 以保持对任意第三方实验脚本的零负担兼容。
        """
        _ = (caps, profile, params)
        return True, ""

    def estimate_runs(self, params: dict[str, Any]) -> int:
        """估计本次点击启动将执行的子试验次数（用于安全确认提示与进度条）。"""
        return 1

    def format_confirm_text(self, params: dict[str, Any]) -> str:
        """发波前的安全确认摘要文本。"""
        return f"即将执行工况「{self.name}」（共 {self.estimate_runs(params)} 次运行）。"

    def recommend_params(
        self,
        sys_snap: dict[str, Any],
        current_params: dict[str, Any],
    ) -> tuple[dict[str, Any], str]:
        """
        根据当前板卡系统参数快照（如 spd_acc_max_pu / spd_dec_max_pu / zero_spd_thd_pu / sensor_type）
        与用户当前输入，自动推算推荐参数字典与透明计算说明（供各工况插件按需覆写）。
        """
        return {}, ""

    def check_timing_warnings(
        self,
        sys_snap: dict[str, Any],
        params: dict[str, Any],
    ) -> list[str]:
        """发波前结合当前系统参数检查是否存在采数时长不足/截断风险（返回警告列表）。"""
        return []

    @abstractmethod
    def run(self, ctx: ExperimentContext, params: dict[str, Any]) -> None:
        """在后台线程中执行完整实验流程并通过 ctx.stop_and_archive() 归档每次运行。"""
