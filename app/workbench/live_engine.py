#!/usr/bin/env python3
"""
PMSM Workbench — 实时多协议高频遥测引擎与惰性分配环形缓冲
==============================================================
独立于 Qt GUI 的高速接收与解码底座 (L1 零 Qt 依赖)：
  - 支持 3 种遥测协议：
      1. bin32     : 32 B 定点二进制科研帧 (0x0106 = 16..18)，自动识别 schema_id，
                     NumPy 向量化 CRC16 快路径 + 失步逐字节回退、16 位 FOC 拍号 seq 解缠绕
      2. justfloat : VOFA+ JustFloat N 通道小端浮点流 (兼容 0x0106 = 1..6 与任意第三方板卡)，
                     向量化帧块解包 + 原始 <f4 bytearray 紧凑录波 (16× 内存压缩)
      3. csv_ascii : 通用串口 ASCII 数值行波形 (逗号/空格/key=val 分隔)
  - 惰性按实际通道数分配 float32 通道环形缓冲（时间戳保持 float64），冷启动 0 MB 预占。
  - 提供两段零拷贝二分裁切 + 实时 min/max 峰值包络抽取 (`snapshot_decimated`)，兼顾 120 Hz 流畅与零丢毛刺。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import re
import struct
import sys
import threading
import time
from typing import Any

import numpy as np

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _telem_proto as tp  # noqa: E402
import _transport as tr  # noqa: E402

_NUM_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")
_RAW_BUF_MAX = 65536
_INT32_FLOAT_BOUND = 2.15e9
_JF_TAIL_U8 = np.frombuffer(tp.JUSTFLOAT_TAIL, dtype=np.uint8)


@dataclass
class LiveStats:
    connected: bool
    protocol: str
    schema_id: int
    schema_code: str
    fs_foc_hz: float
    div: int
    total_frames: int
    eff_hz: float
    seq_drops: int
    bad_crc: int
    resync_bytes: int
    recording: bool
    recorded_frames: int
    last_error: str


def _decimate_minmax(
    t_arr: np.ndarray,
    y_map: dict[str, np.ndarray],
    max_points: int,
) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    """对连续时间序列执行保峰值 min/max 包络抽取（每桶输出 [min, max] 两点，绝不丢失尖峰毛刺）。

    使用向上取整步长 `stride = ceil(n / n_buckets_max)`，确保末端余数严格 `< stride`（< 1 像素）
    并以独立 `[min, max]` 尾桶渲染，彻底消除旧版向下取整在右侧留下大段直线拖曳的问题。
    """
    n = len(t_arr)
    if max_points < 4 or n <= max_points:
        return t_arr, y_map

    max_buckets = max(1, max_points // 2)
    stride = (n + max_buckets - 1) // max_buckets
    if stride <= 1:
        return t_arr, y_map

    n_full = n // stride
    n_trim = n_full * stride
    rem = n - n_trim
    tail_pts = 2 if rem >= 2 else rem
    out_len = n_full * 2 + tail_pts

    t_blk = t_arr[:n_trim].reshape(n_full, stride)
    t_out = np.empty(out_len, dtype=np.float64)
    t_out[0 : n_full * 2 : 2] = t_blk[:, 0]
    t_out[1 : n_full * 2 : 2] = t_blk[:, -1]
    if rem >= 2:
        t_out[-2] = t_arr[n_trim]
        t_out[-1] = t_arr[-1]
    elif rem == 1:
        t_out[-1] = t_arr[-1]

    out_y: dict[str, np.ndarray] = {}
    for name, y in y_map.items():
        y_blk = y[:n_trim].reshape(n_full, stride)
        y_out = np.empty(out_len, dtype=y.dtype)
        y_out[0 : n_full * 2 : 2] = y_blk.min(axis=1)
        y_out[1 : n_full * 2 : 2] = y_blk.max(axis=1)
        if rem >= 2:
            y_tail = y[n_trim:]
            y_out[-2] = y_tail.min()
            y_out[-1] = y_tail.max()
        elif rem == 1:
            y_out[-1] = y[-1]
        out_y[name] = y_out
    return t_out, out_y


def _append_rle_float(runs: list[tuple[int, float]], count: int, val: float) -> None:
    if count <= 0:
        return
    if runs and runs[-1][1] == val:
        runs[-1] = (runs[-1][0] + count, val)
    else:
        runs.append((count, val))


def _append_rle_str(runs: list[tuple[int, str]], count: int, val: str) -> None:
    if count <= 0:
        return
    if runs and runs[-1][1] == val:
        runs[-1] = (runs[-1][0] + count, val)
    else:
        runs.append((count, val))


def _expand_rle_float(runs: list[tuple[int, float]]) -> np.ndarray:
    if not runs:
        return np.empty(0, dtype=np.float64)
    counts = np.array([c for c, _ in runs], dtype=np.int64)
    vals = np.array([v for _, v in runs], dtype=np.float64)
    return np.repeat(vals, counts)


def _expand_rle_str(runs: list[tuple[int, str]]) -> list[str]:
    out: list[str] = []
    for c, v in runs:
        out.extend([v] * c)
    return out


class LiveRingBuffer:
    """惰性分配 NumPy 环形缓冲（通道 float32 / 时间戳 float64）：支持 O(1) 批量追加与两段零拷贝滑窗快照。"""

    def __init__(self, capacity: int = 200_000, max_channels: int = 16) -> None:
        self.capacity = int(capacity)
        self.max_channels = int(max_channels)
        self._lock = threading.Lock()
        self._t: np.ndarray | None = None
        self._data: np.ndarray | None = None
        self._alloc_ch = 0
        self._col_names: list[str] = []
        self._col_units: list[str] = []
        self._write_pos = 0
        self._count = 0
        self._latest: dict[str, float] = {}

    def _ensure_allocated_locked(self, n_ch: int) -> None:
        if self._t is None:
            self._t = np.empty(self.capacity, dtype=np.float64)
        if self._data is None or self._alloc_ch != n_ch:
            self._data = np.empty((n_ch, self.capacity), dtype=np.float32)
            self._alloc_ch = n_ch

    def configure(self, names: list[str], units: list[str]) -> None:
        n = min(len(names), self.max_channels)
        with self._lock:
            self._col_names = list(names[:n])
            self._col_units = list(units[:n])
            self._write_pos = 0
            self._count = 0
            self._latest = {}
            # 若已分配且通道数发生变化，释放旧矩阵等待下次首帧按新通道数重分配
            if self._data is not None and self._alloc_ch != n:
                self._data = None
                self._alloc_ch = 0

    def clear(self) -> None:
        with self._lock:
            self._write_pos = 0
            self._count = 0
            self._latest = {}

    def columns(self) -> tuple[list[str], list[str]]:
        with self._lock:
            return list(self._col_names), list(self._col_units)

    def append_batch(self, t_arr: np.ndarray, ch_arrays: list[np.ndarray]) -> None:
        m = len(t_arr)
        if m == 0:
            return
        with self._lock:
            n_ch = min(len(ch_arrays), len(self._col_names), self.max_channels)
            if n_ch == 0:
                return
            self._ensure_allocated_locked(n_ch)
            assert self._t is not None and self._data is not None
            cap = self.capacity
            if m >= cap:
                t_arr = t_arr[-cap:]
                ch_arrays = [a[-cap:] for a in ch_arrays[:n_ch]]
                self._t[:] = t_arr
                for c in range(n_ch):
                    self._data[c, :] = ch_arrays[c]
                self._write_pos = 0
                self._count = cap
            else:
                pos = self._write_pos
                end = pos + m
                if end <= cap:
                    self._t[pos:end] = t_arr
                    for c in range(n_ch):
                        self._data[c, pos:end] = ch_arrays[c]
                else:
                    first = cap - pos
                    second = m - first
                    self._t[pos:cap] = t_arr[:first]
                    self._t[0:second] = t_arr[first:]
                    for c in range(n_ch):
                        a = ch_arrays[c]
                        self._data[c, pos:cap] = a[:first]
                        self._data[c, 0:second] = a[first:]
                self._write_pos = end % cap
                self._count = min(cap, self._count + m)

            self._latest = {self._col_names[c]: float(ch_arrays[c][-1]) for c in range(n_ch)}

    def load_offline_dataset(self, t_arr: np.ndarray, cols: dict[str, np.ndarray], units: dict[str, str] | None = None) -> None:
        """载入历史 .npz 数据集到环形缓冲以便交互式缩放/光标/FFT 分析。"""
        names = list(cols.keys())[: self.max_channels]
        unit_list = [(units or {}).get(k, "") for k in names]
        self.configure(names, unit_list)
        arrs = [np.asarray(cols[k], dtype=np.float32) for k in names]
        self.append_batch(np.asarray(t_arr, dtype=np.float64), arrs)

    def latest_values(self) -> dict[str, float]:
        with self._lock:
            return dict(self._latest)

    def _slice_locked(
        self,
        window_s: float | None,
        selected: list[str] | None,
    ) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """在持锁状态下使用两段零拷贝二分裁切仅复制目标时窗内数据。"""
        cnt = self._count
        if cnt == 0 or not self._col_names or self._t is None or self._data is None:
            return np.empty(0, dtype=np.float64), {}

        cap = self.capacity
        pos = self._write_pos
        want = set(selected) if selected is not None else set(self._col_names)
        col_indices = [(c, name) for c, name in enumerate(self._col_names) if name in want and c < self._alloc_ch]
        if not col_indices:
            return np.empty(0, dtype=np.float64), {}

        if cnt < cap:
            t_seg = self._t[:cnt]
            if window_s is not None and window_s > 0.0 and cnt > 1:
                idx0 = int(np.searchsorted(t_seg, t_seg[-1] - window_s, side="left"))
            else:
                idx0 = 0
            t_out = t_seg[idx0:].copy()
            out = {name: self._data[c, idx0:cnt].copy() for c, name in col_indices}
            return t_out, out

        # 满环：逻辑序列为 [pos..cap) + [0..pos)
        start = pos
        if start == 0:
            t_seg = self._t
            if window_s is not None and window_s > 0.0 and cap > 1:
                idx0 = int(np.searchsorted(t_seg, t_seg[-1] - window_s, side="left"))
            else:
                idx0 = 0
            t_out = t_seg[idx0:].copy()
            out = {name: self._data[c, idx0:].copy() for c, name in col_indices}
            return t_out, out

        t_p1 = self._t[start:]  # 较早段，长度 n1 = cap - start
        t_p2 = self._t[:start]  # 较新段，长度 n2 = start (> 0)
        if window_s is not None and window_s > 0.0:
            t_cut = float(t_p2[-1]) - window_s
            if t_cut >= float(t_p2[0]):
                # 全部命中较新连续段，完全无需拼接！
                i2 = int(np.searchsorted(t_p2, t_cut, side="left"))
                t_out = t_p2[i2:].copy()
                out = {name: self._data[c, i2:start].copy() for c, name in col_indices}
                return t_out, out
            i1 = int(np.searchsorted(t_p1, t_cut, side="left"))
        else:
            i1 = 0

        t_out = np.concatenate((t_p1[i1:], t_p2))
        out = {name: np.concatenate((self._data[c, start + i1 :], self._data[c, :start])) for c, name in col_indices}
        return t_out, out

    def snapshot(self, window_s: float | None = None, selected: list[str] | None = None) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """返回按时间升序排列的全分辨率连续切片 (t_arr, {col_name: y_arr})。"""
        with self._lock:
            return self._slice_locked(window_s, selected)

    def snapshot_decimated(
        self,
        window_s: float | None = None,
        selected: list[str] | None = None,
        max_points: int = 4000,
    ) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """返回面向实时示波渲染的保峰值抽取切片（<= max_points 点，避免 200k 点直喂 pyqtgraph 掉帧）。"""
        with self._lock:
            t_out, out = self._slice_locked(window_s, selected)
        if len(t_out) <= max_points:
            return t_out, out
        return _decimate_minmax(t_out, out, max_points)


class LiveTelemetryEngine:
    """
    统一高频遥测采集与实时示波引擎：
      - 后台串口读线程批合并（4 ms / 4 KB）+ NumPy 向量化快路径解帧喂入 LiveRingBuffer；
      - 后台无损录波采用原始字节 + RLE 元数据（JustFloat 内存直降 16×，零 GC 卡顿）；
      - 兼容 bin32 (自动识别 16/17/18)、VOFA+ JustFloat (任意 1..12 ch) 与通用 ASCII CSV。
    """

    def __init__(
        self,
        ring_capacity: int = 200_000,
        on_disconnected: Any = None,
    ) -> None:
        self.ring = LiveRingBuffer(capacity=ring_capacity, max_channels=16)
        self._on_disconnected = on_disconnected
        self._lock = threading.Lock()
        self._ctrl_cond = threading.Condition(self._lock)
        self._ser: Any = None
        self._thread: threading.Thread | None = None
        self._stop_evt = threading.Event()
        self._raw_buf = bytearray()
        self._pending_clear = False
        self._flush_req_seq = 0
        self._flush_ack_seq = 0
        self._pending_dtr = False
        self._dtype_cache: dict[tuple[int, str, str, str], np.dtype] = {}
        self._bin_schema_ids: frozenset[int] = frozenset(tp.STD_BIN_IDS)

        self.device = ""
        self.baudrate = 115200
        self.protocol = "bin32"  # "bin32" | "justfloat" | "csv_ascii" | "off"
        self.fs_foc_hz = 20000.0
        self.div = 1
        self.schema_id = 16
        self.jf_channels = 4  # JustFloat 通道数 (标准组 1..5 与自定义组 8..15 为 4，通用板卡可调 1..12)
        self.sensor_type: int | None = None
        self.has_adrc = True
        self.board_profile: Any = None

        # seq / 实时时间轴状态
        self._seq_initialized = False
        self._skip_next_drop_check = False
        self._reconfig_active = False
        self._seq_reset_grace_until = 0.0
        self._last_seq = 0
        self._foc_tick_acc = 0
        self._jf_sample_idx = 0
        self._jf_time_s = 0.0
        self._csv_t0: float | None = None
        self._csv_last_t = -1.0

        # 统计量
        self._total_frames = 0
        self._seq_drops = 0
        self._bad_crc = 0
        self._resync_bytes = 0
        self._rate_t0 = time.monotonic()
        self._rate_frames0 = 0
        self._eff_hz = 0.0
        self._last_error = ""

        # 后台无损录波状态（bin32 原字节 + JustFloat 原 <f4 字节 + RLE 元数据）
        self._recording = False
        self._rec_t0 = 0.0
        self._rec_phase = "idle"
        self._rec_count = 0
        self._rec_bin = bytearray()
        self._rec_jf_raw = bytearray()
        self._rec_jf_nch = 4
        self._rec_ts_runs: list[tuple[int, float]] = []
        self._rec_phase_runs: list[tuple[int, str]] = []
        self._rec_resync0 = 0
        self._rec_bad_crc0 = 0
        self._rec_drops0 = 0

        self._apply_ring_schema()

    def _resolve_schema(self, sid: int) -> tp.TelemSchema | None:
        return tp.resolve_telem_schema(
            sid,
            sensor_type=self.sensor_type,
            has_adrc=self.has_adrc,
            profile=self.board_profile,
        )

    def _get_bin32_dtype(self, schema: tp.TelemSchema) -> np.dtype:
        key = (schema.group_id, schema.code, schema.payload_fmt, schema.flags_layout)
        dt = self._dtype_cache.get(key)
        if dt is None:
            dt = tp.build_bin32_dtype(schema)
            self._dtype_cache[key] = dt
        return dt

    def _rebuild_bin_id_set_locked(self) -> None:
        ids = set(tp.STD_BIN_IDS)
        cmap = getattr(self.board_profile, "telem_custom_schemas", None)
        if isinstance(cmap, dict):
            for sid, sc in cmap.items():
                if sc.is_binary:
                    ids.add(int(sid))
        self._bin_schema_ids = frozenset(ids)

    def set_board_context(
        self,
        *,
        sensor_type: int | None = None,
        has_adrc: bool = True,
        profile: Any = None,
    ) -> None:
        """依据 0xFE0E (传感器) / 0xFE1C (速度环架构) 与外部 od_profile.json 刷新标准/自定义遥测组解析。"""
        want_adrc = bool(has_adrc)
        with self._lock:
            changed = (
                (self.sensor_type != sensor_type)
                or (self.has_adrc != want_adrc)
                or (self.board_profile is not profile)
            )
            self.sensor_type = sensor_type
            self.has_adrc = want_adrc
            self.board_profile = profile
            self._rebuild_bin_id_set_locked()
            if changed:
                self._dtype_cache.clear()
                if self.protocol in ("bin32", "justfloat"):
                    self._apply_ring_schema()

    def _apply_ring_schema(self) -> None:
        if self.protocol == "off":
            self.ring.clear()
            return
        if self.protocol == "bin32":
            schema = self._resolve_schema(self.schema_id) or tp.STANDARD_TELEM_SCHEMAS[16]
            if schema.flags_layout in tp.HALL_FLAGS_LAYOUTS:
                flag_names = ["main_state", "hall_raw", "new_edge"]
                flag_units = ["state", "code", "bit"]
            else:
                flag_names = ["main_state", "obs_mode", "new_edge"]
                flag_units = ["state", "mode", "bit"]
            names = [f.name for f in schema.fields] + flag_names
            units = [f.unit for f in schema.fields] + flag_units
            self.ring.configure(names, units)
        elif self.protocol == "justfloat":
            schema = self._resolve_schema(self.schema_id)
            if schema is not None and not schema.is_binary:
                names = [f.name for f in schema.fields]
                units = [f.unit for f in schema.fields]
            else:
                names = [f"ch{i}" for i in range(self.jf_channels)]
                units = ["raw"] * self.jf_channels
            self.ring.configure(names, units)
        else:
            names = [f"ch{i}" for i in range(8)]
            units = [""] * 8
            self.ring.configure(names, units)

    def configure_stream(
        self,
        *,
        protocol: str | None = None,
        schema_id: int | None = None,
        fs_foc_hz: float | None = None,
        div: int | None = None,
        jf_channels: int | None = None,
        clear_ring: bool = True,
    ) -> None:
        with self._lock:
            prev_proto = self.protocol
            prev_sid = self.schema_id
            prev_div = self.div
            if protocol is not None:
                self.protocol = protocol
            if schema_id is not None:
                self.schema_id = schema_id
                if schema_id == 0 and protocol is None:
                    self.protocol = "off"
                elif self._resolve_schema(schema_id) is not None:
                    sc = self._resolve_schema(schema_id)
                    assert sc is not None
                    self.protocol = "bin32" if sc.is_binary else "justfloat"
                    if not sc.is_binary:
                        self.jf_channels = len(sc.fields)
            if fs_foc_hz is not None and fs_foc_hz > 0.0:
                self.fs_foc_hz = float(fs_foc_hz)
            if div is not None and 1 <= div <= 20:
                self.div = int(div)
            if jf_channels is not None and 1 <= jf_channels <= 12:
                self.jf_channels = int(jf_channels)

            reset_timeline = bool(
                clear_ring
                or (self.protocol != prev_proto)
                or (self.protocol == "bin32" and self.schema_id != prev_sid)
            )
            if reset_timeline:
                # WB-8：后台读线程运行时严禁跨线程直接修改 _raw_buf，置位标志交由读线程安全清空
                self._pending_clear = True
                if self._thread is None or not self._thread.is_alive():
                    self._raw_buf.clear()
                    self._pending_clear = False
                self._reconfig_active = False
                self._seq_initialized = False
                self._skip_next_drop_check = False
                self._seq_reset_grace_until = time.monotonic() + 0.30 if self.protocol == "bin32" else 0.0
                self._foc_tick_acc = 0
                self._jf_sample_idx = 0
                self._jf_time_s = 0.0
                self._csv_t0 = None
                self._csv_last_t = -1.0
                if clear_ring:
                    # 开启全新波形会话（切遥测源 / 点击重发 ↻ / 重连）时同步清零统计，避免残留历史或切流瞬态计数
                    self._seq_drops = 0
                    self._bad_crc = 0
                    self._resync_bytes = 0
                    self._rate_t0 = time.monotonic()
                    self._rate_frames0 = self._total_frames
            elif self.div != prev_div:
                # 仅切换分频系数且保留环形缓冲时，严禁把时间轴归零（否则 t 倒跳会破坏二分滑窗导致黑屏）；
                # 仅豁免固件改分频清空队列造成的首帧丢帧误报，并刷新帧率测速起点。
                self._skip_next_drop_check = True
                self._rate_t0 = time.monotonic()
                self._rate_frames0 = self._total_frames

            if self.protocol == "off":
                self._eff_hz = 0.0
                self._rate_t0 = time.monotonic()
                self._rate_frames0 = self._total_frames
            if clear_ring:
                self._apply_ring_schema()

    def begin_reconfig(self) -> None:
        """在向板卡发送 0x0106/0x011C 切流/重发命令前进入静默期，阻止在途旧拍号与新流归零拍号碰撞。"""
        with self._lock:
            self._reconfig_active = True
            self._pending_clear = True

    def cancel_reconfig(self) -> None:
        """切流命令未生效或失败时退出静默期，并豁免首帧连续性检查避免误报丢包。"""
        with self._lock:
            self._reconfig_active = False
            self._skip_next_drop_check = True

    def arm_skip_next_drop(self) -> None:
        """仅切分频（不清屏）前提前豁免下一帧连续性检查，消除发令窗口内固件清队列产生的单次假丢包。"""
        with self._lock:
            self._skip_next_drop_check = True

    def connect(self, device: str, baudrate: int = 115200) -> tuple[bool, str]:
        self.disconnect()
        try:
            ser = tr.open_byte_stream(device, baudrate=baudrate, timeout=0.005)
            if not tr.is_rtt_endpoint(device):
                time.sleep(0.05)
                try:
                    ser.dtr = True
                except Exception:
                    pass
                time.sleep(0.03)
            else:
                time.sleep(0.02)
            ser.reset_input_buffer()
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            return False, str(exc)

        with self._lock:
            self._ser = ser
            self.device = device
            self.baudrate = baudrate
            self._raw_buf.clear()
            self._pending_clear = False
            self._flush_req_seq = 0
            self._flush_ack_seq = 0
            self._pending_dtr = False
            self._reconfig_active = False
            self._seq_reset_grace_until = 0.0
            self._seq_initialized = False
            self._skip_next_drop_check = False
            self._foc_tick_acc = 0
            self._jf_sample_idx = 0
            self._jf_time_s = 0.0
            self._csv_t0 = None
            self._csv_last_t = -1.0
            self._total_frames = 0
            self._seq_drops = 0
            self._bad_crc = 0
            self._resync_bytes = 0
            self._rate_t0 = time.monotonic()
            self._rate_frames0 = 0
            self._eff_hz = 0.0
            self._last_error = ""
            self._apply_ring_schema()

        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._reader_loop, name="wb-telem-rx", daemon=True)
        self._thread.start()
        return True, ""

    def disconnect(self) -> None:
        self._stop_evt.set()
        with self._ctrl_cond:
            self._ctrl_cond.notify_all()
        if self._thread is not None and threading.current_thread() is not self._thread:
            self._thread.join(timeout=0.6)
        self._thread = None
        ser = self._ser
        self._ser = None
        self.device = ""
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def is_connected(self) -> bool:
        return self._ser is not None and not self._stop_evt.is_set()

    def ensure_dtr(self) -> None:
        """对已连接的物理串口/USB-CDC 补发一次 DTR=1，确保板卡侧 USB VCP 链路门控处于就绪态。"""
        with self._ctrl_cond:
            ser = self._ser
            dev = self.device
            if ser is None or self._stop_evt.is_set() or tr.is_rtt_endpoint(dev):
                return
            thread = self._thread
            if thread is not None and thread.is_alive() and threading.current_thread() is not thread:
                self._pending_dtr = True
                return
        try:
            ser.dtr = True
        except Exception:
            pass

    def flush_rx(self) -> None:
        """安全清空硬件与软件接收缓冲：读线程存活时交由读线程串行执行，避免跨线程 tcflush 击穿 pyserial read。"""
        with self._ctrl_cond:
            self._pending_clear = True
            thread = self._thread
            alive = thread is not None and thread.is_alive()
            if not alive:
                ser = self._ser
                self._raw_buf.clear()
                self._pending_clear = False
            elif threading.current_thread() is thread:
                self._flush_req_seq += 1
                return
            else:
                self._flush_req_seq += 1
                target_seq = self._flush_req_seq
                deadline = time.monotonic() + 0.08
                while (
                    self._flush_ack_seq < target_seq
                    and not self._stop_evt.is_set()
                    and self._ser is not None
                    and self._thread is thread
                    and thread.is_alive()
                ):
                    rem = deadline - time.monotonic()
                    if rem <= 0.0:
                        break
                    self._ctrl_cond.wait(timeout=rem)
                return
        if ser is not None:
            try:
                ser.reset_input_buffer()
            except Exception:
                pass

    def reset_counters(self) -> None:
        with self._lock:
            self._seq_drops = 0
            self._bad_crc = 0
            self._resync_bytes = 0
            self._rate_t0 = time.monotonic()
            self._rate_frames0 = self._total_frames

    def get_stats(self) -> LiveStats:
        now = time.monotonic()
        with self._lock:
            dt = now - self._rate_t0
            if dt >= 0.4:
                self._eff_hz = (self._total_frames - self._rate_frames0) / dt
                self._rate_t0 = now
                self._rate_frames0 = self._total_frames
            if self.protocol == "off":
                code = "off"
            else:
                sc = self._resolve_schema(self.schema_id)
                code = sc.code if (sc is not None and self.protocol != "csv_ascii") else self.protocol
            return LiveStats(
                connected=(self._ser is not None and not self._stop_evt.is_set()),
                protocol=self.protocol,
                schema_id=self.schema_id,
                schema_code=code,
                fs_foc_hz=self.fs_foc_hz,
                div=self.div,
                total_frames=self._total_frames,
                eff_hz=self._eff_hz,
                seq_drops=self._seq_drops,
                bad_crc=self._bad_crc,
                resync_bytes=self._resync_bytes,
                recording=self._recording,
                recorded_frames=self._rec_count,
                last_error=self._last_error,
            )

    def frame_counter(self) -> int:
        with self._lock:
            return self._total_frames

    def start_recording(self, phase: str = "rec") -> float:
        now = time.monotonic()
        with self._lock:
            self._rec_bin = bytearray()
            self._rec_jf_raw = bytearray()
            self._rec_jf_nch = self.jf_channels
            self._rec_ts_runs = []
            self._rec_phase_runs = []
            self._rec_count = 0
            self._rec_t0 = now
            self._rec_phase = phase
            self._rec_resync0 = self._resync_bytes
            self._rec_bad_crc0 = self._bad_crc
            self._rec_drops0 = self._seq_drops
            self._recording = True
        return now

    def set_recording_phase(self, phase: str) -> tuple[int, float]:
        now = time.monotonic()
        with self._lock:
            self._rec_phase = phase
            return self._rec_count, now - self._rec_t0

    def stop_recording(self) -> dict[str, Any]:
        with self._lock:
            self._recording = False
            proto = self.protocol
            sid = self.schema_id
            bin_bytes = bytes(self._rec_bin)
            jf_raw = bytes(self._rec_jf_raw)
            jf_nch = max(1, self._rec_jf_nch)
            ts_runs = self._rec_ts_runs
            ph_runs = self._rec_phase_runs
            resync_d = self._resync_bytes - self._rec_resync0
            bad_crc_d = self._bad_crc - self._rec_bad_crc0
            drops_d = self._seq_drops - self._rec_drops0
            self._rec_bin = bytearray()
            self._rec_jf_raw = bytearray()
            self._rec_ts_runs = []
            self._rec_phase_runs = []
            self._rec_count = 0

        rx_ts = _expand_rle_float(ts_runs)
        phases = _expand_rle_str(ph_runs)
        frame_bytes = jf_nch * 4
        if jf_raw and (len(jf_raw) % frame_bytes) == 0:
            jf_matrix = np.frombuffer(jf_raw, dtype="<f4").reshape(-1, jf_nch).copy()
        else:
            jf_matrix = np.empty((0, jf_nch), dtype=np.float32)

        return {
            "protocol": proto,
            "schema_id": sid,
            "bin_frames": bin_bytes,
            "jf_matrix": jf_matrix,
            "rx_ts": rx_ts,
            "phases": phases,
            "resync_bytes": resync_d,
            "bad_crc_frames": bad_crc_d,
            "seq_drops": drops_d,
        }

    def feed_raw_bytes(self, chunk: bytes, rx_ts: float | None = None) -> None:
        """从外部串口读线程直接注入原始字节块（供通用串口助手波形模式与离线自测复用）。"""
        ts = time.monotonic() if rx_ts is None else rx_ts
        self._feed_chunk(chunk, ts)
        while len(self._raw_buf) >= tp.BIN_FRAME_BYTES and self.protocol == "bin32":
            before = len(self._raw_buf)
            self._feed_bin32(self._raw_buf, ts)
            if len(self._raw_buf) == before:
                break

    def feed_bytes_for_test(self, chunk: bytes, rx_ts: float = 0.0) -> None:
        self.feed_raw_bytes(chunk, rx_ts=rx_ts)

    def _feed_bin32(self, buf: bytearray, rx_ts: float) -> None:
        n = len(buf)
        if n < tp.BIN_FRAME_BYTES:
            return

        accepted: bytes | bytearray
        accepted_sid: int | None = None
        accepted_cnt = 0
        drop_total = 0
        bad_crc = 0

        # 向量化快路径：对齐帧块（99.9%+ 稳态高频流一次校验整批）
        bin_ids = self._bin_schema_ids
        fast_ok = False
        if buf[0] == 0xAA and buf[1] == 0x55:
            sid0 = buf[4]
            if sid0 in bin_ids:
                n_cand = n // tp.BIN_FRAME_BYTES
                if n_cand >= 1:
                    byte_len = n_cand * tp.BIN_FRAME_BYTES
                    raw = np.frombuffer(buf, dtype=np.uint8, count=byte_len).reshape(n_cand, tp.BIN_FRAME_BYTES)
                    if (
                        bool(np.all(raw[:, 0] == 0xAA))
                        and bool(np.all(raw[:, 1] == 0x55))
                        and bool(np.all(raw[:, 4] == sid0))
                    ):
                        crc_rx = raw[:, 30].astype(np.uint16) | (raw[:, 31].astype(np.uint16) << np.uint16(8))
                        crc_calc = tp.crc16_modbus_batch(raw[:, : tp.BIN_BODY_BYTES])
                        if bool(np.all(crc_calc == crc_rx)):
                            accepted = bytes(buf[:byte_len])
                            del raw
                            del buf[:byte_len]
                            accepted_sid = int(sid0)
                            accepted_cnt = n_cand
                            fast_ok = True
                    if not fast_ok:
                        del raw

        if not fast_ok:
            # 失步、杂包、嵌入 0xFE 身份帧或中途切 schema 时无缝回退逐字节重同步
            acc_buf = bytearray()
            idx = 0
            while n - idx >= tp.BIN_FRAME_BYTES:
                if buf[idx] == 0xAA and buf[idx + 1] == 0x55:
                    sid = buf[idx + 4]
                    if sid == tp.BIN_SCHEMA_CHAN_ID:
                        crc_rx = buf[idx + 30] | (buf[idx + 31] << 8)
                        if tp.crc16_modbus(buf[idx : idx + tp.BIN_BODY_BYTES]) == crc_rx:
                            idx += tp.BIN_FRAME_BYTES
                            continue
                    if sid in bin_ids:
                        crc_rx = buf[idx + 30] | (buf[idx + 31] << 8)
                        if tp.crc16_modbus(buf[idx : idx + tp.BIN_BODY_BYTES]) == crc_rx:
                            if accepted_sid is None:
                                accepted_sid = sid
                            if sid != accepted_sid:
                                break
                            acc_buf.extend(buf[idx : idx + tp.BIN_FRAME_BYTES])
                            accepted_cnt += 1
                            idx += tp.BIN_FRAME_BYTES
                            continue
                        bad_crc += 1
                    idx += 1
                    drop_total += 1
                    continue

                nxt = buf.find(tp.BIN_SYNC, idx + 1)
                if nxt < 0:
                    keep = 1 if buf[-1] == 0xAA else 0
                    drop_total += (n - idx) - keep
                    idx = n - keep
                    break
                drop_total += nxt - idx
                idx = nxt

            if idx > 0:
                del buf[:idx]
            if len(buf) > _RAW_BUF_MAX:
                excess = len(buf) - (tp.BIN_FRAME_BYTES - 1)
                del buf[:excess]
                drop_total += excess
            accepted = acc_buf

        if accepted_cnt == 0 and drop_total == 0 and bad_crc == 0:
            return

        if accepted_cnt > 0 and accepted_sid is not None:
            clear_ring_for_reset = False
            # 单次加锁完成 schema 检查、dtype 查表、seq 解缠绕、统计与录制追加
            with self._lock:
                cur_sid = self.schema_id
                fs_foc = self.fs_foc_hz
                div = self.div
                schema = self._resolve_schema(accepted_sid)
                if schema is None:
                    self._bad_crc += bad_crc
                    self._resync_bytes += drop_total
                    return
                if accepted_sid != cur_sid:
                    self.schema_id = accepted_sid
                    self._seq_initialized = False
                    self._foc_tick_acc = 0
                    self._seq_drops = 0
                    self._bad_crc = 0
                    self._resync_bytes = 0
                    self._apply_ring_schema()
                dt = self._get_bin32_dtype(schema)

                arr = np.frombuffer(accepted, dtype=dt, count=accepted_cnt)
                seqs = arr["seq"].astype(np.int64)
                flags = arr["flags"]

                step = max(1, div)
                # 切流/重发 0x0106 后 300 ms 宽限窗内：若在途旧拍号 (>512) 之后出现固件 s_FocSeq=0 归零边沿，
                # 自动截断旧尾、清空残余画面并归零重锚定，彻底杜绝把拍号重置误报为数万帧丢包。
                now_mono = time.monotonic()
                if self._seq_reset_grace_until > 0.0:
                    if now_mono > self._seq_reset_grace_until:
                        self._seq_reset_grace_until = 0.0
                    else:
                        low_thr = max(256, 8 * step)
                        reset_k: int | None = None
                        if (
                            self._seq_initialized
                            and self._last_seq > 512
                            and int(seqs[0]) <= low_thr
                            and ((int(seqs[0]) - self._last_seq) & 0xFFFF) > 512
                        ):
                            reset_k = 0
                        elif accepted_cnt > 1:
                            ds_scan = (seqs[1:] - seqs[:-1]) & 0xFFFF
                            cand = np.flatnonzero(
                                (ds_scan > 512) & (seqs[:-1] > 512) & (seqs[1:] <= low_thr)
                            )
                            if len(cand) > 0:
                                reset_k = int(cand[0]) + 1
                        if reset_k is not None:
                            if reset_k > 0:
                                arr = arr[reset_k:]
                                seqs = seqs[reset_k:]
                                flags = flags[reset_k:]
                                accepted = bytes(accepted[reset_k * tp.BIN_FRAME_BYTES :])
                                accepted_cnt = len(seqs)
                            self._seq_initialized = False
                            self._skip_next_drop_check = False
                            self._foc_tick_acc = 0
                            self._seq_drops = 0
                            self._bad_crc = 0
                            self._resync_bytes = 0
                            self._rate_t0 = now_mono
                            self._rate_frames0 = self._total_frames
                            self._seq_reset_grace_until = 0.0
                            clear_ring_for_reset = True

                ticks = np.empty(accepted_cnt, dtype=np.int64)
                drops_batch = 0
                if not self._seq_initialized:
                    self._seq_initialized = True
                    self._last_seq = int(seqs[0])
                    self._foc_tick_acc = 0
                    ticks[0] = 0
                    start_i = 1
                else:
                    start_i = 0

                if accepted_cnt > start_i:
                    prev_seq = self._last_seq
                    if start_i == 0:
                        d0 = (int(seqs[0]) - prev_seq) & 0xFFFF
                        if self._skip_next_drop_check:
                            self._skip_next_drop_check = False
                            if d0 == 0:
                                d0 = step
                        elif d0 > step:
                            drops_batch += int(round(d0 / step)) - 1
                        self._foc_tick_acc += d0
                        ticks[0] = self._foc_tick_acc
                        start_i = 1
                    if accepted_cnt > start_i:
                        ds = (seqs[start_i:] - seqs[start_i - 1 : -1]) & 0xFFFF
                        bad_d = ds[ds > step]
                        if len(bad_d) > 0:
                            drops_batch += int(np.sum(np.round(bad_d / step).astype(np.int64) - 1))
                        csum = np.cumsum(ds) + self._foc_tick_acc
                        ticks[start_i:] = csum
                        self._foc_tick_acc = int(csum[-1])
                    self._last_seq = int(seqs[-1])

                t_arr = ticks.astype(np.float64) / fs_foc
                self._total_frames += accepted_cnt
                self._seq_drops += drops_batch
                self._bad_crc += bad_crc
                self._resync_bytes += drop_total
                if self._recording:
                    rel_t = rx_ts - self._rec_t0
                    ph = self._rec_phase
                    self._rec_bin.extend(accepted)
                    _append_rle_float(self._rec_ts_runs, accepted_cnt, rel_t)
                    _append_rle_str(self._rec_phase_runs, accepted_cnt, ph)
                    self._rec_count += accepted_cnt

            ch_arrays = [
                f.convert_array(arr[f.name], fs_foc_hz=fs_foc).astype(np.float32, copy=False)
                for f in schema.fields
            ]
            if schema.flags_layout == "hall_v2":
                ch_arrays.append((flags & 0x0F).astype(np.float32))
                ch_arrays.append(((flags >> 4) & 0x07).astype(np.float32))
                ch_arrays.append(((flags >> 7) & 0x01).astype(np.float32))
            elif schema.flags_layout == "hall_v1":
                ch_arrays.append((flags & 0x07).astype(np.float32))
                ch_arrays.append(((flags >> 3) & 0x07).astype(np.float32))
                ch_arrays.append(((flags >> 6) & 0x01).astype(np.float32))
            else:
                ch_arrays.append((flags & 0x0F).astype(np.float32))
                ch_arrays.append(((flags >> 4) & 0x03).astype(np.float32))
                ch_arrays.append(((flags >> 6) & 0x01).astype(np.float32))
            if clear_ring_for_reset:
                self.ring.clear()
            self.ring.append_batch(t_arr, ch_arrays)
        else:
            with self._lock:
                self._bad_crc += bad_crc
                self._resync_bytes += drop_total

    def _feed_justfloat(self, buf: bytearray, rx_ts: float) -> None:
        with self._lock:
            n_ch = self.jf_channels
            sid = self.schema_id
            fs_eff = self.fs_foc_hz / float(max(1, self.div))
            sc = self._resolve_schema(sid)

        frame_bytes = (n_ch + 1) * 4
        if len(buf) < frame_bytes:
            return

        payload_bytes = n_ch * 4
        mat_f32: np.ndarray | None = None
        raw_payload_bytes: bytes | bytearray = b""
        drop_total = 0

        # 向量化快路径：整批对齐帧直接零循环校验帧尾并解包 <f4
        if buf[payload_bytes:frame_bytes] == tp.JUSTFLOAT_TAIL:
            n_cand = len(buf) // frame_bytes
            if n_cand >= 1:
                byte_len = n_cand * frame_bytes
                raw = np.frombuffer(buf, dtype=np.uint8, count=byte_len).reshape(n_cand, frame_bytes)
                if bool(np.all(raw[:, payload_bytes:] == _JF_TAIL_U8)):
                    pay_u8 = np.ascontiguousarray(raw[:, :payload_bytes])
                    cand_f32 = np.frombuffer(pay_u8, dtype="<f4").reshape(n_cand, n_ch)
                    if bool(np.all(np.isfinite(cand_f32) & (np.abs(cand_f32) <= _INT32_FLOAT_BOUND))):
                        mat_f32 = cand_f32.copy()
                        raw_payload_bytes = pay_u8.tobytes()
                        del cand_f32, pay_u8, raw
                        del buf[:byte_len]
                    else:
                        del cand_f32, pay_u8, raw
                else:
                    del raw

        if mat_f32 is None:
            fmt = f"<{n_ch}f"
            raw_acc = bytearray()
            while len(buf) >= frame_bytes:
                if buf[payload_bytes:frame_bytes] == tp.JUSTFLOAT_TAIL:
                    vals = struct.unpack_from(fmt, buf, 0)
                    if all(math.isfinite(v) and abs(v) <= _INT32_FLOAT_BOUND for v in vals):
                        raw_acc.extend(buf[:payload_bytes])
                        del buf[:frame_bytes]
                        continue

                pos = buf.find(tp.JUSTFLOAT_TAIL)
                if pos < 0:
                    if len(buf) > _RAW_BUF_MAX:
                        drop = len(buf) - (frame_bytes - 1)
                        del buf[:drop]
                        drop_total += drop
                    break

                if pos >= payload_bytes:
                    off = pos - payload_bytes
                    vals = struct.unpack_from(fmt, buf, off)
                    if all(math.isfinite(v) and abs(v) <= _INT32_FLOAT_BOUND for v in vals):
                        raw_acc.extend(buf[off:pos])
                        del buf[: pos + 4]
                        drop_total += off
                        continue

                del buf[: pos + 4]
                drop_total += pos + 4

            if raw_acc:
                mat_f32 = np.frombuffer(raw_acc, dtype="<f4").reshape(-1, n_ch).copy()
                raw_payload_bytes = raw_acc

        m = int(mat_f32.shape[0]) if mat_f32 is not None else 0
        if m == 0 and drop_total == 0:
            return

        with self._lock:
            self._resync_bytes += drop_total
            if m == 0:
                return
            dt_s = 1.0 / fs_eff
            t0 = self._jf_time_s
            self._jf_time_s = t0 + m * dt_s
            self._jf_sample_idx += m
            self._total_frames += m
            if self._recording:
                rel_t = rx_ts - self._rec_t0
                ph = self._rec_phase
                self._rec_jf_nch = n_ch
                self._rec_jf_raw.extend(raw_payload_bytes)
                _append_rle_float(self._rec_ts_runs, m, rel_t)
                _append_rle_str(self._rec_phase_runs, m, ph)
                self._rec_count += m

        assert mat_f32 is not None
        use_schema = sc is not None and (not sc.is_binary) and len(sc.fields) == n_ch
        t_arr = t0 + np.arange(m, dtype=np.float64) * dt_s
        if use_schema and sc is not None:
            ch_arrays = [
                sc.fields[c].convert_array(mat_f32[:, c].astype(np.float64), fs_foc_hz=self.fs_foc_hz).astype(np.float32)
                for c in range(n_ch)
            ]
        else:
            ch_arrays = [mat_f32[:, c] for c in range(n_ch)]
        self.ring.append_batch(t_arr, ch_arrays)

    def _feed_csv_ascii(self, buf: bytearray, rx_ts: float) -> None:
        rows: list[list[float]] = []
        while True:
            nl = buf.find(b"\n")
            if nl < 0:
                if len(buf) > 4096:
                    buf.clear()
                break
            line = bytes(buf[:nl]).decode("utf-8", errors="ignore").strip()
            del buf[: nl + 1]
            if not line:
                continue
            nums = [float(x) for x in _NUM_RE.findall(line)]
            if nums:
                rows.append(nums[:8])

        if not rows:
            return
        max_cols = max(len(r) for r in rows)
        cur_names, _ = self.ring.columns()
        if len(cur_names) != max_cols:
            self.ring.configure([f"ch{i}" for i in range(max_cols)], [""] * max_cols)

        m = len(rows)
        mat = np.zeros((m, max_cols), dtype=np.float32)
        for i, r in enumerate(rows):
            mat[i, : len(r)] = r

        with self._lock:
            if self._csv_t0 is None:
                self._csv_t0 = rx_ts
            rel_end = max(0.0, rx_ts - self._csv_t0)
            if m == 1:
                t_val = rel_end if rel_end > self._csv_last_t else (self._csv_last_t + 0.001)
                t_arr = np.array([t_val], dtype=np.float64)
            else:
                t_start = max(self._csv_last_t + 0.001, rel_end - 0.001 * (m - 1)) if self._csv_last_t >= 0.0 else max(0.0, rel_end - 0.001 * (m - 1))
                t_end = max(rel_end, t_start + 0.001 * (m - 1))
                t_arr = np.linspace(t_start, t_end, m, dtype=np.float64)
            self._csv_last_t = float(t_arr[-1])
            self._jf_sample_idx += m
            self._total_frames += m
            if self._recording:
                rel_t = rx_ts - self._rec_t0
                ph = self._rec_phase
                self._rec_jf_nch = max_cols
                self._rec_jf_raw.extend(mat.astype("<f4", copy=False).tobytes())
                _append_rle_float(self._rec_ts_runs, m, rel_t)
                _append_rle_str(self._rec_phase_runs, m, ph)
                self._rec_count += m

        self.ring.append_batch(t_arr, [mat[:, c] for c in range(max_cols)])

    def _feed_chunk(self, chunk: bytes, rx_ts: float) -> None:
        buf = self._raw_buf
        with self._lock:
            if self._reconfig_active:
                buf.clear()
                self._pending_clear = False
                return
            if self._pending_clear:
                buf.clear()
                self._pending_clear = False
            proto = self.protocol
        if proto == "off":
            buf.clear()
            return
        buf.extend(chunk)
        if proto == "bin32":
            self._feed_bin32(buf, rx_ts)
        elif proto == "justfloat":
            self._feed_justfloat(buf, rx_ts)
        else:
            self._feed_csv_ascii(buf, rx_ts)

    def _service_io_requests(self, ser: Any, batch: bytearray) -> bool:
        """在读线程安全点串行执行排队的 DTR 补发与硬件 RX 清空；返回 False 表示串口已物理断开。"""
        with self._ctrl_cond:
            need_dtr = self._pending_dtr
            self._pending_dtr = False
            req_seq = self._flush_req_seq
            need_flush = req_seq > self._flush_ack_seq
        if not need_dtr and not need_flush:
            return True
        if need_dtr:
            try:
                ser.dtr = True
            except Exception:
                pass
        if need_flush:
            try:
                ser.reset_input_buffer()
            except Exception as exc:
                with self._ctrl_cond:
                    self._last_error = str(exc)
                    self._flush_ack_seq = req_seq
                    self._ctrl_cond.notify_all()
                return False
            batch.clear()
            with self._ctrl_cond:
                self._raw_buf.clear()
                self._pending_clear = False
                self._flush_ack_seq = req_seq
                self._ctrl_cond.notify_all()
        return True

    def _reader_loop(self) -> None:
        io_broken = False
        batch = bytearray()
        batch_t0 = 0.0
        while not self._stop_evt.is_set():
            ser = self._ser
            if ser is None:
                break
            if not self._service_io_requests(ser, batch):
                io_broken = True
                break
            try:
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                chunk = ser.read(max(waiting, 4096))
            except Exception as exc:
                with self._lock:
                    self._last_error = str(exc)
                io_broken = True
                break

            if self._flush_req_seq > self._flush_ack_seq:
                # 在本拍 read 期间收到 flush_rx()，直接丢弃旧 chunk 并在无并发 read 的安全点清空硬件 RX
                if not self._service_io_requests(ser, batch):
                    io_broken = True
                    break
                continue

            now = time.monotonic()
            if self._reconfig_active:
                batch.clear()
                self._raw_buf.clear()
                continue
            if chunk:
                if not batch:
                    batch_t0 = now
                batch.extend(chunk)
                # 读端批合并：累计满 4 KB 或 4 ms 再交付解帧，消除 64 B USB 分包高频开销
                if len(batch) < 4096 and (now - batch_t0) < 0.004:
                    continue
            elif not batch:
                continue
            elif (now - batch_t0) < 0.004:
                continue

            payload = bytes(batch)
            batch.clear()
            self._feed_chunk(payload, now)
            # 若发生 mid-chunk schema 切换导致剩余完整帧未消费，立即继续解析
            while len(self._raw_buf) >= tp.BIN_FRAME_BYTES and self.protocol == "bin32":
                before = len(self._raw_buf)
                self._feed_bin32(self._raw_buf, time.monotonic())
                if len(self._raw_buf) == before:
                    break

        with self._ctrl_cond:
            self._ctrl_cond.notify_all()

        if io_broken and not self._stop_evt.is_set():
            ser = self._ser
            self._ser = None
            self.device = ""
            with self._ctrl_cond:
                err_msg = self._last_error
                self._ctrl_cond.notify_all()
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
            if self._on_disconnected is not None:
                try:
                    self._on_disconnected(err_msg or "I/O 断开")
                except Exception:
                    pass
