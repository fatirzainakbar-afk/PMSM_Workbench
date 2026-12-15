#!/usr/bin/env python3
"""
PMSM Workbench — 实时多协议高频遥测引擎与无锁风格环形缓冲
==============================================================
独立于 Qt GUI 的高速接收与解码底座：
  - 支持 3 种遥测协议：
      1. bin32     : 32 B 定点二进制科研帧 (0x0106 = 16..18)，自动识别 schema_id，
                     CRC16 校验、16 位 FOC 拍号 seq 解缠绕与精确丢帧统计
      2. justfloat : VOFA+ JustFloat N 通道小端浮点流 (兼容 0x0106 = 1..6 与任意第三方板卡)
      3. csv_ascii : 通用串口 ASCII 数值行波形 (逗号/空格/key=val 分隔，替代 VOFA+ FireWater)
  - 预分配 NumPy 环形缓冲 (默认 200,000 点 = 20 kHz × 10 s × 最多 16 通道)，零运行期频繁分配。
  - 同时支持“实时示波 + 后台无损录波”，UI 刷新绝不阻塞串口接收线程。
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

_NUM_RE = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")
_RAW_BUF_MAX = 65536
_INT32_FLOAT_BOUND = 2.15e9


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


class LiveRingBuffer:
    """预分配固定容量 NumPy 环形缓冲：支持 O(1) 批量追加与 O(W) 连续滑窗快照。"""

    def __init__(self, capacity: int = 200_000, max_channels: int = 16) -> None:
        self.capacity = int(capacity)
        self.max_channels = int(max_channels)
        self._lock = threading.Lock()
        self._t = np.zeros(self.capacity, dtype=np.float64)
        self._data = np.zeros((self.max_channels, self.capacity), dtype=np.float64)
        self._col_names: list[str] = []
        self._col_units: list[str] = []
        self._write_pos = 0
        self._count = 0
        self._latest: dict[str, float] = {}

    def configure(self, names: list[str], units: list[str]) -> None:
        n = min(len(names), self.max_channels)
        with self._lock:
            self._col_names = list(names[:n])
            self._col_units = list(units[:n])
            self._write_pos = 0
            self._count = 0
            self._latest = {}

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
        arrs = [np.asarray(cols[k], dtype=np.float64) for k in names]
        self.append_batch(np.asarray(t_arr, dtype=np.float64), arrs)

    def latest_values(self) -> dict[str, float]:
        with self._lock:
            return dict(self._latest)

    def snapshot(self, window_s: float | None = None, selected: list[str] | None = None) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """返回按时间升序排列的连续切片 (t_arr, {col_name: y_arr})。"""
        with self._lock:
            cnt = self._count
            if cnt == 0 or not self._col_names:
                return np.empty(0, dtype=np.float64), {}
            cap = self.capacity
            pos = self._write_pos
            if cnt < cap:
                t_all = self._t[:cnt].copy()
                order_is_wrapped = False
                start = 0
            else:
                start = pos
                order_is_wrapped = start != 0
                if order_is_wrapped:
                    t_all = np.concatenate((self._t[start:], self._t[:start]))
                else:
                    t_all = self._t.copy()

            if window_s is not None and window_s > 0.0 and len(t_all) > 1:
                t_cut = t_all[-1] - window_s
                idx0 = int(np.searchsorted(t_all, t_cut, side="left"))
            else:
                idx0 = 0
            t_out = t_all[idx0:]

            want = set(selected) if selected is not None else set(self._col_names)
            out: dict[str, np.ndarray] = {}
            for c, name in enumerate(self._col_names):
                if name not in want:
                    continue
                if cnt < cap:
                    y_all = self._data[c, idx0:cnt].copy()
                elif order_is_wrapped:
                    part1 = self._data[c, start:]
                    part2 = self._data[c, :start]
                    n1 = len(part1)
                    if idx0 >= n1:
                        y_all = part2[idx0 - n1 :].copy()
                    else:
                        y_all = np.concatenate((part1[idx0:], part2))
                else:
                    y_all = self._data[c, idx0:].copy()
                out[name] = y_all
            return t_out, out


class LiveTelemetryEngine:
    """
    统一高频遥测采集与实时示波引擎：
      - 后台串口读线程持续喂入 LiveRingBuffer (用于 60 FPS 实时示波)；
      - 同时支持无损后台录波 (start_recording / stop_recording)，用于科研实验台零丢帧落盘；
      - 兼容 bin32 (自动识别 16/17/18)、VOFA+ JustFloat (任意 1..12 ch) 与通用 ASCII CSV。
    """

    def __init__(self, ring_capacity: int = 200_000) -> None:
        self.ring = LiveRingBuffer(capacity=ring_capacity, max_channels=16)
        self._lock = threading.Lock()
        self._ser: Any = None
        self._thread: threading.Thread | None = None
        self._stop_evt = threading.Event()
        self._raw_buf = bytearray()

        self.device = ""
        self.baudrate = 115200
        self.protocol = "bin32"  # "bin32" | "justfloat" | "csv_ascii"
        self.fs_foc_hz = 20000.0
        self.div = 1
        self.schema_id = 16
        self.jf_channels = 4  # JustFloat 通道数 (组 1..6 为 4，通用板卡可调 1..12)
        self.sensor_type: int | None = None
        self.has_adrc = True

        # seq / 实时时间轴状态
        self._seq_initialized = False
        self._last_seq = 0
        self._foc_tick_acc = 0
        self._jf_sample_idx = 0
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

        # 后台无损录波状态
        self._recording = False
        self._rec_t0 = 0.0
        self._rec_phase = "idle"
        self._rec_bin = bytearray()
        self._rec_jf: list[tuple[float, str, tuple[float, ...]]] = []
        self._rec_rx_ts: list[float] = []
        self._rec_phases: list[str] = []
        self._rec_resync0 = 0
        self._rec_bad_crc0 = 0
        self._rec_drops0 = 0

        self._apply_ring_schema()

    def _resolve_schema(self, sid: int) -> tp.TelemSchema | None:
        return tp.resolve_telem_schema(sid, sensor_type=self.sensor_type, has_adrc=self.has_adrc)

    def set_board_context(self, *, sensor_type: int | None = None, has_adrc: bool = True) -> None:
        """依据 0xFE0E (传感器类型) 与 0xFE1C (速度环架构) 切换标准遥测组的语义列名与单位。"""
        want_adrc = bool(has_adrc)
        with self._lock:
            changed = (self.sensor_type != sensor_type) or (self.has_adrc != want_adrc)
            self.sensor_type = sensor_type
            self.has_adrc = want_adrc
            if changed and self.protocol in ("bin32", "justfloat"):
                self._apply_ring_schema()

    def _apply_ring_schema(self) -> None:
        if self.protocol == "off":
            self.ring.clear()
            return
        if self.protocol == "bin32":
            schema = self._resolve_schema(self.schema_id) or tp.TELEM_SCHEMAS[16]
            if self.sensor_type == 4:
                flag_names = ["main_state", "sensor_code", "z_latched"]
            elif self.sensor_type in (None, 1):
                flag_names = ["main_state", "hall_raw", "new_edge"]
            else:
                flag_names = ["main_state", "sensor_code", "flag_bit6"]
            names = [f.name for f in schema.fields] + flag_names
            units = [f.unit for f in schema.fields] + ["state", "code", "bit"]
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
            self._raw_buf.clear()
            self._seq_initialized = False
            self._foc_tick_acc = 0
            self._jf_sample_idx = 0
            self._csv_t0 = None
            self._csv_last_t = -1.0
            if self.protocol == "off":
                self._eff_hz = 0.0
                self._rate_t0 = time.monotonic()
                self._rate_frames0 = self._total_frames
            if clear_ring:
                self._apply_ring_schema()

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
                timeout=0.02,
            )
            try:
                ser.dtr = True
            except Exception:
                pass
            time.sleep(0.08)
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
            self._seq_initialized = False
            self._foc_tick_acc = 0
            self._jf_sample_idx = 0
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

    def flush_rx(self) -> None:
        ser = self._ser
        if ser is not None:
            try:
                ser.reset_input_buffer()
            except Exception:
                pass
        with self._lock:
            self._raw_buf.clear()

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
            rec_cnt = len(self._rec_rx_ts)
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
                recorded_frames=rec_cnt,
                last_error=self._last_error,
            )

    def frame_counter(self) -> int:
        with self._lock:
            return self._total_frames

    def start_recording(self, phase: str = "rec") -> float:
        now = time.monotonic()
        with self._lock:
            self._rec_bin = bytearray()
            self._rec_jf = []
            self._rec_rx_ts = []
            self._rec_phases = []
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
            return len(self._rec_rx_ts), now - self._rec_t0

    def stop_recording(self) -> dict[str, Any]:
        with self._lock:
            self._recording = False
            proto = self.protocol
            sid = self.schema_id
            bin_bytes = bytes(self._rec_bin)
            jf_rows = self._rec_jf
            rx_ts = self._rec_rx_ts
            phases = self._rec_phases
            resync_d = self._resync_bytes - self._rec_resync0
            bad_crc_d = self._bad_crc - self._rec_bad_crc0
            drops_d = self._seq_drops - self._rec_drops0
            self._rec_bin = bytearray()
            self._rec_jf = []
            self._rec_rx_ts = []
            self._rec_phases = []
        return {
            "protocol": proto,
            "schema_id": sid,
            "bin_frames": bin_bytes,
            "jf_rows": jf_rows,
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
        with self._lock:
            cur_sid = self.schema_id
            fs_foc = self.fs_foc_hz
            div = self.div

        accepted = bytearray()
        accepted_sid: int | None = None
        accepted_cnt = 0
        drop_total = 0
        bad_crc = 0

        idx = 0
        n = len(buf)
        while n - idx >= tp.BIN_FRAME_BYTES:
            if buf[idx] == 0xAA and buf[idx + 1] == 0x55:
                sid = buf[idx + 4]
                if sid == tp.BIN_SCHEMA_CHAN_ID:
                    crc_rx = buf[idx + 30] | (buf[idx + 31] << 8)
                    if tp.crc16_modbus(buf[idx : idx + tp.BIN_BODY_BYTES]) == crc_rx:
                        idx += tp.BIN_FRAME_BYTES
                        continue
                if sid in tp.TELEM_SCHEMAS and tp.TELEM_SCHEMAS[sid].is_binary:
                    crc_rx = buf[idx + 30] | (buf[idx + 31] << 8)
                    if tp.crc16_modbus(buf[idx : idx + tp.BIN_BODY_BYTES]) == crc_rx:
                        if accepted_sid is None:
                            accepted_sid = sid
                        if sid != accepted_sid:
                            break  # schema switched mid-chunk; flush first batch then process rest
                        accepted.extend(buf[idx : idx + tp.BIN_FRAME_BYTES])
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

        if accepted_cnt == 0 and drop_total == 0 and bad_crc == 0:
            return

        if accepted_cnt > 0 and accepted_sid is not None:
            with self._lock:
                schema = self._resolve_schema(accepted_sid) or tp.TELEM_SCHEMAS[accepted_sid]
                if accepted_sid != cur_sid:
                    self.schema_id = accepted_sid
                    self._seq_initialized = False
                    self._foc_tick_acc = 0
                    self._apply_ring_schema()

            dt = tp.build_bin32_dtype(schema)
            arr = np.frombuffer(accepted, dtype=dt, count=accepted_cnt)
            seqs = arr["seq"].astype(np.int64)
            flags = arr["flags"]

            with self._lock:
                step = max(1, div)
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
                        if d0 > step:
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
                    self._rec_rx_ts.extend([rel_t] * accepted_cnt)
                    self._rec_phases.extend([ph] * accepted_cnt)

            ch_arrays = [f.convert_array(arr[f.name]) for f in schema.fields]
            ch_arrays.append((flags & 0x07).astype(np.float64))
            ch_arrays.append(((flags >> 3) & 0x07).astype(np.float64))
            ch_arrays.append(((flags >> 6) & 0x01).astype(np.float64))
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

        frame_bytes = (n_ch + 1) * 4
        fmt = f"<{n_ch}f"
        frames_out: list[tuple[float, ...]] = []
        drop_total = 0

        while len(buf) >= frame_bytes:
            if buf[frame_bytes - 4 : frame_bytes] == tp.JUSTFLOAT_TAIL:
                vals = struct.unpack_from(fmt, buf, 0)
                if all(math.isfinite(v) and abs(v) <= _INT32_FLOAT_BOUND for v in vals):
                    del buf[:frame_bytes]
                    frames_out.append(vals)
                    continue

            pos = buf.find(tp.JUSTFLOAT_TAIL)
            if pos < 0:
                if len(buf) > _RAW_BUF_MAX:
                    drop = len(buf) - (frame_bytes - 1)
                    del buf[:drop]
                    drop_total += drop
                break

            if pos >= n_ch * 4:
                off = pos - n_ch * 4
                vals = struct.unpack_from(fmt, buf, off)
                if all(math.isfinite(v) and abs(v) <= _INT32_FLOAT_BOUND for v in vals):
                    del buf[: pos + 4]
                    drop_total += off
                    frames_out.append(vals)
                    continue

            del buf[: pos + 4]
            drop_total += pos + 4

        if not frames_out and drop_total == 0:
            return

        with self._lock:
            sc = self._resolve_schema(sid)
        use_schema = sc is not None and (not sc.is_binary) and len(sc.fields) == n_ch

        with self._lock:
            self._resync_bytes += drop_total
            m = len(frames_out)
            if m == 0:
                return
            idx0 = self._jf_sample_idx
            self._jf_sample_idx += m
            self._total_frames += m
            if self._recording:
                rel_t = rx_ts - self._rec_t0
                ph = self._rec_phase
                self._rec_jf.extend((rel_t, ph, v) for v in frames_out)
                self._rec_rx_ts.extend([rel_t] * m)
                self._rec_phases.extend([ph] * m)

        mat = np.asarray(frames_out, dtype=np.float64)
        t_arr = (np.arange(idx0, idx0 + m, dtype=np.float64)) / fs_eff
        if use_schema and sc is not None:
            ch_arrays = [sc.fields[c].convert_array(mat[:, c]) for c in range(n_ch)]
        else:
            ch_arrays = [mat[:, c] for c in range(n_ch)]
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
        mat = np.zeros((m, max_cols), dtype=np.float64)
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
                self._rec_jf.extend((rel_t, ph, tuple(mat[i])) for i in range(m))
                self._rec_rx_ts.extend([rel_t] * m)
                self._rec_phases.extend([ph] * m)

        self.ring.append_batch(t_arr, [mat[:, c] for c in range(max_cols)])

    def _feed_chunk(self, chunk: bytes, rx_ts: float) -> None:
        buf = self._raw_buf
        buf.extend(chunk)
        with self._lock:
            proto = self.protocol
        if proto == "off":
            buf.clear()
            return
        if proto == "bin32":
            self._feed_bin32(buf, rx_ts)
        elif proto == "justfloat":
            self._feed_justfloat(buf, rx_ts)
        else:
            self._feed_csv_ascii(buf, rx_ts)

    def _reader_loop(self) -> None:
        io_broken = False
        while not self._stop_evt.is_set():
            ser = self._ser
            if ser is None:
                break
            try:
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                chunk = ser.read(max(waiting, 1024))
            except Exception as exc:
                with self._lock:
                    self._last_error = str(exc)
                io_broken = True
                break
            if chunk:
                self._feed_chunk(chunk, time.monotonic())
                # 若发生 mid-chunk schema 切换导致剩余完整帧未消费，立即继续解析
                while len(self._raw_buf) >= tp.BIN_FRAME_BYTES and self.protocol == "bin32":
                    before = len(self._raw_buf)
                    self._feed_bin32(self._raw_buf, time.monotonic())
                    if len(self._raw_buf) == before:
                        break
        if io_broken and not self._stop_evt.is_set():
            ser = self._ser
            self._ser = None
            self.device = ""
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
