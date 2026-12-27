#!/usr/bin/env python3
"""
PMSM SDK V3 — 高频遥测统一协议编解码层 (JustFloat 4ch + 32 B 定点二进制科研帧)
================================================================================
单一协议真值模块，同时服务 CLI 自动化采集 (_telem_capture.py) 与桌面上位机：
  - VOFA+ JustFloat (0x0106 = 1..6): 4 × float32 LE + 0x00 0x00 0x80 0x7F (20 B/帧)
  - 32 B 定点二进制科研帧 (0x0106 = 16..18):
      Byte[0..1]   : 0xAA 0x55
      Byte[2..3]   : uint16_t seq       (FOC ISR 递增拍号，支持精确时基与丢帧定位)
      Byte[4]      : uint8_t  schema_id (16=ADRC_FULL, 17=HALL_GEO, 18=FOC_INNER)
      Byte[5]      : uint8_t  flags     (bit0..2 MainState | bit3..5 HallRaw | bit6 NewEdge | bit7 SpdValid)
      Byte[6..29]  : 24 B 小端定点载荷
      Byte[30..31] : uint16_t crc16     (CRC16-Modbus, poly=0xA001, init=0xFFFF)
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
import threading
import time
from typing import Any

import numpy as np

JUSTFLOAT_TAIL = b"\x00\x00\x80\x7f"
JUSTFLOAT_FRAME_BYTES = 20

BIN_SYNC = b"\xaa\x55"
BIN_FRAME_BYTES = 32
BIN_BODY_BYTES = 30
BIN_SCHEMA_CHAN_ID = 0xFE
CHAN_ID_PROBE_BYTES = b"?PMSM:ID\n"
SYS_MAGIC_VAL = 0x504D5333

CHAN_ROLE_CMD = 1
CHAN_ROLE_DATA = 2
CHAN_ROLE_LOG = 3
CHAN_ROLE_NAMES: dict[int, str] = {
    CHAN_ROLE_CMD: "CMD",
    CHAN_ROLE_DATA: "DATA",
    CHAN_ROLE_LOG: "LOG",
}

_RAW_BUF_MAX_BYTES = 32768
_INT32_FLOAT_BOUND = 2.15e9

Q16_SCALE = 65536.0
Q15_SCALE = 32768.0
Q14_SCALE = 16384.0
TICKS_TO_DEG = 360.0 / 65536.0

MAIN_STATE_NAMES: dict[int, str] = {
    0: "INIT",
    1: "DIAG",
    2: "CALIB",
    3: "IDLE",
    4: "READY",
    5: "RUN",
    6: "RAMPDN",
    7: "FAULT",
    8: "ALIGN",
}


def _build_crc16_table() -> tuple[int, ...]:
    tbl: list[int] = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
        tbl.append(crc)
    return tuple(tbl)


_CRC16_LUT = _build_crc16_table()
_CRC16_LUT_NP = np.array(_CRC16_LUT, dtype=np.uint16)


def crc16_modbus(data: bytes | bytearray | memoryview) -> int:
    """CRC16-Modbus (poly=0xA001, init=0xFFFF)，与固件 KIT_CRC16_Update 逐位一致。"""
    crc = 0xFFFF
    lut = _CRC16_LUT
    for b in data:
        crc = (crc >> 8) ^ lut[(crc ^ b) & 0xFF]
    return crc


def crc16_modbus_batch(body_u8: np.ndarray) -> np.ndarray:
    """向量化批量计算 `(N, M)` uint8 矩阵每行 CRC16-Modbus（供 20 kHz USB-CDC 帧块快路径使用）。"""
    n_rows = int(body_u8.shape[0])
    if n_rows == 0:
        return np.empty(0, dtype=np.uint16)
    crc = np.full(n_rows, 0xFFFF, dtype=np.uint16)
    lut = _CRC16_LUT_NP
    n_cols = int(body_u8.shape[1])
    for col in range(n_cols):
        crc = (crc >> np.uint16(8)) ^ lut[(crc ^ body_u8[:, col].astype(np.uint16)) & np.uint16(0xFF)]
    return crc


@dataclass(frozen=True)
class ChanIdInfo:
    """通道只读握手身份解析结果（统一承载 CMD / DATA / LOG 身份回执）。"""
    role: int          # 1=CMD, 2=DATA, 3=LOG
    board_tag: str     # e.g. "DEMO", "MTR1"
    fw_ver_str: str    # e.g. "v3.1.0"
    uid32: int         # 32-bit MCU UID hash
    proto_ver: int = 0
    chan_caps: int = 0

    @property
    def role_name(self) -> str:
        return CHAN_ROLE_NAMES.get(self.role, str(self.role))

    @property
    def uid32_hex(self) -> str:
        return f"0x{self.uid32 & 0xFFFFFFFF:08X}"


def _unpack_tag4(val: int) -> str:
    chars = []
    for sh in (24, 16, 8, 0):
        b = (val >> sh) & 0xFF
        chars.append(chr(b) if 0x20 <= b <= 0x7E else "?")
    return "".join(chars)


def parse_chan_id_bin32(raw: bytes | bytearray) -> ChanIdInfo | None:
    """在字节流中搜索并校验 32 B 二进制通道身份帧 (`0xAA 0x55`, `schema_id=0xFE`, `CRC16`)。"""
    n = len(raw)
    idx = 0
    while n - idx >= BIN_FRAME_BYTES:
        pos = raw.find(BIN_SYNC, idx)
        if pos < 0 or n - pos < BIN_FRAME_BYTES:
            return None
        if raw[pos + 4] == BIN_SCHEMA_CHAN_ID:
            crc_rx = raw[pos + 30] | (raw[pos + 31] << 8)
            if crc16_modbus(raw[pos : pos + BIN_BODY_BYTES]) == crc_rx:
                role = int(raw[pos + 5])
                magic, proto_ver, board_tag, fw_ver, uid32, chan_caps = struct.unpack_from("<6I", raw, pos + 6)
                if magic == SYS_MAGIC_VAL and role in CHAN_ROLE_NAMES:
                    ver_s = f"v{(fw_ver >> 16) & 0xFF}.{(fw_ver >> 8) & 0xFF}.{fw_ver & 0xFF}"
                    return ChanIdInfo(
                        role=role,
                        board_tag=_unpack_tag4(board_tag),
                        fw_ver_str=ver_s,
                        uid32=uid32,
                        proto_ver=proto_ver,
                        chan_caps=chan_caps,
                    )
        idx = pos + 1
    return None


def parse_chan_id_ascii(raw: bytes | bytearray | str) -> ChanIdInfo | None:
    """解析 LOG 通道只读身份应答行 (`[I][ID] PMSM3 CH=LOG TAG=DEMO VER=1.0.0 UID=1234ABCD`)。"""
    import re

    txt = raw.decode("ascii", errors="ignore") if isinstance(raw, (bytes, bytearray)) else raw
    m = re.search(
        r"PMSM3\s+CH=(CMD|DATA|LOG)\s+TAG=([A-Za-z0-9_\-\?]{4})\s+VER=(\d+\.\d+\.\d+)\s+UID=([0-9A-Fa-f]{8})",
        txt,
    )
    if m is None:
        return None
    role_map = {"CMD": CHAN_ROLE_CMD, "DATA": CHAN_ROLE_DATA, "LOG": CHAN_ROLE_LOG}
    return ChanIdInfo(
        role=role_map[m.group(1)],
        board_tag=m.group(2),
        fw_ver_str=f"v{m.group(3)}",
        uid32=int(m.group(4), 16),
    )


@dataclass(frozen=True)
class FieldSpec:
    name: str
    unit: str
    ctype: str  # "i16" | "u16" | "u32" | "u8" | "i8" | "f32"
    kind: str   # "q16" | "q15" | "q14" | "angle_deg" | "raw"

    @property
    def col_name(self) -> str:
        return f"{self.name}_{self.unit}"

    def convert_scalar(self, raw_val: float) -> float:
        if self.kind == "q16":
            return raw_val / Q16_SCALE
        if self.kind == "q15":
            return raw_val / Q15_SCALE
        if self.kind == "q14":
            return raw_val / Q14_SCALE
        if self.kind == "angle_deg":
            return (raw_val % 65536.0) * TICKS_TO_DEG
        return float(raw_val)

    def convert_array(self, arr: np.ndarray) -> np.ndarray:
        a = arr.astype(np.float64, copy=False)
        if self.kind == "q16":
            return a / Q16_SCALE
        if self.kind == "q15":
            return a / Q15_SCALE
        if self.kind == "q14":
            return a / Q14_SCALE
        if self.kind == "angle_deg":
            return np.mod(a, 65536.0) * TICKS_TO_DEG
        return a


@dataclass(frozen=True)
class TelemSchema:
    group_id: int
    code: str
    mode: str  # "justfloat" | "bin32"
    desc: str
    fields: tuple[FieldSpec, ...]
    payload_fmt: str = ""          # struct format for 24 B binary payload (bin32 only)
    spd_field: str | None = None   # field name for overspeed guard
    iq_field: str | None = None    # field name for overcurrent guard
    live_fields: tuple[str, str] = ("", "")  # 2 fields printed on status line

    @property
    def is_binary(self) -> bool:
        return self.mode == "bin32"

    def field_index(self, name: str) -> int | None:
        for idx, f in enumerate(self.fields):
            if f.name == name:
                return idx
        return None


TELEM_SCHEMAS: dict[int, TelemSchema] = {
    # --- VOFA+ JustFloat 4 通道目视组 (0x0106 = 1..6) ---
    1: TelemSchema(
        1,
        "speed",
        "justfloat",
        "速度参考 / 传感测速 / LESO2 速度 / 扰动观测 Z2 (VOFA+ 4ch)",
        (
            FieldSpec("spd_ref", "PU", "f32", "q16"),
            FieldSpec("spd_meas", "PU", "f32", "q16"),
            FieldSpec("spd_obs", "PU", "f32", "q16"),
            FieldSpec("spd_dist_obs", "PU", "f32", "q16"),
        ),
        spd_field="spd_obs",
        live_fields=("spd_obs", "spd_dist_obs"),
    ),
    2: TelemSchema(
        2,
        "adrc",
        "justfloat",
        "LESO2 速度 / 扰动观测 Z2 / 同步前 IqRef / 同步输入 IqSync (u_c) (VOFA+ 4ch)",
        (
            FieldSpec("spd_obs", "PU", "f32", "q16"),
            FieldSpec("spd_dist_obs", "PU", "f32", "q16"),
            FieldSpec("iq_ref", "PU", "f32", "q16"),
            FieldSpec("iq_sync", "PU", "f32", "q16"),
        ),
        spd_field="spd_obs",
        iq_field="iq_ref",
        live_fields=("spd_obs", "iq_ref"),
    ),
    3: TelemSchema(
        3,
        "curr",
        "justfloat",
        "Iq 参考 / Iq 反馈 / Id 反馈 / Uq 电压指令 (VOFA+ 4ch)",
        (
            FieldSpec("iq_ref", "PU", "f32", "q16"),
            FieldSpec("iq_fbk", "PU", "f32", "q16"),
            FieldSpec("id_fbk", "PU", "f32", "q16"),
            FieldSpec("uq_ref", "PU", "f32", "q16"),
        ),
        iq_field="iq_fbk",
        live_fields=("iq_ref", "iq_fbk"),
    ),
    4: TelemSchema(
        4,
        "phase",
        "justfloat",
        "三相重构相电流 Ia/Ib/Ic 与换相电角 (VOFA+ 4ch)",
        (
            FieldSpec("ia_fbk", "PU", "f32", "q16"),
            FieldSpec("ib_fbk", "PU", "f32", "q16"),
            FieldSpec("ic_fbk", "PU", "f32", "q16"),
            FieldSpec("elec_angle", "deg", "f32", "angle_deg"),
        ),
        live_fields=("ia_fbk", "elec_angle"),
    ),
    5: TelemSchema(
        5,
        "pwm",
        "justfloat",
        "三相 PWM 占空比与滤波母线电压 Vbus (VOFA+ 4ch)",
        (
            FieldSpec("pwm_a", "ticks", "f32", "raw"),
            FieldSpec("pwm_b", "ticks", "f32", "raw"),
            FieldSpec("pwm_c", "ticks", "f32", "raw"),
            FieldSpec("vbus", "PU", "f32", "q16"),
        ),
        live_fields=("pwm_a", "vbus"),
    ),
    6: TelemSchema(
        6,
        "hall",
        "justfloat",
        "Hall 原始扇区 / 换相周期 / 换相电角 / 机械角 (VOFA+ 4ch)",
        (
            FieldSpec("raw_sector", "code", "f32", "raw"),
            FieldSpec("step_period", "ticks", "f32", "raw"),
            FieldSpec("elec_angle", "deg", "f32", "angle_deg"),
            FieldSpec("mech_angle", "deg", "f32", "angle_deg"),
        ),
        live_fields=("raw_sector", "elec_angle"),
    ),
    # --- 32 B 定点二进制科研帧 (0x0106 = 16..18, 自带 seq/flags/CRC16) ---
    16: TelemSchema(
        16,
        "bin_adrc",
        "bin32",
        "12 通道 ADRC/Hall 同步与电流电压全貌 (32 B 定点 + seq + flags + CRC16)",
        (
            FieldSpec("spd_ref", "PU", "i16", "q14"),
            FieldSpec("spd_meas", "PU", "i16", "q14"),
            FieldSpec("spd_corr", "PU", "i16", "q14"),
            FieldSpec("spd_obs", "PU", "i16", "q14"),
            FieldSpec("spd_dist_obs", "PU", "i16", "q14"),
            FieldSpec("iq_ref", "PU", "i16", "q14"),
            FieldSpec("iq_sync", "PU", "i16", "q14"),
            FieldSpec("iq_fbk", "PU", "i16", "q14"),
            FieldSpec("id_fbk", "PU", "i16", "q14"),
            FieldSpec("uq_ref", "PU", "i16", "q14"),
            FieldSpec("ud_ref", "PU", "i16", "q14"),
            FieldSpec("elec_angle", "deg", "u16", "angle_deg"),
        ),
        payload_fmt="<11hH",
        spd_field="spd_obs",
        iq_field="iq_fbk",
        live_fields=("spd_obs", "iq_ref"),
    ),
    17: TelemSchema(
        17,
        "bin_hall_geo",
        "bin32",
        "Hall 六扇区几何捕获 (32-bit 周期/偏移 + 电/机械角 + 速度/电流 + 逻辑扇区)",
        (
            FieldSpec("step_period", "ticks", "u32", "raw"),
            FieldSpec("step_elapsed", "ticks", "u32", "raw"),
            FieldSpec("elec_angle", "deg", "u16", "angle_deg"),
            FieldSpec("mech_angle", "deg", "u16", "angle_deg"),
            FieldSpec("spd_meas", "PU", "i16", "q14"),
            FieldSpec("spd_obs", "PU", "i16", "q14"),
            FieldSpec("spd_dist_obs", "PU", "i16", "q14"),
            FieldSpec("iq_ref", "PU", "i16", "q14"),
            FieldSpec("iq_fbk", "PU", "i16", "q14"),
            FieldSpec("hall_logical", "idx", "u8", "raw"),
            FieldSpec("hall_dir", "sign", "i8", "raw"),
        ),
        payload_fmt="<2I2H5hBb",
        spd_field="spd_obs",
        iq_field="iq_fbk",
        live_fields=("spd_obs", "step_period"),
    ),
    18: TelemSchema(
        18,
        "bin_foc_inner",
        "bin32",
        "12 通道内环与逆变器全貌 (Ia/Ib/Ic + Id/Iq Ref/Fbk + Ud/Uq + PWM_A/B/C)",
        (
            FieldSpec("ia_fbk", "PU", "i16", "q14"),
            FieldSpec("ib_fbk", "PU", "i16", "q14"),
            FieldSpec("ic_fbk", "PU", "i16", "q14"),
            FieldSpec("id_ref", "PU", "i16", "q14"),
            FieldSpec("id_fbk", "PU", "i16", "q14"),
            FieldSpec("iq_ref", "PU", "i16", "q14"),
            FieldSpec("iq_fbk", "PU", "i16", "q14"),
            FieldSpec("ud_ref", "PU", "i16", "q14"),
            FieldSpec("uq_ref", "PU", "i16", "q14"),
            FieldSpec("pwm_a", "ticks", "u16", "raw"),
            FieldSpec("pwm_b", "ticks", "u16", "raw"),
            FieldSpec("pwm_c", "ticks", "u16", "raw"),
        ),
        payload_fmt="<9h3H",
        iq_field="iq_fbk",
        live_fields=("iq_ref", "iq_fbk"),
    ),
}

# 传感器/控制架构自适应标准视图变体（共享完全相同的线缆帧格式与组号，仅随 0xFE0E/0xFE1C 切换语义列名）
_SCHEMA_1_SPEED_CTRL = TelemSchema(
    1,
    "speed",
    "justfloat",
    "速度参考 / 传感测速 / 滤波速度 / 保留0 (VOFA+ 4ch)",
    (
        FieldSpec("spd_ref", "PU", "f32", "q16"),
        FieldSpec("spd_meas", "PU", "f32", "q16"),
        FieldSpec("spd_filt", "PU", "f32", "q16"),
        FieldSpec("rsv0", "PU", "f32", "q16"),
    ),
    spd_field="spd_filt",
    live_fields=("spd_ref", "spd_filt"),
)

_SCHEMA_6_ABZ = TelemSchema(
    6,
    "abz",
    "justfloat",
    "ABZ 累积计数 / 单圈计数 / 换相电角 / 单圈机械角 (VOFA+ 4ch)",
    (
        FieldSpec("raw_count", "cnt", "f32", "raw"),
        FieldSpec("pos_in_rev", "cnt", "f32", "raw"),
        FieldSpec("elec_angle", "deg", "f32", "angle_deg"),
        FieldSpec("mech_angle", "deg", "f32", "angle_deg"),
    ),
    live_fields=("pos_in_rev", "elec_angle"),
)

_SCHEMA_6_SENSOR_GENERIC = TelemSchema(
    6,
    "sensor",
    "justfloat",
    "传感器状态字 / 质量度 / 换相电角 / 单圈机械角 (VOFA+ 4ch)",
    (
        FieldSpec("status_flags", "mask", "f32", "raw"),
        FieldSpec("quality", "raw", "f32", "raw"),
        FieldSpec("elec_angle", "deg", "f32", "angle_deg"),
        FieldSpec("mech_angle", "deg", "f32", "angle_deg"),
    ),
    live_fields=("status_flags", "elec_angle"),
)

_SCHEMA_16_CTRL = TelemSchema(
    16,
    "bin_ctrl",
    "bin32",
    "12 通道速度/电流/电压/电角控制全貌 (32 B 定点 + seq + flags + CRC16)",
    (
        FieldSpec("spd_ref", "PU", "i16", "q14"),
        FieldSpec("spd_meas", "PU", "i16", "q14"),
        FieldSpec("spd_corr", "PU", "i16", "q14"),
        FieldSpec("spd_filt", "PU", "i16", "q14"),
        FieldSpec("rsv0", "PU", "i16", "q14"),
        FieldSpec("iq_ref", "PU", "i16", "q14"),
        FieldSpec("iq_ref_dup", "PU", "i16", "q14"),
        FieldSpec("iq_fbk", "PU", "i16", "q14"),
        FieldSpec("id_fbk", "PU", "i16", "q14"),
        FieldSpec("uq_ref", "PU", "i16", "q14"),
        FieldSpec("ud_ref", "PU", "i16", "q14"),
        FieldSpec("elec_angle", "deg", "u16", "angle_deg"),
    ),
    payload_fmt="<11hH",
    spd_field="spd_meas",
    iq_field="iq_fbk",
    live_fields=("spd_meas", "iq_ref"),
)


def resolve_telem_schema(
    group_id: int,
    *,
    sensor_type: int | None = None,
    has_adrc: bool = True,
) -> TelemSchema | None:
    """按 SDK 统一标准遥测契约及板卡 0xFE0E (传感器) / 0xFE1C (速度环架构) 解析有效 Schema。"""
    if group_id == 6:
        if sensor_type == 4:
            return _SCHEMA_6_ABZ
        if sensor_type in (None, 1):
            return TELEM_SCHEMAS[6]
        return _SCHEMA_6_SENSOR_GENERIC
    if group_id == 16 and not has_adrc:
        return _SCHEMA_16_CTRL
    if group_id == 1 and not has_adrc:
        return _SCHEMA_1_SPEED_CTRL
    return TELEM_SCHEMAS.get(group_id)

_CTYPE_TO_NP: dict[str, str] = {
    "i16": "<i2",
    "u16": "<u2",
    "u32": "<u4",
    "u8": "<u1",
    "i8": "<i1",
    "f32": "<f4",
}


def build_bin32_dtype(schema: TelemSchema) -> np.dtype:
    """构造与 32 B 固件二进制帧逐字节对齐的 NumPy 结构化 dtype（用于向量化零拷贝解包）。"""
    assert schema.is_binary
    fields: list[tuple[str, str]] = [
        ("sync", "<u2"),
        ("seq", "<u2"),
        ("schema_id", "<u1"),
        ("flags", "<u1"),
    ]
    for f in schema.fields:
        fields.append((f.name, _CTYPE_TO_NP[f.ctype]))
    fields.append(("crc16", "<u2"))
    dt = np.dtype(fields)
    assert dt.itemsize == BIN_FRAME_BYTES, f"schema {schema.code} size={dt.itemsize} != 32"
    return dt


def unwrap_seq_ticks(seqs: np.ndarray) -> np.ndarray:
    """将 16 位回绕 FOC 拍号解缠绕为单调 64 位相对 FOC 拍数（首帧对齐为 0）。"""
    n = len(seqs)
    if n == 0:
        return np.empty(0, dtype=np.int64)
    if n == 1:
        return np.zeros(1, dtype=np.int64)
    deltas = (seqs[1:].astype(np.int64) - seqs[:-1].astype(np.int64)) & 0xFFFF
    out = np.empty(n, dtype=np.int64)
    out[0] = 0
    np.cumsum(deltas, out=out[1:])
    return out


def analyze_seq_integrity(seqs: np.ndarray, expected_div: int) -> dict[str, int]:
    """统计 16 位 FOC 拍号连续性：返回总缺帧数、异常跳变次数与实测中位分频。"""
    if len(seqs) < 2:
        return {"dropped_frames": 0, "gap_events": 0, "median_step_ticks": expected_div}
    deltas = (seqs[1:].astype(np.int64) - seqs[:-1].astype(np.int64)) & 0xFFFF
    step = max(1, int(expected_div))
    bad = deltas != step
    gap_events = int(np.sum(bad))
    dropped_frames = 0
    if gap_events > 0:
        for d in deltas[bad]:
            if d > step:
                dropped_frames += int(round(d / step)) - 1
    return {
        "dropped_frames": dropped_frames,
        "gap_events": gap_events,
        "median_step_ticks": int(np.median(deltas)),
    }


def decode_bin32_buffer(
    raw_bytes: bytes | bytearray,
    schema: TelemSchema,
    fs_foc_hz: float,
    expected_div: int = 1,
) -> tuple[dict[str, np.ndarray], dict[str, int]]:
    """向量化解码连续 32 B 已校验二进制帧流，返回物理量字典与丢帧统计。"""
    dt = build_bin32_dtype(schema)
    n_frames = len(raw_bytes) // BIN_FRAME_BYTES
    if n_frames == 0:
        empty: dict[str, np.ndarray] = {
            "seq": np.empty(0, dtype=np.uint16),
            "foc_tick": np.empty(0, dtype=np.int64),
            "t_foc_s": np.empty(0, dtype=np.float64),
            "main_state": np.empty(0, dtype=np.uint8),
            "hall_raw": np.empty(0, dtype=np.uint8),
            "new_edge": np.empty(0, dtype=np.uint8),
            "spd_valid": np.empty(0, dtype=np.uint8),
        }
        for f in schema.fields:
            empty[f.col_name] = np.empty(0, dtype=np.float64)
        return empty, {"dropped_frames": 0, "gap_events": 0, "median_step_ticks": expected_div}

    arr = np.frombuffer(raw_bytes, dtype=dt, count=n_frames)
    seqs = arr["seq"].copy()
    foc_tick = unwrap_seq_ticks(seqs)
    t_foc_s = foc_tick.astype(np.float64) / float(fs_foc_hz)
    flags = arr["flags"]
    cols: dict[str, np.ndarray] = {
        "seq": seqs,
        "foc_tick": foc_tick,
        "t_foc_s": t_foc_s,
        "main_state": (flags & 0x07).astype(np.uint8),
        "hall_raw": ((flags >> 3) & 0x07).astype(np.uint8),
        "new_edge": ((flags >> 6) & 0x01).astype(np.uint8),
        "spd_valid": ((flags >> 7) & 0x01).astype(np.uint8),
    }
    for f in schema.fields:
        cols[f.col_name] = f.convert_array(arr[f.name])
    stats = analyze_seq_integrity(seqs, expected_div)
    return cols, stats


def decode_bin32_single(frame: bytes | bytearray | memoryview, schema: TelemSchema) -> tuple[int, int, tuple[float, ...]]:
    """解码单帧 32 B 二进制数据（用于实时状态回显与软件护栏）。"""
    seq = frame[2] | (frame[3] << 8)
    flags = frame[5]
    raw_vals = struct.unpack_from(schema.payload_fmt, frame, 6)
    phys_vals = tuple(f.convert_scalar(float(v)) for f, v in zip(schema.fields, raw_vals))
    return seq, flags, phys_vals


def _unpack_justfloat(buf: bytearray, offset: int) -> tuple[float, float, float, float] | None:
    vals = struct.unpack_from("<4f", buf, offset)
    for v in vals:
        if not math.isfinite(v) or abs(v) > _INT32_FLOAT_BOUND:
            return None
    return vals


class TelemStreamReceiver:
    """USB-CDC 后台只读接收线程：同时支持 VOFA+ JustFloat (20 B) 与 32 B 定点二进制帧。"""

    def __init__(self, device: str, baudrate: int) -> None:
        self.device = device
        self.baudrate = baudrate
        self._ser: Any = None
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._raw_buf = bytearray()
        self._schema: TelemSchema = TELEM_SCHEMAS[16]
        self._recording = False
        self._rec_t0 = 0.0
        self._rec_phase = "idle"
        # JustFloat 录波缓冲: list[(rx_t, phase, v0, v1, v2, v3)]
        self._jf_samples: list[tuple[float, str, float, float, float, float]] = []
        # Binary 32 B 录波缓冲: 原始紧凑字节 + 同步阶段标记
        self._bin_frames = bytearray()
        self._bin_rx_ts: list[float] = []
        self._bin_phases: list[str] = []
        self._latest_phys: tuple[float, dict[str, float]] | None = None
        self.total_frames = 0
        self.resync_bytes = 0
        self.bad_crc_frames = 0
        self.had_io_error = False
        self.last_error = ""

    def set_schema(self, schema: TelemSchema) -> None:
        with self._lock:
            self._schema = schema
            self._raw_buf.clear()
            self._latest_phys = None

    def open(self) -> tuple[bool, str]:
        import _transport as tr

        try:
            ser = tr.open_byte_stream(self.device, baudrate=self.baudrate, timeout=0.02)
            time.sleep(0.05 if tr.is_rtt_endpoint(self.device) else 0.10)
            ser.reset_input_buffer()
        except Exception as exc:
            return False, str(exc)

        with self._lock:
            self._ser = ser
            self._raw_buf.clear()
            self.had_io_error = False
            self.last_error = ""
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._reader_loop, name="usb-telem-rx", daemon=True)
        self._thread.start()
        return True, ""

    def close(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=0.5)
            self._thread = None
        ser = self._ser
        self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def flush_rx(self) -> None:
        ser = self._ser
        if ser is not None:
            try:
                ser.reset_input_buffer()
            except Exception:
                pass
        with self._lock:
            self._raw_buf.clear()

    def start_recording(self, phase: str) -> tuple[float, int, int]:
        now = time.monotonic()
        with self._lock:
            self._jf_samples = []
            self._bin_frames = bytearray()
            self._bin_rx_ts = []
            self._bin_phases = []
            self._rec_t0 = now
            self._rec_phase = phase
            self._recording = True
            resync0 = self.resync_bytes
            bad_crc0 = self.bad_crc_frames
        return now, resync0, bad_crc0

    def set_phase(self, phase: str) -> tuple[int, float]:
        now = time.monotonic()
        with self._lock:
            self._rec_phase = phase
            cnt = len(self._bin_rx_ts) if self._schema.is_binary else len(self._jf_samples)
            return cnt, now - self._rec_t0

    def stop_recording(self, resync0: int, bad_crc0: int) -> dict[str, Any]:
        with self._lock:
            self._recording = False
            is_bin = self._schema.is_binary
            jf_samples = self._jf_samples
            bin_frames = bytes(self._bin_frames)
            bin_rx_ts = self._bin_rx_ts
            bin_phases = self._bin_phases
            self._jf_samples = []
            self._bin_frames = bytearray()
            self._bin_rx_ts = []
            self._bin_phases = []
            resync_delta = self.resync_bytes - resync0
            bad_crc_delta = self.bad_crc_frames - bad_crc0
        return {
            "is_binary": is_bin,
            "jf_samples": jf_samples,
            "bin_frames": bin_frames,
            "bin_rx_ts": bin_rx_ts,
            "bin_phases": bin_phases,
            "resync_bytes": resync_delta,
            "bad_crc_frames": bad_crc_delta,
        }

    def latest_phys(self) -> tuple[float, dict[str, float]] | None:
        with self._lock:
            return self._latest_phys

    def frame_counter(self) -> int:
        with self._lock:
            return self.total_frames

    def recorded_count(self) -> int:
        with self._lock:
            return len(self._bin_rx_ts) if self._schema.is_binary else len(self._jf_samples)

    def feed_bytes_for_test(self, chunk: bytes, rx_ts: float = 0.0) -> None:
        """离线单测入口：直接注入原始字节分片。"""
        self._feed_chunk(chunk, rx_ts)

    def _feed_chunk_justfloat(self, buf: bytearray, rx_ts: float, schema: TelemSchema) -> None:
        frames_out: list[tuple[float, float, float, float]] = []
        drop_total = 0
        while len(buf) >= JUSTFLOAT_FRAME_BYTES:
            if buf[16:20] == JUSTFLOAT_TAIL:
                vals = _unpack_justfloat(buf, 0)
                if vals is not None:
                    del buf[:JUSTFLOAT_FRAME_BYTES]
                    frames_out.append(vals)
                    continue

            jf_pos = buf.find(JUSTFLOAT_TAIL)
            if jf_pos < 0:
                if len(buf) > _RAW_BUF_MAX_BYTES:
                    drop = len(buf) - (JUSTFLOAT_FRAME_BYTES - 1)
                    del buf[:drop]
                    drop_total += drop
                break

            if jf_pos >= 16:
                vals = _unpack_justfloat(buf, jf_pos - 16)
                if vals is not None:
                    drop = jf_pos - 16
                    del buf[: jf_pos + 4]
                    drop_total += drop
                    frames_out.append(vals)
                    continue

            drop = jf_pos + 4
            del buf[:drop]
            drop_total += drop

        if not frames_out and drop_total == 0:
            return

        with self._lock:
            self.resync_bytes += drop_total
            if frames_out:
                self.total_frames += len(frames_out)
                last_vals = frames_out[-1]
                self._latest_phys = (
                    rx_ts,
                    {f.name: f.convert_scalar(v) for f, v in zip(schema.fields, last_vals)},
                )
                if self._recording:
                    rel_t = rx_ts - self._rec_t0
                    ph = self._rec_phase
                    self._jf_samples.extend((rel_t, ph, v[0], v[1], v[2], v[3]) for v in frames_out)

    def _feed_chunk_bin32(self, buf: bytearray, rx_ts: float, schema: TelemSchema) -> None:
        expected_id = schema.group_id
        accepted = bytearray()
        accepted_cnt = 0
        last_frame: bytes | None = None
        drop_total = 0
        bad_crc = 0

        idx = 0
        n = len(buf)
        while n - idx >= BIN_FRAME_BYTES:
            if buf[idx] == 0xAA and buf[idx + 1] == 0x55:
                sid = buf[idx + 4]
                if sid == BIN_SCHEMA_CHAN_ID:
                    crc_rx = buf[idx + 30] | (buf[idx + 31] << 8)
                    if crc16_modbus(buf[idx : idx + BIN_BODY_BYTES]) == crc_rx:
                        idx += BIN_FRAME_BYTES
                        continue
                if sid == expected_id:
                    crc_rx = buf[idx + 30] | (buf[idx + 31] << 8)
                    if crc16_modbus(buf[idx : idx + BIN_BODY_BYTES]) == crc_rx:
                        frame_b = bytes(buf[idx : idx + BIN_FRAME_BYTES])
                        accepted.extend(frame_b)
                        last_frame = frame_b
                        accepted_cnt += 1
                        idx += BIN_FRAME_BYTES
                        continue
                    bad_crc += 1
                idx += 1
                drop_total += 1
                continue

            nxt = buf.find(BIN_SYNC, idx + 1)
            if nxt < 0:
                keep = 1 if buf[-1] == 0xAA else 0
                drop_total += (n - idx) - keep
                idx = n - keep
                break
            drop_total += nxt - idx
            idx = nxt

        if idx > 0:
            del buf[:idx]
        if len(buf) > _RAW_BUF_MAX_BYTES:
            excess = len(buf) - (BIN_FRAME_BYTES - 1)
            del buf[:excess]
            drop_total += excess

        if accepted_cnt == 0 and drop_total == 0 and bad_crc == 0:
            return

        latest_dict: dict[str, float] | None = None
        if last_frame is not None:
            _seq, _flags, phys = decode_bin32_single(last_frame, schema)
            latest_dict = {f.name: v for f, v in zip(schema.fields, phys)}

        with self._lock:
            self.resync_bytes += drop_total
            self.bad_crc_frames += bad_crc
            if accepted_cnt > 0:
                self.total_frames += accepted_cnt
                if latest_dict is not None:
                    self._latest_phys = (rx_ts, latest_dict)
                if self._recording:
                    rel_t = rx_ts - self._rec_t0
                    ph = self._rec_phase
                    self._bin_frames.extend(accepted)
                    self._bin_rx_ts.extend([rel_t] * accepted_cnt)
                    self._bin_phases.extend([ph] * accepted_cnt)

    def _feed_chunk(self, chunk: bytes, rx_ts: float) -> None:
        with self._lock:
            schema = self._schema
        buf = self._raw_buf
        buf.extend(chunk)
        if schema.is_binary:
            self._feed_chunk_bin32(buf, rx_ts, schema)
        else:
            self._feed_chunk_justfloat(buf, rx_ts, schema)

    def _reader_loop(self) -> None:
        while not self._stop_evt.is_set():
            ser = self._ser
            if ser is None:
                break
            try:
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                chunk = ser.read(max(waiting, 1024))
            except Exception as exc:
                with self._lock:
                    self.had_io_error = True
                    self.last_error = str(exc)
                break
            if chunk:
                self._feed_chunk(chunk, time.monotonic())


def pack_bin32_frame(schema_id: int, seq: int, flags: int, values: tuple[Any, ...]) -> bytes:
    """按指定 32 B Schema 打包一帧含 CRC16 的二进制测试帧（用于离线自检与仿真回放）。"""
    schema = TELEM_SCHEMAS[schema_id]
    assert schema.is_binary
    hdr = struct.pack("<2BH2B", 0xAA, 0x55, seq & 0xFFFF, schema_id & 0xFF, flags & 0xFF)
    payload = struct.pack(schema.payload_fmt, *values)
    body = hdr + payload
    assert len(body) == BIN_BODY_BYTES
    crc = crc16_modbus(body)
    return body + struct.pack("<H", crc)


def self_test() -> str:
    """离线协议自检：校验 CRC16、全部 3 套 32 B Schema 编解码、假同步头抗扰、丢帧定位与回绕。"""
    assert crc16_modbus(b"123456789") == 0x4B37

    # 1. Verify dtype sizes and round-trip across all 3 binary schemas
    for sid in (16, 17, 18):
        dt = build_bin32_dtype(TELEM_SCHEMAS[sid])
        assert dt.itemsize == BIN_FRAME_BYTES

    # 2. Construct ADRC_FULL stream with seq wraparound (65534, 65535, 0, 2 -> 1 drop!),
    #    garbage prefix, embedded 0xAA55 inside payload, and 1 corrupted CRC frame
    rx = TelemStreamReceiver("/dev/null", 115200)
    rx.set_schema(TELEM_SCHEMAS[16])
    _, r0, c0 = rx.start_recording("test")

    f_vals = (
        int(round(1.00 * Q14_SCALE)),    # spd_ref (exact +1.0 PU)
        int(round(1.15 * Q14_SCALE)),    # spd_meas (> +1.0 PU overshoot preserved!)
        int(round(1.01 * Q14_SCALE)),    # spd_corr (SGSC calibrated speed)
        int(round(-1.12 * Q14_SCALE)),   # spd_obs (< -1.0 PU overshoot preserved!)
        int(round(-0.005 * Q14_SCALE)),  # spd_dist_obs
        int(round(0.02 * Q14_SCALE)),    # iq_ref
        int(round(0.018 * Q14_SCALE)),   # iq_sync (u_c)
        int(round(0.019 * Q14_SCALE)),   # iq_fbk
        int(round(0.001 * Q14_SCALE)),   # id_fbk
        int(round(0.25 * Q14_SCALE)),    # uq_ref
        int(round(-0.02 * Q14_SCALE)),   # ud_ref
        0x55AA,                          # elec_angle -> bytes AA 55 embedded in payload!
    )
    f0 = pack_bin32_frame(16, 65534, (5 | (4 << 3) | 0x40 | 0x80), f_vals)
    f1 = pack_bin32_frame(16, 65535, (5 | (6 << 3) | 0x80), f_vals)
    f_bad = bytearray(pack_bin32_frame(16, 0, (5 | (2 << 3) | 0x80), f_vals))
    f_bad[10] ^= 0x01  # corrupt 1 bit -> CRC must reject
    f2 = pack_bin32_frame(16, 0, (5 | (2 << 3) | 0x80), f_vals)
    f3 = pack_bin32_frame(16, 2, (6 | (3 << 3) | 0x40 | 0x80), f_vals)  # skip seq=1 -> 1 dropped frame!

    stream = b"\x00\xaa\x55\xff\x12" + f0 + f1 + bytes(f_bad) + f2 + f3
    # Feed in awkward small chunks (1, 3, 7, 13, 19 bytes)
    pos = 0
    for step in (1, 3, 7, 13, 19, 5, 11, 23, 29, 100):
        if pos >= len(stream):
            break
        rx.feed_bytes_for_test(stream[pos : pos + step], rx_ts=0.001 * pos)
        pos += step

    rec = rx.stop_recording(r0, c0)
    assert rec["is_binary"] is True
    assert len(rec["bin_frames"]) == 4 * BIN_FRAME_BYTES
    assert rec["bad_crc_frames"] >= 1
    assert rec["resync_bytes"] >= 5 + BIN_FRAME_BYTES

    cols, stats = decode_bin32_buffer(rec["bin_frames"], TELEM_SCHEMAS[16], fs_foc_hz=20000.0, expected_div=1)
    assert list(cols["seq"]) == [65534, 65535, 0, 2]
    assert list(cols["foc_tick"]) == [0, 1, 2, 4]
    assert stats["dropped_frames"] == 1
    assert stats["gap_events"] == 1
    assert list(cols["main_state"]) == [5, 5, 5, 6]
    assert list(cols["hall_raw"]) == [4, 6, 2, 3]
    assert list(cols["new_edge"]) == [1, 0, 0, 1]
    assert list(cols["spd_valid"]) == [1, 1, 1, 1]
    assert abs(cols["spd_ref_PU"][0] - 1.00) < 1e-6
    assert abs(cols["spd_meas_PU"][0] - 1.15) < 2e-4
    assert abs(cols["spd_corr_PU"][0] - 1.01) < 2e-4
    assert abs(cols["spd_obs_PU"][0] - (-1.12)) < 2e-4
    assert abs(cols["elec_angle_deg"][0] - (0x55AA * TICKS_TO_DEG)) < 1e-4

    # 3. Verify Schema 17 (HALL_GEO, mixed u32/u16/i16/u8/i8) and Schema 18 (FOC_INNER)
    g17 = pack_bin32_frame(17, 10, 0xC5, (123456, 4567, 16384, 32768, 9830, 9800, -100, 500, 480, 3, -1))
    cols17, _ = decode_bin32_buffer(g17, TELEM_SCHEMAS[17], fs_foc_hz=20000.0, expected_div=1)
    assert int(cols17["step_period_ticks"][0]) == 123456
    assert int(cols17["step_elapsed_ticks"][0]) == 4567
    assert int(cols17["hall_logical_idx"][0]) == 3
    assert int(cols17["hall_dir_sign"][0]) == -1

    g18 = pack_bin32_frame(18, 20, 0x85, (1000, -500, -500, 0, 10, 800, 790, -100, 4000, 1200, 1800, 2400))
    cols18, _ = decode_bin32_buffer(g18, TELEM_SCHEMAS[18], fs_foc_hz=20000.0, expected_div=1)
    assert int(cols18["pwm_c_ticks"][0]) == 2400

    # 4. Verify DATA (BIN32 schema=0xFE) & LOG (ASCII) channel identity handshake parsing
    cid_body = struct.pack("<2sHBB6I", BIN_SYNC, 7, BIN_SCHEMA_CHAN_ID, CHAN_ROLE_DATA, SYS_MAGIC_VAL, 0x00010000, 0x44454D4F, 0x00010000, 0x1234ABCD, 0x000000FF)
    cid_frame = cid_body + struct.pack("<H", crc16_modbus(cid_body))
    ci_bin = parse_chan_id_bin32(b"\x01\x02" + cid_frame)
    assert ci_bin is not None and ci_bin.role == CHAN_ROLE_DATA and ci_bin.board_tag == "DEMO" and ci_bin.uid32 == 0x1234ABCD and ci_bin.fw_ver_str == "v1.0.0"
    ci_log = parse_chan_id_ascii(b"boot...\r\n[I][ID] PMSM3 CH=LOG TAG=DEMO VER=1.0.0 UID=1234ABCD\r\n")
    assert ci_log is not None and ci_log.role == CHAN_ROLE_LOG and ci_log.board_tag == "DEMO" and ci_log.uid32 == 0x1234ABCD

    # 5. Verify sensor/regulator-adaptive standard schema resolution (Group 1 / 6 / 16)
    s6_abz = resolve_telem_schema(6, sensor_type=4, has_adrc=False)
    assert s6_abz is not None and s6_abz.code == "abz" and [f.name for f in s6_abz.fields] == ["raw_count", "pos_in_rev", "elec_angle", "mech_angle"]
    s6_hall = resolve_telem_schema(6, sensor_type=1, has_adrc=True)
    assert s6_hall is not None and s6_hall.code == "hall" and s6_hall.fields[0].name == "raw_sector"
    s16_ctrl = resolve_telem_schema(16, sensor_type=4, has_adrc=False)
    assert (
        s16_ctrl is not None
        and s16_ctrl.code == "bin_ctrl"
        and s16_ctrl.payload_fmt == "<11hH"
        and s16_ctrl.fields[2].name == "spd_corr"
        and s16_ctrl.fields[3].name == "spd_filt"
    )
    assert build_bin32_dtype(s16_ctrl).itemsize == BIN_FRAME_BYTES

    return "TELEM_PROTO_SELF_TEST_PASS (CRC16 + 3x32B Schema + 传感/架构自适配 + 通道身份帧0xFE + 假同步抗扰 + seq回绕丢帧)"


if __name__ == "__main__":
    print(self_test())
