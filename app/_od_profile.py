#!/usr/bin/env python3
"""
PMSM SDK V3 — 外部对象字典描述文件 (PMSM-EDS JSON) 校验、哈希与匹配引擎

设计职责:
1. 解析并严格校验目标工程的外部业务字典描述文件 (`Config/od_profile.json`):
   - 阻断所有落入 SDK 固定核心区 (`0x0000..0x0018`, `0x0100..0x011E`, `0xFE00..0xFFFF`) 的地址;
   - 阻断奇数地址、越界地址、重复地址、重复名称、非法类型/权限、非法域归属与非法枚举引用。
2. 计算确定性 32 位 FNV-1a 结构指纹 `schema_hash` (对应固件 `0xFE22 OD_SCHEMA_HASH`):
   - 仅哈希 `(addr, dtype, access, stop_only, nvm)` 契约元组，修改中文说明/单位不触发误报;
   - 改动任意地址、类型、读写权限或停机/NVM 属性时立即变值，防固件与 JSON 漂移。
3. 结合 `0xFE00 SysIdentity` 评估可选条件谓词 (`when` / `writable_when`)，生成运行时生效条目。
4. 提供 `BOARD_TAG` 自动检索（内置 SDK 评估板目录 + 用户访达历史记忆）与 `app_od_schema.h` 头文件生成/核对工具。
"""

from __future__ import annotations

import json
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

_APP_DIR = str(Path(__file__).resolve().parent)
if _APP_DIR not in sys.path:
    sys.path.insert(0, _APP_DIR)

import _modbus_core as _mc  # noqa: E402
import _telem_proto as _tp  # noqa: E402

# ============================================================
# SDK 固定核心保留区间与契约常量（任何外部 JSON 均不得越界占用）
# ============================================================
SCHEMA_VERSION_SUPPORTED = 1

FIXED_RESERVED_RANGES: tuple[tuple[int, int, str], ...] = (
    (0x0000, 0x0018, "SDK 固定核心域 0 (通用物理遥测 0x0000..0x0018)"),
    (0x0100, 0x011E, "SDK 固定核心域 1 (通用控制与维护命令 0x0100..0x011E)"),
    (0xFE00, 0xFFFF, "SDK 固定高位系统自描述区与协议锁 (0xFE00..0xFFFF)"),
)

FIXED_CORE_NAMES: frozenset[str] = frozenset({
    # 域 0 核心 (0x0000..0x0018)
    "FAULT_CODE", "MAIN_STATE", "SPD_OBS", "SPD_FBK", "IQ_FBK", "ID_FBK",
    "VBUS_FBK", "ELEC_ANGLE", "MECH_ANGLE", "QUIESCENT", "CAPS",
    "STATUS_FLAGS", "TEMP_DC", "POS_FBK",
    # 域 1 核心 (0x0100..0x011E)
    "RUN_CMD", "FAULT_CLR", "CTRL_MODE", "TELEM_GROUP", "SPD_TARGET",
    "POS_TARGET", "ID_SHADOW", "IQ_SHADOW", "UD_SHADOW",
    "UQ_SHADOW", "SYNC_TOKEN", "VF_STEP", "STOP_MODE", "TELEM_DIV", "SYS_CMD",
    # 高位系统自描述区 (0xFE00..0xFE24) + 扩展/快照/外环拓扑区 (0xFE26..0xFE40) + 协议锁 (0xFF00)
    "SYS_MAGIC", "SYS_PROTO_VER", "SYS_BOARD_TAG", "SYS_FW_VER", "SYS_UID32",
    "SYS_CHAN_CAPS", "SYS_MOTOR_CAPS", "SYS_SENSOR_TYPE", "SYS_SENSOR_MASK",
    "SYS_FOC_FREQ_HZ", "SYS_POLE_PAIRS", "SYS_SPD_BASE_RPM", "SYS_SPD_MIN_PU",
    "SYS_SPD_MAX_PU", "SYS_REG_TYPES", "OD_EPOCH", "NVM_STATE",
    "OD_SCHEMA_HASH", "SYS_CORE_VER",
    "SYS_VBASE_MV", "SYS_IBASE_MA", "SYS_PWM_SCALE", "SYS_EXT_PROFILE_ID", "SYS_EXT_CAP_MASK",
    "FAULT_SNAP_META", "FAULT_SNAP_FIRST", "FAULT_SNAP_SPD", "FAULT_SNAP_SREF",
    "FAULT_SNAP_IQ", "FAULT_SNAP_IQREF", "FAULT_SNAP_VBUS", "FAULT_SNAP_AUX",
    "SYS_FAULT_META", "SYS_FAULT_FIRST", "SYS_FAULT_SPD_FBK", "SYS_FAULT_SPD_REF",
    "SYS_FAULT_IQ_FBK", "SYS_FAULT_IQ_REF", "SYS_FAULT_VBUS", "SYS_FAULT_AUX",
    "SYS_OUTER_FREQ_HZ", "LOCK_CTRL",
})

VALID_DTYPES: frozenset[str] = frozenset({
    "U32", "S32", "Q16", "BOOL", "HEX32", "ANGLE", "ENUM", "HALLSEQ", "TEMP_DC",
})

VALID_ACCESS: frozenset[str] = frozenset({"RO", "RW", "WO"})

# 单一协议真源：复用 _modbus_core 的传感器与调节器名称映射，消除漂移
SENSOR_ID_TO_NAME: dict[int, str] = _mc.SENSOR_TYPE_NAMES
REG_ID_TO_NAME: dict[int, str] = _mc.REG_TYPE_NAMES

_IDENT_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_]{0,31}$")
_BOARD_TAG_RE = re.compile(r"^[\x21-\x7E]{4}$")
_SEMVER_RE = re.compile(r"^\d+\.\d+\.\d+$")


# ============================================================
# 数据结构
# ============================================================
class OdProfileError(ValueError):
    """外部 OD 描述文件格式或安全规则校验失败异常。"""


@dataclass(frozen=True)
class OdZoneDef:
    zone_id: int
    name: str
    addr_min: int | None = None
    addr_max: int | None = None


@dataclass(frozen=True)
class OdObjectDef:
    addr: int
    zone: int
    name: str
    dtype: str
    access: str
    stop_only: bool
    nvm: bool
    desc: str
    unit: str = ""
    enum_name: str | None = None
    val_range: tuple[float, float] | None = None
    max_step: float | None = None
    role: str | None = None
    when: dict[str, list[str]] | None = None
    writable_when: dict[str, list[str]] | None = None
    nvm_when: dict[str, list[str]] | None = None

    @property
    def readable(self) -> bool:
        return self.access in ("RO", "RW")

    @property
    def writable(self) -> bool:
        return self.access in ("RW", "WO")


@dataclass(frozen=True)
class EvaluatedOdObject:
    """结合板卡 0xFE00 身份评估后的运行时对象条目（供 UI / CLI / Bench 直接消费）。"""
    obj: OdObjectDef
    zone_name: str
    active: bool
    readable: bool
    writable: bool
    stop_only: bool
    nvm: bool
    enum_map: dict[int, str] = field(default_factory=dict)

    @property
    def addr(self) -> int:
        return self.obj.addr

    @property
    def zone(self) -> int:
        return self.obj.zone

    @property
    def name(self) -> str:
        return self.obj.name

    @property
    def dtype(self) -> str:
        return self.obj.dtype

    @property
    def access(self) -> str:
        if self.readable and self.writable:
            return "RW"
        if self.writable:
            return "WO"
        return "RO"

    @property
    def desc(self) -> str:
        parts = [self.obj.desc] if self.obj.desc else []
        if self.obj.unit and self.obj.unit not in self.obj.desc:
            parts.append(f"[{self.obj.unit}]")
        if self.obj.val_range is not None:
            lo, hi = self.obj.val_range
            lo_s = str(int(lo)) if float(lo).is_integer() else f"{lo:g}"
            hi_s = str(int(hi)) if float(hi).is_integer() else f"{hi:g}"
            rng_s = f"[{lo_s}, {hi_s}]"
            if rng_s not in self.obj.desc:
                parts.append(rng_s)
        if self.obj.max_step is not None:
            st = self.obj.max_step
            st_s = str(int(st)) if float(st).is_integer() else f"{st:g}"
            parts.append(f"步长≤{st_s}")
        return " ".join(parts)

    @property
    def role(self) -> str | None:
        return self.obj.role


@dataclass(frozen=True)
class OdTelemCustomDef:
    """外部描述文件声明的板级自定义遥测组定义（含可选 sensor/spd_reg 条件谓词）。"""
    schema: _tp.TelemSchema
    when: dict[str, list[str]] | None = None


@dataclass(frozen=True)
class ExtensionManifest:
    """声明式固件扩展包清单 (`Config/manifest.json`)。"""
    schema_version: int
    ext_profile_id: str
    board_tag: str
    board_name: str
    description: str
    od_profile_file: str = "od_profile.json"
    telem_groups_file: str | None = None
    experiments: tuple[str, ...] = ()
    source_path: Path | None = None


@dataclass(frozen=True)
class OdProfile:
    schema_version: int
    board_tag: str
    board_name: str
    fw_ver: str
    description: str
    zones: tuple[OdZoneDef, ...]
    enums: dict[str, dict[int, str]]
    objects: tuple[OdObjectDef, ...]
    schema_hash: int
    source_path: Path | None = None
    has_telem_spec: bool = False
    telem_standard_ids: tuple[int, ...] = (1, 2, 3, 4, 5, 16, 17)
    telem_roles: dict[str, int] = field(default_factory=lambda: {"default_scope": 16, "ctrl": 16, "inner": 17})
    telem_custom_defs: tuple[OdTelemCustomDef, ...] = ()
    ext_profile_id: str = ""
    recommended_experiments: tuple[str, ...] = ()
    manifest_path: Path | None = None
    telem_groups_path: Path | None = None

    @property
    def telem_custom_schemas(self) -> dict[int, _tp.TelemSchema]:
        return {d.schema.group_id: d.schema for d in self.telem_custom_defs}

    def evaluate_telem_custom(
        self,
        *,
        sensor_type: int | None = None,
        spd_reg_type: int | None = None,
        pos_reg_type: int | None = None,
    ) -> tuple[_tp.TelemSchema, ...]:
        """根据板卡 0xFE00 身份过滤当前生效的板级自定义遥测组。"""
        out: list[_tp.TelemSchema] = []
        for d in self.telem_custom_defs:
            if _match_pred(d.when, sensor_type=sensor_type, spd_reg_type=spd_reg_type, pos_reg_type=pos_reg_type):
                out.append(d.schema)
        return tuple(out)

    def zone_name(self, zone_id: int) -> str:
        for z in self.zones:
            if z.zone_id == zone_id:
                return z.name
        return f"域{zone_id}"

    def find_by_addr(self, addr: int) -> OdObjectDef | None:
        for o in self.objects:
            if o.addr == addr:
                return o
        return None

    def find_by_name(self, name: str) -> OdObjectDef | None:
        key = name.upper()
        for o in self.objects:
            if o.name.upper() == key:
                return o
        return None

    def find_by_role(self, role: str) -> OdObjectDef | None:
        for o in self.objects:
            if o.role == role:
                return o
        return None

    def evaluate(
        self,
        *,
        sensor_type: int | None = None,
        spd_reg_type: int | None = None,
        pos_reg_type: int | None = None,
    ) -> list[EvaluatedOdObject]:
        """根据板卡 0xFE00 身份评估每个业务对象的激活态与实际读写权限。"""
        out: list[EvaluatedOdObject] = []
        for o in self.objects:
            active = _match_pred(o.when, sensor_type=sensor_type, spd_reg_type=spd_reg_type, pos_reg_type=pos_reg_type)
            if o.writable_when is not None:
                eff_w = _match_pred(o.writable_when, sensor_type=sensor_type, spd_reg_type=spd_reg_type, pos_reg_type=pos_reg_type)
            else:
                eff_w = o.writable
            if o.nvm_when is not None:
                eff_nvm = _match_pred(o.nvm_when, sensor_type=sensor_type, spd_reg_type=spd_reg_type, pos_reg_type=pos_reg_type)
            else:
                eff_nvm = o.nvm
            eff_stop = o.stop_only if eff_w else False
            emap = dict(self.enums.get(o.enum_name, {})) if o.enum_name else {}
            out.append(EvaluatedOdObject(
                obj=o,
                zone_name=self.zone_name(o.zone),
                active=active,
                readable=o.readable,
                writable=eff_w,
                stop_only=eff_stop,
                nvm=eff_nvm,
                enum_map=emap,
            ))
        return out


# ============================================================
# 内部解析、校验与哈希
# ============================================================
def _parse_addr(raw: Any, ctx: str) -> int:
    if isinstance(raw, bool):
        raise OdProfileError(f"{ctx}: 地址不能为布尔值")
    if isinstance(raw, int):
        val = raw
    elif isinstance(raw, str):
        s = raw.strip()
        try:
            val = int(s, 0)
        except ValueError as e:
            raise OdProfileError(f"{ctx}: 无法解析地址 '{raw}'") from e
    else:
        raise OdProfileError(f"{ctx}: 地址必须为十六进制字符串或整数，收到 {type(raw).__name__}")
    if val < 0 or val > 0xFFFF:
        raise OdProfileError(f"{ctx}: 地址 0x{val:X} 超出 16 位 Modbus 范围 (0x0000..0xFFFF)")
    if (val & 1) != 0:
        raise OdProfileError(f"{ctx}: 地址 0x{val:04X} 非偶数对齐（SDK 统一 32 位双字偶数步进）")
    return val


def _check_not_in_fixed(addr: int, ctx: str) -> None:
    for lo, hi, desc in FIXED_RESERVED_RANGES:
        if lo <= addr <= hi:
            raise OdProfileError(f"{ctx}: 地址 0x{addr:04X} 落入保留区间 {desc}，禁止在业务描述文件中覆写")


def _parse_pred(raw: Any, ctx: str) -> dict[str, list[str]] | None:
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise OdProfileError(f"{ctx}: 条件谓词必须为对象")
    allowed_keys = {"sensor", "spd_reg", "pos_reg"}
    valid_vals = {
        "sensor": set(SENSOR_ID_TO_NAME.values()),
        "spd_reg": set(REG_ID_TO_NAME.values()),
        "pos_reg": set(REG_ID_TO_NAME.values()),
    }
    res: dict[str, list[str]] = {}
    for k, v in raw.items():
        if k not in allowed_keys:
            raise OdProfileError(f"{ctx}: 不支持的条件键 '{k}'（仅支持 {sorted(allowed_keys)}）")
        if not isinstance(v, list) or not v:
            raise OdProfileError(f"{ctx}.{k}: 必须为非空字符串列表")
        norm: list[str] = []
        for item in v:
            if not isinstance(item, str) or item.upper() not in valid_vals[k]:
                raise OdProfileError(f"{ctx}.{k}: 非法值 '{item}'（允许 {sorted(valid_vals[k])}）")
            norm.append(item.upper())
        res[k] = norm
    return res


def _match_pred(
    pred: dict[str, list[str]] | None,
    *,
    sensor_type: int | None,
    spd_reg_type: int | None,
    pos_reg_type: int | None,
) -> bool:
    if not pred:
        return True
    if "sensor" in pred and sensor_type is not None:
        s_name = SENSOR_ID_TO_NAME.get(sensor_type, "")
        if s_name not in pred["sensor"]:
            return False
    if "spd_reg" in pred and spd_reg_type is not None:
        r_name = REG_ID_TO_NAME.get(spd_reg_type, "")
        if r_name not in pred["spd_reg"]:
            return False
    if "pos_reg" in pred and pos_reg_type is not None:
        r_name = REG_ID_TO_NAME.get(pos_reg_type, "")
        if r_name not in pred["pos_reg"]:
            return False
    return True


def _parse_telem_groups(
    raw: Any,
) -> tuple[bool, tuple[int, ...], dict[str, int], tuple[OdTelemCustomDef, ...]]:
    """解析并严格校验可选的顶层 telem_groups 声明节（不参与 0xFE22 字典对象哈希）。"""
    default_std = (1, 2, 3, 4, 5, 16, 17)
    default_roles = {"default_scope": 16, "ctrl": 16, "inner": 17}
    if raw is None:
        return False, default_std, default_roles, ()
    if not isinstance(raw, dict):
        raise OdProfileError("telem_groups 必须为对象")

    # 1. standard: 声明本板支持的标准组子集 (1..5, 16..17)
    raw_std = raw.get("standard")
    if raw_std is None:
        std_ids = default_std
    else:
        if not isinstance(raw_std, list):
            raise OdProfileError("telem_groups.standard 必须为整数列表")
        seen_std: set[int] = set()
        std_list: list[int] = []
        for idx, item in enumerate(raw_std):
            if isinstance(item, bool) or not isinstance(item, int):
                raise OdProfileError(f"telem_groups.standard[{idx}] 必须为整数")
            if item not in _tp.ALL_STD_TELEM_IDS:
                raise OdProfileError(
                    f"telem_groups.standard[{idx}]={item} 不是合法的 SDK 标准遥测组号 (允许 {sorted(_tp.ALL_STD_TELEM_IDS)})"
                )
            if item in seen_std:
                raise OdProfileError(f"telem_groups.standard 包含重复组号 {item}")
            seen_std.add(item)
            std_list.append(item)
        std_ids = tuple(std_list)

    # 2. custom: 声明板级自定义组 (JustFloat: 8..15, BIN32: 32..63)
    raw_custom = raw.get("custom", [])
    if not isinstance(raw_custom, list):
        raise OdProfileError("telem_groups.custom 必须为列表")
    custom_defs: list[OdTelemCustomDef] = []
    seen_custom_ids: set[int] = set()
    seen_codes: set[str] = set()
    for ci, rc in enumerate(raw_custom):
        cctx = f"telem_groups.custom[{ci}]"
        if not isinstance(rc, dict):
            raise OdProfileError(f"{cctx} 必须为对象")
        gid = rc.get("id")
        if isinstance(gid, bool) or not isinstance(gid, int):
            raise OdProfileError(f"{cctx}.id 必须为整数")
        if gid in seen_custom_ids:
            raise OdProfileError(f"{cctx}.id={gid} 重复定义")
        seen_custom_ids.add(gid)

        code = rc.get("code")
        if not isinstance(code, str) or not _IDENT_RE.match(code):
            raise OdProfileError(f"{cctx}.code '{code}' 非法（须为字母开头标识符）")
        if code.lower() in seen_codes:
            raise OdProfileError(f"{cctx}.code '{code}' 重复定义")
        seen_codes.add(code.lower())

        mode = rc.get("mode")
        if not isinstance(mode, str):
            raise OdProfileError(f"{cctx}.mode 必须为字符串 ('justfloat' 或 'bin32')")

        raw_fields = rc.get("fields")
        if not isinstance(raw_fields, list) or not raw_fields:
            raise OdProfileError(f"{cctx}.fields 必须为非空列表")
        f_specs: list[_tp.FieldSpec] = []
        for fi, rf in enumerate(raw_fields):
            fctx = f"{cctx}.fields[{fi}]"
            if not isinstance(rf, dict):
                raise OdProfileError(f"{fctx} 必须为对象")
            fname = rf.get("name")
            if not isinstance(fname, str) or not _IDENT_RE.match(fname):
                raise OdProfileError(f"{fctx}.name '{fname}' 非法")
            funit = str(rf.get("unit", "")).strip()
            fctype = rf.get("ctype")
            fkind = rf.get("kind")
            if not isinstance(fctype, str) or not isinstance(fkind, str):
                raise OdProfileError(f"{fctx} 缺少字符串类型的 ctype 或 kind")
            f_specs.append(_tp.FieldSpec(name=fname, unit=funit, ctype=fctype, kind=fkind))

        live_raw = rc.get("live_fields", [])
        if not isinstance(live_raw, list) or len(live_raw) > 2:
            raise OdProfileError(f"{cctx}.live_fields 必须为长度 <= 2 的字段名列表")

        when_pred = _parse_pred(rc.get("when"), f"{cctx}.when")
        try:
            schema = _tp.build_custom_telem_schema(
                group_id=gid,
                code=code,
                mode=mode,
                fields=tuple(f_specs),
                desc=str(rc.get("desc", "")).strip(),
                label=str(rc.get("label", "")).strip(),
                flags_layout=str(rc.get("flags_layout", "obs_v2")).strip() or "obs_v2",
                spd_field=rc.get("spd_field"),
                iq_field=rc.get("iq_field"),
                live_fields=live_raw,
            )
        except ValueError as e:
            raise OdProfileError(f"{cctx}: {e}") from e
        custom_defs.append(OdTelemCustomDef(schema=schema, when=when_pred))

    # 3. roles: 语义角色到已声明组号的映射 (default_scope / ctrl / inner 等)
    declared_ids = set(std_ids) | seen_custom_ids
    roles: dict[str, int] = {}
    raw_roles = raw.get("roles")
    if raw_roles is not None:
        if not isinstance(raw_roles, dict):
            raise OdProfileError("telem_groups.roles 必须为对象")
        for rkey, rval in raw_roles.items():
            if not isinstance(rkey, str) or not _IDENT_RE.match(rkey):
                raise OdProfileError(f"telem_groups.roles 键名 '{rkey}' 非法")
            if isinstance(rval, bool) or not isinstance(rval, int):
                raise OdProfileError(f"telem_groups.roles['{rkey}'] 必须为整数遥测组号")
            if rval != 0 and rval not in declared_ids:
                raise OdProfileError(
                    f"telem_groups.roles['{rkey}']={rval} 未在 standard 或 custom 中声明"
                )
            roles[rkey] = rval

    return True, std_ids, roles, tuple(custom_defs)


def compute_schema_hash(objects: tuple[OdObjectDef, ...] | list[OdObjectDef]) -> int:
    """
    计算确定性 32 位 FNV-1a 对象字典契约指纹（与固件 0xFE22 OD_SCHEMA_HASH 对齐）。
    仅包含按地址排序后的 (addr, dtype, access, stop_only, nvm)，不含注释/单位文本。
    返回值恒非 0（0 在固件侧保留表示“跳过强哈希校验”）。
    """
    h = 0x811C9DC5
    for o in sorted(objects, key=lambda x: x.addr):
        line = f"{o.addr:04X}|{o.dtype}|{o.access}|{1 if o.stop_only else 0}|{1 if o.nvm else 0}\n"
        for b in line.encode("utf-8"):
            h ^= b
            h = (h * 0x01000193) & 0xFFFFFFFF
    return h if h != 0 else 1


def parse_od_profile_dict(data: dict[str, Any], *, source_path: Path | None = None) -> OdProfile:
    """解析并严格校验 JSON 字典对象，返回只读 OdProfile。"""
    if not isinstance(data, dict):
        raise OdProfileError("描述文件根节点必须为 JSON 对象")

    sv = data.get("schema_version")
    if sv != SCHEMA_VERSION_SUPPORTED:
        raise OdProfileError(f"不支持的 schema_version={sv!r}（当前仅支持 {SCHEMA_VERSION_SUPPORTED}）")

    board_tag = data.get("board_tag")
    if not isinstance(board_tag, str) or not _BOARD_TAG_RE.match(board_tag):
        raise OdProfileError(f"board_tag 必须为 4 位可见 ASCII 字符（如 'DEMO'/'MTR1'），收到 {board_tag!r}")

    board_name = str(data.get("board_name", board_tag)).strip() or board_tag
    fw_ver = str(data.get("fw_ver", "1.0.0")).strip()
    if not _SEMVER_RE.match(fw_ver):
        raise OdProfileError(f"fw_ver 必须为 'MAJOR.MINOR.PATCH' 格式，收到 {fw_ver!r}")
    description = str(data.get("description", "")).strip()

    # 1. 解析并校验自定义域 zones
    raw_zones = data.get("zones")
    if not isinstance(raw_zones, list) or not raw_zones:
        raise OdProfileError("zones 必须为非空列表")
    zones: list[OdZoneDef] = []
    zone_map: dict[int, OdZoneDef] = {}
    for zi, rz in enumerate(raw_zones):
        zctx = f"zones[{zi}]"
        if not isinstance(rz, dict):
            raise OdProfileError(f"{zctx} 必须为对象")
        zid = rz.get("id")
        if isinstance(zid, bool) or not isinstance(zid, int) or zid < 0 or zid > 0xFD:
            raise OdProfileError(f"{zctx}.id 必须为 0..253 的整数")
        if zid in zone_map:
            raise OdProfileError(f"{zctx}.id={zid} 重复定义")
        zname = str(rz.get("name", "")).strip()
        if not zname:
            raise OdProfileError(f"{zctx}.name 不能为空")
        amin: int | None = None
        amax: int | None = None
        if "range" in rz and rz["range"] is not None:
            rr = rz["range"]
            if not isinstance(rr, list) or len(rr) != 2:
                raise OdProfileError(f"{zctx}.range 必须为 [起址, 止址] 二元数组")
            amin = _parse_addr(rr[0], f"{zctx}.range[0]")
            amax = _parse_addr(rr[1], f"{zctx}.range[1]")
            if amin > amax:
                raise OdProfileError(f"{zctx}.range 起址 0x{amin:04X} 大于止址 0x{amax:04X}")
            _check_not_in_fixed(amin, f"{zctx}.range[0]")
            _check_not_in_fixed(amax, f"{zctx}.range[1]")
            # 检查 range 整体不跨越固定保留区
            for lo, hi, fdesc in FIXED_RESERVED_RANGES:
                if amin <= hi and amax >= lo:
                    raise OdProfileError(f"{zctx}.range [0x{amin:04X}..0x{amax:04X}] 与 {fdesc} 重叠")
        zdef = OdZoneDef(zone_id=zid, name=zname, addr_min=amin, addr_max=amax)
        zones.append(zdef)
        zone_map[zid] = zdef

    # 检查有 range 的域之间不重叠
    ranged_zones = [z for z in zones if z.addr_min is not None and z.addr_max is not None]
    for i in range(len(ranged_zones)):
        for j in range(i + 1, len(ranged_zones)):
            za, zb = ranged_zones[i], ranged_zones[j]
            assert za.addr_min is not None and za.addr_max is not None
            assert zb.addr_min is not None and zb.addr_max is not None
            if za.addr_min <= zb.addr_max and za.addr_max >= zb.addr_min:
                raise OdProfileError(
                    f"域 {za.zone_id} [0x{za.addr_min:04X}..0x{za.addr_max:04X}] 与域 {zb.zone_id} "
                    f"[0x{zb.addr_min:04X}..0x{zb.addr_max:04X}] 地址范围重叠"
                )

    # 2. 解析并校验枚举词典 enums
    raw_enums = data.get("enums", {})
    if not isinstance(raw_enums, dict):
        raise OdProfileError("enums 必须为对象")
    enums: dict[str, dict[int, str]] = {}
    for ename, emap_raw in raw_enums.items():
        if not isinstance(ename, str) or not _IDENT_RE.match(ename):
            raise OdProfileError(f"enums 键名 '{ename}' 非法")
        if not isinstance(emap_raw, dict) or not emap_raw:
            raise OdProfileError(f"enums['{ename}'] 必须为非空键值映射")
        emap: dict[int, str] = {}
        for kv, lbl in emap_raw.items():
            try:
                iv = int(str(kv), 0)
            except ValueError as e:
                raise OdProfileError(f"enums['{ename}'] 包含非整数键 '{kv}'") from e
            emap[iv] = str(lbl)
        enums[ename] = emap

    # 3. 解析并校验业务对象表 objects
    raw_objs = data.get("objects")
    if not isinstance(raw_objs, list) or not raw_objs:
        raise OdProfileError("objects 必须为非空列表")
    seen_addrs: set[int] = set()
    seen_names: set[str] = set()
    objects: list[OdObjectDef] = []
    for oi, ro in enumerate(raw_objs):
        octx = f"objects[{oi}]"
        if not isinstance(ro, dict):
            raise OdProfileError(f"{octx} 必须为对象")
        addr = _parse_addr(ro.get("addr"), f"{octx}.addr")
        _check_not_in_fixed(addr, f"{octx}.addr")
        if addr in seen_addrs:
            raise OdProfileError(f"{octx}: 地址 0x{addr:04X} 重复定义")
        seen_addrs.add(addr)

        name = ro.get("name")
        if not isinstance(name, str) or not _IDENT_RE.match(name):
            raise OdProfileError(f"{octx}.name '{name}' 非法（须为字母开头、仅含字母/数字/下划线）")
        uname = name.upper()
        if uname in FIXED_CORE_NAMES:
            raise OdProfileError(f"{octx}.name '{name}' 与 SDK 固定核心寄存器重名")
        if uname in seen_names:
            raise OdProfileError(f"{octx}.name '{name}' 重复定义")
        seen_names.add(uname)

        zid = ro.get("zone")
        if isinstance(zid, bool) or not isinstance(zid, int) or zid not in zone_map:
            raise OdProfileError(f"{octx} ({name}): zone={zid!r} 未在 zones 中声明")
        zdef = zone_map[zid]
        if zdef.addr_min is not None and zdef.addr_max is not None:
            if not (zdef.addr_min <= addr <= zdef.addr_max):
                raise OdProfileError(
                    f"{octx} ({name}): 地址 0x{addr:04X} 超出所属域 {zid} 范围 [0x{zdef.addr_min:04X}..0x{zdef.addr_max:04X}]"
                )

        dtype = ro.get("dtype")
        if not isinstance(dtype, str) or dtype not in VALID_DTYPES:
            raise OdProfileError(f"{octx} ({name}): 非法 dtype={dtype!r}（允许 {sorted(VALID_DTYPES)}）")

        access = ro.get("access")
        if not isinstance(access, str) or access not in VALID_ACCESS:
            raise OdProfileError(f"{octx} ({name}): 非法 access={access!r}（允许 RO/RW/WO）")

        stop_only = bool(ro.get("stop_only", False))
        nvm = bool(ro.get("nvm", False))
        if access == "RO" and (stop_only or nvm) and ro.get("writable_when") is None:
            raise OdProfileError(f"{octx} ({name}): RO 只读对象（无 writable_when）不能同时标记 stop_only 或 nvm")

        enum_name = ro.get("enum")
        if dtype == "ENUM":
            if not isinstance(enum_name, str) or enum_name not in enums:
                raise OdProfileError(f"{octx} ({name}): dtype=ENUM 必须指定已在 enums 中定义的 enum 名称")
        elif enum_name is not None:
            if not isinstance(enum_name, str) or enum_name not in enums:
                raise OdProfileError(f"{octx} ({name}): 引用了未定义的 enum '{enum_name}'")

        val_range: tuple[float, float] | None = None
        if "range" in ro and ro["range"] is not None:
            rr = ro["range"]
            if not isinstance(rr, list) or len(rr) != 2 or not all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in rr):
                raise OdProfileError(f"{octx} ({name}): range 必须为二元数值数组 [min, max]")
            if float(rr[0]) > float(rr[1]):
                raise OdProfileError(f"{octx} ({name}): range 下限大于上限")
            val_range = (float(rr[0]), float(rr[1]))

        max_step: float | None = None
        if "max_step" in ro and ro["max_step"] is not None:
            ms = ro["max_step"]
            if isinstance(ms, bool) or not isinstance(ms, (int, float)) or float(ms) < 0:
                raise OdProfileError(f"{octx} ({name}): max_step 必须为非负数值")
            max_step = float(ms)

        role = ro.get("role")
        if role is not None and (not isinstance(role, str) or not _IDENT_RE.match(role)):
            raise OdProfileError(f"{octx} ({name}): role '{role}' 非法")

        when = _parse_pred(ro.get("when"), f"{octx} ({name}).when")
        writable_when = _parse_pred(ro.get("writable_when"), f"{octx} ({name}).writable_when")
        nvm_when = _parse_pred(ro.get("nvm_when"), f"{octx} ({name}).nvm_when")

        objects.append(OdObjectDef(
            addr=addr,
            zone=zid,
            name=name,
            dtype=dtype,
            access=access,
            stop_only=stop_only,
            nvm=nvm,
            desc=str(ro.get("desc", "")).strip(),
            unit=str(ro.get("unit", "")).strip(),
            enum_name=enum_name,
            val_range=val_range,
            max_step=max_step,
            role=role,
            when=when,
            writable_when=writable_when,
            nvm_when=nvm_when,
        ))

    has_telem_spec, telem_std_ids, telem_roles, telem_custom_defs = _parse_telem_groups(data.get("telem_groups"))

    objs_tuple = tuple(objects)
    shash = compute_schema_hash(objs_tuple)
    return OdProfile(
        schema_version=sv,
        board_tag=board_tag,
        board_name=board_name,
        fw_ver=fw_ver,
        description=description,
        zones=tuple(zones),
        enums=enums,
        objects=objs_tuple,
        schema_hash=shash,
        source_path=source_path,
        has_telem_spec=has_telem_spec,
        telem_standard_ids=telem_std_ids,
        telem_roles=telem_roles,
        telem_custom_defs=telem_custom_defs,
    )


def _load_json_object(p: Path, label: str) -> dict[str, Any]:
    if not p.is_file():
        raise OdProfileError(f"{label}不存在: {p}")
    try:
        raw = json.loads(p.read_text(encoding="utf-8"))
    except json.JSONDecodeError as e:
        raise OdProfileError(f"{label} JSON 语法错误 ({p.name} 第 {e.lineno} 行第 {e.colno} 列): {e.msg}") from e
    except OSError as e:
        raise OdProfileError(f"无法读取{label} {p}: {e}") from e
    if not isinstance(raw, dict):
        raise OdProfileError(f"{label}根节点必须为 JSON 对象 ({p.name})")
    return raw


def parse_extension_manifest_dict(data: dict[str, Any], *, source_path: Path | None = None) -> ExtensionManifest:
    """解析并严格校验固件扩展包清单 (`manifest.json`)。"""
    sv = data.get("schema_version")
    if sv != SCHEMA_VERSION_SUPPORTED:
        raise OdProfileError(f"manifest.json 不支持的 schema_version={sv!r}（当前仅支持 {SCHEMA_VERSION_SUPPORTED}）")

    ext_id = data.get("ext_profile_id")
    if not isinstance(ext_id, str) or not _BOARD_TAG_RE.match(ext_id):
        raise OdProfileError(f"manifest.json ext_profile_id 必须为 4 位可见 ASCII 字符，收到 {ext_id!r}")

    board_tag = data.get("board_tag", ext_id)
    if not isinstance(board_tag, str) or not _BOARD_TAG_RE.match(board_tag):
        raise OdProfileError(f"manifest.json board_tag 必须为 4 位可见 ASCII 字符，收到 {board_tag!r}")

    board_name = str(data.get("board_name", board_tag)).strip() or board_tag
    description = str(data.get("description", "")).strip()

    files_raw = data.get("files", {})
    if not isinstance(files_raw, dict):
        raise OdProfileError("manifest.json files 必须为对象")
    od_file = str(files_raw.get("od_profile", "od_profile.json")).strip()
    if not od_file:
        raise OdProfileError("manifest.json files.od_profile 不能为空")
    tg_raw = files_raw.get("telem_groups")
    tg_file: str | None = None
    if tg_raw is not None:
        if not isinstance(tg_raw, str) or not tg_raw.strip():
            raise OdProfileError("manifest.json files.telem_groups 必须为非空相对路径字符串")
        tg_file = tg_raw.strip()

    exps_raw = data.get("experiments", [])
    if not isinstance(exps_raw, list) or not all(isinstance(x, str) and x.strip() for x in exps_raw):
        raise OdProfileError("manifest.json experiments 必须为非空字符串列表")

    return ExtensionManifest(
        schema_version=sv,
        ext_profile_id=ext_id,
        board_tag=board_tag,
        board_name=board_name,
        description=description,
        od_profile_file=od_file,
        telem_groups_file=tg_file,
        experiments=tuple(x.strip() for x in exps_raw),
        source_path=source_path,
    )


def load_extension_manifest(path: str | Path) -> ExtensionManifest:
    """从磁盘加载并校验 `manifest.json`。"""
    p = Path(path).expanduser().resolve()
    raw = _load_json_object(p, "扩展包清单 manifest.json")
    return parse_extension_manifest_dict(raw, source_path=p)


def load_telem_groups_file(
    path: str | Path,
    *,
    expected_ext_profile_id: str | None = None,
) -> tuple[str, tuple[int, ...], dict[str, int], tuple[OdTelemCustomDef, ...]]:
    """从独立 `telem_groups.json` 加载并严格校验声明式遥测组与角色。"""
    p = Path(path).expanduser().resolve()
    raw = _load_json_object(p, "独立遥测组声明 telem_groups.json")
    sv = raw.get("schema_version")
    if sv != SCHEMA_VERSION_SUPPORTED:
        raise OdProfileError(
            f"telem_groups.json 不支持的 schema_version={sv!r}（当前仅支持 {SCHEMA_VERSION_SUPPORTED}）"
        )
    ext_id = raw.get("ext_profile_id")
    if not isinstance(ext_id, str) or not _BOARD_TAG_RE.match(ext_id):
        raise OdProfileError(f"telem_groups.json ext_profile_id 必须为 4 位可见 ASCII 字符，收到 {ext_id!r}")
    if expected_ext_profile_id and ext_id != expected_ext_profile_id:
        raise OdProfileError(
            f"telem_groups.json ext_profile_id='{ext_id}' 与 manifest/板卡 '{expected_ext_profile_id}' 不一致"
        )
    _, std_ids, roles, custom_defs = _parse_telem_groups(raw)
    return ext_id, std_ids, roles, custom_defs


def _attach_sibling_extension_files(
    prof: OdProfile,
    *,
    manifest: ExtensionManifest | None = None,
    telem_groups_path: Path | None = None,
) -> OdProfile:
    """将同目录 `manifest.json` 与独立 `telem_groups.json` 合并附加到 `OdProfile`（不改变 `schema_hash`）。"""
    eff_ext_id = manifest.ext_profile_id if manifest is not None else prof.ext_profile_id
    eff_exps = manifest.experiments if manifest is not None else prof.recommended_experiments
    eff_man_path = manifest.source_path if manifest is not None else prof.manifest_path
    has_telem = prof.has_telem_spec
    std_ids = prof.telem_standard_ids
    roles = prof.telem_roles
    custom_defs = prof.telem_custom_defs
    eff_tg_path = prof.telem_groups_path

    if manifest is not None and manifest.board_tag != prof.board_tag:
        raise OdProfileError(
            f"manifest.json board_tag='{manifest.board_tag}' 与 {prof.source_path.name if prof.source_path else 'od_profile.json'} "
            f"board_tag='{prof.board_tag}' 不一致"
        )

    if telem_groups_path is not None and telem_groups_path.is_file():
        tg_ext_id, std_ids, roles, custom_defs = load_telem_groups_file(
            telem_groups_path,
            expected_ext_profile_id=(eff_ext_id or None),
        )
        if not eff_ext_id:
            eff_ext_id = tg_ext_id
        has_telem = True
        eff_tg_path = telem_groups_path.resolve()

    return OdProfile(
        schema_version=prof.schema_version,
        board_tag=prof.board_tag,
        board_name=prof.board_name,
        fw_ver=prof.fw_ver,
        description=prof.description,
        zones=prof.zones,
        enums=prof.enums,
        objects=prof.objects,
        schema_hash=prof.schema_hash,
        source_path=prof.source_path,
        has_telem_spec=has_telem,
        telem_standard_ids=std_ids,
        telem_roles=roles,
        telem_custom_defs=custom_defs,
        ext_profile_id=eff_ext_id,
        recommended_experiments=eff_exps,
        manifest_path=eff_man_path,
        telem_groups_path=eff_tg_path,
    )


def load_extension_pack(path_or_dir: str | Path) -> tuple[OdProfile, ExtensionManifest | None]:
    """统一加载声明式固件扩展包（支持传入 `Config/` 目录、`manifest.json` 或 `od_profile.json`）。"""
    p = Path(path_or_dir).expanduser().resolve()
    if p.is_dir():
        man_p = p / "manifest.json"
        if man_p.is_file():
            p = man_p
        else:
            p = p / "od_profile.json"

    if p.name == "manifest.json":
        man = load_extension_manifest(p)
        base_dir = p.parent
        od_p = (base_dir / man.od_profile_file).resolve()
        raw_od = _load_json_object(od_p, "对象字典描述文件 od_profile.json")
        prof = parse_od_profile_dict(raw_od, source_path=od_p)
        tg_p: Path | None = None
        if man.telem_groups_file is not None:
            tg_p = (base_dir / man.telem_groups_file).resolve()
            if not tg_p.is_file():
                raise OdProfileError(f"manifest.json 引用的 telem_groups 文件不存在: {tg_p}")
        return _attach_sibling_extension_files(prof, manifest=man, telem_groups_path=tg_p), man

    raw_od = _load_json_object(p, "对象字典描述文件 od_profile.json")
    prof = parse_od_profile_dict(raw_od, source_path=p)
    base_dir = p.parent
    man_cand = base_dir / "manifest.json"
    man: ExtensionManifest | None = None
    tg_p = base_dir / "telem_groups.json"
    if man_cand.is_file():
        man_try = load_extension_manifest(man_cand)
        if (base_dir / man_try.od_profile_file).resolve() == p:
            man = man_try
            if man.telem_groups_file is not None:
                tg_p = (base_dir / man.telem_groups_file).resolve()
                if not tg_p.is_file():
                    raise OdProfileError(f"manifest.json 引用的 telem_groups 文件不存在: {tg_p}")
            else:
                tg_p = None
    if tg_p is not None and not tg_p.is_file():
        tg_p = None
    return _attach_sibling_extension_files(prof, manifest=man, telem_groups_path=tg_p), man


def load_od_profile(path: str | Path) -> OdProfile:
    """从磁盘 JSON 文件或扩展包目录加载并严格校验 OdProfile（自动联动同目录 manifest.json 与 telem_groups.json）。"""
    prof, _ = load_extension_pack(path)
    return prof


def verify_profile_against_board(
    profile: OdProfile,
    *,
    board_tag_str: str,
    fw_schema_hash: int,
) -> tuple[bool, str, str]:
    """
    校验已加载描述文件与在线板卡 0xFE00 身份是否匹配。
    返回 (allow_load, status_kind, message):
      - status_kind == "ok":            板型与哈希完全一致（允许完整读写）
      - status_kind == "ok_unhashed":   板型一致，固件 0xFE22==0 跳过强哈希校验（允许完整读写）
      - status_kind == "hash_mismatch": 板型一致但哈希不一致（允许载入但建议只读防误写）
      - status_kind == "tag_mismatch":  板型不匹配（强制拒载）
    """
    if profile.board_tag != board_tag_str:
        return (
            False,
            "tag_mismatch",
            f"板型不匹配：当前在线板卡为 '{board_tag_str}'，但所选描述文件面向 '{profile.board_tag}' ({profile.board_name})。已拒绝加载。",
        )
    if fw_schema_hash == 0:
        return (
            True,
            "ok_unhashed",
            f"已匹配板型 {board_tag_str} ({profile.board_name}, 固件未启用强哈希校验, JSON=0x{profile.schema_hash:08X})",
        )
    if (fw_schema_hash & 0xFFFFFFFF) != profile.schema_hash:
        return (
            True,
            "hash_mismatch",
            f"板型 {board_tag_str} 一致，但字典指纹不匹配（固件 0xFE22=0x{fw_schema_hash:08X} ≠ 文件 0x{profile.schema_hash:08X}）。"
            "已切换为只读保护模式，请确认固件与 od_profile.json 版本同步后再写入。",
        )
    return (
        True,
        "ok",
        f"✓ 已匹配 {board_tag_str} ({profile.board_name}, {len(profile.objects)} 项, Hash=0x{profile.schema_hash:08X})",
    )


import _app_paths as ap  # noqa: E402


# ============================================================
# 描述文件自动发现与用户历史记忆
# ============================================================
def _user_registry_path() -> Path:
    return ap.user_config_dir() / "od_profiles.json"


def _load_user_registry() -> dict[str, Any]:
    try:
        p = _user_registry_path()
        if not p.is_file():
            return {"by_tag": {}, "recent": []}
        data = json.loads(p.read_text(encoding="utf-8"))
        if isinstance(data, dict):
            return {
                "by_tag": dict(data.get("by_tag", {})) if isinstance(data.get("by_tag"), dict) else {},
                "recent": list(data.get("recent", [])) if isinstance(data.get("recent"), list) else [],
            }
    except Exception:
        pass
    return {"by_tag": {}, "recent": []}


def remember_profile_path(board_tag: str, path: str | Path) -> None:
    """将用户通过访达选中的描述文件路径按 board_tag 持久化记忆。"""
    p_str = str(Path(path).expanduser().resolve())
    reg = _load_user_registry()
    reg["by_tag"][board_tag] = p_str
    recent = [x for x in reg["recent"] if x != p_str]
    recent.insert(0, p_str)
    reg["recent"] = recent[:12]
    try:
        rp = _user_registry_path()
        rp.parent.mkdir(parents=True, exist_ok=True)
        rp.write_text(json.dumps(reg, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    except OSError:
        pass


def get_builtin_profile_paths() -> list[Path]:
    """扫描用户扩展目录、开发态相邻固件工程以及独立仓库/安装包内置的扩展包与描述文件。"""
    candidates: list[Path] = []
    # 1. 用户自定义放置目录 (~/Documents/PMSM_Workbench/profiles/{*/manifest.json, *.json})
    try:
        user_pdir = ap.user_profiles_dir()
        if user_pdir.is_dir():
            candidates.extend(sorted(user_pdir.glob("*/manifest.json")))
            candidates.extend(sorted(user_pdir.glob("*.json")))
    except OSError:
        pass
    # 2. 源码开发态（位于研究工作区时）：优先发现同工作区 SDK 评估板声明式扩展包与产品工程字典
    ws_root = ap.sibling_workspace_root()
    if ws_root is not None:
        targets_dir = ws_root / "embedded" / "PMSM_SDK_V3" / "Targets"
        if targets_dir.is_dir():
            candidates.extend(sorted(targets_dir.glob("*/Config/manifest.json")))
            candidates.extend(sorted(targets_dir.glob("*/Config/od_profile.json")))
        proj_dir = ws_root / "项目"
        if proj_dir.is_dir():
            candidates.extend(sorted(proj_dir.glob("*/Config/manifest.json")))
            candidates.extend(sorted(proj_dir.glob("*/Config/od_profile.json")))
    # 3. 独立仓库 / 冻结安装包内置扩展包与示例描述文件
    bundled_pdir = ap.bundled_profiles_dir()
    if bundled_pdir is not None:
        candidates.extend(sorted(bundled_pdir.glob("*/manifest.json")))
        candidates.extend(sorted(bundled_pdir.glob("*.json")))
    return candidates


def auto_discover_profile(
    board_tag: str,
    fw_schema_hash: int = 0,
    *,
    ext_profile_id: str = "",
) -> OdProfile | None:
    """
    按优先级自动查找匹配 `ext_profile_id` (`0xFE2C`) 或 `board_tag` (`0xFE04`) 的声明式扩展包/描述文件:
    1. 用户上次为该身份手动选中的路径（优先完全命中哈希）；
    2. 同工作区或内置扩展包 (`Config/manifest.json` + `od_profile.json` + `telem_groups.json`)；
    3. 用户最近历史路径列表。
    """
    reg = _load_user_registry()
    cand_paths: list[Path] = []
    seen: set[str] = set()

    def _add(p: Path) -> None:
        ps = str(p.expanduser().resolve()) if p.exists() else str(p.expanduser())
        if ps not in seen and p.is_file():
            seen.add(ps)
            cand_paths.append(p)

    if ext_profile_id:
        mapped_ext = reg["by_tag"].get(ext_profile_id)
        if isinstance(mapped_ext, str):
            _add(Path(mapped_ext))
    mapped = reg["by_tag"].get(board_tag)
    if isinstance(mapped, str):
        _add(Path(mapped))
    for p in get_builtin_profile_paths():
        _add(p)
    for r in reg["recent"]:
        if isinstance(r, str):
            _add(Path(r))

    loaded: list[OdProfile] = []
    seen_od_paths: set[str] = set()
    for p in cand_paths:
        try:
            prof = load_od_profile(p)
        except OdProfileError:
            continue
        key = str(prof.source_path) if prof.source_path else str(p)
        if key in seen_od_paths:
            continue
        seen_od_paths.add(key)
        loaded.append(prof)

    target_hash = fw_schema_hash & 0xFFFFFFFF

    # 第一优先级：精确匹配固件 0xFE2C 声明的 ext_profile_id
    if ext_profile_id:
        ext_fallback: OdProfile | None = None
        for prof in loaded:
            if prof.ext_profile_id != ext_profile_id:
                continue
            if target_hash == 0 or prof.schema_hash == target_hash:
                return prof
            if ext_fallback is None:
                ext_fallback = prof
        if ext_fallback is not None:
            return ext_fallback

    # 第二优先级：兼容旧固件，按 0xFE04 board_tag 匹配
    tag_fallback: OdProfile | None = None
    for prof in loaded:
        if prof.board_tag != board_tag:
            continue
        if target_hash == 0 or prof.schema_hash == target_hash:
            return prof
        if tag_fallback is None:
            tag_fallback = prof
    return tag_fallback


# ============================================================
# C 头文件指纹生成与 app_dict.h 地址一致性核对
# ============================================================
_REG_DEF_RE = re.compile(r"^\s*#define\s+(APP_DICT_REG_[A-Z0-9_]+)\s+\(?(0x[0-9A-Fa-f]+)[uUlL]*\)?")


def check_profile_against_dict_h(profile: OdProfile, dict_h_path: str | Path) -> list[str]:
    """核对 od_profile.json 中每一项地址是否与 C 头文件 app_dict.h 中的 APP_DICT_REG_* 宏一致。"""
    p = Path(dict_h_path)
    if not p.is_file():
        return [f"找不到头文件: {p}"]
    addr_to_macros: dict[int, list[str]] = {}
    for line in p.read_text(encoding="utf-8").splitlines():
        m = _REG_DEF_RE.match(line)
        if m:
            macro, hex_s = m.group(1), m.group(2)
            addr_to_macros.setdefault(int(hex_s, 16), []).append(macro)

    issues: list[str] = []
    for o in profile.objects:
        if o.addr not in addr_to_macros:
            issues.append(f"JSON 对象 0x{o.addr:04X} ({o.name}) 在 {p.name} 中未找到对应的 APP_DICT_REG_* 宏定义")
    return issues


def emit_schema_header(profile: OdProfile, out_h_path: str | Path) -> Path:
    """由 od_profile.json 生成极简 C 头文件 Config/app_od_schema.h（仅含指纹与条目数常量）。"""
    out = Path(out_h_path)
    src_name = profile.source_path.name if profile.source_path else "od_profile.json"
    guard = re.sub(r"[^A-Z0-9]+", "_", out.name.upper()).strip("_")
    content = (
        f"/**\n"
        f" * @file      {out.name}\n"
        f" * @brief     {profile.board_name} 外部对象字典描述文件 ({src_name}) 自动生成契约指纹\n"
        f" * @note\n"
        f" * - 本文件由 `pmsm_cli.py od-check --emit-schema` 基于 `{src_name}` 自动生成，请勿手工修改哈希值。\n"
        f" * - 固件在 `0xFE22 (KIT_OD_SYS_OD_SCHEMA_HASH)` 导出 `APP_OD_SCHEMA_HASH`，上位机加载 JSON 时自动比对。\n"
        f" ******************************************************************************\n"
        f" */\n\n"
        f"#ifndef {guard}\n"
        f"#define {guard}\n\n"
        f"#define APP_OD_SCHEMA_HASH           (0x{profile.schema_hash:08X}UL) /**< `{src_name}` FNV-1a 32 位业务字典契约指纹 (`0xFE22`) */\n"
        f"#define APP_OD_PROFILE_OBJECT_COUNT  ({len(profile.objects)}U)           /**< `{src_name}` 业务对象条目总数 */\n\n"
        f"#endif /* {guard} */\n"
        f"/* =========================================================\n"
        f" * End of File: {out.name}\n"
        f" * ========================================================= */\n"
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(content, encoding="utf-8")
    return out


# ============================================================
# 离线自检
# ============================================================
def run_self_test() -> None:
    sample_ok = {
        "schema_version": 1,
        "board_tag": "TEST",
        "board_name": "测试板",
        "fw_ver": "1.0.0",
        "zones": [
            {"id": 2, "name": "域2 · 电机", "range": ["0x0200", "0x021E"]},
            {"id": 4, "name": "域4 · 业务", "range": ["0x0400", "0x041E"]},
        ],
        "enums": {
            "WORK_MODE": {"0": "IDLE", "1": "RUN"},
        },
        "objects": [
            {
                "addr": "0x0200", "zone": 2, "name": "LD_PU", "dtype": "Q16",
                "access": "RW", "stop_only": True, "nvm": True, "unit": "PU",
                "range": [0, 10], "desc": "D轴电感",
            },
            {
                "addr": "0x0400", "zone": 4, "name": "WORK_MODE", "dtype": "ENUM",
                "access": "RW", "stop_only": False, "nvm": False, "enum": "WORK_MODE",
                "desc": "工作模式",
            },
        ],
    }
    prof = parse_od_profile_dict(sample_ok)
    assert prof.schema_hash != 0
    # 改中文说明不应改变哈希
    sample_desc = json.loads(json.dumps(sample_ok))
    sample_desc["objects"][0]["desc"] = "修改后的中文说明"
    assert parse_od_profile_dict(sample_desc).schema_hash == prof.schema_hash
    # 改地址必须改变哈希
    sample_addr = json.loads(json.dumps(sample_ok))
    sample_addr["objects"][0]["addr"] = "0x0202"
    assert parse_od_profile_dict(sample_addr).schema_hash != prof.schema_hash

    # 校验负向用例：落入固定域、奇数地址、重复地址、重名
    for bad_mut in (
        lambda d: d["objects"].append({"addr": "0x0004", "zone": 2, "name": "BAD_Z0", "dtype": "U32", "access": "RO"}),
        lambda d: d["objects"].append({"addr": "0x0108", "zone": 2, "name": "BAD_Z1", "dtype": "U32", "access": "RW"}),
        lambda d: d["objects"].append({"addr": "0xFE04", "zone": 2, "name": "BAD_HI", "dtype": "U32", "access": "RO"}),
        lambda d: d["objects"].append({"addr": "0x0201", "zone": 2, "name": "BAD_ODD", "dtype": "U32", "access": "RO"}),
        lambda d: d["objects"].append({"addr": "0x0200", "zone": 2, "name": "BAD_DUP", "dtype": "U32", "access": "RO"}),
        lambda d: d["objects"].append({"addr": "0x0204", "zone": 2, "name": "RUN_CMD", "dtype": "U32", "access": "RO"}),
    ):
        d = json.loads(json.dumps(sample_ok))
        bad_mut(d)
        try:
            parse_od_profile_dict(d)
        except OdProfileError:
            pass
        else:
            raise AssertionError("预期抛出 OdProfileError 但未抛出")

    # 校验板型/哈希匹配防呆
    ok1, k1, _ = verify_profile_against_board(prof, board_tag_str="TEST", fw_schema_hash=prof.schema_hash)
    assert ok1 and k1 == "ok"
    ok2, k2, _ = verify_profile_against_board(prof, board_tag_str="OTHR", fw_schema_hash=prof.schema_hash)
    assert (not ok2) and k2 == "tag_mismatch"
    ok3, k3, _ = verify_profile_against_board(prof, board_tag_str="TEST", fw_schema_hash=prof.schema_hash ^ 1)
    assert ok3 and k3 == "hash_mismatch"

    # 校验声明式 telem_groups 解析、条件过滤与错误拦截（且不改变 objects 契约指纹）
    sample_telem = json.loads(json.dumps(sample_ok))
    sample_telem["telem_groups"] = {
        "standard": [1, 2, 3, 4, 5, 16, 17],
        "roles": {"default_scope": 32, "ctrl": 32, "inner": 17},
        "custom": [
            {
                "id": 8,
                "code": "jf_demo",
                "mode": "justfloat",
                "when": {"sensor": ["HALL"]},
                "fields": [
                    {"name": "a", "unit": "PU", "ctype": "f32", "kind": "q16"},
                    {"name": "b", "unit": "PU", "ctype": "f32", "kind": "q16"},
                    {"name": "c", "unit": "PU", "ctype": "f32", "kind": "q16"},
                    {"name": "d", "unit": "deg", "ctype": "f32", "kind": "angle_deg"},
                ],
            },
            {
                "id": 32,
                "code": "bin_demo",
                "mode": "bin32",
                "flags_layout": "obs_v2",
                "fields": [
                    {"name": f"v{i}", "unit": "PU", "ctype": "i16", "kind": "q14"} for i in range(12)
                ],
            },
        ],
    }
    prof_t = parse_od_profile_dict(sample_telem)
    assert prof_t.schema_hash == prof.schema_hash
    assert prof_t.has_telem_spec and prof_t.telem_roles["ctrl"] == 32
    assert len(prof_t.evaluate_telem_custom(sensor_type=1)) == 2
    assert len(prof_t.evaluate_telem_custom(sensor_type=4)) == 1
    assert _tp.resolve_telem_role("ctrl", profile=prof_t) == 32
    assert _tp.resolve_telem_role("inner", profile=prof_t) == 17

    for bad_t in (
        lambda d: d["telem_groups"].update({"standard": [1, 6]}),
        lambda d: d["telem_groups"]["custom"][0].update({"id": 6}),
        lambda d: d["telem_groups"]["custom"][1].update({"id": 19}),
        lambda d: d["telem_groups"]["custom"][1]["fields"].pop(),
        lambda d: d["telem_groups"]["roles"].update({"ctrl": 33}),
    ):
        dt = json.loads(json.dumps(sample_telem))
        bad_t(dt)
        try:
            parse_od_profile_dict(dt)
        except OdProfileError:
            pass
        else:
            raise AssertionError("预期 telem_groups 校验抛出 OdProfileError 但未抛出")

    # 校验独立声明式扩展包目录 (manifest.json + 无内联遥测的 od_profile.json + 独立 telem_groups.json)
    import struct
    import tempfile

    with tempfile.TemporaryDirectory(prefix="pmsm_ext_pack_") as td:
        pack_dir = Path(td)
        (pack_dir / "od_profile.json").write_text(json.dumps(sample_ok, ensure_ascii=False), encoding="utf-8")
        (pack_dir / "manifest.json").write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "ext_profile_id": "XPK1",
                    "board_tag": "TEST",
                    "board_name": "扩展包测试板",
                    "description": "声明式扩展包离线自检",
                    "files": {
                        "od_profile": "od_profile.json",
                        "telem_groups": "telem_groups.json",
                    },
                    "experiments": ["STD_001"],
                },
                ensure_ascii=False,
            ),
            encoding="utf-8",
        )
        (pack_dir / "telem_groups.json").write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "ext_profile_id": "XPK1",
                    "standard": [1, 3, 16, 17],
                    "roles": {"default_scope": 35, "ctrl": 35, "inner": 17},
                    "custom": [
                        {
                            "id": 9,
                            "code": "jf_ext_demo",
                            "mode": "justfloat",
                            "fields": [
                                {"name": "a", "unit": "PU", "ctype": "f32", "kind": "q16"},
                                {"name": "b", "unit": "PU", "ctype": "f32", "kind": "q16"},
                                {"name": "c", "unit": "deg", "ctype": "f32", "kind": "angle_deg"},
                                {"name": "d", "unit": "ms", "ctype": "f32", "kind": "step_q8_ms"},
                            ],
                        },
                        {
                            "id": 35,
                            "code": "bin_ext_demo",
                            "mode": "bin32",
                            "flags_layout": "obs_v2",
                            "spd_field": "spd_gt",
                            "fields": [
                                {"name": "spd_gt", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "step_p", "unit": "ms", "ctype": "u32", "kind": "step_q8_ms"},
                                {"name": "elec", "unit": "deg", "ctype": "u16", "kind": "angle_deg"},
                                {"name": "f0", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "f1", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "f2", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "f3", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "f4", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "f5", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "f6", "unit": "PU", "ctype": "i16", "kind": "q14"},
                                {"name": "k_shift", "unit": "bits", "ctype": "u8", "kind": "raw"},
                                {"name": "align_st", "unit": "code", "ctype": "u8", "kind": "raw"},
                            ],
                        },
                    ],
                },
                ensure_ascii=False,
            ),
            encoding="utf-8",
        )
        prof_pack, man = load_extension_pack(pack_dir)
        assert man is not None and man.ext_profile_id == "XPK1"
        assert prof_pack.ext_profile_id == "XPK1"
        assert prof_pack.schema_hash == prof.schema_hash
        assert prof_pack.has_telem_spec and prof_pack.telem_roles["default_scope"] == 35
        sc35 = _tp.resolve_telem_schema(35, profile=prof_pack)
        assert sc35 is not None and sc35.is_binary and sc35.code == "bin_ext_demo"
        # 动态解码自定义 BIN32 组 35（零硬编码）
        body = (
            b"\xaa\x55"
            + struct.pack("<HBB", 12, 35, 0xD5)
            + struct.pack(sc35.payload_fmt, 8192, 2560, 16384, 0, 0, 0, 0, 0, 0, 0, 8, 2)
        )
        crc = _tp.crc16_modbus(body)
        raw_frame = body + struct.pack("<H", crc)
        cols, stats = _tp.decode_bin32_buffer(raw_frame, sc35, fs_foc_hz=20000.0)
        assert stats["dropped_frames"] == 0
        assert abs(float(cols["spd_gt_PU"][0]) - 0.5) < 1e-4
        assert abs(float(cols["elec_deg"][0]) - 90.0) < 1e-3
        assert int(cols["k_shift_bits"][0]) == 8 and int(cols["align_st_code"][0]) == 2

        # 校验负例：telem_groups.json ext_profile_id 与 manifest 不一致必须拦截
        bad_tg = json.loads((pack_dir / "telem_groups.json").read_text(encoding="utf-8"))
        bad_tg["ext_profile_id"] = "BAD1"
        (pack_dir / "telem_groups.json").write_text(json.dumps(bad_tg), encoding="utf-8")
        try:
            load_extension_pack(pack_dir)
        except OdProfileError:
            pass
        else:
            raise AssertionError("预期 ext_profile_id 不一致抛出 OdProfileError 但未抛出")

    # 校验 0xFE2C/0xFE2E 握手探针 (count=10) 与旧固件自动回退 (count=6)
    import _bench_comm as bc

    def _u32_to_2regs(v: int) -> list[int]:
        return [v & 0xFFFF, (v >> 16) & 0xFFFF]

    base_words: list[int] = []
    for w in (
        _mc.SYS_MAGIC_VAL, _mc.SYS_PROTO_VER_MIN, 0x43353632, 0x00030400, 0x11223344,
        _mc.CHAN_CAP_CMD_MODBUS | _mc.CHAN_CAP_DATA_TELEM, 0x00210101, 1, 2,
        20000, 7, 3000, 0, 65536, (4 << 16) | (1 << 8) | 1, 1, 0, 0x12345678, 0x00030400,
    ):
        base_words.extend(_u32_to_2regs(w))
    ext10_words = (
        _u32_to_2regs(27713)
        + _u32_to_2regs(20000)
        + _u32_to_2regs((500 << 16) | 3600)
        + _u32_to_2regs(0x43353632)
        + _u32_to_2regs(
            _mc.EXT_CAP_OD_PROFILE
            | _mc.EXT_CAP_TELEM_GROUPS
            | _mc.EXT_CAP_CALIBRATION
            | _mc.EXT_CAP_DIAG_VIEW
        )
    )

    class _MockExtDrv(bc.ModbusDriver):
        def __init__(self, support_ext10: bool, outer_hz: int = 0) -> None:
            self._support_ext10 = support_ext10
            self._outer_hz = outer_hz

        def read_regs(self, addr: int, count: int, **_kw: Any) -> tuple[bool, list[int] | None, int | None, str]:
            if addr == _mc.REG_SYS_BASE and count == _mc.SYS_REG_COUNT:
                return True, list(base_words), None, ""
            if addr == _mc.REG_SYS_EXT_BASE and count == _mc.SYS_EXT_REG_COUNT:
                if self._support_ext10:
                    return True, list(ext10_words), None, ""
                return False, None, 2, "illegal address"
            if addr == _mc.REG_SYS_EXT_BASE and count == _mc.SYS_EXT_REG_COUNT_V1:
                return True, list(ext10_words[:6]), None, ""
            if addr == _mc.REG_SYS_OUTER_FREQ_HZ and count == 2:
                if self._outer_hz > 0:
                    return True, _u32_to_2regs(self._outer_hz), None, ""
                return False, None, 2, "illegal address"
            return False, None, 2, "unexpected"

    ok_new, id_new, _ = _MockExtDrv(True, outer_hz=2000).read_sys_identity()
    assert ok_new and id_new is not None
    assert id_new.ext_profile_id_str == "C562" and id_new.has_ext_telem_groups and id_new.vbase_mv == 27713
    assert id_new.has_ext_calibration and id_new.has_ext_diag_view
    assert id_new.foc_freq_hz == 20000 and id_new.outer_freq_hz == 2000

    ok_old, id_old, _ = _MockExtDrv(False, outer_hz=0).read_sys_identity()
    assert ok_old and id_old is not None
    assert id_old.ext_profile_id == 0 and id_old.ext_cap_mask == 0 and id_old.effective_ext_id == "C562"
    assert id_old.vbase_mv == 27713 and id_old.ibase_ma == 20000 and id_old.pwm_arr_ticks == 3600
    assert id_old.foc_freq_hz == 20000 and id_old.outer_freq_hz == 20000

    print("OD_PROFILE_SELF_TEST_PASS (JSON 规则校验 + 固定域越界拦截 + 声明式扩展包/独立 telem_groups + 0xFE2C/2E 握手与回退 + FNV-1a 指纹)")


if __name__ == "__main__":
    run_self_test()
