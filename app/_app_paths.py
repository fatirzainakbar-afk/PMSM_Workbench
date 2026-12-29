#!/usr/bin/env python3
"""
PMSM Workbench — 跨平台运行路径、版本元数据与操作系统集成适配层 (零 Qt 依赖)
================================================================================
同时兼容：
  1. 源码开发态（直接通过 `.venv/bin/python app/pmsm_workbench.py` 运行）；
  2. 独立冻结应用态（PyInstaller 打包为 macOS `.app` 或 Windows `.exe`）。
"""

from __future__ import annotations

from datetime import datetime
import json
import os
from pathlib import Path
import re
import subprocess
import sys

APP_NAME = "PMSM Workbench"
APP_VERSION = "1.2.0"
APP_BUNDLE_ID = "com.pmsm.workbench"
APP_AUTHOR = "fatirzainakbar-afk"
APP_LICENSE = "Apache-2.0"
GITHUB_REPO = "fatirzainakbar-afk/PMSM_Workbench"
GITHUB_REPO_URL = f"https://github.com/{GITHUB_REPO}"
DEFAULT_OTA_MANIFEST_URL = (
    f"{GITHUB_REPO_URL}/releases/latest/download/release_manifest.json"
)
GITHUB_RELEASES_API_URL = f"https://api.github.com/repos/{GITHUB_REPO}/releases/latest"
RELEASES_PAGE_URL = f"{GITHUB_REPO_URL}/releases"
PROTOCOL_DOC_URL = f"{GITHUB_REPO_URL}/blob/main/firmware_integration/protocol_spec.md"
ISSUES_PAGE_URL = f"{GITHUB_REPO_URL}/issues"


def is_frozen() -> bool:
    """当前进程是否运行于 PyInstaller / Nuitka 独立打包态。"""
    return bool(getattr(sys, "frozen", False))


def bundle_root() -> Path:
    """返回只读资源根目录（打包态为 `_MEIPASS`，开发态为 `PMSM_Workbench/` 仓库根）。"""
    if is_frozen() and hasattr(sys, "_MEIPASS"):
        return Path(getattr(sys, "_MEIPASS")).resolve()
    return Path(__file__).resolve().parent.parent


def bundled_profiles_dir() -> Path | None:
    """返回随独立安装包或仓库内置的官方 `od_profile.json` 目录（不存在时返回 `None`）。"""
    if is_frozen():
        cand = bundle_root() / "bundled_profiles"
        if cand.is_dir():
            return cand
        return None
    dev_cand = bundle_root() / "profiles"
    if dev_cand.is_dir():
        return dev_cand
    return None


def app_icon_path() -> Path | None:
    """返回跨平台应用窗口图标 (`app_icon.png`) 路径（兼容打包冻结态与源码开发态）。"""
    if is_frozen():
        cand = bundle_root() / "assets" / "app_icon.png"
        if cand.is_file():
            return cand
    dev_cand = Path(__file__).resolve().parent / "workbench" / "assets" / "app_icon.png"
    if dev_cand.is_file():
        return dev_cand
    return None


def user_config_dir() -> Path:
    """返回用户配置目录（持久化记忆上次手动载入的 `od_profile.json` 路径等）。"""
    if os.name == "nt":
        appdata = os.environ.get("APPDATA")
        base = Path(appdata) if appdata else Path.home()
        return base / "PMSM_Workbench"
    return Path.home() / ".config" / "pmsm_workbench"


def user_data_dir() -> Path:
    """返回独立软件可写用户数据目录（macOS/Windows 均落于 `Documents/PMSM_Workbench`）。"""
    return Path.home() / "Documents" / "PMSM_Workbench"


def sibling_workspace_root() -> Path | None:
    """源码开发态下若位于研究工作区根目录，返回包含 `embedded/` 的父目录，否则返回 `None`。"""
    if is_frozen():
        return None
    ws = bundle_root().parent
    if (ws / "embedded" / "PMSM_SDK_V3").is_dir():
        return ws
    return None


def measurements_dir() -> Path:
    """返回录波与实验归档根目录（研究工作区开发态沿用 `embedded/measurements`，独立运行/打包态落于用户文档目录）。"""
    ws = sibling_workspace_root()
    if ws is not None:
        return ws / "embedded" / "measurements"
    return user_data_dir() / "measurements"


def sanitize_path_token(raw: str, fallback: str = "GENERIC") -> str:
    """将板卡代号、工况编号或批次标签规范为跨平台安全 ASCII 目录名。"""
    cleaned = re.sub(r"[^0-9A-Za-z._-]+", "_", (raw or "").strip()).strip("._-")
    return cleaned or fallback


def board_archive_dir(board_tag: str | None = None, *, create: bool = False) -> Path:
    """返回指定板卡的一级归档目录 `<measurements_root>/<BOARD_TAG>`（未识别板卡回退 `GENERIC`）。"""
    key = sanitize_path_token((board_tag or "").upper(), fallback="GENERIC")
    d = measurements_dir() / key
    if create:
        d.mkdir(parents=True, exist_ok=True)
    return d


def resolve_experiment_archive_dir(
    *,
    board_tag: str | None,
    exp_code: str,
    exp_id: str,
    batch_tag: str = "",
    stamp: str | None = None,
    create: bool = True,
) -> tuple[Path, Path, bool]:
    """
    统一三级实验归档解析器（源码开发态与打包应用态共用）：
      1. `<measurements_root>/<BOARD_TAG>/`：按板卡代号一级分类；
      2. `<EXP_CODE>_<EXP_ID>/`：按专属工况编号精确检索，若该板卡下已存在 `<EXP_CODE>_*` 则直接复用，否则新建；
      3. `<YYYYMMDD_HHMMSS>_<batch_tag>/`：单次执行批次目录，避免重复实验覆写旧数据。
    返回 `(exp_dir, batch_dir, created_exp_dir)`。
    """
    bdir = board_archive_dir(board_tag, create=create)
    code_tok = sanitize_path_token(exp_code.upper(), fallback="EXT")
    id_tok = sanitize_path_token(exp_id, fallback="exp")
    prefix = f"{code_tok}_"

    exp_dir: Path | None = None
    if bdir.is_dir():
        for child in sorted(bdir.iterdir()):
            if child.is_dir() and (child.name == code_tok or child.name.startswith(prefix)):
                exp_dir = child
                break

    created_exp_dir = False
    if exp_dir is None:
        folder_name = f"{code_tok}_{id_tok}" if id_tok and id_tok.upper() != code_tok else code_tok
        exp_dir = bdir / folder_name
        created_exp_dir = True

    ts = stamp or datetime.now().strftime("%Y%m%d_%H%M%S")
    tag_tok = sanitize_path_token(batch_tag, fallback=id_tok)
    batch_dir = exp_dir / f"{ts}_{tag_tok}"
    if create:
        batch_dir.mkdir(parents=True, exist_ok=True)
    return exp_dir, batch_dir, created_exp_dir


def param_ident_archive_dir(board_tag: str | None = None, *, create: bool = True) -> Path:
    """返回指定板卡的离线参数辨识录波归档目录 `<measurements_root>/<BOARD_TAG>/PARAM_IDENT`。"""
    d = board_archive_dir(board_tag, create=create) / "PARAM_IDENT"
    if create:
        d.mkdir(parents=True, exist_ok=True)
    return d


def scope_snap_archive_dir(board_tag: str | None = None, *, create: bool = True) -> Path:
    """返回指定板卡的示波器手动导出快照目录 `<measurements_root>/<BOARD_TAG>/SCOPE_SNAP`。"""
    d = board_archive_dir(board_tag, create=create) / "SCOPE_SNAP"
    if create:
        d.mkdir(parents=True, exist_ok=True)
    return d


def user_profiles_dir() -> Path:
    """返回用户可自定义放置 `od_profile.json` 的目录（独立软件自动检索）。"""
    return user_data_dir() / "profiles"


def user_experiments_dir() -> Path:
    """返回用户可选放置外部 `exp_*.py` 实验插件的默认目录。"""
    return user_data_dir() / "experiments"


def bundled_experiments_dir() -> Path | None:
    """返回随软件内置的官方通用示例工况脚本目录（兼容冻结应用态与源码开发态）。"""
    if is_frozen():
        cand = bundle_root() / "bundled_experiments"
        return cand if cand.is_dir() else None
    dev_cand = bundle_root() / "experiments"
    return dev_cand if dev_cand.is_dir() else None


def bundled_rtt_bridge_path() -> Path | None:
    """返回随软件内置或源码编译产出的高速 Rust RTT 桥接可执行文件路径 (`pmsm-rtt-bridge`)。"""
    exe_name = "pmsm-rtt-bridge.exe" if os.name == "nt" else "pmsm-rtt-bridge"
    candidates: list[Path] = []
    if is_frozen():
        candidates.append(bundle_root() / "bin" / exe_name)
        candidates.append(bundle_root() / exe_name)
    else:
        root = bundle_root()
        candidates.append(root / "rtt_bridge" / "target" / "release" / exe_name)
        candidates.append(root / "rtt_bridge" / "target" / "debug" / exe_name)
    for cand in candidates:
        if cand.is_file():
            return cand
    return None


def _prefs_file() -> Path:
    return user_config_dir() / "workbench_prefs.json"


def load_custom_experiments_dir() -> Path | None:
    """读取用户在「自动化实验」页手动选择的自定义工况脚本目录（持久化记忆）。"""
    p = _prefs_file()
    try:
        if not p.is_file():
            return None
        data = json.loads(p.read_text(encoding="utf-8"))
        raw = data.get("custom_experiments_dir") if isinstance(data, dict) else None
        if isinstance(raw, str) and raw.strip():
            cand = Path(raw).expanduser()
            if cand.is_dir():
                return cand
    except Exception:
        pass
    return None


def _read_prefs_dict() -> dict[str, object]:
    p = _prefs_file()
    try:
        if not p.is_file():
            return {}
        loaded = json.loads(p.read_text(encoding="utf-8"))
        if isinstance(loaded, dict):
            return loaded
    except Exception:
        pass
    return {}


def _write_prefs_dict(data: dict[str, object], p: Path | None = None) -> None:
    target = _prefs_file() if p is None else p
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    except OSError:
        pass


def save_custom_experiments_dir(path: str | Path | None) -> None:
    """保存或清除用户自定义的工况脚本目录。"""
    p = _prefs_file()
    data = _read_prefs_dict()
    if path is None or not str(path).strip():
        data.pop("custom_experiments_dir", None)
    else:
        data["custom_experiments_dir"] = str(Path(path).expanduser().resolve())
    _write_prefs_dict(data, p)


def load_ota_prefs() -> dict[str, object]:
    """读取 OTA 检查更新用户偏好（是否启动自动检查、自定义源、镜像加速前缀、跳过的版本）。"""
    raw = _read_prefs_dict().get("ota")
    ota = raw if isinstance(raw, dict) else {}
    return {
        "auto_check": bool(ota.get("auto_check", True)),
        "manifest_url": str(ota.get("manifest_url", "") or "").strip(),
        "mirror_prefix": str(ota.get("mirror_prefix", "") or "").strip(),
        "skipped_version": str(ota.get("skipped_version", "") or "").strip(),
    }


def save_ota_prefs(
    *,
    auto_check: bool | None = None,
    manifest_url: str | None = None,
    mirror_prefix: str | None = None,
    skipped_version: str | None = None,
) -> dict[str, object]:
    """更新并持久化 OTA 用户偏好。"""
    data = _read_prefs_dict()
    cur = load_ota_prefs()
    if auto_check is not None:
        cur["auto_check"] = bool(auto_check)
    if manifest_url is not None:
        cur["manifest_url"] = manifest_url.strip()
    if mirror_prefix is not None:
        cur["mirror_prefix"] = mirror_prefix.strip()
    if skipped_version is not None:
        cur["skipped_version"] = skipped_version.strip()
    data["ota"] = cur
    _write_prefs_dict(data)
    return cur


def default_profile_browse_dir() -> Path:
    """返回点击「载入描述文件」时文件对话框的默认起始目录。"""
    ws = sibling_workspace_root()
    if ws is not None:
        targets = ws / "embedded" / "PMSM_SDK_V3" / "Targets"
        if targets.is_dir():
            return targets
    up = user_profiles_dir()
    if up.is_dir():
        return up
    bp = bundled_profiles_dir()
    if bp is not None:
        return bp
    return Path.home()


def open_path_in_os(path: str | Path) -> None:
    """跨平台在系统文件管理器（Finder / 资源管理器 / xdg-open）中打开指定目录或文件。"""
    p = Path(path)
    if not p.exists():
        return
    if sys.platform == "darwin":
        subprocess.Popen(["open", str(p)])
    elif os.name == "nt":
        os.startfile(str(p))  # type: ignore[attr-defined]
    else:
        subprocess.Popen(["xdg-open", str(p)])
