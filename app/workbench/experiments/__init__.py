#!/usr/bin/env python3
"""
PMSM Workbench — 自动化实验工况插件自动发现与注册中心
======================================================
按以下优先级扫描并加载 `exp_*.py` 工况插件（去重按 exp_id 保留高优先级实现）：
  1. 用户在界面「载入目录」手动选择的自定义脚本目录（持久化记忆，跨重启生效）；
  2. 用户默认扩展目录 `~/Documents/PMSM_Workbench/experiments/`；
  3. 源码开发态（位于研究工作区时）：相邻 `embedded/experiments/` 目录；
  4. 软件内置官方通用示例工况目录 `experiments/`（打包态为 `bundled_experiments/`）。
"""

from __future__ import annotations

import importlib
import importlib.util
import inspect
from pathlib import Path
import sys
from typing import Any

import _app_paths as ap
from workbench.experiments.base import BaseExperiment, ExperimentContext, MetricColumn, ParamSpec

__all__ = [
    "BaseExperiment",
    "ExperimentContext",
    "MetricColumn",
    "ParamSpec",
    "discover_experiments",
    "last_discovery_warnings",
    "plugin_search_dirs",
]

_LAST_DISCOVERY_WARNINGS: list[str] = []


def last_discovery_warnings() -> list[str]:
    """返回最近一次 `discover_experiments()` 期间捕获的插件编号冲突或加载告警列表。"""
    return list(_LAST_DISCOVERY_WARNINGS)


def _collect_from_module(
    mod: Any,
    source_file: Path,
    found: list[BaseExperiment],
    seen_ids: set[str],
    seen_codes: dict[str, tuple[str, str]],
    warnings: list[str],
) -> None:
    for _, obj in inspect.getmembers(mod, inspect.isclass):
        if issubclass(obj, BaseExperiment) and obj is not BaseExperiment and not inspect.isabstract(obj):
            inst = obj()
            if inst.exp_id in seen_ids:
                continue
            code = inst.canonical_exp_code()
            if code in seen_codes:
                prev_id, prev_file = seen_codes[code]
                msg = (
                    f"工况编号冲突 [{code}]: {source_file.name} ({inst.exp_id}) 与 "
                    f"{prev_file} ({prev_id}) 重复，已跳过后者以防归档目录混写"
                )
                warnings.append(msg)
                print(f"[WARN] {msg}", file=sys.stderr)
                continue
            seen_ids.add(inst.exp_id)
            seen_codes[code] = (inst.exp_id, source_file.name)
            found.append(inst)


def plugin_search_dirs() -> list[Path]:
    """返回当前运行态下用于扫描 `exp_*.py` 的目录列表（按优先级排序）。"""
    dirs: list[Path] = []
    # 1. 用户通过「载入目录」选中的自定义路径（最高优先级）
    custom = ap.load_custom_experiments_dir()
    if custom is not None:
        dirs.append(custom)
    # 2. 用户文档默认扩展目录
    dirs.append(ap.user_experiments_dir())
    # 3. 源码开发态：若位于研究工作区，自动发现相邻 embedded/experiments/
    if not ap.is_frozen():
        ws = ap.sibling_workspace_root()
        if ws is not None:
            dirs.append(ws / "embedded" / "experiments")
    # 4. 仓库/安装包内置官方通用示例工况目录
    bundled = ap.bundled_experiments_dir()
    if bundled is not None:
        dirs.append(bundled)
    return dirs


def _load_external_py(py_file: Path, mod_name: str, *, reload_modules: bool) -> Any | None:
    if reload_modules and mod_name in sys.modules:
        sys.modules.pop(mod_name, None)
    spec = importlib.util.spec_from_file_location(mod_name, py_file)
    if spec is None or spec.loader is None:
        return None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[mod_name] = mod
    spec.loader.exec_module(mod)
    return mod


def discover_experiments(reload_modules: bool = False) -> list[BaseExperiment]:
    """扫描所有扩展与内置目录加载 `exp_*.py` 插件，校验 `exp_code` 全局唯一并按 `(order, exp_id)` 排序返回。"""
    global _LAST_DISCOVERY_WARNINGS
    found: list[BaseExperiment] = []
    seen_ids: set[str] = set()
    seen_codes: dict[str, tuple[str, str]] = {}
    seen_files: set[Path] = set()
    warnings: list[str] = []

    for d in plugin_search_dirs():
        if not d.is_dir():
            continue
        for py_file in sorted(d.glob("exp_*.py")):
            rp = py_file.resolve()
            if rp in seen_files:
                continue
            seen_files.add(rp)
            try:
                mod_name = f"pmsm_exp_{abs(hash(str(rp))) & 0xFFFFFFFF:08x}_{py_file.stem}"
                mod = _load_external_py(rp, mod_name, reload_modules=reload_modules)
                if mod is not None:
                    _collect_from_module(mod, rp, found, seen_ids, seen_codes, warnings)
            except Exception as exc:
                msg = f"跳过加载失败的实验插件 {py_file.name}: {exc}"
                warnings.append(msg)
                print(f"[WARN] {msg}", file=sys.stderr)

    _LAST_DISCOVERY_WARNINGS = warnings
    found.sort(key=lambda e: (e.order, e.exp_id))
    return found
