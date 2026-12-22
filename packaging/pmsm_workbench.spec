# -*- mode: python ; coding: utf-8 -*-
"""
PMSM Workbench — PyInstaller 跨平台打包规范 (macOS .app + Windows --onedir .exe)
=================================================================================
请优先通过同目录 `build_app.py` 调用本 spec，自动完成内置 `od_profile.json` 归集、
瘦身剔除、macOS `.dmg` 与 Windows `Setup.exe`/便携 `.zip` 成品打包。
"""

from __future__ import annotations

import os
from pathlib import Path
import sys

SPEC_DIR = Path(SPECPATH).resolve()
REPO_ROOT = SPEC_DIR.parent
APP_DIR = REPO_ROOT / "app"
ASSETS_DIR = APP_DIR / "workbench" / "assets"

sys.path.insert(0, str(APP_DIR))
import _app_paths as ap  # noqa: E402

# 优先使用 build_app.py 归集的内置 od_profile.json 目录；直接调用 pyinstaller 时回退至仓库 profiles/
_staged_profiles = os.environ.get("PMSM_BUNDLED_PROFILES_DIR", "").strip()
datas: list[tuple[str, str]] = []
if _staged_profiles and Path(_staged_profiles).is_dir():
    for jf in sorted(Path(_staged_profiles).glob("*.json")):
        datas.append((str(jf), "bundled_profiles"))
elif (REPO_ROOT / "profiles").is_dir():
    for jf in sorted((REPO_ROOT / "profiles").glob("*.json")):
        datas.append((str(jf), "bundled_profiles"))

# 内置官方通用示例实验脚本 (experiments/exp_*.py)
EXP_DIR = REPO_ROOT / "experiments"
if EXP_DIR.is_dir():
    for ef in sorted(EXP_DIR.glob("exp_*.py")):
        datas.append((str(ef), "bundled_experiments"))

# 内置运行时窗口图标与三端打包图标资源
_png_icon = ASSETS_DIR / "app_icon.png"
_icns_icon = ASSETS_DIR / "app_icon.icns"
_ico_icon = ASSETS_DIR / "app_icon.ico"
if _png_icon.is_file():
    datas.append((str(_png_icon), "assets"))

# 随发行包附带开源许可证与第三方依赖声明 (Apache-2.0 / LGPL-3.0 合规)
for _legal_name in ("LICENSE", "NOTICE"):
    _legal_file = REPO_ROOT / _legal_name
    if _legal_file.is_file():
        datas.append((str(_legal_file), "."))

# 显式剔除未使用的重型 Qt6 子模块与第三方科学包，显著减小安装包体积
excludes = [
    "PySide6.Qt3DAnimation",
    "PySide6.Qt3DCore",
    "PySide6.Qt3DExtras",
    "PySide6.Qt3DInput",
    "PySide6.Qt3DLogic",
    "PySide6.Qt3DRender",
    "PySide6.QtBluetooth",
    "PySide6.QtCharts",
    "PySide6.QtDataVisualization",
    "PySide6.QtDesigner",
    "PySide6.QtGraphs",
    "PySide6.QtGraphsWidgets",
    "PySide6.QtHelp",
    "PySide6.QtHttpServer",
    "PySide6.QtLocation",
    "PySide6.QtMultimedia",
    "PySide6.QtMultimediaWidgets",
    "PySide6.QtNfc",
    "PySide6.QtPdf",
    "PySide6.QtPdfWidgets",
    "PySide6.QtPositioning",
    "PySide6.QtQml",
    "PySide6.QtQuick",
    "PySide6.QtQuick3D",
    "PySide6.QtQuickControls2",
    "PySide6.QtQuickWidgets",
    "PySide6.QtRemoteObjects",
    "PySide6.QtScxml",
    "PySide6.QtSensors",
    "PySide6.QtSerialBus",
    "PySide6.QtSerialPort",
    "PySide6.QtSpatialAudio",
    "PySide6.QtSql",
    "PySide6.QtStateMachine",
    "PySide6.QtTest",
    "PySide6.QtTextToSpeech",
    "PySide6.QtWebChannel",
    "PySide6.QtWebEngineCore",
    "PySide6.QtWebEngineQuick",
    "PySide6.QtWebEngineWidgets",
    "PySide6.QtWebSockets",
    "PySide6.QtWebView",
    "matplotlib",
    "scipy",
    "pandas",
    "tkinter",
    "pytest",
    "IPython",
    "jupyter",
]

hiddenimports = [
    "pymodbus.client",
    "pymodbus.exceptions",
    "pymodbus.framer",
    "pymodbus.pdu",
    "serial.tools.list_ports",
    "serial.tools.list_ports_common",
    "serial.tools.list_ports_osx",
    "serial.tools.list_ports_windows",
    "serial.tools.list_ports_linux",
    "_modbus_cli",
    "_bench_diag",
    "_bench_runner",
    "_bench_cases_static",
    "_bench_cases_motion",
    "_bench_suite",
    "_param_ident",
    "_transport",
    "workbench.capabilities",
    "workbench.channel_controller",
    "workbench.ident_runner",
    "workbench.monitor_panels",
    "workbench.param_ident_widget",
    "workbench.experiments",
    "workbench.experiments.base",
]

# 内置 Rust 高速 SWD RTT 桥接二进制 (pmsm-rtt-bridge / pmsm-rtt-bridge.exe)，开箱即用零外部依赖
binaries: list[tuple[str, str]] = []
_rtt_exe_name = "pmsm-rtt-bridge.exe" if sys.platform == "win32" else "pmsm-rtt-bridge"
_rtt_env_bin = os.environ.get("PMSM_BUNDLED_RTT_BRIDGE", "").strip()
_rtt_bin_path = Path(_rtt_env_bin) if _rtt_env_bin else (REPO_ROOT / "rtt_bridge" / "target" / "release" / _rtt_exe_name)
if _rtt_bin_path.is_file():
    binaries.append((str(_rtt_bin_path), "bin"))

a = Analysis(
    [str(APP_DIR / "pmsm_workbench.py")],
    pathex=[str(APP_DIR)],
    binaries=binaries,
    datas=datas,
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=excludes,
    noarchive=False,
    optimize=1,
)

pyz = PYZ(a.pure)

exe_name = "PMSM_Workbench" if sys.platform == "win32" else "PMSM Workbench"
exe_icon = str(_ico_icon) if (sys.platform == "win32" and _ico_icon.is_file()) else None
mac_icon = str(_icns_icon) if (sys.platform == "darwin" and _icns_icon.is_file()) else None

exe = EXE(
    pyz,
    a.scripts,
    [],
    exclude_binaries=True,
    name=exe_name,
    icon=exe_icon,
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
)

coll = COLLECT(
    exe,
    a.binaries,
    a.datas,
    strip=False,
    upx=False,
    name="PMSM_Workbench",
)

if sys.platform == "darwin":
    app = BUNDLE(
        coll,
        name="PMSM Workbench.app",
        icon=mac_icon,
        bundle_identifier=ap.APP_BUNDLE_ID,
        info_plist={
            "CFBundleName": ap.APP_NAME,
            "CFBundleDisplayName": ap.APP_NAME,
            "CFBundleShortVersionString": ap.APP_VERSION,
            "CFBundleVersion": ap.APP_VERSION,
            "NSHighResolutionCapable": True,
            "LSMinimumSystemVersion": "12.0",
        },
    )
