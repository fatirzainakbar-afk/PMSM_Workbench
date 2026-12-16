#!/usr/bin/env python3
"""
PMSM Workbench — 跨平台永磁同步电机示波、调参与自动化实验桌面入口 (PySide6 + pyqtgraph)
======================================================================================
直接启动:
  .venv/bin/python PMSM_Workbench/app/pmsm_workbench.py
或经统一 CLI 启动:
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py gui
"""

from __future__ import annotations

import multiprocessing
from pathlib import Path
import sys

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)


def main(argv: list[str] | None = None) -> int:
    multiprocessing.freeze_support()
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("com.pmsm.workbench")
        except Exception:
            pass
    try:
        from PySide6.QtGui import QIcon
        from PySide6.QtWidgets import QApplication
    except ImportError as exc:
        print(f"错误: 缺少 PySide6 或 pyqtgraph ({exc})，请确认已安装至运行环境。")
        return 1

    import _app_paths as ap
    import _transport as tr
    from workbench.main_window import MainWindow
    from workbench.theme import build_app_stylesheet, detect_system_theme, set_current_theme

    tr.install_exit_signal_handlers()
    app = QApplication(sys.argv if argv is None else ["pmsm_workbench", *argv])
    app.aboutToQuit.connect(tr.stop_all_rtt_bridges)
    if sys.platform == "win32":
        # Windows 原生样式叠加全局自定义 QSS 时，QComboBox 弹窗易出现点击命中错位；统一采用 Fusion 跨平台样式
        app.setStyle("Fusion")
    app.setApplicationName(ap.APP_NAME)
    app.setApplicationVersion(ap.APP_VERSION)
    icon_file = ap.app_icon_path()
    if icon_file is not None:
        app.setWindowIcon(QIcon(str(icon_file)))
    t = set_current_theme(detect_system_theme(app))
    app.setStyleSheet(build_app_stylesheet(t))

    win = MainWindow()
    if not app.windowIcon().isNull():
        win.setWindowIcon(app.windowIcon())
    win.show()
    try:
        return int(app.exec())
    finally:
        tr.stop_all_rtt_bridges()


if __name__ == "__main__":
    raise SystemExit(main())
