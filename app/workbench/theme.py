#!/usr/bin/env python3
"""
PMSM Workbench — 统一深浅主题令牌与 macOS 系统外观自动跟随引擎
==============================================================
  - DARK_THEME / LIGHT_THEME : 面向示波器波形、状态胶囊、权限徽章与终端日志的双套高对比度语义令牌
  - detect_system_theme()    : 通过 Qt 6.5+ `QStyleHints.colorScheme()` 自动识别 macOS 浅色/深色外观
  - build_app_stylesheet()   : 由 ThemeTokens 生成完整 Qt QSS（含禁用态、表格、终端与弹窗统一样式）
  - current_theme() / set_current_theme() : 供 L3 各视图组件动态换肤与实时刷新
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from dataclasses import dataclass
import subprocess
import sys

from PySide6.QtCore import Qt
from PySide6.QtGui import QPalette
from PySide6.QtWidgets import QApplication


@dataclass(frozen=True)
class ThemeTokens:
    mode: str  # "dark" | "light"
    # 基础背景与边框
    bg_window: str
    bg_surface: str
    bg_elevated: str
    bg_input: str
    bg_alt_row: str
    bg_header: str
    bg_terminal: str
    bg_card: str
    bg_hover: str
    bg_pressed: str
    border: str
    border_strong: str
    # 文本色
    text_primary: str
    text_secondary: str
    text_muted: str
    text_accent: str
    text_title: str
    # 禁用态
    disabled_bg: str
    disabled_fg: str
    disabled_border: str
    # 语义强调色
    ok_fg: str
    ok_bg: str
    ok_border: str
    warn_fg: str
    warn_bg: str
    warn_border: str
    err_fg: str
    err_bg: str
    err_border: str
    info_fg: str
    info_bg: str
    info_border: str
    accent_purple: str
    accent_green: str
    # 主操作/选中态按钮
    btn_checked_bg: str
    btn_checked_border: str
    btn_checked_fg: str
    btn_primary_bg: str
    btn_primary_hover: str
    btn_primary_fg: str
    btn_enable_bg: str
    btn_enable_hover: str
    # 顶栏状态胶囊
    pill_neutral_bg: str
    pill_neutral_fg: str
    pill_neutral_border: str
    pill_state_idle_bg: str
    pill_state_idle_fg: str
    pill_state_run_bg: str
    pill_state_run_fg: str
    pill_state_fault_bg: str
    pill_state_fault_fg: str
    pill_telem_ok_bg: str
    pill_telem_ok_fg: str
    pill_telem_warn_bg: str
    pill_telem_warn_fg: str
    pill_telem_off_bg: str
    pill_telem_off_fg: str
    # OD 表格输入框专用态
    od_clean_bg: str
    od_clean_fg: str
    od_clean_border: str
    od_focus_bg: str
    od_focus_border: str
    od_dirty_bg: str
    od_dirty_fg: str
    od_dirty_border: str
    od_ok_bg: str
    od_ok_fg: str
    od_ok_border: str
    od_err_bg: str
    od_err_fg: str
    od_err_border: str
    od_locked_bg: str
    od_locked_fg: str
    od_locked_border: str
    od_ro_bg: str
    od_ro_fg: str
    # 示波器 (pyqtgraph)
    plot_bg: str
    plot_fg: str
    plot_grid_alpha: float
    scope_palette: tuple[str, ...]
    fft_curve_color: str
    fft_peak_fg: str
    cursor1_color: str
    cursor2_color: str
    # CLI & Debug 终端日志色
    cli_cmd: str
    cli_ok: str
    cli_err: str
    cli_warn: str
    cli_info: str
    cli_raw: str
    log_i: str
    log_w: str
    log_e: str
    log_raw: str


DARK_THEME = ThemeTokens(
    mode="dark",
    bg_window="#0E131A",
    bg_surface="#11161D",
    bg_elevated="#1E293B",
    bg_input="#161E29",
    bg_alt_row="#161E29",
    bg_header="#1A2330",
    bg_terminal="#0B0F14",
    bg_card="#151D28",
    bg_hover="#273549",
    bg_pressed="#0F172A",
    border="#243040",
    border_strong="#334155",
    text_primary="#D7E0EA",
    text_secondary="#CBD5E1",
    text_muted="#94A3B8",
    text_accent="#7DD3FC",
    text_title="#F8FAFC",
    disabled_bg="#151C26",
    disabled_fg="#526074",
    disabled_border="#1F2937",
    ok_fg="#4ADE80",
    ok_bg="#0E261B",
    ok_border="#22C55E",
    warn_fg="#F59E0B",
    warn_bg="#2A1F0E",
    warn_border="#F59E0B",
    err_fg="#F87171",
    err_bg="#3B1219",
    err_border="#EF4444",
    info_fg="#93C5FD",
    info_bg="#121B26",
    info_border="#243447",
    accent_purple="#C084FC",
    accent_green="#86EFAC",
    btn_checked_bg="#0369A1",
    btn_checked_border="#38BDF8",
    btn_checked_fg="#FFFFFF",
    btn_primary_bg="#0369A1",
    btn_primary_hover="#0284C7",
    btn_primary_fg="#FFFFFF",
    btn_enable_bg="#15803D",
    btn_enable_hover="#16A34A",
    pill_neutral_bg="#1E293B",
    pill_neutral_fg="#E2E8F0",
    pill_neutral_border="#334155",
    pill_state_idle_bg="#1E3A5F",
    pill_state_idle_fg="#F8FAFC",
    pill_state_run_bg="#15803D",
    pill_state_run_fg="#FFFFFF",
    pill_state_fault_bg="#991B1B",
    pill_state_fault_fg="#FFFFFF",
    pill_telem_ok_bg="#14532D",
    pill_telem_ok_fg="#DCFCE7",
    pill_telem_warn_bg="#7C2D12",
    pill_telem_warn_fg="#FFEDD5",
    pill_telem_off_bg="#334155",
    pill_telem_off_fg="#FDE68A",
    od_clean_bg="#111822",
    od_clean_fg="#F1F5F9",
    od_clean_border="#263447",
    od_focus_bg="#0F1C2E",
    od_focus_border="#38BDF8",
    od_dirty_bg="#3B1F0B",
    od_dirty_fg="#FEF08A",
    od_dirty_border="#F59E0B",
    od_ok_bg="#112B1E",
    od_ok_fg="#BBF7D0",
    od_ok_border="#22C55E",
    od_err_bg="#3B1219",
    od_err_fg="#FCA5A5",
    od_err_border="#EF4444",
    od_locked_bg="#1C1914",
    od_locked_fg="#CBD5E1",
    od_locked_border="#78350F",
    od_ro_bg="#12171F",
    od_ro_fg="#64748B",
    plot_bg="#11161D",
    plot_fg="#D7E0EA",
    plot_grid_alpha=0.25,
    scope_palette=(
        "#4FC3F7",  # sky blue
        "#FF8A65",  # coral
        "#81C784",  # mint green
        "#FFD54F",  # amber
        "#CE93D8",  # lavender
        "#4DD0E1",  # cyan
        "#F06292",  # pink
        "#AED581",  # lime
        "#FFB74D",  # orange
        "#90A4AE",  # slate
        "#E57373",  # red
        "#64B5F6",  # blue
        "#DCE775",  # yellow-green
        "#A1887F",  # warm gray
        "#BA68C8",  # purple
        "#FFFFFF",  # white
    ),
    fft_curve_color="#38BDF8",
    fft_peak_fg="#FDE047",
    cursor1_color="#F59E0B",
    cursor2_color="#EC4899",
    cli_cmd="#38BDF8",
    cli_ok="#86EFAC",
    cli_err="#F87171",
    cli_warn="#FBBF24",
    cli_info="#CBD5E1",
    cli_raw="#64748B",
    log_i="#86EFAC",
    log_w="#FBBF24",
    log_e="#F87171",
    log_raw="#CBD5E1",
)

LIGHT_THEME = ThemeTokens(
    mode="light",
    bg_window="#F1F5F9",
    bg_surface="#FFFFFF",
    bg_elevated="#E2E8F0",
    bg_input="#FFFFFF",
    bg_alt_row="#F8FAFC",
    bg_header="#E2E8F0",
    bg_terminal="#FFFFFF",
    bg_card="#F8FAFC",
    bg_hover="#E2E8F0",
    bg_pressed="#CBD5E1",
    border="#CBD5E1",
    border_strong="#94A3B8",
    text_primary="#0F172A",
    text_secondary="#334155",
    text_muted="#64748B",
    text_accent="#0369A1",
    text_title="#0F172A",
    disabled_bg="#E9EEF4",
    disabled_fg="#94A3B8",
    disabled_border="#CBD5E1",
    ok_fg="#15803D",
    ok_bg="#DCFCE7",
    ok_border="#22C55E",
    warn_fg="#B45309",
    warn_bg="#FEF3C7",
    warn_border="#D97706",
    err_fg="#B91C1C",
    err_bg="#FEE2E2",
    err_border="#EF4444",
    info_fg="#0369A1",
    info_bg="#EFF6FF",
    info_border="#BFDBFE",
    accent_purple="#7E22CE",
    accent_green="#15803D",
    btn_checked_bg="#0284C7",
    btn_checked_border="#0369A1",
    btn_checked_fg="#FFFFFF",
    btn_primary_bg="#0284C7",
    btn_primary_hover="#0369A1",
    btn_primary_fg="#FFFFFF",
    btn_enable_bg="#15803D",
    btn_enable_hover="#166534",
    pill_neutral_bg="#E2E8F0",
    pill_neutral_fg="#0F172A",
    pill_neutral_border="#CBD5E1",
    pill_state_idle_bg="#DBEAFE",
    pill_state_idle_fg="#1E3A8A",
    pill_state_run_bg="#15803D",
    pill_state_run_fg="#FFFFFF",
    pill_state_fault_bg="#DC2626",
    pill_state_fault_fg="#FFFFFF",
    pill_telem_ok_bg="#DCFCE7",
    pill_telem_ok_fg="#166534",
    pill_telem_warn_bg="#FFEDD5",
    pill_telem_warn_fg="#9A3412",
    pill_telem_off_bg="#FEF3C7",
    pill_telem_off_fg="#92400E",
    od_clean_bg="#FFFFFF",
    od_clean_fg="#0F172A",
    od_clean_border="#CBD5E1",
    od_focus_bg="#F0F9FF",
    od_focus_border="#0284C7",
    od_dirty_bg="#FEF3C7",
    od_dirty_fg="#92400E",
    od_dirty_border="#D97706",
    od_ok_bg="#DCFCE7",
    od_ok_fg="#166534",
    od_ok_border="#16A34A",
    od_err_bg="#FEE2E2",
    od_err_fg="#991B1B",
    od_err_border="#DC2626",
    od_locked_bg="#FFFBEB",
    od_locked_fg="#475569",
    od_locked_border="#F59E0B",
    od_ro_bg="#F1F5F9",
    od_ro_fg="#94A3B8",
    plot_bg="#FFFFFF",
    plot_fg="#1E293B",
    plot_grid_alpha=0.18,
    scope_palette=(
        "#0284C7",  # ocean blue
        "#EA580C",  # vivid orange
        "#16A34A",  # emerald
        "#B45309",  # deep amber
        "#9333EA",  # violet
        "#0891B2",  # teal
        "#DB2777",  # magenta
        "#4D7C0F",  # olive green
        "#D97706",  # ochre
        "#475569",  # slate
        "#DC2626",  # crimson
        "#2563EB",  # royal blue
        "#65A30D",  # lime dark
        "#78350F",  # brown
        "#7C3AED",  # indigo
        "#0F172A",  # ink black
    ),
    fft_curve_color="#0284C7",
    fft_peak_fg="#B45309",
    cursor1_color="#D97706",
    cursor2_color="#DB2777",
    cli_cmd="#0369A1",
    cli_ok="#15803D",
    cli_err="#DC2626",
    cli_warn="#B45309",
    cli_info="#334155",
    cli_raw="#64748B",
    log_i="#15803D",
    log_w="#B45309",
    log_e="#DC2626",
    log_raw="#334155",
)

_CURRENT_THEME: ThemeTokens = DARK_THEME


def get_theme(mode: str) -> ThemeTokens:
    return LIGHT_THEME if mode == "light" else DARK_THEME


def current_theme() -> ThemeTokens:
    return _CURRENT_THEME


def set_current_theme(mode: str) -> ThemeTokens:
    global _CURRENT_THEME
    _CURRENT_THEME = get_theme(mode)
    return _CURRENT_THEME


def detect_system_theme(app: QApplication | None = None) -> str:
    """探测操作系统当前深浅外观（优先使用 Qt 6.5+ 原生 QStyleHints.colorScheme）。"""
    inst = app if app is not None else QApplication.instance()
    if isinstance(inst, QApplication):
        hints = inst.styleHints()
        if hasattr(hints, "colorScheme"):
            scheme = hints.colorScheme()
            if scheme == Qt.ColorScheme.Dark:
                return "dark"
            if scheme == Qt.ColorScheme.Light:
                return "light"

    # macOS 无头或 Unknown 兜底：读取 AppleInterfaceStyle
    if sys.platform == "darwin":
        try:
            res = subprocess.run(
                ["defaults", "read", "-g", "AppleInterfaceStyle"],
                capture_output=True,
                text=True,
                timeout=0.5,
                check=False,
            )
            if res.returncode == 0 and "dark" in res.stdout.lower():
                return "dark"
            if res.returncode != 0:
                return "light"
        except Exception:
            pass

    # Windows 10/11 Unknown 兜底：读取注册表 AppsUseLightTheme
    if sys.platform == "win32":
        try:
            import winreg  # type: ignore[import-not-found]

            with winreg.OpenKey(
                winreg.HKEY_CURRENT_USER,
                r"Software\Microsoft\Windows\CurrentVersion\Themes\Personalize",
            ) as key:
                val, _ = winreg.QueryValueEx(key, "AppsUseLightTheme")
                return "light" if int(val) != 0 else "dark"
        except Exception:
            pass

    if isinstance(inst, QApplication):
        bg = inst.palette().color(QPalette.ColorRole.Window)
        return "dark" if bg.lightness() < 128 else "light"
    return "dark"


def build_app_stylesheet(t: ThemeTokens) -> str:
    """根据 ThemeTokens 生成全应用一致的 Qt 样式表（兼容 macOS 与 Windows 原生字体）。"""
    return f"""
QMainWindow, QWidget {{
    background-color: {t.bg_window};
    color: {t.text_primary};
    font-family: -apple-system, "PingFang SC", "Microsoft YaHei UI", "Segoe UI", "Helvetica Neue", sans-serif;
    font-size: 12px;
}}
QDialog {{
    background-color: {t.bg_window};
    color: {t.text_primary};
}}
QTabWidget::pane {{
    border: 1px solid {t.border};
    background-color: {t.bg_surface};
}}
QTabBar::tab {{
    background-color: {t.bg_elevated};
    color: {t.text_muted};
    padding: 7px 16px;
    border: 1px solid {t.border};
    border-bottom: none;
    margin-right: 2px;
    border-top-left-radius: 5px;
    border-top-right-radius: 5px;
}}
QTabBar::tab:selected {{
    background-color: {t.bg_surface};
    color: {t.text_title};
    font-weight: 600;
}}
QGroupBox {{
    border: 1px solid {t.border};
    border-radius: 6px;
    margin-top: 9px;
    padding-top: 7px;
    font-weight: 600;
    color: {t.text_accent};
}}
QGroupBox::title {{
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
}}
QGroupBox:disabled {{
    color: {t.disabled_fg};
    border-color: {t.disabled_border};
}}
QPushButton {{
    background-color: {t.bg_elevated};
    color: {t.text_primary};
    border: 1px solid {t.border_strong};
    border-radius: 4px;
    padding: 4px 10px;
}}
QPushButton:hover {{
    background-color: {t.bg_hover};
    border-color: {t.text_accent};
}}
QPushButton:pressed {{
    background-color: {t.bg_pressed};
}}
QPushButton:checked {{
    background-color: {t.btn_checked_bg};
    border-color: {t.btn_checked_border};
    color: {t.btn_checked_fg};
}}
QPushButton:disabled {{
    color: {t.disabled_fg};
    background-color: {t.disabled_bg};
    border-color: {t.disabled_border};
}}
QComboBox, QLineEdit, QSpinBox, QDoubleSpinBox {{
    background-color: {t.bg_input};
    color: {t.text_primary};
    border: 1px solid {t.border_strong};
    border-radius: 4px;
    padding: 3px 6px;
}}
QComboBox:disabled, QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {{
    background-color: {t.disabled_bg};
    color: {t.disabled_fg};
    border-color: {t.disabled_border};
}}
QComboBox QAbstractItemView {{
    background-color: {t.bg_surface};
    color: {t.text_primary};
    border: 1px solid {t.border_strong};
    selection-background-color: {t.btn_checked_bg};
    selection-color: {t.btn_checked_fg};
    outline: none;
}}
QComboBox QAbstractItemView::item:disabled {{
    color: {t.disabled_fg};
}}
QCheckBox {{
    border: none;
    spacing: 6px;
    padding: 2px 10px 2px 2px;
}}
QCheckBox:disabled {{
    color: {t.disabled_fg};
}}
QTableWidget {{
    background-color: {t.bg_surface};
    alternate-background-color: {t.bg_alt_row};
    color: {t.text_primary};
    gridline-color: {t.border};
    border: 1px solid {t.border};
}}
QHeaderView::section {{
    background-color: {t.bg_header};
    color: {t.text_secondary};
    border: 1px solid {t.border};
    padding: 4px;
    font-weight: 600;
}}
QPlainTextEdit {{
    background-color: {t.bg_terminal};
    color: {t.text_primary};
    border: 1px solid {t.border};
    font-family: Menlo, "Cascadia Mono", Consolas, Monaco, "SF Mono", monospace;
    font-size: 11.5px;
}}
QProgressBar {{
    border: 1px solid {t.border_strong};
    border-radius: 4px;
    background-color: {t.bg_input};
    text-align: center;
    color: {t.text_primary};
}}
QProgressBar::chunk {{
    background-color: {t.btn_primary_bg};
}}
QStatusBar {{
    background-color: {t.bg_window};
    color: {t.text_secondary};
    border-top: 1px solid {t.border};
}}
"""
