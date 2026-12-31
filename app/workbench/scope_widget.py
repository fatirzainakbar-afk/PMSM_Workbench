#!/usr/bin/env python3
"""
PMSM Workbench — 60 FPS 多通道实时示波器 + 实时 FFT + 双光标测量 (pyqtgraph)
================================================================================
替代 VOFA+ 波形页，直接面向 20 kHz × 12 通道科研与工程调试：
  - 峰值保持降采样 (setDownsampling mode='peak') + clipToView，200,000 点满速 60 FPS 流畅渲染
  - 12 通道独立勾选、快捷视图预设（速度跟踪 / ADRC同步 / 电流电压 / 全部）、实时数值面板
  - 可切换双光标 (X1/X2) 自动计算 Δt、频率 1/Δt 与各选中通道 Δy
  - 可切换实时 FFT 频谱副图（Hanning 窗，自动标注主峰频率与幅值，一眼抓偏心/谐波峰）
  - 支持加载历史 .npz 文件直接离线复盘，以及一键导出当前视窗 .npz / .csv / .png
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import time
from typing import Any, Callable

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QScrollArea,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

import _app_paths as ap
import _telem_proto as tp
from workbench.live_engine import LiveTelemetryEngine
from workbench.theme import ThemeTokens, current_theme
from workbench.ui_utils import (
    DeviceBoundCombo,
    FlowLayout,
    LINK_CMD,
    LINK_DATA,
    LINK_NONE,
    apply_compact_combobox,
)

CHANNEL_PRESETS: dict[str, set[str]] = {
    "速度跟踪": {"spd_ref", "spd_meas", "spd_corr", "spd_obs", "spd_filt", "gt_spd"},
    "ADRC同步": {"spd_corr", "spd_obs", "spd_dist_obs", "iq_ref", "iq_sync", "gt_spd"},
    "电流电压": {"iq_ref", "iq_fbk", "id_fbk", "uq_ref", "ud_ref"},
    "三相内环": {"ia_fbk", "ib_fbk", "ic_fbk", "iq_ref", "iq_fbk"},
    "霍尔几何": {"spd_meas", "spd_obs", "step_period", "raw_sector", "elec_angle", "mech_angle"},
    "编码器": {"raw_count", "pos_in_rev", "elec_angle", "mech_angle", "gt_elec", "gt_mech", "step_period"},
    "真值对照": {"spd_ref", "spd_meas", "spd_corr", "spd_obs", "gt_spd", "elec_angle", "gt_elec", "obs_mode"},
}


class ScopeWidget(QWidget):
    """60 FPS 多通道实时示波器 + 实时 FFT + 双光标组件。"""

    sig_offline_changed = Signal(bool)

    def __init__(self, engine: LiveTelemetryEngine, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._engine = engine
        self._link_mask = LINK_NONE
        self._fw_has_data_telem = True
        self._board_has_bin32 = True
        self._board_has_jf4 = True
        self._board_foc_hz = 20000
        self._board_sensor_type: int | None = None
        self._board_has_adrc = True
        self._board_profile: Any = None
        self._board_tag: str = ""
        self._telem_groups: tuple[tp.TelemSchema, ...] = ()
        self._telem_commit_fn: Callable[[int, int, bool, bool], bool] | None = None
        self._paused = False
        self._offline_mode = False
        self._offline_title = ""
        self._offline_t = np.empty(0, dtype=np.float64)
        self._offline_data: dict[str, np.ndarray] = {}
        self._offline_names: list[str] = []
        self._offline_units: list[str] = []
        self._live_saved_state: dict[str, Any] | None = None
        self._col_names: list[str] = []
        self._col_units: list[str] = []
        self._checks: dict[str, QCheckBox] = {}
        self._swatches: dict[str, QFrame] = {}
        self._val_labels: dict[str, QLabel] = {}
        self._curves: dict[str, pg.PlotDataItem] = {}
        self._last_t = np.empty(0, dtype=np.float64)
        self._last_y: dict[str, np.ndarray] = {}
        self._last_drawn_frames = -1
        self._plot_dirty = True
        self._last_val_ts = 0.0
        self._last_fft_ts = 0.0
        self._last_badge_ts = 0.0
        self._last_badge_key: tuple[str, bool, str, bool] | None = None
        self._fps_val = 60
        self._hanning_cache: dict[int, tuple[np.ndarray, float]] = {}

        t = current_theme()
        pg.setConfigOptions(antialias=False, background=t.plot_bg, foreground=t.plot_fg)

        self._fft_debounce = QTimer(self)
        self._fft_debounce.setSingleShot(True)
        self._fft_debounce.setInterval(60)
        self._fft_debounce.timeout.connect(self._update_fft)

        self._timer = QTimer(self)
        self._timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._timer.setInterval(16)  # 默认 60 Hz 流畅重绘（支持 30 / 60 / 120 Hz 切换）
        self._timer.timeout.connect(self._on_tick)

        self._build_ui()
        self.apply_theme(t)
        self._sync_timer_state()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # --- 顶部工具条（流式折行，窄屏零横向溢出）---
        bar = FlowLayout(margin=0, h_spacing=6, v_spacing=4)

        self._lbl_telem_src = QLabel("遥测源:")
        bar.addWidget(self._lbl_telem_src)
        self.cb_group = DeviceBoundCombo()
        self._rebuild_group_items()
        self.cb_group.sync_confirmed(("off", 0), force=True)
        apply_compact_combobox(self.cb_group, min_chars=12, min_width=145, expanding=False)
        self.cb_group.set_commit_handler(self._on_group_commit)
        bar.addWidget(self.cb_group)

        self._lbl_telem_div = QLabel("分频:")
        bar.addWidget(self._lbl_telem_div)
        self.cb_div = DeviceBoundCombo()
        for d, lbl in ((1, "1 (20kHz)"), (2, "2 (10kHz)"), (4, "4 (5kHz)"), (10, "10 (2kHz)"), (20, "20 (1kHz)")):
            self.cb_div.addItem(lbl, d)
        self.cb_div.sync_confirmed(1, force=True)
        apply_compact_combobox(self.cb_div, min_chars=8, min_width=92, expanding=False)
        self.cb_div.set_commit_handler(self._on_div_commit)
        bar.addWidget(self.cb_div)

        self.btn_apply_telem = QPushButton("↻")
        self.btn_apply_telem.setMaximumWidth(28)
        self.btn_apply_telem.setToolTip("手动重发当前遥测组 (0x0106) 与分频 (0x011C) 到板卡（如板卡复位后）")
        self.btn_apply_telem.clicked.connect(self._on_resend_telem)
        bar.addWidget(self.btn_apply_telem)

        self._vsep_line = self._vsep()
        bar.addWidget(self._vsep_line)
        bar.addWidget(QLabel("时窗:"))
        self.cb_win = QComboBox()
        for ws, lbl in ((0.2, "0.2 s"), (0.5, "0.5 s"), (1.0, "1.0 s"), (2.0, "2.0 s"), (5.0, "5.0 s"), (10.0, "10.0 s"), (0.0, "全部")):
            self.cb_win.addItem(lbl, ws)
        self.cb_win.setCurrentIndex(3)  # 默认 2.0 s
        self.cb_win.currentIndexChanged.connect(self._mark_plot_dirty)
        bar.addWidget(self.cb_win)

        self._lbl_fps = QLabel("刷新:")
        bar.addWidget(self._lbl_fps)
        self.cb_fps = QComboBox()
        for fps, interval_ms, lbl in ((30, 33, "30 Hz"), (60, 16, "60 Hz"), (120, 8, "120 Hz")):
            self.cb_fps.addItem(lbl, (fps, interval_ms))
        self.cb_fps.setCurrentIndex(1)  # 默认 60 Hz
        self.cb_fps.setToolTip("示波器界面重绘帧率（仅影响显示流畅度，不影响 20 kHz 后台无损采数）")
        self.cb_fps.currentIndexChanged.connect(self._on_fps_changed)
        bar.addWidget(self.cb_fps)

        self.btn_pause = QPushButton("暂停")
        self.btn_pause.setCheckable(True)
        self.btn_pause.toggled.connect(self._on_pause_toggled)
        bar.addWidget(self.btn_pause)

        self.btn_clear = QPushButton("清屏")
        self.btn_clear.clicked.connect(self._on_clear)
        bar.addWidget(self.btn_clear)

        self.chk_autoy = QCheckBox("自动 Y")
        self.chk_autoy.setChecked(True)
        self.chk_autoy.toggled.connect(self._on_autoy_toggled)
        bar.addWidget(self.chk_autoy)

        self.chk_cursors = QCheckBox("双光标")
        self.chk_cursors.toggled.connect(self._on_toggle_cursors)
        bar.addWidget(self.chk_cursors)

        self.chk_fft = QCheckBox("FFT")
        self.chk_fft.setToolTip("显示/隐藏下方实时 FFT 频谱分析面板")
        self.chk_fft.toggled.connect(self._on_toggle_fft)
        bar.addWidget(self.chk_fft)

        self.btn_open_npz = QPushButton("载入")
        self.btn_open_npz.setToolTip("载入历史录波 .npz 文件进入离线复盘")
        self.btn_open_npz.clicked.connect(self._on_open_npz)
        bar.addWidget(self.btn_open_npz)

        self.btn_return_live = QPushButton("返回实时")
        self.btn_return_live.setVisible(False)
        self.btn_return_live.clicked.connect(self._on_return_live)
        bar.addWidget(self.btn_return_live)

        self.btn_export = QPushButton("导出")
        self.btn_export.setToolTip("导出当前示波器波形快照 (.npz / .csv)")
        self.btn_export.clicked.connect(self._on_export_snapshot)
        bar.addWidget(self.btn_export)

        root.addLayout(bar)

        # --- 主体：左侧通道面板 + 右侧波形与 FFT ---
        splitter = QSplitter(Qt.Orientation.Horizontal)

        # 左侧通道选择栏
        left = QWidget()
        left.setMinimumWidth(185)
        left.setMaximumWidth(265)
        llay = QVBoxLayout(left)
        llay.setContentsMargins(0, 0, 4, 0)
        llay.setSpacing(4)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(4)
        self.cb_preset = QComboBox()
        self.cb_preset.addItems(
            ["快捷视图...", "速度跟踪", "ADRC同步", "电流电压", "三相内环", "霍尔几何", "编码器", "真值对照", "全选", "清空"]
        )
        self.cb_preset.currentTextChanged.connect(self._on_preset_selected)
        preset_row.addWidget(self.cb_preset)
        llay.addLayout(preset_row)

        self.lbl_mode_badge = QLabel("实时流 | bin_adrc")
        self.lbl_mode_badge.setStyleSheet("color:#7DD3FC; font-weight:600; padding:2px 4px;")
        llay.addWidget(self.lbl_mode_badge)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._ch_container = QWidget()
        self._ch_layout = QVBoxLayout(self._ch_container)
        self._ch_layout.setContentsMargins(2, 2, 2, 2)
        self._ch_layout.setSpacing(3)
        self._ch_layout.addStretch(1)
        scroll.setWidget(self._ch_container)
        llay.addWidget(scroll, 1)

        # 光标与 FFT 摘要区
        self.lbl_cursor_info = QLabel("双光标未开启")
        self.lbl_cursor_info.setWordWrap(True)
        self.lbl_cursor_info.setStyleSheet(
            "background:#171E28; border:1px solid #2A3544; border-radius:4px; padding:6px; font-family:Menlo,monospace; font-size:11px; color:#CBD5E1;"
        )
        llay.addWidget(self.lbl_cursor_info)

        splitter.addWidget(left)

        # 右侧主示波器 + 可选 FFT 面板
        right_split = QSplitter(Qt.Orientation.Vertical)

        self.plot_main = pg.PlotWidget()
        self.plot_main.showGrid(x=True, y=True, alpha=0.25)
        self.plot_main.setLabel("bottom", "Time (FOC)", units="s")
        self.plot_main.setLabel("left", "Value")
        # 左侧通道面板已承担彩色图例、显隐开关与实时数值，画布内不叠加重复浮动图例以免遮挡波形
        self.plot_main.setClipToView(True)
        self.plot_main.setDownsampling(auto=True, mode="peak")
        self.plot_main.getViewBox().sigStateChanged.connect(self._on_viewbox_state_changed)

        # 双光标
        self.cursor1 = pg.InfiniteLine(pos=0.0, angle=90, movable=True, pen=pg.mkPen("#F59E0B", width=1.4, style=Qt.PenStyle.DashLine))
        self.cursor2 = pg.InfiniteLine(pos=0.1, angle=90, movable=True, pen=pg.mkPen("#EC4899", width=1.4, style=Qt.PenStyle.DashLine))
        self.cursor1.setVisible(False)
        self.cursor2.setVisible(False)
        self.cursor1.sigPositionChanged.connect(self._update_cursor_readout)
        self.cursor2.sigPositionChanged.connect(self._update_cursor_readout)
        self.plot_main.addItem(self.cursor1, ignoreBounds=True)
        self.plot_main.addItem(self.cursor2, ignoreBounds=True)

        right_split.addWidget(self.plot_main)

        # FFT 副图
        self.fft_panel = QWidget()
        fft_lay = QVBoxLayout(self.fft_panel)
        fft_lay.setContentsMargins(0, 2, 0, 0)
        fft_lay.setSpacing(2)
        fft_bar = QHBoxLayout()
        fft_bar.addWidget(QLabel("FFT 目标通道:"))
        self.cb_fft_ch = QComboBox()
        self.cb_fft_ch.currentTextChanged.connect(lambda _t: self._on_fft_channel_changed())
        fft_bar.addWidget(self.cb_fft_ch)
        self.lbl_fft_peak = QLabel("峰值: —")
        self.lbl_fft_peak.setStyleSheet("color:#FDE047; font-family:Menlo,monospace;")
        fft_bar.addWidget(self.lbl_fft_peak)
        fft_bar.addStretch(1)
        fft_lay.addLayout(fft_bar)

        self.plot_fft = pg.PlotWidget()
        self.plot_fft.showGrid(x=True, y=True, alpha=0.25)
        self.plot_fft.setLabel("bottom", "Frequency", units="Hz")
        self.plot_fft.setLabel("left", "Amplitude")
        self.plot_fft.setXRange(0, 500)
        self.fft_curve = self.plot_fft.plot([], [], pen=pg.mkPen("#38BDF8", width=1.4))
        fft_lay.addWidget(self.plot_fft)

        self.fft_panel.setVisible(False)
        right_split.addWidget(self.fft_panel)
        right_split.setSizes([600, 240])

        splitter.addWidget(right_split)
        splitter.setSizes([235, 980])
        root.addWidget(splitter, 1)
        self._update_cursor_availability()
        self.set_link_state(LINK_NONE)
        self.plot_main.enableAutoRange(axis="y", enable=self.chk_autoy.isChecked())

    @staticmethod
    def _vsep() -> QFrame:
        line = QFrame()
        line.setFrameShape(QFrame.Shape.VLine)
        line.setStyleSheet("color:#2B3646;")
        return line

    def apply_theme(self, t: ThemeTokens) -> None:
        """实时跟随深浅主题刷新示波器画布、坐标轴、高对比度曲线调色板、双光标与 FFT 副图。"""
        pg.setConfigOptions(background=t.plot_bg, foreground=t.plot_fg)
        for pw in (self.plot_main, self.plot_fft):
            pw.setBackground(t.plot_bg)
            pw.showGrid(x=True, y=True, alpha=t.plot_grid_alpha)
            for ax_name in ("bottom", "left"):
                ax = pw.getPlotItem().getAxis(ax_name)
                ax.setPen(pg.mkPen(t.plot_fg))
                ax.setTextPen(pg.mkPen(t.plot_fg))

        self.cursor1.setPen(pg.mkPen(t.cursor1_color, width=1.4, style=Qt.PenStyle.DashLine))
        self.cursor2.setPen(pg.mkPen(t.cursor2_color, width=1.4, style=Qt.PenStyle.DashLine))
        self.fft_curve.setPen(pg.mkPen(t.fft_curve_color, width=1.4))
        self.lbl_fft_peak.setStyleSheet(f"color:{t.fft_peak_fg}; font-family:Menlo,monospace;")
        self.lbl_cursor_info.setStyleSheet(
            f"background:{t.bg_card}; border:1px solid {t.border}; border-radius:4px; padding:6px; "
            f"font-family:Menlo,monospace; font-size:11px; color:{t.text_secondary};"
        )
        self._vsep_line.setStyleSheet(f"color:{t.border};")

        pal = t.scope_palette
        for idx, name in enumerate(self._col_names):
            color = pal[idx % len(pal)]
            if name in self._swatches:
                self._swatches[name].setStyleSheet(f"background-color: {color}; border-radius: 2px;")
            if name in self._checks:
                self._checks[name].setStyleSheet(f"QCheckBox {{ color: {color}; font-size: 12px; }}")
            if name in self._val_labels:
                self._val_labels[name].setStyleSheet(f"font-family:Menlo,monospace; font-size:11px; color:{t.text_primary};")
            if name in self._curves:
                self._curves[name].setPen(pg.mkPen(color=color, width=1.4))

        self._last_badge_key = None
        self._refresh_mode_badge_style(t)

    def _refresh_mode_badge_style(self, t: ThemeTokens) -> None:
        if self._offline_mode:
            self.lbl_mode_badge.setStyleSheet(f"color:{t.text_accent}; font-weight:600; padding:2px 4px;")
            return
        stats = self._engine.get_stats()
        if stats.protocol == "off":
            col = t.warn_fg if stats.connected else t.text_muted
            self.lbl_mode_badge.setStyleSheet(f"color:{col}; font-weight:600; padding:2px 4px;")
        elif not stats.connected:
            self.lbl_mode_badge.setStyleSheet(f"color:{t.text_muted}; font-weight:600; padding:2px 4px;")
        else:
            self.lbl_mode_badge.setStyleSheet(f"color:{t.text_accent}; font-weight:600; padding:2px 4px;")

    def _rebuild_channel_list(self, names: list[str], units: list[str]) -> None:
        self._col_names = list(names)
        self._col_units = list(units)
        for c in self._curves.values():
            self.plot_main.removeItem(c)
        self._curves.clear()
        self._checks.clear()
        self._swatches.clear()
        self._val_labels.clear()

        while self._ch_layout.count() > 0:
            item = self._ch_layout.takeAt(0)
            w = item.widget()
            if w is not None:
                w.deleteLater()

        self.cb_fft_ch.clear()
        default_on = (
            {"spd_ref", "spd_meas", "spd_corr", "spd_obs", "spd_dist_obs", "iq_ref", "iq_sync", "gt_spd"}
            if self._board_has_adrc
            else {"spd_ref", "spd_meas", "spd_filt", "iq_ref", "iq_fbk", "gt_spd"}
        )
        has_default_match = any(n in default_on for n in names)
        t = current_theme()
        pal = t.scope_palette

        for idx, name in enumerate(names):
            color = pal[idx % len(pal)]
            unit = units[idx] if idx < len(units) else ""
            row = QWidget()
            rlay = QHBoxLayout(row)
            rlay.setContentsMargins(2, 1, 2, 1)
            rlay.setSpacing(5)

            swatch = QFrame()
            swatch.setFixedSize(10, 4)
            swatch.setStyleSheet(f"background-color: {color}; border-radius: 2px;")
            rlay.addWidget(swatch)

            chk = QCheckBox(f"{name}" + (f" ({unit})" if unit else ""))
            chk.setChecked((name in default_on) if has_default_match else (idx < 4))
            chk.setStyleSheet(f"QCheckBox {{ color: {color}; font-size: 11.5px; }}")
            rlay.addWidget(chk, 1)

            val_lbl = QLabel("—")
            val_lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            val_lbl.setMinimumWidth(50)
            val_lbl.setStyleSheet(f"font-family:Menlo,monospace; font-size:10.5px; color:{t.text_primary};")
            rlay.addWidget(val_lbl)

            self._ch_layout.addWidget(row)
            self._swatches[name] = swatch
            self._checks[name] = chk
            self._val_labels[name] = val_lbl

            pen = pg.mkPen(color=color, width=1.4)
            curve = self.plot_main.plot([], [], name=name, pen=pen)
            curve.setVisible(chk.isChecked())
            chk.toggled.connect(lambda checked, c=curve, n=name: self._on_channel_toggled(n, c, checked))
            self._curves[name] = curve
            self.cb_fft_ch.addItem(name)

        self._ch_layout.addStretch(1)
        if "spd_obs" in names:
            self.cb_fft_ch.setCurrentText("spd_obs")
        elif "spd_filt" in names:
            self.cb_fft_ch.setCurrentText("spd_filt")
        elif "spd_meas" in names:
            self.cb_fft_ch.setCurrentText("spd_meas")
        self._refresh_preset_items()

    def stop_timer(self) -> None:
        self._timer.stop()
        self._fft_debounce.stop()

    def _sync_timer_state(self) -> None:
        """按页签可见性、实时流连接态与暂停态按需启停重绘定时器（空闲/切页零唤醒，配合 macOS App Nap）。"""
        has_data = bool(self._link_mask & LINK_DATA) or self._engine.is_connected()
        want_run = (
            self.isVisible()
            and (not self._offline_mode)
            and (not self._paused)
            and has_data
            and (self._engine.protocol != "off")
        )
        if want_run:
            want_type = Qt.TimerType.CoarseTimer if self._fps_val <= 30 else Qt.TimerType.PreciseTimer
            if self._timer.timerType() != want_type:
                self._timer.setTimerType(want_type)
            if not self._timer.isActive():
                self._timer.start()
        else:
            if self._timer.isActive():
                self._timer.stop()

    def showEvent(self, event: Any) -> None:
        super().showEvent(event)
        self._sync_timer_state()
        if not self._offline_mode:
            self._update_mode_badge(force=True)
            if not self._paused and (bool(self._link_mask & LINK_DATA) or self._engine.is_connected()):
                self._plot_dirty = True
                QTimer.singleShot(0, lambda: self._on_tick(force=True))

    def hideEvent(self, event: Any) -> None:
        super().hideEvent(event)
        self._sync_timer_state()

    def _update_mode_badge(self, stats: Any = None, *, force: bool = False, now: float | None = None) -> None:
        if self._offline_mode:
            return
        if stats is None:
            stats = self._engine.get_stats()
        if now is None:
            now = time.monotonic()
        badge_key = (stats.protocol, stats.connected, stats.schema_code, stats.recording)
        if force or badge_key != self._last_badge_key or (now - self._last_badge_ts) >= 0.20:
            self._last_badge_ts = now
            t = current_theme()
            if stats.protocol == "off":
                self.lbl_mode_badge.setText("板卡遥测已关闭 (0x0106=0)")
            elif not stats.connected:
                self.lbl_mode_badge.setText(f"未连接 DATA | {stats.schema_code}")
            else:
                rec_tag = f" | ● 录波中 ({stats.recorded_frames})" if stats.recording else ""
                self.lbl_mode_badge.setText(f"实时流 | {stats.schema_code} ({stats.eff_hz:.0f} Hz){rec_tag}")
            if badge_key != self._last_badge_key:
                self._last_badge_key = badge_key
                self._refresh_mode_badge_style(t)

    def is_offline_mode(self) -> bool:
        return self._offline_mode

    def _sync_return_live_btn(self) -> None:
        self.btn_return_live.setVisible(self._offline_mode)
        self.btn_return_live.setText("返回实时" if (self._link_mask & LINK_DATA) else "关闭复盘")

    def _set_offline_mode(self, active: bool) -> None:
        prev = self._offline_mode
        self._offline_mode = bool(active)
        self._sync_telem_bar_state()
        self._sync_return_live_btn()
        self._sync_timer_state()
        if prev != self._offline_mode:
            self.sig_offline_changed.emit(self._offline_mode)

    def set_telem_commit_handler(self, fn: Callable[[int, int, bool, bool], bool]) -> None:
        """注入经 CMD 写板卡 0x0106/0x011C 的同步提交器 (group_id, div, write_group, write_div) -> ack_ok。"""
        self._telem_commit_fn = fn

    def _rebuild_group_items(self) -> None:
        """完全按 SessionCapabilities / od_profile.json 声明的遥测组构建下拉列表（零板型硬编码）。"""
        schemas = self._telem_groups
        if not schemas:
            schemas = tuple(
                tp.list_telem_schemas(
                    profile=self._board_profile,
                    has_bin32=self._board_has_bin32,
                    has_jf4=self._board_has_jf4,
                    sensor_type=self._board_sensor_type,
                    has_adrc=self._board_has_adrc,
                )
            )
        items: list[tuple[str, Any]] = [("0: OFF (板卡遥测已关闭)", ("off", 0))]
        for sc in schemas:
            proto = "bin32" if sc.is_binary else "justfloat"
            items.append((sc.display_label, (proto, sc.group_id)))
        self.cb_group.set_items(items, fallback_data=("off", 0))

    def set_board_caps(
        self,
        *,
        foc_freq_hz: int = 20000,
        has_bin32: bool = True,
        has_jf4: bool = True,
        sensor_type: int | None = None,
        has_adrc: bool = True,
        profile: Any = None,
        telem_groups: tuple[tp.TelemSchema, ...] = (),
    ) -> None:
        """按 0xFE00 系统自描述与外部 od_profile.json 更新分频频率标签、遥测下拉项与快捷视图。"""
        self._board_has_bin32 = bool(has_bin32)
        self._board_has_jf4 = bool(has_jf4)
        self._board_sensor_type = sensor_type
        self._board_has_adrc = bool(has_adrc)
        self._board_profile = profile
        self._telem_groups = tuple(telem_groups)
        self._engine.set_board_context(
            sensor_type=sensor_type,
            has_adrc=self._board_has_adrc,
            profile=profile,
        )
        self._rebuild_group_items()

        if foc_freq_hz > 0:
            self._board_foc_hz = int(foc_freq_hz)
            for i in range(self.cb_div.count()):
                d = int(self.cb_div.itemData(i))
                hz = self._board_foc_hz / max(1, d)
                if hz < 1000.0:
                    hz_s = f"{int(round(hz))}Hz" if abs(hz - round(hz)) < 1e-6 else f"{hz:.1f}Hz"
                elif abs(hz % 1000.0) < 1e-6:
                    hz_s = f"{int(round(hz // 1000))}kHz"
                else:
                    hz_s = f"{hz / 1000.0:g}kHz"
                self.cb_div.setItemText(i, f"{d} ({hz_s})")
        self.set_link_state(self._link_mask)
        self._refresh_preset_items()

    def _refresh_preset_items(self) -> None:
        """依据板卡能力、声明遥测组字段与当前流实际通道动态仅展示可用的快捷视图（零板型硬编码）。"""
        col_set = set(self._col_names)
        declared_cols: set[str] = set()
        for sc in self._telem_groups:
            declared_cols.update(f.name for f in sc.fields)
        is_hall_ok = self._board_sensor_type in (None, 1)
        is_enc_ok = self._board_sensor_type in (None, 2, 4)
        has_gt_cols = bool({"gt_spd", "gt_elec", "gt_mech"} & (col_set | declared_cols))
        ordered_presets = ("速度跟踪", "ADRC同步", "电流电压", "三相内环", "霍尔几何", "编码器", "真值对照")
        want_items: list[str] = ["快捷视图..."]
        for txt in ordered_presets:
            cap_ok = True
            if txt == "ADRC同步":
                cap_ok = self._board_has_adrc
            elif txt == "霍尔几何":
                cap_ok = is_hall_ok
            elif txt == "编码器":
                cap_ok = is_enc_ok
            elif txt == "真值对照":
                cap_ok = has_gt_cols
            col_ok = (not col_set) or bool(CHANNEL_PRESETS[txt] & col_set)
            if cap_ok and col_ok:
                want_items.append(txt)
        want_items.extend(("全选", "清空"))

        cur_items = [self.cb_preset.itemText(i) for i in range(self.cb_preset.count())]
        if cur_items == want_items:
            return
        self.cb_preset.blockSignals(True)
        self.cb_preset.clear()
        self.cb_preset.addItems(want_items)
        self.cb_preset.setCurrentIndex(0)
        self.cb_preset.blockSignals(False)

    def apply_capabilities(self, caps: Any) -> None:
        """按统一五源策略快照投影示波器通道态、扩展遥测组 (0xFE2E bit1) 与工具条显隐。"""
        ui = caps.ui
        ident = getattr(caps, "identity", None)
        prof = getattr(ui, "board_profile", None)
        self._board_tag = (
            (ident.board_tag_str if ident is not None and getattr(ident, "board_tag_str", "") else "")
            or (str(getattr(prof, "board_tag", "") or "").strip() if prof is not None else "")
        )
        self._fw_has_data_telem = bool(caps.engine.fw_has_data_telem)
        self.set_link_state(int(caps.links.link_mask))
        self.set_board_caps(
            foc_freq_hz=ui.foc_freq_hz,
            has_bin32=ui.has_bin32,
            has_jf4=ui.has_jf4,
            sensor_type=ui.sensor_type,
            has_adrc=ui.has_adrc,
            profile=prof,
            telem_groups=getattr(ui, "telem_groups", ()),
        )

    def _sync_telem_bar_state(self) -> None:
        """依据固件 DATA_TELEM 能力、实时/离线复盘状态与 CMD 连接态同步示波器顶栏控件显隐与启停。"""
        has_data = bool(self._link_mask & LINK_DATA)
        show_telem = bool(self._fw_has_data_telem) and (not self._offline_mode or has_data)
        for w in (
            self._lbl_telem_src,
            self.cb_group,
            self._lbl_telem_div,
            self.cb_div,
            self.btn_apply_telem,
            self._vsep_line,
        ):
            w.setVisible(show_telem)

        show_live_ctl = not self._offline_mode
        for w in (self._lbl_fps, self.cb_fps, self.btn_pause):
            w.setVisible(show_live_ctl)

        can_cmd = bool(self._link_mask & LINK_CMD) and show_telem
        self.cb_group.setEnabled(can_cmd)
        if can_cmd:
            self.cb_group.setToolTip(
                "与板卡 0x0106 实时同步；仅列出当前固件支持的遥测源，选中经 CMD 下发收到 ACK 后生效"
            )
        else:
            self.cb_group.setToolTip("需先连接 CMD (Modbus) 串口；如需零握手通用 JustFloat/CSV 波形请切至「串口终端」页")

        self.cb_div.setEnabled(can_cmd)
        self.cb_div.setToolTip("选中经 CMD 下发 0x011C，收到固件 ACK 后生效" if can_cmd else "需先连接 CMD (Modbus) 串口")
        self.btn_apply_telem.setEnabled(can_cmd)
        self.btn_apply_telem.setToolTip(
            "手动重发当前遥测组 (0x0106) 与分频 (0x011C) 到板卡（如板卡复位后）" if can_cmd else "需先连接 CMD (Modbus) 串口"
        )

    def set_link_state(self, link_mask: int) -> None:
        """按通信通道位掩码门控遥测源、分频与重发按钮。"""
        self._link_mask = int(link_mask)
        self._sync_telem_bar_state()
        self._sync_return_live_btn()
        self._sync_timer_state()
        self._update_mode_badge(force=True)

    def sync_telem_ui(self, group_id: int = -1, div: int = -1) -> None:
        """幂等同步板卡 0x0106/0x011C 到示波器下拉框与本地解码引擎（值未变时不清空环形缓冲）。"""
        if group_id >= 0:
            target_data = None
            for i in range(self.cb_group.count()):
                data = self.cb_group.itemData(i)
                if data is not None and data[1] == group_id:
                    target_data = data
                    break
            if target_data is not None:
                self.cb_group.sync_confirmed(target_data)
            if group_id == 0:
                if self._engine.protocol != "off":
                    self._engine.configure_stream(protocol="off", schema_id=0, clear_ring=True)
                    if not self._offline_mode:
                        self._clear_plot_display()
                    self._last_drawn_frames = -1
                    self._plot_dirty = True
            else:
                if self._engine.protocol == "off" or self._engine.schema_id != group_id or getattr(self._engine, "_reconfig_active", False):
                    self._engine.configure_stream(schema_id=group_id, clear_ring=True)
                    self._last_drawn_frames = -1
                    self._plot_dirty = True
        if div >= 1:
            self.cb_div.sync_confirmed(div)
            if self._engine.div != div:
                self._engine.configure_stream(div=div, clear_ring=False)
                self._last_drawn_frames = -1
                self._plot_dirty = True
        self._sync_timer_state()
        self._update_mode_badge(force=True)

    def _on_viewbox_state_changed(self, vb: Any) -> None:
        """实时模式下若用户手动拖拽/缩放 Y 轴导致 ViewBox 关闭自动 Y，同步取消勾选框避免状态失真。"""
        if self._offline_mode or getattr(self, "_syncing_autoy", False):
            return
        auto_enabled = vb.autoRangeEnabled()
        if isinstance(auto_enabled, (list, tuple)) and len(auto_enabled) >= 2:
            vb_y_auto = bool(auto_enabled[1])
            if not vb_y_auto and self.chk_autoy.isChecked():
                self.chk_autoy.blockSignals(True)
                self.chk_autoy.setChecked(False)
                self.chk_autoy.blockSignals(False)

    def _fit_y_to_visible(self) -> None:
        """按当前可见通道与当前 X 视窗重算并缩放 Y 轴（勾选增大、取消勾选立即回缩，不改 X 轴缩放）。"""
        if not self.chk_autoy.isChecked():
            return
        t = self._offline_t if self._offline_mode else self._last_t
        src = self._offline_data if self._offline_mode else self._last_y
        if len(t) == 0:
            return

        vb = self.plot_main.getViewBox()
        xr = vb.viewRange()[0]
        i0 = int(np.searchsorted(t, float(xr[0]), side="left"))
        i1 = int(np.searchsorted(t, float(xr[1]), side="right"))
        if i1 - i0 < 2:
            i0, i1 = 0, len(t)

        ymin = float("inf")
        ymax = float("-inf")
        for name, chk in self._checks.items():
            if not chk.isChecked() or name not in src:
                continue
            seg = src[name][i0:i1]
            if len(seg) == 0:
                continue
            lo = float(np.nanmin(seg))
            hi = float(np.nanmax(seg))
            if np.isfinite(lo) and lo < ymin:
                ymin = lo
            if np.isfinite(hi) and hi > ymax:
                ymax = hi

        self._syncing_autoy = True
        try:
            if np.isfinite(ymin) and np.isfinite(ymax):
                span = ymax - ymin
                pad = (0.06 * span) if span > 1e-6 else max(0.05, abs(ymax) * 0.1 + 0.05)
                self.plot_main.setYRange(ymin - pad, ymax + pad, padding=0.0)
            # 在实时模式下维持 ViewBox 自动 Y 跟踪；在离线模式下用上述精确可见区间重算即可
            if not self._offline_mode:
                self.plot_main.enableAutoRange(axis="y", enable=True)
        finally:
            self._syncing_autoy = False

    def _on_autoy_toggled(self, checked: bool) -> None:
        self._syncing_autoy = True
        try:
            self.plot_main.enableAutoRange(axis="y", enable=checked and not self._offline_mode)
        finally:
            self._syncing_autoy = False
        if checked:
            self._fit_y_to_visible()
        self._plot_dirty = True

    def _on_channel_toggled(self, name: str, curve: pg.PlotDataItem, checked: bool) -> None:
        curve.setVisible(checked)
        if checked and len(self._last_t) > 0:
            if name in self._last_y:
                curve.setData(self._last_t, self._last_y[name])
            elif self._offline_mode and name in self._offline_data:
                self._last_y[name] = self._offline_data[name]
                curve.setData(self._offline_t, self._offline_data[name])
        elif not checked:
            # 隐藏时清掉不可见曲线的点缓存，确保实时/离线自动 Y 缩放彻底忽略已取消通道
            curve.setData([], [])
        self._plot_dirty = True
        if self.chk_autoy.isChecked():
            self._fit_y_to_visible()
        if self.chk_cursors.isChecked():
            self._update_cursor_readout()

    def _on_fft_channel_changed(self) -> None:
        if not self.fft_panel.isVisible():
            return
        ch = self.cb_fft_ch.currentText()
        if ch and ch not in self._last_y:
            if self._offline_mode and ch in self._offline_data:
                self._last_y[ch] = self._offline_data[ch]
            elif not self._offline_mode:
                win_s = float(self.cb_win.currentData())
                t_arr, d = self._engine.ring.snapshot(window_s=(win_s if win_s > 0.0 else None), selected=[ch])
                if len(t_arr) > 0 and ch in d:
                    self._last_t = t_arr
                    self._last_y[ch] = d[ch]
        self._update_fft()

    def _save_live_state_if_needed(self) -> None:
        """进入离线复盘前保存当前实时示波器完整状态，供「返回实时」原样恢复。"""
        if self._offline_mode or self._live_saved_state is not None:
            return
        self._live_saved_state = {
            "win_idx": self.cb_win.currentIndex(),
            "paused": self._paused,
            "autoy": self.chk_autoy.isChecked(),
            "cursors": self.chk_cursors.isChecked(),
            "fft": self.chk_fft.isChecked(),
            "fft_ch": self.cb_fft_ch.currentText(),
            "checked": {name: chk.isChecked() for name, chk in self._checks.items()},
        }

    def _clear_plot_display(self) -> None:
        """清空当前画布曲线与实时数值显示（不影响后台硬件连接）。"""
        self._last_t = np.empty(0, dtype=np.float64)
        self._last_y = {}
        for c in self._curves.values():
            c.setData([], [])
        for lbl in self._val_labels.values():
            lbl.setText("—")

    def _update_cursor_availability(self) -> None:
        """双光标仅在暂停态或离线复盘态可用；实时滚动中置灰禁用并自动收起，避免绝对坐标漂出视窗。"""
        can_use = self._offline_mode or self._paused
        self.chk_cursors.setEnabled(can_use)
        if can_use:
            self.chk_cursors.setToolTip("开启双光标测量 Δt / 1/Δt / Δy 及光标区间精准 FFT")
            if not self.chk_cursors.isChecked():
                self.lbl_cursor_info.setText("双光标未开启（勾选即可测量）")
        else:
            self.chk_cursors.setToolTip("双光标仅在「暂停」或「离线复盘」时可用")
            if self.chk_cursors.isChecked():
                self.chk_cursors.setChecked(False)
            else:
                self.cursor1.setVisible(False)
                self.cursor2.setVisible(False)
            self.lbl_cursor_info.setText("实时滚动中（点击「暂停」后可开启双光标）")

    def _on_return_live(self) -> None:
        self._offline_title = ""
        self._offline_t = np.empty(0, dtype=np.float64)
        self._offline_data = {}
        self._offline_names = []
        self._offline_units = []
        self.btn_pause.setEnabled(True)
        self._set_offline_mode(False)

        # 先恢复实时通道列表，再原样恢复进入复盘前的时窗、勾选、暂停、光标与 FFT 状态
        names, units = self._engine.ring.columns()
        if names != self._col_names:
            self._rebuild_channel_list(names, units)

        saved = self._live_saved_state
        self._live_saved_state = None
        want_cursors = False
        self.chk_cursors.setChecked(False)
        if saved is not None:
            self.cb_win.setCurrentIndex(int(saved["win_idx"]))
            self.chk_autoy.setChecked(bool(saved["autoy"]))
            self.btn_pause.setChecked(bool(saved["paused"]))
            for name, chk in self._checks.items():
                if name in saved["checked"]:
                    chk.setChecked(bool(saved["checked"][name]))
            self._update_cursor_availability()
            want_cursors = bool(self._paused and saved["cursors"])
            self.chk_fft.setChecked(bool(saved["fft"]))
            if saved["fft_ch"] and saved["fft_ch"] in self._checks:
                self.cb_fft_ch.setCurrentText(str(saved["fft_ch"]))
        else:
            if self.cb_win.currentIndex() == self.cb_win.count() - 1:
                self.cb_win.setCurrentIndex(3)  # 默认回 2.0 s
            self.btn_pause.setChecked(False)
            self._update_cursor_availability()

        self._on_tick(force=True)
        self._syncing_autoy = True
        try:
            self.plot_main.enableAutoRange(axis="y", enable=self.chk_autoy.isChecked())
        finally:
            self._syncing_autoy = False
        self._sync_timer_state()
        if want_cursors:
            self.chk_cursors.setChecked(True)

    def _exit_offline_for_live_cfg(self) -> None:
        if self._offline_mode and self._live_saved_state is not None:
            self.cb_win.setCurrentIndex(int(self._live_saved_state["win_idx"]))
        self._live_saved_state = None
        self.btn_pause.setEnabled(True)
        self._set_offline_mode(False)
        self._update_cursor_availability()
        self._syncing_autoy = True
        try:
            self.plot_main.enableAutoRange(axis="y", enable=self.chk_autoy.isChecked())
        finally:
            self._syncing_autoy = False

    def _mark_plot_dirty(self, *_args: Any) -> None:
        self._plot_dirty = True

    def _on_fps_changed(self) -> None:
        data = self.cb_fps.currentData()
        if not data:
            return
        fps, interval_ms = data
        self._fps_val = int(fps)
        self._timer.setInterval(max(4, int(interval_ms)))
        self._sync_timer_state()
        self._plot_dirty = True

    def _on_group_commit(self, proposed_data: Any, _text: str) -> bool:
        _proto, gid = proposed_data
        cur_div = int(self.cb_div.confirmed_data() or self.cb_div.currentData() or 1)
        if not self._fw_has_data_telem or not (self._link_mask & LINK_CMD) or self._telem_commit_fn is None:
            return False
        if gid > 0:
            self._engine.ensure_dtr()
        self._engine.begin_reconfig()
        try:
            ok = bool(self._telem_commit_fn(int(gid), cur_div, True, gid > 0))
        except Exception:
            self._engine.cancel_reconfig()
            raise
        if not ok:
            self._engine.cancel_reconfig()
            return False
        self._exit_offline_for_live_cfg()
        self._engine.flush_rx()
        if gid == 0:
            self._engine.configure_stream(protocol="off", schema_id=0, div=cur_div, clear_ring=True)
            self._clear_plot_display()
        else:
            self._engine.configure_stream(schema_id=int(gid), div=cur_div, clear_ring=True)
            self._clear_plot_display()
        self._last_drawn_frames = -1
        self._plot_dirty = True
        self._sync_timer_state()
        self._update_mode_badge(force=True)
        return True

    def _on_div_commit(self, proposed_data: Any, _text: str) -> bool:
        new_div = int(proposed_data)
        if not self._fw_has_data_telem or not (self._link_mask & LINK_CMD) or self._telem_commit_fn is None:
            return False
        cur_group = self.cb_group.confirmed_data() or self.cb_group.currentData()
        cur_gid = int(cur_group[1]) if cur_group is not None else 0
        self._engine.arm_skip_next_drop()
        ok = bool(self._telem_commit_fn(max(0, cur_gid), new_div, False, True))
        if not ok:
            return False
        self._exit_offline_for_live_cfg()
        self._engine.configure_stream(div=new_div, clear_ring=False)
        self._last_drawn_frames = -1
        self._plot_dirty = True
        self._sync_timer_state()
        self._update_mode_badge(force=True)
        return True

    def _on_resend_telem(self) -> None:
        if not self._fw_has_data_telem or not (self._link_mask & LINK_CMD) or self._telem_commit_fn is None:
            return
        cur_group = self.cb_group.confirmed_data() or self.cb_group.currentData()
        cur_div = int(self.cb_div.confirmed_data() or self.cb_div.currentData() or 1)
        if cur_group is None:
            return
        _proto, gid = cur_group
        if gid > 0:
            self._engine.ensure_dtr()
        self._engine.begin_reconfig()
        try:
            ok = bool(self._telem_commit_fn(int(gid), cur_div, True, gid > 0))
        except Exception:
            self._engine.cancel_reconfig()
            raise
        if ok:
            self._exit_offline_for_live_cfg()
            self._engine.flush_rx()
            if gid == 0:
                self._engine.configure_stream(protocol="off", schema_id=0, div=cur_div, clear_ring=True)
            else:
                self._engine.configure_stream(schema_id=int(gid), div=cur_div, clear_ring=True)
            self._clear_plot_display()
            self._last_drawn_frames = -1
            self._plot_dirty = True
            self._sync_timer_state()
            self._update_mode_badge(force=True)
        else:
            self._engine.cancel_reconfig()

    def _on_pause_toggled(self, checked: bool) -> None:
        self._paused = checked
        self.btn_pause.setText("继续" if checked else "暂停")
        self._update_cursor_availability()
        if checked and not self._offline_mode and self._engine.protocol != "off":
            # 暂停瞬间取一帧全分辨率窗口快照，确保放大、双光标与 FFT 均为 100% 无损原始采样点
            win_s = float(self.cb_win.currentData())
            t_full, d_full = self._engine.ring.snapshot(
                window_s=(win_s if win_s > 0.0 else None),
                selected=list(self._col_names),
            )
            if len(t_full) > 0:
                self._last_t = t_full
                self._last_y = d_full
                for name, chk in self._checks.items():
                    if chk.isChecked() and name in d_full and name in self._curves:
                        self._curves[name].setData(t_full, d_full[name])
                if self.fft_panel.isVisible():
                    self._update_fft()
        elif not checked:
            self._syncing_autoy = True
            try:
                self.plot_main.enableAutoRange(axis="y", enable=self.chk_autoy.isChecked() and not self._offline_mode)
            finally:
                self._syncing_autoy = False
            self._plot_dirty = True
        self._sync_timer_state()

    def _on_clear(self) -> None:
        if self._offline_mode and self._live_saved_state is not None:
            self.cb_win.setCurrentIndex(int(self._live_saved_state["win_idx"]))
        self._live_saved_state = None
        self._offline_title = ""
        self._offline_t = np.empty(0, dtype=np.float64)
        self._offline_data = {}
        self.btn_pause.setEnabled(True)
        self._set_offline_mode(False)
        self._update_cursor_availability()
        self._engine.ring.clear()
        self._engine.reset_counters()
        self._clear_plot_display()
        self._last_drawn_frames = -1
        self._plot_dirty = True
        self._sync_timer_state()
        self._update_mode_badge(force=True)

    def _on_toggle_cursors(self, checked: bool) -> None:
        can_use = self._offline_mode or self._paused
        if checked and not can_use:
            self.chk_cursors.blockSignals(True)
            self.chk_cursors.setChecked(False)
            self.chk_cursors.blockSignals(False)
            self.cursor1.setVisible(False)
            self.cursor2.setVisible(False)
            self.lbl_cursor_info.setText("实时滚动中（点击「暂停」后可开启双光标）")
            return
        self.cursor1.setVisible(checked)
        self.cursor2.setVisible(checked)
        if checked and len(self._last_t) >= 2:
            xr = self.plot_main.getViewBox().viewRange()[0]
            lo = max(float(self._last_t[0]), float(xr[0]))
            hi = min(float(self._last_t[-1]), float(xr[1]))
            if hi - lo < 1e-4:
                lo, hi = float(self._last_t[0]), float(self._last_t[-1])
            span = max(1e-4, hi - lo)
            self.cursor1.setValue(lo + 0.30 * span)
            self.cursor2.setValue(lo + 0.70 * span)
            self._update_cursor_readout()
        elif not checked:
            self.lbl_cursor_info.setText(
                "双光标未开启（勾选即可测量）" if can_use else "实时滚动中（点击「暂停」后可开启双光标）"
            )
            if self.fft_panel.isVisible():
                self._update_fft()

    def _on_toggle_fft(self, checked: bool) -> None:
        self.fft_panel.setVisible(checked)
        if checked:
            self._on_fft_channel_changed()

    def _on_preset_selected(self, text: str) -> None:
        if text == "快捷视图...":
            return
        if text == "全选":
            for chk in self._checks.values():
                chk.setChecked(True)
        elif text == "清空":
            for chk in self._checks.values():
                chk.setChecked(False)
        elif text in CHANNEL_PRESETS:
            want = CHANNEL_PRESETS[text]
            if any(name in want for name in self._checks):
                for name, chk in self._checks.items():
                    chk.setChecked(name in want)
        self.cb_preset.setCurrentIndex(0)

    def load_npz_file(self, path: str | Path) -> None:
        """将任意采集产出的 .npz 文件直接加载进示波器做交互复盘与 FFT 分析（不干扰后台实时流）。"""
        p = Path(path)
        if not p.is_file():
            return
        z = np.load(p, allow_pickle=False)
        if "t_foc_s" not in z:
            return
        t_arr = np.asarray(z["t_foc_s"], dtype=np.float64)
        skip = {"t_foc_s", "rx_t_s", "phase", "seq", "foc_tick"}
        cols: dict[str, np.ndarray] = {}
        units: dict[str, str] = {}
        for k in z.files:
            if k in skip:
                continue
            arr = z[k]
            if arr.ndim != 1 or len(arr) != len(t_arr):
                continue
            if not np.issubdtype(arr.dtype, np.number):
                continue
            parts = k.rsplit("_", 1)
            if len(parts) == 2 and parts[1] in ("PU", "deg", "ticks", "ms", "code", "idx", "sign", "bits"):
                short, unit = parts[0], parts[1]
            else:
                short, unit = k, ""
            cols[short] = arr.astype(np.float64)
            units[short] = unit
        self._save_live_state_if_needed()
        self._offline_title = p.name
        self._offline_t = t_arr
        self._offline_data = cols
        self._offline_names = list(cols.keys())[:16]
        self._offline_units = [units.get(k, "") for k in self._offline_names]
        self._set_offline_mode(True)
        self.cb_win.setCurrentIndex(self.cb_win.count() - 1)  # 全部
        self.btn_pause.setChecked(False)
        self.btn_pause.setEnabled(False)
        self._update_cursor_availability()
        self._on_tick(force=True)

    def _on_open_npz(self) -> None:
        bdir = ap.board_archive_dir(self._board_tag, create=False) if self._board_tag else ap.measurements_dir()
        default_dir = str(bdir if bdir.is_dir() else ap.measurements_dir())
        fn, _ = QFileDialog.getOpenFileName(self, "打开科研采集 .npz 文件", default_dir, "NumPy Archive (*.npz)")
        if fn:
            self.load_npz_file(fn)

    def _on_export_snapshot(self) -> None:
        if not self._offline_mode and not self._paused:
            win_s = float(self.cb_win.currentData())
            exp_t, exp_y = self._engine.ring.snapshot(
                window_s=(win_s if win_s > 0.0 else None),
                selected=list(self._col_names),
            )
        else:
            exp_t, exp_y = self._last_t, self._last_y
        if len(exp_t) == 0:
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        default_dir = ap.scope_snap_archive_dir(self._board_tag or "GENERIC", create=True)
        fn, _ = QFileDialog.getSaveFileName(
            self,
            "导出当前示波器窗口快照",
            str(default_dir / f"scope_snap_{stamp}.npz"),
            "NumPy Archive (*.npz);;CSV (*.csv)",
        )
        if not fn:
            return
        p = Path(fn)
        if p.suffix.lower() == ".csv":
            import csv

            keys = list(exp_y.keys())
            with p.open("w", newline="", encoding="utf-8") as fp:
                w = csv.writer(fp)
                w.writerow(["t_foc_s", *keys])
                for i in range(len(exp_t)):
                    w.writerow([f"{exp_t[i]:.6f}", *[f"{exp_y[k][i]:.6f}" for k in keys]])
        else:
            save_d: dict[str, Any] = {"t_foc_s": exp_t}
            save_d.update(exp_y)
            np.savez_compressed(p, **save_d)

    def _update_cursor_readout(self) -> None:
        if not self.chk_cursors.isChecked() or len(self._last_t) < 2:
            return
        x1 = float(self.cursor1.value())
        x2 = float(self.cursor2.value())
        dt = abs(x2 - x1)
        freq_s = f"{(1.0 / dt):.2f} Hz" if dt > 1e-6 else "∞"
        i1 = int(np.clip(np.searchsorted(self._last_t, x1), 0, len(self._last_t) - 1))
        i2 = int(np.clip(np.searchsorted(self._last_t, x2), 0, len(self._last_t) - 1))
        lines = [f"X1={self._last_t[i1]:.4f}s  X2={self._last_t[i2]:.4f}s", f"Δt={dt * 1000:.2f} ms ({freq_s})"]
        shown = 0
        for name, chk in self._checks.items():
            if chk.isChecked() and name in self._last_y and shown < 5:
                y = self._last_y[name]
                lines.append(f"{name:<11s}: {y[i1]:+.4f} → {y[i2]:+.4f} (Δ={y[i2] - y[i1]:+.4f})")
                shown += 1
        self.lbl_cursor_info.setText("\n".join(lines))
        if self.fft_panel.isVisible():
            self._fft_debounce.start()

    def _update_fft(
        self,
        *,
        t_override: np.ndarray | None = None,
        y_override: np.ndarray | None = None,
    ) -> None:
        t = self._last_t if t_override is None else t_override
        if not self.fft_panel.isVisible() or len(t) < 64:
            return
        if y_override is not None:
            y = y_override
        else:
            ch = self.cb_fft_ch.currentText()
            if ch not in self._last_y:
                return
            y = self._last_y[ch]
        if len(y) < 64:
            return
        # 仅取前 512 点估计步长，避免 200k 点全量 np.median(np.diff(t)) 的排序开销
        dt_n = min(len(t), 512)
        dt = float(np.median(np.diff(t[:dt_n])))
        if dt <= 0.0:
            return
        # 若开启双光标，对光标区间做精准 FFT；否则对整个当前视窗做 FFT
        if self.chk_cursors.isChecked():
            lo, hi = sorted((float(self.cursor1.value()), float(self.cursor2.value())))
            i0 = int(np.searchsorted(t, lo))
            i1 = int(np.searchsorted(t, hi))
            if i1 - i0 >= 64:
                y = y[i0:i1]
        # 截断至不超过 65536 的最大 2^k 长度，强制命中 Radix-2 FFT 快速路径并复用 Hanning 窗
        n_raw = min(len(y), 65536)
        n_fft = 1 << (n_raw.bit_length() - 1)
        if n_fft < 64:
            return
        y_seg = np.asarray(y[-n_fft:], dtype=np.float64)
        y0 = y_seg - float(np.mean(y_seg))
        cached = self._hanning_cache.get(n_fft)
        if cached is None:
            win = np.hanning(n_fft)
            norm = float(2.0 / np.sum(win))
            if len(self._hanning_cache) >= 16:
                self._hanning_cache.clear()
            self._hanning_cache[n_fft] = (win, norm)
        else:
            win, norm = cached
        spec = np.abs(np.fft.rfft(y0 * win)) * norm
        freqs = np.fft.rfftfreq(n_fft, d=dt)
        self.fft_curve.setData(freqs, spec)
        if len(spec) > 2:
            pk = int(np.argmax(spec[1:])) + 1
            self.lbl_fft_peak.setText(f"主峰: {freqs[pk]:.2f} Hz  幅值={spec[pk]:.5f}  (N={n_fft}, fs={1.0 / dt:.0f} Hz)")

    def _on_tick(self, force: bool = False) -> None:
        if self._offline_mode:
            if not force:
                return
            if self._offline_names != self._col_names:
                self._rebuild_channel_list(self._offline_names, self._offline_units)
            self.lbl_mode_badge.setText(f"离线复盘 | {self._offline_title} ({len(self._offline_t)} pts)")
            self._refresh_mode_badge_style(current_theme())
            self._last_t = self._offline_t
            self._last_y = dict(self._offline_data)
            for name, lbl in self._val_labels.items():
                if name in self._offline_data and len(self._offline_data[name]) > 0:
                    lbl.setText(f"{self._offline_data[name][-1]:+.4f}")
            if len(self._offline_t) > 0:
                for name, chk in self._checks.items():
                    if chk.isChecked() and name in self._offline_data and name in self._curves:
                        self._curves[name].setData(self._offline_t, self._offline_data[name])
                self.plot_main.setXRange(float(self._offline_t[0]), float(self._offline_t[-1]), padding=0.02)
                if self.chk_autoy.isChecked():
                    self._fit_y_to_visible()
                if self.chk_cursors.isChecked():
                    self._update_cursor_readout()
                if self.fft_panel.isVisible():
                    self._update_fft()
            return

        names, units = self._engine.ring.columns()
        if names != self._col_names:
            self._rebuild_channel_list(names, units)
            self._plot_dirty = True

        now = time.monotonic()
        stats = self._engine.get_stats()
        self._update_mode_badge(stats, force=force, now=now)

        if stats.protocol == "off":
            return

        if self._paused and not force:
            return

        # 若既无新采样帧也无视图状态变更，直接跳过重绘以节省高频 (60/120 Hz) CPU 占用
        if not force and not self._plot_dirty and stats.total_frames == self._last_drawn_frames:
            return
        self._last_drawn_frames = stats.total_frames
        need_force_aux = force or self._plot_dirty
        self._plot_dirty = False

        win_s = float(self.cb_win.currentData())
        sel = [n for n, chk in self._checks.items() if chk.isChecked()]
        fft_due = self.fft_panel.isVisible() and (need_force_aux or (now - self._last_fft_ts) >= 0.08)
        fft_ch = self.cb_fft_ch.currentText()

        # 实时滚动采用 min/max 峰值包络抽稀（单帧 ≤4000 点，单点毛刺 100% 保留，渲染提速 5x+）
        max_pts = max(2000, min(6000, int(max(self.plot_main.width(), 800) * 2.5)))
        t_arr, data_map = self._engine.ring.snapshot_decimated(
            window_s=(win_s if win_s > 0.0 else None),
            selected=sel,
            max_points=max_pts,
        )
        self._last_t = t_arr
        self._last_y = data_map

        # 左侧实时数值文本降频至 ~10 Hz，避免高刷下高频改写 QLabel 文本拖慢主线程
        if need_force_aux or (now - self._last_val_ts) >= 0.10:
            self._last_val_ts = now
            latest = self._engine.ring.latest_values()
            for name, lbl in self._val_labels.items():
                if name in latest:
                    lbl.setText(f"{latest[name]:+.4f}")

        if len(t_arr) > 0:
            for name in sel:
                if name in data_map and name in self._curves:
                    self._curves[name].setData(t_arr, data_map[name])
            self._syncing_autoy = True
            try:
                if win_s > 0.0:
                    self.plot_main.setXRange(float(t_arr[-1]) - win_s, float(t_arr[-1]), padding=0.01)
                else:
                    self.plot_main.setXRange(float(t_arr[0]), float(t_arr[-1]), padding=0.01)
            finally:
                self._syncing_autoy = False

            if self.chk_cursors.isChecked():
                self._update_cursor_readout()
            if fft_due and fft_ch:
                self._last_fft_ts = now
                t_fft, d_fft = self._engine.ring.snapshot(
                    window_s=(win_s if win_s > 0.0 else None),
                    selected=[fft_ch],
                )
                if len(t_fft) >= 64 and fft_ch in d_fft:
                    self._update_fft(t_override=t_fft, y_override=d_fft[fft_ch])
