#!/usr/bin/env python3
"""
PMSM Workbench — 独立通用串口助手与通用波形示波器 (零握手)
==========================================================
完全独立于 SDK V3 三通道握手体系，无需连接 PMSM 固件即可随时作为 macOS 通用串口上位机使用：
  - 零握手直连任意串口（自定义波特率 9600..2000000 与校验位 8N1/8E1/8O1/8N2）
  - 三种视图模式一键切换：终端模式 (ASCII/HEX) | 波形模式 (JustFloat/CSV) | 分屏模式
  - 终端区：ASCII / HEX 收发、时间戳、关键字过滤、发送历史、定时循环发送、日志导出
  - 波形区：复用 LiveTelemetryEngine (JustFloat 1..12ch / ASCII CSV 1..12ch)、自动 Y、导出 CSV/PNG
  - 与 SDK 三通道共享底层串口扫描，自动感知端口占用避免互抢
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import deque
from datetime import datetime
from pathlib import Path
import threading
from typing import Any, Callable

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QKeyEvent, QTextCharFormat, QTextCursor
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from workbench.live_engine import LiveTelemetryEngine
from workbench.theme import ThemeTokens, current_theme
from workbench.ui_utils import FlowLayout, apply_compact_combobox

_COMMON_BAUDS: tuple[int, ...] = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600, 1000000, 2000000)

_FRAMING_MAP: dict[str, tuple[int, str, float]] = {
    "8N1": (8, "N", 1),
    "8E1": (8, "E", 1),
    "8O1": (8, "O", 1),
    "8N2": (8, "N", 2),
}


class _TxHistoryEdit(QLineEdit):
    """支持 ↑/↓ 发送历史与回车触发发送的输入框。"""

    sig_send = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._hist: list[str] = []
        self._idx = 0

    def push(self, txt: str) -> None:
        if txt and (not self._hist or self._hist[-1] != txt):
            self._hist.append(txt)
            if len(self._hist) > 200:
                self._hist = self._hist[-150:]
        self._idx = len(self._hist)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        key = event.key()
        if key in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            event.accept()
            self.sig_send.emit()
            return
        if key == Qt.Key.Key_Up and self._hist:
            self._idx = max(0, self._idx - 1)
            self.setText(self._hist[self._idx])
            return
        if key == Qt.Key.Key_Down and self._hist:
            if self._idx < len(self._hist) - 1:
                self._idx += 1
                self.setText(self._hist[self._idx])
            else:
                self._idx = len(self._hist)
                self.clear()
            return
        super().keyPressEvent(event)


class GenericSerialWidget(QWidget):
    """独立通用串口助手（零握手 ASCII/HEX 终端 + 通用 JustFloat/CSV 示波器）。"""

    sig_rx_chunk = Signal(bytes)
    sig_rx_bytes_only = Signal(int)
    sig_unplugged = Signal(str)
    sig_status = Signal(str)
    sig_conn_changed = Signal()

    def __init__(
        self,
        owner_lookup: Callable[[str], str | None] | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._owner_lookup = owner_lookup
        self._ser_lock = threading.Lock()
        self._ser: Any = None
        self._stop_evt = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._device = ""

        self._rx_bytes = 0
        self._tx_bytes = 0
        self._ascii_buf = bytearray()
        self._all_lines: deque[tuple[str, str]] = deque(maxlen=5000)  # ("RX"|"TX"|"SYS", text)
        self._view_mode = "term"  # "term" | "scope" | "split"

        # 通用波形引擎与画布采用按需惰性创建（默认纯终端模式零内存、零 PlotWidget 分配）
        self._engine: LiveTelemetryEngine | None = None
        self._scope_built = False
        self.scope_pane: QWidget | None = None
        self.plot_main: Any = None
        self._scope_paused = False
        self._col_names: list[str] = []
        self._checks: dict[str, QCheckBox] = {}
        self._swatches: dict[str, QFrame] = {}
        self._val_labels: dict[str, QLabel] = {}
        self._curves: dict[str, Any] = {}
        self._last_t = np.empty(0, dtype=np.float64)
        self._last_y: dict[str, np.ndarray] = {}

        self.sig_rx_chunk.connect(self._on_rx_chunk)
        self.sig_rx_bytes_only.connect(self._on_rx_bytes_only)
        self.sig_unplugged.connect(self._on_unplugged)

        self._tx_timer = QTimer(self)
        self._tx_timer.timeout.connect(self._on_send_clicked)

        self._scope_timer = QTimer(self)
        self._scope_timer.setTimerType(Qt.TimerType.CoarseTimer)
        self._scope_timer.setInterval(40)
        self._scope_timer.timeout.connect(self._on_scope_tick)

        self._build_ui()
        self.apply_theme(current_theme())
        self._set_view_mode("term")

    # =========================================================================
    # 对外状态与串口列表联动
    # =========================================================================
    def is_connected(self) -> bool:
        with self._ser_lock:
            return self._ser is not None and not self._stop_evt.is_set()

    def connected_device(self) -> str:
        with self._ser_lock:
            return self._device if self._ser is not None else ""

    def update_scanned_ports(self, all_ports: list[tuple[Any, bool]]) -> None:
        """接收主窗体后台串口扫描结果，刷新本页下拉列表并标注 SDK 占用情况。"""
        present = {p.device for p, _ in all_ports}
        if self.btn_conn.isChecked() and ((not self.is_connected()) or (self.connected_device() not in present)):
            self._disconnect_serial("通用串口已拔出或断开")

        prev = self.cb_port.currentData()
        lock_dev = self.connected_device()
        self.cb_port.blockSignals(True)
        self.cb_port.clear()
        for p, busy in all_ports:
            owner = self._owner_lookup(p.device) if self._owner_lookup is not None else None
            if lock_dev and p.device == lock_dev:
                tag = " [当前已连]"
            elif owner:
                tag = f" [SDK已连:{owner}]"
            elif busy:
                tag = f" [占用:{p.busy_by}]"
            else:
                tag = ""
            self.cb_port.addItem(f"{Path(p.device).name} — {p.label_detail()}{tag}", p.device)
        target = lock_dev or prev
        if target:
            idx = self.cb_port.findData(target)
            if idx >= 0:
                self.cb_port.setCurrentIndex(idx)
        self.cb_port.blockSignals(False)

    # =========================================================================
    # UI 构建
    # =========================================================================
    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        # --- 顶部串口参数与视图模式栏（流式折行）---
        top = FlowLayout(margin=0, h_spacing=6, v_spacing=4)

        top.addWidget(QLabel("串口:"))
        self.cb_port = QComboBox()
        apply_compact_combobox(self.cb_port, min_chars=16, min_width=185, expanding=False)
        top.addWidget(self.cb_port)

        top.addWidget(QLabel("波特率:"))
        self.cb_baud = QComboBox()
        for b in _COMMON_BAUDS:
            self.cb_baud.addItem(str(b), b)
        self.cb_baud.setCurrentIndex(4)  # 115200
        self.cb_baud.setMinimumWidth(88)
        top.addWidget(self.cb_baud)

        top.addWidget(QLabel("格式:"))
        self.cb_framing = QComboBox()
        for k in _FRAMING_MAP:
            self.cb_framing.addItem(k, k)
        top.addWidget(self.cb_framing)

        self.btn_conn = QPushButton("连接")
        self.btn_conn.setCheckable(True)
        self.btn_conn.clicked.connect(self._on_toggle_conn)
        top.addWidget(self.btn_conn)

        top.addWidget(QLabel("视图:"))
        self.btn_mode_term = QPushButton("终端")
        self.btn_mode_scope = QPushButton("波形")
        self.btn_mode_split = QPushButton("分屏")
        for btn, mode in (
            (self.btn_mode_term, "term"),
            (self.btn_mode_scope, "scope"),
            (self.btn_mode_split, "split"),
        ):
            btn.setCheckable(True)
            btn.clicked.connect(lambda _c=False, m=mode: self._set_view_mode(m))
            top.addWidget(btn)

        self.lbl_stats = QLabel("RX: 0 B | TX: 0 B")
        top.addWidget(self.lbl_stats)
        btn_rst_cnt = QPushButton("清计数")
        btn_rst_cnt.setMaximumHeight(24)
        btn_rst_cnt.clicked.connect(self._on_reset_counters)
        top.addWidget(btn_rst_cnt)
        root.addLayout(top)

        # --- 主垂直分割：上通用波形（惰性创建） / 下终端收发 ---
        self.main_split = QSplitter(Qt.Orientation.Vertical)
        self.term_pane = self._build_term_pane()
        self.main_split.addWidget(self.term_pane)
        root.addWidget(self.main_split, 1)

    def _ensure_scope_initialized(self) -> None:
        if self._scope_built:
            return
        self._engine = LiveTelemetryEngine(ring_capacity=100_000)
        self._engine.configure_stream(protocol="justfloat", schema_id=0, jf_channels=4, clear_ring=True)
        self.scope_pane = self._build_scope_pane()
        self.main_split.insertWidget(0, self.scope_pane)
        self.main_split.setSizes([380, 340])
        self._scope_built = True
        self._apply_scope_theme(current_theme())
        self._rebuild_scope_channels()

    def _build_scope_pane(self) -> QWidget:
        import pyqtgraph as pg

        pane = QWidget()
        lay = QVBoxLayout(pane)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)

        sbar = FlowLayout(margin=0, h_spacing=6, v_spacing=4)
        sbar.addWidget(QLabel("波形协议:"))
        self.cb_proto = QComboBox()
        self.cb_proto.addItem("VOFA+ JustFloat (float32 LE)", "justfloat")
        self.cb_proto.addItem("通用 ASCII CSV (逗号/空格)", "csv_ascii")
        apply_compact_combobox(self.cb_proto, min_chars=14, min_width=165, expanding=False)
        self.cb_proto.currentIndexChanged.connect(self._on_scope_proto_changed)
        sbar.addWidget(self.cb_proto)

        sbar.addWidget(QLabel("通道数:"))
        self.sp_ch_cnt = QSpinBox()
        self.sp_ch_cnt.setRange(1, 12)
        self.sp_ch_cnt.setValue(4)
        self.sp_ch_cnt.valueChanged.connect(self._on_scope_proto_changed)
        sbar.addWidget(self.sp_ch_cnt)

        sbar.addWidget(QLabel("时窗:"))
        self.cb_win = QComboBox()
        for ws, lbl in ((0.5, "0.5 s"), (2.0, "2.0 s"), (5.0, "5.0 s"), (10.0, "10.0 s"), (0.0, "全部")):
            self.cb_win.addItem(lbl, ws)
        self.cb_win.setCurrentIndex(1)
        sbar.addWidget(self.cb_win)

        self.btn_scope_pause = QPushButton("暂停")
        self.btn_scope_pause.setCheckable(True)
        self.btn_scope_pause.toggled.connect(self._on_scope_pause)
        sbar.addWidget(self.btn_scope_pause)

        btn_clr = QPushButton("清屏")
        btn_clr.clicked.connect(self._on_scope_clear)
        sbar.addWidget(btn_clr)

        self.chk_autoy = QCheckBox("自动 Y")
        self.chk_autoy.setChecked(True)
        self.chk_autoy.toggled.connect(self._on_autoy_toggled)
        sbar.addWidget(self.chk_autoy)

        btn_csv = QPushButton("导出 CSV")
        btn_csv.clicked.connect(self._on_export_csv)
        sbar.addWidget(btn_csv)
        lay.addLayout(sbar)

        hsplit = QSplitter(Qt.Orientation.Horizontal)

        ch_scroll = QScrollArea()
        ch_scroll.setWidgetResizable(True)
        ch_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        ch_scroll.setMaximumWidth(210)
        ch_scroll.setMinimumWidth(155)
        ch_box = QWidget()
        self._ch_layout = QVBoxLayout(ch_box)
        self._ch_layout.setContentsMargins(4, 4, 4, 4)
        self._ch_layout.setSpacing(3)
        self._ch_layout.addStretch(1)
        ch_scroll.setWidget(ch_box)
        hsplit.addWidget(ch_scroll)

        self.plot_main = pg.PlotWidget()
        self.plot_main.showGrid(x=True, y=True, alpha=0.22)
        self.plot_main.setDownsampling(auto=True, mode="peak")
        self.plot_main.setClipToView(True)
        self.plot_main.setLabel("bottom", "Time", units="s")
        self.plot_main.setLabel("left", "Value")
        self.plot_main.getViewBox().enableAutoRange(axis=pg.ViewBox.YAxis, enable=True)
        hsplit.addWidget(self.plot_main)
        hsplit.setSizes([185, 1100])
        lay.addWidget(hsplit, 1)
        return pane

    def _build_term_pane(self) -> QWidget:
        pane = QWidget()
        lay = QVBoxLayout(pane)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        self.chk_rx_hex = QCheckBox("HEX 显示")
        self.chk_rx_ts = QCheckBox("时间戳")
        self.chk_rx_ts.setChecked(True)
        self.chk_rx_scroll = QCheckBox("自动滚屏")
        self.chk_rx_scroll.setChecked(True)
        self.chk_rx_pause = QCheckBox("暂停显示")
        for w in (self.chk_rx_hex, self.chk_rx_ts, self.chk_rx_scroll, self.chk_rx_pause):
            bar.addWidget(w)

        self.ed_filter = QLineEdit()
        self.ed_filter.setPlaceholderText("关键字过滤...")
        self.ed_filter.textChanged.connect(self._refilter_term)
        bar.addWidget(self.ed_filter, 1)

        btn_clr = QPushButton("清空")
        btn_clr.clicked.connect(self._on_term_clear)
        btn_save = QPushButton("保存日志")
        btn_save.clicked.connect(self._on_term_save)
        bar.addWidget(btn_clr)
        bar.addWidget(btn_save)
        lay.addLayout(bar)

        self.txt_rx = QPlainTextEdit()
        self.txt_rx.setReadOnly(True)
        self.txt_rx.setMaximumBlockCount(5000)
        self.txt_rx.setPlaceholderText("通用串口终端（零握手直连，支持任意板卡 ASCII / HEX 收发与 JustFloat / CSV 波形）...")
        lay.addWidget(self.txt_rx, 1)

        # --- TX 发送栏 ---
        txbar = QHBoxLayout()
        txbar.setSpacing(6)
        self.chk_tx_hex = QCheckBox("HEX 发送")
        txbar.addWidget(self.chk_tx_hex)

        self.cb_tx_eol = QComboBox()
        self.cb_tx_eol.addItem("换行: 无", b"")
        self.cb_tx_eol.addItem("换行: \\r\\n", b"\r\n")
        self.cb_tx_eol.addItem("换行: \\n", b"\n")
        self.cb_tx_eol.addItem("换行: \\r", b"\r")
        self.cb_tx_eol.setCurrentIndex(1)
        txbar.addWidget(self.cb_tx_eol)

        self.ed_tx = _TxHistoryEdit()
        self.ed_tx.setPlaceholderText("输入发送内容 (ASCII 或 HEX 如 'AA 55 01 02')，Enter 发送，↑↓ 历史...")
        self.ed_tx.sig_send.connect(self._on_send_clicked)
        txbar.addWidget(self.ed_tx, 1)

        self.chk_tx_repeat = QCheckBox("定时")
        self.chk_tx_repeat.toggled.connect(self._on_repeat_toggled)
        txbar.addWidget(self.chk_tx_repeat)
        self.sp_tx_ms = QSpinBox()
        self.sp_tx_ms.setRange(50, 10000)
        self.sp_tx_ms.setValue(500)
        self.sp_tx_ms.setSuffix(" ms")
        self.sp_tx_ms.valueChanged.connect(lambda v: self._tx_timer.setInterval(int(v)))
        txbar.addWidget(self.sp_tx_ms)

        self.btn_send = QPushButton("发送")
        self.btn_send.clicked.connect(self._on_send_clicked)
        txbar.addWidget(self.btn_send)
        lay.addLayout(txbar)
        return pane

    # =========================================================================
    # 主题与视图切换
    # =========================================================================
    def _apply_scope_theme(self, t: ThemeTokens) -> None:
        if not self._scope_built or self.plot_main is None:
            return
        import pyqtgraph as pg

        self.plot_main.setBackground(t.plot_bg)
        for ax_name in ("bottom", "left"):
            ax = self.plot_main.getPlotItem().getAxis(ax_name)
            ax.setPen(pg.mkPen(t.plot_fg))
            ax.setTextPen(pg.mkPen(t.plot_fg))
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

    def apply_theme(self, t: ThemeTokens) -> None:
        self.lbl_stats.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_muted};")
        self._apply_scope_theme(t)
        self._refilter_term()

    def _sync_scope_timer(self) -> None:
        want = (
            self.isVisible()
            and self._scope_built
            and (self._view_mode in ("scope", "split"))
            and (not self._scope_paused)
        )
        if want:
            if not self._scope_timer.isActive():
                self._scope_timer.start()
        elif self._scope_timer.isActive():
            self._scope_timer.stop()

    def showEvent(self, event: Any) -> None:
        super().showEvent(event)
        self._sync_scope_timer()

    def hideEvent(self, event: Any) -> None:
        super().hideEvent(event)
        self._sync_scope_timer()

    def _set_view_mode(self, mode: str) -> None:
        self._view_mode = mode
        self.btn_mode_term.setChecked(mode == "term")
        self.btn_mode_scope.setChecked(mode == "scope")
        self.btn_mode_split.setChecked(mode == "split")
        if mode in ("scope", "split"):
            self._ensure_scope_initialized()
        if self.scope_pane is not None:
            self.scope_pane.setVisible(mode in ("scope", "split"))
        self.term_pane.setVisible(mode in ("term", "split"))
        self._sync_scope_timer()

    # =========================================================================
    # 零握手串口连接与后台读取
    # =========================================================================
    def _on_toggle_conn(self, checked: bool) -> None:
        if checked:
            dev = self.cb_port.currentData()
            if not dev:
                self.btn_conn.setChecked(False)
                return
            if self._owner_lookup is not None:
                owner = self._owner_lookup(dev)
                if owner and owner != "通用串口":
                    self.btn_conn.setChecked(False)
                    QMessageBox.warning(self, "串口冲突", f"{dev} 已被 SDK 通道 [{owner}] 占用，请先断开对应通道。")
                    return
            baud = int(self.cb_baud.currentData() or 115200)
            bs, par, sb = _FRAMING_MAP.get(str(self.cb_framing.currentData() or "8N1"), (8, "N", 1))
            ok, err = self._connect_serial(dev, baud, bs, par, sb)
            if not ok:
                self.btn_conn.blockSignals(True)
                self.btn_conn.setChecked(False)
                self.btn_conn.setText("连接")
                self.btn_conn.blockSignals(False)
                QMessageBox.warning(self, "通用串口打开失败", err)
                return
            self.btn_conn.blockSignals(True)
            self.btn_conn.setChecked(True)
            self.btn_conn.setText("断开")
            self.btn_conn.blockSignals(False)
            self.cb_port.setEnabled(False)
            self.cb_baud.setEnabled(False)
            self.cb_framing.setEnabled(False)
            self._append_term_line("SYS", f"=== 已直连 {dev} @ {baud} {self.cb_framing.currentText()} (零握手) ===")
            self.sig_status.emit(f"✓ 通用串口已连接: {dev} @ {baud}")
            self.sig_conn_changed.emit()
        else:
            self._disconnect_serial("用户断开通用串口")

    def _close_serial_hw(self) -> None:
        """仅关闭底层串口与接收线程，不修改连接按钮选中态。"""
        self._tx_timer.stop()
        if self.chk_tx_repeat.isChecked():
            self.chk_tx_repeat.setChecked(False)
        self._stop_evt.set()
        th = self._rx_thread
        if th is not None and threading.current_thread() is not th:
            th.join(timeout=0.4)
        self._rx_thread = None
        with self._ser_lock:
            ser = self._ser
            self._ser = None
            self._device = ""
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _connect_serial(self, dev: str, baud: int, bytesize: int, parity: str, stopbits: float) -> tuple[bool, str]:
        import serial  # type: ignore[import-untyped]

        self._close_serial_hw()
        try:
            ser = serial.Serial(
                port=dev,
                baudrate=baud,
                bytesize=bytesize,
                parity=parity,
                stopbits=stopbits,
                timeout=0.05,
            )
            try:
                ser.dtr = True
            except Exception:
                pass
        except Exception as exc:
            return False, str(exc)

        with self._ser_lock:
            self._ser = ser
            self._device = dev
        self._stop_evt.clear()
        self._rx_thread = threading.Thread(target=self._rx_loop, name="wb-gen-serial", daemon=True)
        self._rx_thread.start()
        return True, ""

    def _disconnect_serial(self, reason: str) -> None:
        self._close_serial_hw()
        self.btn_conn.blockSignals(True)
        self.btn_conn.setChecked(False)
        self.btn_conn.setText("连接")
        self.btn_conn.blockSignals(False)
        self.cb_port.setEnabled(True)
        self.cb_baud.setEnabled(True)
        self.cb_framing.setEnabled(True)
        if reason:
            self._append_term_line("SYS", f"=== {reason} ===")
            self.sig_status.emit(reason)
            self.sig_conn_changed.emit()

    def _rx_loop(self) -> None:
        err_msg = ""
        while not self._stop_evt.is_set():
            with self._ser_lock:
                ser = self._ser
            if ser is None:
                break
            try:
                waiting = int(getattr(ser, "in_waiting", 0) or 0)
                chunk = ser.read(max(waiting, 256))
            except Exception as exc:
                err_msg = str(exc)
                break
            if chunk:
                data = bytes(chunk)
                mode = self._view_mode
                eng = self._engine
                if mode in ("scope", "split") and eng is not None:
                    # 在后台接收线程直接解码波形帧，绝不占用 Qt 主线程
                    eng.feed_raw_bytes(data)
                if mode in ("term", "split"):
                    self.sig_rx_chunk.emit(data)
                else:
                    self.sig_rx_bytes_only.emit(len(data))
        if err_msg and not self._stop_evt.is_set():
            self.sig_unplugged.emit(err_msg)

    def _on_unplugged(self, err: str) -> None:
        self._disconnect_serial(f"通用串口异常断开 ({err})")

    # =========================================================================
    # 数据分发（同时支持真实串口与离线自测注入）
    # =========================================================================
    def feed_rx_bytes(self, chunk: bytes) -> None:
        """同步注入接收字节（供离线自动化回归测试直接验证 ASCII/HEX 与波形解析）。"""
        if not chunk:
            return
        if self._view_mode in ("scope", "split"):
            self._ensure_scope_initialized()
            if self._engine is not None:
                self._engine.feed_raw_bytes(chunk)
        self._on_rx_chunk(chunk)

    def _on_rx_bytes_only(self, n_bytes: int) -> None:
        if n_bytes > 0:
            self._rx_bytes += n_bytes
            self._update_counter_label()

    def _on_rx_chunk(self, chunk: bytes) -> None:
        if not chunk:
            return
        self._rx_bytes += len(chunk)
        self._update_counter_label()

        if self._view_mode not in ("term", "split") or self.chk_rx_pause.isChecked():
            return

        ts = f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] " if self.chk_rx_ts.isChecked() else ""
        if self.chk_rx_hex.isChecked():
            hex_s = " ".join(f"{b:02X}" for b in chunk)
            self._append_term_line("RX", f"{ts}RX: {hex_s}")
            return

        self._ascii_buf.extend(chunk)
        while True:
            nl = self._ascii_buf.find(b"\n")
            if nl < 0:
                if len(self._ascii_buf) > 512:
                    raw = bytes(self._ascii_buf)
                    self._ascii_buf.clear()
                    self._append_term_line("RX", ts + raw.decode("utf-8", errors="replace"))
                break
            raw_line = bytes(self._ascii_buf[:nl]).rstrip(b"\r")
            del self._ascii_buf[: nl + 1]
            self._append_term_line("RX", ts + raw_line.decode("utf-8", errors="replace"))

    def _append_term_line(self, kind: str, text: str) -> None:
        self._all_lines.append((kind, text))
        flt = self.ed_filter.text().strip().lower()
        if flt and flt not in text.lower():
            return
        t = current_theme()
        fmt = QTextCharFormat()
        col = t.text_accent if kind == "TX" else (t.warn_fg if kind == "SYS" else t.log_raw)
        fmt.setForeground(QColor(col))
        cur = self.txt_rx.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.insertText(text + "\n", fmt)
        if self.chk_rx_scroll.isChecked():
            self.txt_rx.setTextCursor(cur)
            self.txt_rx.ensureCursorVisible()

    def _refilter_term(self) -> None:
        self.txt_rx.clear()
        flt = self.ed_filter.text().strip().lower()
        t = current_theme()
        cur = self.txt_rx.textCursor()
        for kind, text in list(self._all_lines)[-1500:]:
            if flt and flt not in text.lower():
                continue
            fmt = QTextCharFormat()
            col = t.text_accent if kind == "TX" else (t.warn_fg if kind == "SYS" else t.log_raw)
            fmt.setForeground(QColor(col))
            cur.movePosition(QTextCursor.MoveOperation.End)
            cur.insertText(text + "\n", fmt)

    def _on_term_clear(self) -> None:
        self._all_lines.clear()
        self._ascii_buf.clear()
        self.txt_rx.clear()

    def _on_term_save(self) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fn, _ = QFileDialog.getSaveFileName(self, "保存通用串口日志", f"serial_log_{stamp}.log", "Log (*.log *.txt)")
        if fn:
            Path(fn).write_text("\n".join(txt for _, txt in self._all_lines) + "\n", encoding="utf-8")
            self.sig_status.emit(f"✓ 已保存串口日志: {Path(fn).name}")

    def _on_reset_counters(self) -> None:
        self._rx_bytes = 0
        self._tx_bytes = 0
        self._update_counter_label()

    def _update_counter_label(self) -> None:
        self.lbl_stats.setText(f"RX: {self._rx_bytes} B | TX: {self._tx_bytes} B")

    # =========================================================================
    # 发送 (ASCII / HEX / 定时)
    # =========================================================================
    def _on_repeat_toggled(self, checked: bool) -> None:
        if checked:
            if not self.is_connected():
                self.chk_tx_repeat.setChecked(False)
                QMessageBox.warning(self, "串口未连接", "请先连接通用串口后再开启定时发送。")
                return
            self._tx_timer.start(int(self.sp_tx_ms.value()))
        else:
            self._tx_timer.stop()

    def _on_send_clicked(self) -> None:
        if not self.is_connected():
            self._tx_timer.stop()
            self.chk_tx_repeat.setChecked(False)
            QMessageBox.warning(self, "串口未连接", "请先在顶部连接一个通用串口。")
            return
        raw_txt = self.ed_tx.text()
        if not raw_txt:
            return
        self.ed_tx.push(raw_txt)
        try:
            if self.chk_tx_hex.isChecked():
                cleaned = raw_txt.replace("0x", "").replace("0X", "").replace(",", " ").strip()
                payload = bytes.fromhex(cleaned)
            else:
                eol = self.cb_tx_eol.currentData() or b""
                payload = raw_txt.encode("utf-8") + eol
        except ValueError as exc:
            self._tx_timer.stop()
            self.chk_tx_repeat.setChecked(False)
            QMessageBox.warning(self, "HEX 格式错误", f"请按十六进制字节输入（如 AA 55 01）：\n{exc}")
            return

        write_err: Exception | None = None
        with self._ser_lock:
            ser = self._ser
            if ser is None:
                return
            try:
                ser.write(payload)
                ser.flush()
            except Exception as exc:
                write_err = exc
        if write_err is not None:
            # 必须在释放 _ser_lock 后再断开，防止与 _close_serial_hw() 重入同一非递归锁导致永久死锁
            self._disconnect_serial(f"发送失败 ({write_err})")
            return

        self._tx_bytes += len(payload)
        self._update_counter_label()
        ts = f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] " if self.chk_rx_ts.isChecked() else ""
        disp = " ".join(f"{b:02X}" for b in payload) if self.chk_tx_hex.isChecked() else raw_txt
        self._append_term_line("TX", f"{ts}TX> {disp}")

    # =========================================================================
    # 通用示波器 (JustFloat / ASCII CSV)
    # =========================================================================
    def _on_scope_proto_changed(self) -> None:
        if self._engine is None:
            return
        proto = str(self.cb_proto.currentData() or "justfloat")
        n_ch = int(self.sp_ch_cnt.value())
        self._engine.configure_stream(protocol=proto, schema_id=0, jf_channels=n_ch, clear_ring=True)
        self._rebuild_scope_channels()

    def _rebuild_scope_channels(self) -> None:
        if not self._scope_built or self._engine is None or self.plot_main is None:
            return
        import pyqtgraph as pg

        names, _ = self._engine.ring.columns()
        if names == self._col_names and self._curves:
            return
        self._col_names = list(names)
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

        t = current_theme()
        pal = t.scope_palette
        for idx, name in enumerate(names):
            color = pal[idx % len(pal)]
            row = QWidget()
            rlay = QHBoxLayout(row)
            rlay.setContentsMargins(2, 1, 2, 1)
            rlay.setSpacing(5)
            sw = QFrame()
            sw.setFixedSize(10, 4)
            sw.setStyleSheet(f"background-color: {color}; border-radius: 2px;")
            rlay.addWidget(sw)
            chk = QCheckBox(name)
            chk.setChecked(idx < 4)
            chk.setStyleSheet(f"QCheckBox {{ color: {color}; font-size: 12px; }}")
            rlay.addWidget(chk, 1)
            vl = QLabel("—")
            vl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            vl.setMinimumWidth(62)
            vl.setStyleSheet(f"font-family:Menlo,monospace; font-size:11px; color:{t.text_primary};")
            rlay.addWidget(vl)
            self._ch_layout.addWidget(row)
            self._swatches[name] = sw
            self._checks[name] = chk
            self._val_labels[name] = vl
            curve = self.plot_main.plot([], [], name=name, pen=pg.mkPen(color=color, width=1.4))
            curve.setVisible(chk.isChecked())
            chk.toggled.connect(lambda checked, c=curve: c.setVisible(checked))
            self._curves[name] = curve
        self._ch_layout.addStretch(1)

    def _on_scope_pause(self, checked: bool) -> None:
        self._scope_paused = checked
        self.btn_scope_pause.setText("继续" if checked else "暂停")
        self._sync_scope_timer()

    def _on_scope_clear(self) -> None:
        if self._engine is not None:
            self._engine.ring.clear()
        for c in self._curves.values():
            c.setData([], [])
        for vl in self._val_labels.values():
            vl.setText("—")

    def _on_autoy_toggled(self, checked: bool) -> None:
        if self.plot_main is None:
            return
        import pyqtgraph as pg

        self.plot_main.getViewBox().enableAutoRange(axis=pg.ViewBox.YAxis, enable=checked)

    def _on_scope_tick(self) -> None:
        if not self._scope_built or self._engine is None or self.plot_main is None:
            return
        if self._view_mode not in ("scope", "split") or self._scope_paused:
            return
        names, _ = self._engine.ring.columns()
        if names != self._col_names:
            self._rebuild_scope_channels()
        win_s = float(self.cb_win.currentData() or 0.0)
        sel = [n for n, chk in self._checks.items() if chk.isChecked()]
        t_arr, y_map = self._engine.ring.snapshot_decimated(
            window_s=win_s if win_s > 0.0 else None,
            selected=sel or None,
            max_points=3000,
        )
        if len(t_arr) == 0:
            return
        self._last_t = t_arr
        self._last_y = y_map
        latest = self._engine.ring.latest_values()
        for name, vl in self._val_labels.items():
            if name in latest:
                vl.setText(f"{latest[name]:+.4f}")
        for name in sel:
            curve = self._curves.get(name)
            arr = y_map.get(name)
            if curve is not None and arr is not None and len(arr) == len(t_arr):
                curve.setData(t_arr, arr)
        if win_s > 0.0:
            t_end = float(t_arr[-1])
            self.plot_main.setXRange(max(0.0, t_end - win_s), t_end, padding=0.0)

    def _on_export_csv(self) -> None:
        if self._engine is not None:
            win_s = float(self.cb_win.currentData() or 0.0)
            exp_t, exp_y = self._engine.ring.snapshot(window_s=win_s if win_s > 0.0 else None)
        else:
            exp_t, exp_y = self._last_t, self._last_y
        if len(exp_t) == 0:
            QMessageBox.information(self, "无波形数据", "当前示波器缓冲区为空。")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fn, _ = QFileDialog.getSaveFileName(self, "导出通用波形 CSV", f"generic_wave_{stamp}.csv", "CSV (*.csv)")
        if not fn:
            return
        cols = [n for n in self._col_names if n in exp_y]
        header = ",".join(["time_s", *cols])
        mat = np.column_stack([exp_t, *[exp_y[c] for c in cols]])
        np.savetxt(fn, mat, delimiter=",", header=header, comments="", fmt="%.6f")
        self.sig_status.emit(f"✓ 已导出通用波形 CSV ({len(exp_t)} 点): {Path(fn).name}")

    def shutdown(self) -> None:
        self._scope_timer.stop()
        self._tx_timer.stop()
        self._disconnect_serial("")
