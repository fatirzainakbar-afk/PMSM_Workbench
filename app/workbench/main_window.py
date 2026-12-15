#!/usr/bin/env python3
"""
PMSM Workbench — macOS 通用电机调试与分析上位机主窗体 (PySide6 + pyqtgraph)
==========================================================================
三通道职责正交解耦，页面与功能面板按实际连接状态自动显隐：
  - CMD  (Modbus RTU) : 双向主交互通道（运行监控快捷控制、命令终端、参数配置、标定与验收）
  - DATA (USB-CDC)    : 单向高速遥测通道（实时波形/FFT/双光标，联合 CMD 启用自动化实验）
  - LOG  (Debug UART) : 只读调试日志通道（连入自动展开调试日志面板）
  - 串口终端          : 零握手独立通用串口与通用波形页，常驻可用
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from datetime import datetime
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any

from PySide6.QtCore import Qt, QThread, QTimer, Signal
from PySide6.QtGui import QColor, QGuiApplication, QKeySequence, QShortcut, QTextCharFormat, QTextCursor
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QSlider,
    QSpinBox,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _app_paths as ap  # noqa: E402
import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _ota_updater as ota  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.bench_widget import BenchWidget  # noqa: E402
from workbench.cli_widget import ModbusCliWidget  # noqa: E402
from workbench.comm_hub import ModbusService, ReadOnlyLogService, list_serial_ports  # noqa: E402
from workbench.experiment_studio import ExperimentStudioWidget  # noqa: E402
from workbench.generic_serial_widget import GenericSerialWidget  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.od_widget import OdParamsWidget  # noqa: E402
from workbench.scope_widget import ScopeWidget  # noqa: E402
from workbench.update_dialog import OtaCheckWorker, UpdateDialog  # noqa: E402
from workbench.theme import (  # noqa: E402
    DARK_THEME,
    ThemeTokens,
    build_app_stylesheet,
    current_theme,
    detect_system_theme,
    set_current_theme,
)
from workbench.ui_utils import (  # noqa: E402
    LINK_CMD,
    LINK_DATA,
    LINK_LOG,
    LINK_NONE,
    DeviceBoundCombo,
    DeviceBoundSlider,
    DeviceBoundSpinBox,
    LinkGateManager,
    NoWheelFilter,
    diagnose_write_rejection,
)

APP_STYLESHEET = build_app_stylesheet(DARK_THEME)


class _SafeExitWorker(QThread):
    """非停机态关窗时的安全停机后台工作线程：停机 → 轮询确认停稳(含掉电容错) → 关遥测。"""

    sig_step = Signal(int, str)  # progress 0..100, status text
    sig_done = Signal(str)       # completion reason

    def __init__(
        self,
        modbus: ModbusService,
        studio: ExperimentStudioWidget,
        bench: BenchWidget | None = None,
    ) -> None:
        super().__init__()
        self._modbus = modbus
        self._studio = studio
        self._bench = bench

    def run(self) -> None:
        self.sig_step.emit(15, "1/4 正在中止后台科研实验/台架验收并接管总线...")
        if self._studio.is_running():
            self._studio.wait_stop(1500)
        if self._bench is not None and self._bench.is_running():
            self._bench.wait_stop(1500)

        self.sig_step.emit(30, "2/4 下发安全停机指令 (RUN_CMD=0, Idq/Udq=0)...")
        ok_run, _, _ = self._modbus.write_u32(mt.REG_RUN_CMD, 0)
        self._modbus.write_vectors(0.0, 0.0, 0.0, 0.0)
        if not ok_run and not self._modbus.is_connected():
            self.sig_step.emit(100, "检测到板卡已掉电或串口断开，立即退出。")
            self.sig_done.emit("power_lost")
            return

        self.sig_step.emit(40, "3/4 等待电机减速停稳进入安全待机态 (QUIESCENT=1)...")
        t0 = time.monotonic()
        max_wait_s = 12.0
        fail_streak = 0
        reason = "stopped"
        while True:
            elapsed = time.monotonic() - t0
            ok, sample, _ = self._modbus.read_zone0()
            if not ok or sample is None:
                fail_streak += 1
                self.sig_step.emit(
                    min(85, 40 + int(elapsed * 5)),
                    f"3/4 通信无应答 ({fail_streak}/3) — 若系统已断电将自动退出...",
                )
                if fail_streak >= 3 or not self._modbus.is_connected():
                    reason = "power_lost"
                    break
            else:
                fail_streak = 0
                st_name = tp.MAIN_STATE_NAMES.get(sample.state, str(sample.state))
                pct = min(85, 40 + int(min(1.0, elapsed / 4.0) * 45))
                self.sig_step.emit(
                    pct,
                    f"3/4 等待停稳：STATE={st_name}, Spd={sample.spd_pu:+.3f} PU, QUIESCENT={sample.quiescent}",
                )
                if sample.quiescent == 1 and sample.state in (3, 4, 7):  # IDLE / READY / FAULT
                    reason = "quiescent"
                    break
            if elapsed >= max_wait_s:
                reason = "timeout"
                break
            time.sleep(0.10)

        if reason != "power_lost" and self._modbus.is_connected():
            self.sig_step.emit(88, "4/5 正在关闭高频遥测流 (TELEM_GROUP=0)...")
            self._modbus.write_u32(mt.REG_TELEM_GROUP, 0)

            self.sig_step.emit(92, "5/5 正在执行安全软复位并等待板卡回到 READY...")
            ok_rst, _, _ = self._modbus.soft_reset()
            if ok_rst:
                time.sleep(0.35)
                rst_deadline = time.monotonic() + 2.5
                while time.monotonic() < rst_deadline:
                    ok_r, s_r, _ = self._modbus.read_zone0()
                    if ok_r and s_r is not None and s_r.state == 4 and s_r.quiescent == 1:
                        reason = "reset_ready"
                        break
                    if not self._modbus.is_connected():
                        break
                    time.sleep(0.08)

        self.sig_step.emit(100, "系统已进入安全待机状态，正在退出上位机...")
        self.sig_done.emit(reason)


class _SafeExitDialog(QDialog):
    """不可手动关闭的安全停机模态进度窗（防止电机带电旋转期间误关软件失控）。"""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._allow_close = False
        self.setWindowTitle("安全停机保护 — 请稍候")
        self.setModal(True)
        self.setFixedSize(460, 145)
        self.setWindowFlags(
            Qt.WindowType.Dialog
            | Qt.WindowType.CustomizeWindowHint
            | Qt.WindowType.WindowTitleHint
        )

        lay = QVBoxLayout(self)
        lay.setContentsMargins(16, 14, 16, 14)
        lay.setSpacing(10)

        t = current_theme()
        title = QLabel("⛔ 检测到电机处于非停机态，正在执行自动安全停机")
        title.setStyleSheet(f"font-size:13px; font-weight:700; color:{t.warn_fg};")
        lay.addWidget(title)

        self.lbl_detail = QLabel("正在向驱动器发送停机指令...")
        self.lbl_detail.setWordWrap(True)
        self.lbl_detail.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_primary};")
        lay.addWidget(self.lbl_detail)

        self.bar = QProgressBar()
        self.bar.setRange(0, 100)
        self.bar.setValue(10)
        lay.addWidget(self.bar)

        hint = QLabel("停稳确认后将自动关闭（若板卡直接断电将在失联后自动退出）。")
        hint.setStyleSheet(f"color:{t.text_muted}; font-size:11px;")
        lay.addWidget(hint)

    def update_progress(self, pct: int, text: str) -> None:
        self.bar.setValue(pct)
        self.lbl_detail.setText(text)

    def finish_and_close(self) -> None:
        self._allow_close = True
        self.accept()

    def reject(self) -> None:
        if self._allow_close:
            super().reject()

    def closeEvent(self, event: Any) -> None:
        if self._allow_close:
            super().closeEvent(event)
        else:
            event.ignore()


class MainWindow(QMainWindow):
    """PMSM SDK V3 多页一体化桌面上位机主窗体。"""

    sig_debug_rx = Signal(bytes)
    sig_debug_err = Signal(str)
    sig_debug_unplugged = Signal(str)
    sig_poll_bundle = Signal(dict)                  # page-aware live poll bundle
    sig_ports_scanned = Signal(list, list)          # free_ports, busy_ports
    sig_board_synced = Signal(dict)                 # initial board state sync
    sig_reboot_completed = Signal(bool, str)        # post soft-reset readiness notify
    sig_cmd_handshake_done = Signal(bool, str, object)                # ok, msg/dev, SysIdentity | None
    sig_data_handshake_done = Signal(bool, str, str, object)          # ok, msg, dev, ChanIdInfo
    sig_log_handshake_done = Signal(bool, str, str, int, object)      # ok, msg, dev, baud, ChanIdInfo
    sig_discover_done = Signal(list, list)          # list[PortProbeResult], list[SerialPortInfo]

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(f"{ap.APP_NAME} v{ap.APP_VERSION} — 电机调试与分析平台")
        screen = QGuiApplication.primaryScreen()
        if screen is not None:
            avail = screen.availableGeometry()
            self.resize(
                min(1360, max(1060, int(avail.width() * 0.96))),
                min(840, max(660, int(avail.height() * 0.94))),
            )
        else:
            self.resize(1280, 800)

        # 自动探测并同步 macOS 系统深浅外观
        self._no_wheel_filter = NoWheelFilter(self)
        self._theme_hooked = False
        app_inst = QApplication.instance()
        init_mode = detect_system_theme(app_inst if isinstance(app_inst, QApplication) else None)
        set_current_theme(init_mode)
        if isinstance(app_inst, QApplication):
            app_inst.installEventFilter(self._no_wheel_filter)
            app_inst.setStyleSheet(build_app_stylesheet(current_theme()))
            hints = app_inst.styleHints()
            if hasattr(hints, "colorSchemeChanged"):
                hints.colorSchemeChanged.connect(self._on_system_color_scheme_changed)
                self._theme_hooked = True

        self._link_gate = LinkGateManager()
        self.modbus = ModbusService()
        self.telem = LiveTelemetryEngine(ring_capacity=200_000)
        self.telem.configure_stream(protocol="off", schema_id=0, clear_ring=True)
        self.log_ser = ReadOnlyLogService(
            on_rx=lambda data: self.sig_debug_rx.emit(data),
            on_error=lambda err: self.sig_debug_err.emit(err),
            on_disconnected=lambda err: self.sig_debug_unplugged.emit(err),
        )

        self._poll_busy = False
        self._poll_tick_cnt = 0
        self._poll_force_page = False
        self._reboot_in_progress = False
        self._last_seen_epoch: int | None = None
        self._scan_busy = False
        self._safe_exit_done = False
        self._safe_exit_worker: _SafeExitWorker | None = None
        self._safe_exit_dialog: _SafeExitDialog | None = None
        self._last_state: int | None = None
        self._last_quiescent: int | None = None
        self._last_fault: int | None = None
        self._last_sensor_type: int | None = None
        self._last_studio_epoch: int | None = None
        self._board_identity: bc.SysIdentity | None = None
        self._board_profile: op.OdProfile | None = None
        self._sync_mode_addr: int | None = None
        self._data_chan_info: tp.ChanIdInfo | None = None
        self._log_chan_info: tp.ChanIdInfo | None = None
        self._discover_busy = False
        self._cmd_connecting = False
        self._data_connecting = False
        self._log_connecting = False
        self._last_port_sig: tuple[tuple[str, str, bool, str], ...] = ()
        self._avail_panels: dict[str, bool] = {"scope": False, "quick": False, "cli": False, "log": False}
        self._debug_buf = bytearray()
        self._debug_all_lines: list[tuple[str, str]] = []
        self._ota_worker: OtaCheckWorker | None = None
        self._ota_latest_result: ota.UpdateCheckResult | None = None
        self._pending_ota_install: tuple[Path, str] | None = None
        self._update_dialog_open: bool = False
        self._active_update_dialog: UpdateDialog | None = None

        self.sig_debug_rx.connect(self._on_debug_rx)
        self.sig_debug_err.connect(self._on_debug_err)
        self.sig_debug_unplugged.connect(self._on_debug_unplugged)
        self.sig_poll_bundle.connect(self._on_poll_bundle)
        self.sig_ports_scanned.connect(self._apply_scanned_ports)
        self.sig_board_synced.connect(self._apply_board_sync)
        self.sig_reboot_completed.connect(self._on_reboot_completed)
        self.sig_cmd_handshake_done.connect(self._on_cmd_handshake_done)
        self.sig_data_handshake_done.connect(self._on_data_handshake_done)
        self.sig_log_handshake_done.connect(self._on_log_handshake_done)
        self.sig_discover_done.connect(self._on_discover_done)

        self._build_ui()
        self._setup_link_gates()
        self._setup_shortcuts()
        self.apply_theme(current_theme().mode)

        # 周期状态与断线监护 (200 ms)
        self._status_timer = QTimer(self)
        self._status_timer.setInterval(200)
        self._status_timer.timeout.connect(self._on_status_tick)
        self._status_timer.start()

        # 后台热插拔串口自动扫描 (1500 ms，零 GUI 卡顿)
        self._port_timer = QTimer(self)
        self._port_timer.setInterval(1500)
        self._port_timer.timeout.connect(self._trigger_port_scan)
        self._port_timer.start()
        self._trigger_port_scan()

        # 启动后延迟 1.8 s 后台自动检查更新（无网静默跳过；发现新版自动弹出更新提示窗）
        if os.environ.get("QT_QPA_PLATFORM", "").lower() != "offscreen":
            QTimer.singleShot(1800, self._start_silent_ota_check)

    # =========================================================================
    # 主窗体布局
    # =========================================================================
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        # --- 顶部全局三通道串口栏 + 健康状态 + 急停 ---
        self._conn_box_default_tip = (
            "CMD (Modbus RTU, 0xFE00 握手) · DATA (高速遥测) · LOG (只读调试日志)，按芯片 UID32 自动配对。\n"
            "若需零握手连接普通串口或 VOFA+ 设备，请切至「串口终端」页。"
        )
        self.conn_box = QGroupBox("通信连接")
        self.conn_box.setToolTip(self._conn_box_default_tip)
        clay = QVBoxLayout(self.conn_box)
        clay.setContentsMargins(8, 5, 8, 5)
        clay.setSpacing(4)

        def _make_port_combo(min_w: int = 120) -> QComboBox:
            cb = QComboBox()
            cb.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            cb.setMinimumContentsLength(12)
            cb.setMinimumWidth(min_w)
            cb.view().setMinimumWidth(340)
            return cb

        row1 = QHBoxLayout()
        row1.setSpacing(6)

        cmd_box = QWidget()
        cmd_lay = QHBoxLayout(cmd_box)
        cmd_lay.setContentsMargins(0, 0, 0, 0)
        cmd_lay.setSpacing(4)
        cmd_lay.addWidget(QLabel("CMD:"))
        self.cb_mb_port = _make_port_combo(125)
        cmd_lay.addWidget(self.cb_mb_port, 1)
        self.cb_mb_baud = QComboBox()
        for b in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600):
            self.cb_mb_baud.addItem(str(b), b)
        self.cb_mb_baud.setCurrentIndex(4)  # 默认 115200
        self.cb_mb_baud.setToolTip("Modbus RTU (CMD) 波特率：兼容 TTL 全双工 / RS-485 半双工 / USB-CDC")
        cmd_lay.addWidget(self.cb_mb_baud)
        self.sp_mb_id = QSpinBox()
        self.sp_mb_id.setRange(1, 247)
        self.sp_mb_id.setValue(1)
        self.sp_mb_id.setPrefix("ID:")
        self.sp_mb_id.setMaximumWidth(58)
        self.sp_mb_id.setToolTip("Modbus RTU 从机地址 (1..247)")
        cmd_lay.addWidget(self.sp_mb_id)
        self.btn_mb_conn = QPushButton("连接")
        self.btn_mb_conn.setCheckable(True)
        self.btn_mb_conn.clicked.connect(self._on_toggle_modbus)
        cmd_lay.addWidget(self.btn_mb_conn)
        row1.addWidget(cmd_box, 1)

        self._chan_data_box = QWidget()
        data_lay = QHBoxLayout(self._chan_data_box)
        data_lay.setContentsMargins(0, 0, 0, 0)
        data_lay.setSpacing(4)
        data_lay.addWidget(QLabel("DATA:"))
        self.cb_usb_port = _make_port_combo(120)
        data_lay.addWidget(self.cb_usb_port, 1)
        self.btn_usb_conn = QPushButton("连接")
        self.btn_usb_conn.setCheckable(True)
        self.btn_usb_conn.clicked.connect(self._on_toggle_usb)
        data_lay.addWidget(self.btn_usb_conn)
        row1.addWidget(self._chan_data_box, 1)

        self._chan_log_box = QWidget()
        log_lay = QHBoxLayout(self._chan_log_box)
        log_lay.setContentsMargins(0, 0, 0, 0)
        log_lay.setSpacing(4)
        log_lay.addWidget(QLabel("LOG:"))
        self.cb_dbg_port = _make_port_combo(115)
        log_lay.addWidget(self.cb_dbg_port, 1)
        self.cb_dbg_baud = QComboBox()
        for b in (115200, 230400, 460800, 921600):
            self.cb_dbg_baud.addItem(str(b), b)
        log_lay.addWidget(self.cb_dbg_baud)
        self.btn_dbg_conn = QPushButton("连接")
        self.btn_dbg_conn.setCheckable(True)
        self.btn_dbg_conn.clicked.connect(self._on_toggle_debug)
        log_lay.addWidget(self.btn_dbg_conn)
        row1.addWidget(self._chan_log_box, 1)

        self.btn_conn_all = QPushButton("自动连接")
        self.btn_conn_all.setToolTip("并发探测空闲 USB 串口，按 UID32 自动识别配对并连接同板 CMD / DATA / LOG")
        self.btn_conn_all.clicked.connect(self._on_auto_discover)
        row1.addWidget(self.btn_conn_all)
        self.btn_disc_all = QPushButton("全部断开")
        self.btn_disc_all.clicked.connect(self._on_disconnect_all)
        row1.addWidget(self.btn_disc_all)
        clay.addLayout(row1)

        self._status_row_widget = QWidget()
        row2 = QHBoxLayout(self._status_row_widget)
        row2.setContentsMargins(0, 0, 0, 0)
        row2.setSpacing(6)
        self.lbl_st_state = self._pill("STATE: —")
        self.lbl_st_fault = self._pill("FAULT: —")
        self.lbl_st_vbus = self._pill("Vbus: —")
        self.lbl_st_temp = self._pill("Temp: —")
        self.lbl_st_spd = self._pill("Spd: —")
        self.lbl_st_iq = self._pill("Iq: —")
        self.lbl_st_telem = self._pill("Telem: 离线")
        for w in (self.lbl_st_state, self.lbl_st_fault, self.lbl_st_vbus, self.lbl_st_temp, self.lbl_st_spd, self.lbl_st_iq, self.lbl_st_telem):
            row2.addWidget(w)

        row2.addStretch(1)
        self.btn_estop = QPushButton("⛔ 急停 (Space)")
        self.btn_estop.setMinimumHeight(27)
        self.btn_estop.setStyleSheet(
            "QPushButton { background-color:#B91C1C; color:#FFFFFF; font-weight:700; border:1px solid #F87171; border-radius:5px; padding:3px 12px; }"
            "QPushButton:hover { background-color:#DC2626; }"
            "QPushButton:pressed { background-color:#7F1D1D; }"
        )
        self.btn_estop.clicked.connect(self._on_estop)
        row2.addWidget(self.btn_estop)
        self._cmd_status_widgets = (
            self.lbl_st_state,
            self.lbl_st_fault,
            self.lbl_st_vbus,
            self.lbl_st_temp,
            self.lbl_st_spd,
            self.lbl_st_iq,
            self.btn_estop,
        )
        clay.addWidget(self._status_row_widget)
        root.addWidget(self.conn_box)

        # --- 主功能标签页（按物理连接状态动态显隐） ---
        self.tabs = QTabWidget()
        self.monitor_tab = self._build_monitor_tab()
        self.tabs.addTab(self.monitor_tab, "实时监控")

        self.od_tab = OdParamsWidget(self.modbus)
        self.od_tab.sig_status.connect(lambda m: self.statusBar().showMessage(m))
        self.od_tab.sig_param_written.connect(self._on_board_reg_written)
        self.od_tab.sig_sys_action.connect(self._on_od_sys_action)
        self.od_tab.sig_profile_changed.connect(self._on_od_profile_changed)
        self.tabs.addTab(self.od_tab, "参数配置")

        self.studio_tab = ExperimentStudioWidget(self.modbus, self.telem)
        self.studio_tab.sig_status.connect(lambda m: self.statusBar().showMessage(m))
        self.studio_tab.sig_open_npz.connect(self._on_open_npz_in_cockpit)
        self.studio_tab.sig_queue_finished.connect(self._on_studio_finished)
        self.studio_tab.sig_plugins_changed.connect(lambda _n: self._sync_channel_driven_ui())
        self.tabs.addTab(self.studio_tab, "自动化实验")

        self.bench_tab = BenchWidget(self.modbus)
        self.bench_tab.sig_status.connect(lambda m: self.statusBar().showMessage(m))
        self.bench_tab.sig_finished.connect(self._on_bench_finished)
        self.tabs.addTab(self.bench_tab, "标定与验收")

        self.generic_tab = GenericSerialWidget(owner_lookup=self._active_port_owner)
        self.generic_tab.sig_status.connect(lambda m: self.statusBar().showMessage(m))
        self.generic_tab.sig_conn_changed.connect(self._on_generic_conn_changed)
        self.tabs.addTab(self.generic_tab, "串口终端")
        self.tabs.currentChanged.connect(self._on_tab_changed)

        root.addWidget(self.tabs, 1)
        self.btn_update = QPushButton(f"v{ap.APP_VERSION} · 关于与更新")
        self.btn_update.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_update.setToolTip("查看关于信息、GitHub 快捷入口与在线 OTA 自动更新")
        self.btn_update.clicked.connect(self._open_update_dialog)
        self.statusBar().addPermanentWidget(self.btn_update)
        self.statusBar().showMessage("就绪 — 点击「自动连接」自动识别配对同板通道，或切至「串口终端」直连普通串口（全局急停: Space / Esc / Ctrl+Space）")

    @staticmethod
    def _pill_style(bg: str, fg: str, border: str, *, bold: bool = False) -> str:
        wt = " font-weight:600;" if bold else ""
        return (
            f"background-color:{bg}; color:{fg}; border:1px solid {border}; border-radius:4px; "
            f"padding:2px 6px; font-family:Menlo,monospace; font-size:11px;{wt}"
        )

    @classmethod
    def _pill(cls, text: str) -> QLabel:
        t = current_theme()
        lbl = QLabel(text)
        lbl.setStyleSheet(cls._pill_style(t.pill_neutral_bg, t.pill_neutral_fg, t.pill_neutral_border))
        return lbl

    def _setup_shortcuts(self) -> None:
        QShortcut(QKeySequence("Ctrl+Space"), self).activated.connect(self._on_estop)
        QShortcut(QKeySequence(Qt.Key.Key_Escape), self).activated.connect(self._on_estop)
        QShortcut(QKeySequence(Qt.Key.Key_Space), self).activated.connect(self._on_space_key)

    def _on_space_key(self) -> None:
        fw = QApplication.focusWidget()
        if isinstance(fw, (QLineEdit, QPlainTextEdit, QSpinBox, QDoubleSpinBox)):
            return
        self._on_estop()

    # =========================================================================
    # Tab 1: 实时监控 (实时波形 + 快捷控制 + 命令终端 + 调试日志，按通道连接态自动显隐)
    # =========================================================================
    def _build_monitor_tab(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(4)

        # 面板显隐快捷条（仅展示当前已连接通道对应的开关；全未连时整条隐出）
        self._monitor_tbar_widget = QWidget()
        tbar = QHBoxLayout(self._monitor_tbar_widget)
        tbar.setContentsMargins(0, 0, 0, 0)
        tbar.setSpacing(6)
        self._lbl_dock_title = QLabel("视图面板:")
        tbar.addWidget(self._lbl_dock_title)

        self.btn_tog_scope = QPushButton("实时波形")
        self.btn_tog_scope.setCheckable(True)
        self.btn_tog_scope.setChecked(True)
        self.btn_tog_scope.toggled.connect(self._sync_monitor_panels)

        self.btn_tog_quick = QPushButton("快捷控制")
        self.btn_tog_quick.setCheckable(True)
        self.btn_tog_quick.setChecked(True)
        self.btn_tog_quick.toggled.connect(self._sync_monitor_panels)

        self.btn_tog_cli = QPushButton("命令终端")
        self.btn_tog_cli.setCheckable(True)
        self.btn_tog_cli.setChecked(True)
        self.btn_tog_cli.toggled.connect(self._sync_monitor_panels)

        self.btn_tog_log = QPushButton("调试日志")
        self.btn_tog_log.setCheckable(True)
        self.btn_tog_log.setChecked(True)
        self.btn_tog_log.toggled.connect(self._sync_monitor_panels)

        for b in (self.btn_tog_scope, self.btn_tog_quick, self.btn_tog_cli, self.btn_tog_log):
            b.setMaximumHeight(23)
            tbar.addWidget(b)

        self.btn_open_offline_npz = QPushButton("载入 .npz 复盘")
        self.btn_open_offline_npz.setMaximumHeight(23)
        self.btn_open_offline_npz.setToolTip("打开历史录波 .npz 文件并在波形示波器中离线复盘分析（无需连接 DATA 串口）")
        self.btn_open_offline_npz.clicked.connect(self._on_pick_offline_npz)
        self.btn_open_offline_npz.setVisible(False)
        tbar.addWidget(self.btn_open_offline_npz)

        tbar.addStretch(1)
        lay.addWidget(self._monitor_tbar_widget)

        # 主水平分割：左 [上: 实时波形 / 下: 命令终端 | 调试日志] + 右 [快捷控制]
        # 任意 1/2/3 通道组合隐出其余面板后均自动铺满窗口，无死区留白
        self.monitor_hsplit = QSplitter(Qt.Orientation.Horizontal)

        self.left_vsplit = QSplitter(Qt.Orientation.Vertical)
        self.scope_tab = ScopeWidget(self.telem)
        self.scope_tab.set_telem_commit_handler(self._commit_scope_telem)
        self.scope_tab.sig_offline_changed.connect(self._on_scope_offline_changed)
        self.left_vsplit.addWidget(self.scope_tab)

        self.bottom_hsplit = QSplitter(Qt.Orientation.Horizontal)
        self.cli_widget = ModbusCliWidget(self.modbus)
        self.cli_widget.sig_telem_changed.connect(self._on_cli_telem_changed)
        self.cli_widget.sig_board_cmd_written.connect(self._on_board_reg_written)
        self.bottom_hsplit.addWidget(self.cli_widget)

        self.log_panel = self._build_readonly_log_panel()
        self.bottom_hsplit.addWidget(self.log_panel)
        self.bottom_hsplit.setSizes([640, 420])
        self.left_vsplit.addWidget(self.bottom_hsplit)
        self.left_vsplit.setSizes([480, 235])
        self.monitor_hsplit.addWidget(self.left_vsplit)

        self.quick_rail = self._build_quick_control_rail()
        self.monitor_hsplit.addWidget(self.quick_rail)
        self.monitor_hsplit.setSizes([1060, 285])
        lay.addWidget(self.monitor_hsplit, 1)

        # 空状态引导卡（未连接任何通道或手动收起全部面板时居中展示）
        self._empty_monitor_host = QWidget()
        el = QVBoxLayout(self._empty_monitor_host)
        el.setContentsMargins(24, 24, 24, 24)
        el.addStretch(1)

        self._empty_card = QFrame()
        self._empty_card.setMaximumWidth(520)
        cl = QVBoxLayout(self._empty_card)
        cl.setContentsMargins(28, 24, 28, 22)
        cl.setSpacing(10)

        self._lbl_empty_title = QLabel("未连接设备通道")
        self._lbl_empty_title.setAlignment(Qt.AlignmentFlag.AlignCenter)
        cl.addWidget(self._lbl_empty_title)

        self._lbl_empty_desc = QLabel(
            "连接顶部任意通信通道后，对应监控与控制面板将自动展开：\n"
            "CMD (快捷控制 · 命令终端 · 参数配置 · 标定与验收)  ·  DATA (实时波形 · 自动化实验)  ·  LOG (调试日志)"
        )
        self._lbl_empty_desc.setWordWrap(True)
        self._lbl_empty_desc.setAlignment(Qt.AlignmentFlag.AlignCenter)
        cl.addWidget(self._lbl_empty_desc)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(10)
        btn_row.addStretch(1)
        self._btn_empty_auto = QPushButton("自动连接")
        self._btn_empty_auto.setMinimumHeight(32)
        self._btn_empty_auto.clicked.connect(self._on_auto_discover)
        btn_row.addWidget(self._btn_empty_auto)

        self._btn_empty_npz = QPushButton("载入 .npz 复盘")
        self._btn_empty_npz.setMinimumHeight(32)
        self._btn_empty_npz.clicked.connect(self._on_pick_offline_npz)
        btn_row.addWidget(self._btn_empty_npz)
        btn_row.addStretch(1)
        cl.addLayout(btn_row)

        self._lbl_empty_foot = QLabel("如需零握手连接普通串口或 VOFA+ 设备，请切换至「串口终端」页。")
        self._lbl_empty_foot.setAlignment(Qt.AlignmentFlag.AlignCenter)
        cl.addWidget(self._lbl_empty_foot)

        h_center = QHBoxLayout()
        h_center.addStretch(1)
        h_center.addWidget(self._empty_card)
        h_center.addStretch(1)
        el.addLayout(h_center)
        el.addStretch(1)
        lay.addWidget(self._empty_monitor_host, 1)
        return page

    def _on_scope_offline_changed(self, _active: bool) -> None:
        self._sync_channel_driven_ui()

    def _sync_monitor_panels(self) -> None:
        """按“物理通道可用性 ∧ 用户手动开关”同步实时监控页各面板与空态引导卡。"""
        avail_scope = self._avail_panels["scope"]
        avail_quick = self._avail_panels["quick"]
        avail_cli = self._avail_panels["cli"]
        avail_log = self._avail_panels["log"]
        any_avail = avail_scope or avail_quick or avail_cli or avail_log

        show_scope = avail_scope and self.btn_tog_scope.isChecked()
        show_quick = avail_quick and self.btn_tog_quick.isChecked()
        show_cli = avail_cli and self.btn_tog_cli.isChecked()
        show_log = avail_log and self.btn_tog_log.isChecked()

        left_visible = show_scope or show_cli or show_log
        any_visible = left_visible or show_quick

        self.scope_tab.setVisible(show_scope)
        self.cli_widget.setVisible(show_cli)
        self.log_panel.setVisible(show_log)
        self.bottom_hsplit.setVisible(show_cli or show_log)
        self.left_vsplit.setVisible(left_visible)
        self.quick_rail.setVisible(show_quick)
        self.quick_rail.setMaximumWidth(315 if left_visible else 460)
        self.monitor_hsplit.setVisible(any_visible)

        self._monitor_tbar_widget.setVisible(any_avail)
        self.btn_open_offline_npz.setVisible(any_avail and (not show_scope))

        self._empty_monitor_host.setVisible(not any_visible)
        if not any_visible:
            if any_avail:
                self._lbl_empty_title.setText("当前视图面板已全部收起")
                self._lbl_empty_desc.setText("点击上方「视图面板」中的对应开关即可重新展开监控或控制区。")
                self._btn_empty_auto.setVisible(False)
                self._lbl_empty_foot.setVisible(False)
            else:
                self._lbl_empty_title.setText("未连接设备通道")
                self._lbl_empty_desc.setText(
                    "连接顶部任意通信通道后，对应监控与控制面板将自动展开：\n"
                    "CMD (快捷控制 · 命令终端 · 参数配置 · 标定与验收)  ·  DATA (实时波形 · 自动化实验)  ·  LOG (调试日志)"
                )
                self._btn_empty_auto.setVisible(True)
                self._lbl_empty_foot.setVisible(True)

    def _on_pick_offline_npz(self) -> None:
        default_dir = str(ap.measurements_dir())
        fn, _ = QFileDialog.getOpenFileName(self, "载入历史录波 .npz 离线复盘", default_dir, "NumPy Archive (*.npz)")
        if fn:
            self.scope_tab.load_npz_file(fn)
            self.btn_tog_scope.setChecked(True)
            self._sync_channel_driven_ui()
            self.statusBar().showMessage(f"已在波形示波器加载离线复盘数据: {Path(fn).name}")

    def _build_quick_control_rail(self) -> QWidget:
        """右侧窄栏：高频快捷动作（全量完备操作交给下方 CLI）。"""
        rail = QWidget()
        rail.setMinimumWidth(235)
        rail.setMaximumWidth(320)
        lay = QVBoxLayout(rail)
        lay.setContentsMargins(4, 0, 2, 0)
        lay.setSpacing(6)

        # 启停与模式（所有部件受 CMD 通道门控，先发令、凭固件 ACK 更新显示）
        run_box = QGroupBox("运行控制")
        rg = QGridLayout(run_box)
        rg.setContentsMargins(6, 6, 6, 6)
        rg.setSpacing(5)

        self.btn_en = QPushButton("▶ 使能")
        self.btn_en.clicked.connect(lambda: self._mb_write(mt.REG_RUN_CMD, 1, "使能 (RUN_CMD=1)"))
        btn_dis = QPushButton("■ 停机")
        btn_dis.clicked.connect(lambda: self._mb_write(mt.REG_RUN_CMD, 0, "停机 (RUN_CMD=0)"))
        btn_clr = QPushButton("清故障")
        btn_clr.clicked.connect(lambda: self._mb_write(mt.REG_FAULT_CLR, 1, "清故障 (FAULT_CLR=1)"))
        rg.addWidget(self.btn_en, 0, 0)
        rg.addWidget(btn_dis, 0, 1)
        rg.addWidget(btn_clr, 0, 2)

        rg.addWidget(QLabel("模式:"), 1, 0)
        self.cb_ctrl_mode = DeviceBoundCombo()
        for k, v in mt.CTRL_MODE_NAMES.items():
            self.cb_ctrl_mode.addItem(f"{k}:{v}", k)
        self.cb_ctrl_mode.sync_confirmed(2, force=True)
        self.cb_ctrl_mode.setToolTip("选中经 CMD 下发控制模式；仅固件回复 ACK 后更新（运行态切模式会被固件拒绝）")
        self.cb_ctrl_mode.set_commit_handler(
            lambda val, txt: self._mb_write(mt.REG_CTRL_MODE, int(val), f"控制模式 ({txt})")
        )
        rg.addWidget(self.cb_ctrl_mode, 1, 1, 1, 2)

        rg.addWidget(QLabel("停机:"), 2, 0)
        self.cb_stop_mode = DeviceBoundCombo()
        self.cb_stop_mode.addItem("0:FREE (自由滑行)", 0)
        self.cb_stop_mode.addItem("1:BRAKE (电子刹车)", 1)
        self.cb_stop_mode.sync_confirmed(0, force=True)
        self.cb_stop_mode.setToolTip("选中经 CMD 下发停机策略，收到固件 ACK 后更新")
        self.cb_stop_mode.set_commit_handler(
            lambda val, txt: self._mb_write(mt.REG_STOP_MODE, int(val), f"停机策略 ({txt})")
        )
        rg.addWidget(self.cb_stop_mode, 2, 1, 1, 2)

        rg.addWidget(QLabel("同步核:"), 3, 0)
        self.cb_sync_mode = DeviceBoundCombo()
        for k, v in mt.SPD_SYNC_MODE_NAMES.items():
            self.cb_sync_mode.addItem(f"{k}:{v}", k)
        self.cb_sync_mode.sync_confirmed(2, force=True)
        self.cb_sync_mode.setToolTip("选中经 CMD 下发 Hall 观测同步核，仅非运行态允许切换")
        self.cb_sync_mode.set_commit_handler(self._commit_sync_mode)
        rg.addWidget(self.cb_sync_mode, 3, 1, 1, 2)
        lay.addWidget(run_box)

        # 速度给定（未编辑时实时镜像板卡 SPD_TARGET；回车/松手先发令、凭 ACK 生效）
        spd_box = QGroupBox("速度给定")
        spd_box.setToolTip("空闲时实时同步板卡 SPD_TARGET；输入框按 Enter 或滑条松手下发并凭固件 ACK 生效")
        sl = QVBoxLayout(spd_box)
        sl.setContentsMargins(6, 6, 6, 6)
        sl.setSpacing(5)

        sr = QHBoxLayout()
        self.sp_spd_target = DeviceBoundSpinBox()
        self.sp_spd_target.setRange(-1.0, 1.0)
        self.sp_spd_target.setDecimals(3)
        self.sp_spd_target.setSingleStep(0.05)
        self.sp_spd_target.sync_confirmed(0.0, force=True)
        self.sp_spd_target.setToolTip("空闲时自动同步板卡 SPD_TARGET；输入数值按 Enter 下发（Esc 或失焦取消草稿）")
        self.sp_spd_target.set_commit_handler(self._commit_spd_target)
        sr.addWidget(self.sp_spd_target, 1)
        self._lbl_spd_unit = QLabel("PU ↵")
        sr.addWidget(self._lbl_spd_unit)
        sl.addLayout(sr)

        self.sl_spd = DeviceBoundSlider(Qt.Orientation.Horizontal)
        self.sl_spd.setRange(-100, 100)
        self.sl_spd.sync_confirmed(0, force=True)
        self.sl_spd.setToolTip("拖动仅预览速度值，松开鼠标下发 1 帧 Modbus 并凭回复生效")
        self.sl_spd.set_handlers(
            commit=self._commit_spd_slider,
            preview=self._on_slider_preview,
            revert=self._on_slider_revert,
        )
        sl.addWidget(self.sl_spd)

        qgrid = QGridLayout()
        qgrid.setSpacing(3)
        presets = (-0.5, -0.3, -0.2, 0.0, 0.2, 0.3, 0.5)
        for idx, val in enumerate(presets):
            b = QPushButton(f"{val:+.1f}" if val != 0 else "0")
            b.setStyleSheet("QPushButton { padding: 3px 2px; font-size:11px; }")
            if val == 0:
                b.setToolTip("下发 0 PU（仅 SpdMin=0 时固件允许；停机请点「■ 停机」）")
            b.clicked.connect(lambda _c=False, v=val: self._quick_spd(v))
            qgrid.addWidget(b, idx // 4, idx % 4)
        sl.addLayout(qgrid)
        lay.addWidget(spd_box)

        # 可折叠矢量给定区（仅展开时参与按页回读）
        self.btn_vec_fold = QPushButton("▸ 矢量给定 (Idq / Udq)")
        self.btn_vec_fold.setCheckable(True)
        self.btn_vec_fold.setChecked(False)
        lay.addWidget(self.btn_vec_fold)

        self.vec_box = QWidget()
        vg = QGridLayout(self.vec_box)
        vg.setContentsMargins(4, 2, 4, 2)
        vg.setSpacing(4)
        self.sp_id = self._q16_spin(-0.5, 0.5, 0.0)
        self.sp_iq = self._q16_spin(-0.5, 0.5, 0.0)
        self.sp_ud = self._q16_spin(-0.5, 0.5, 0.0)
        self.sp_uq = self._q16_spin(-0.5, 0.5, 0.0)
        vg.addWidget(QLabel("Id:"), 0, 0)
        vg.addWidget(self.sp_id, 0, 1)
        vg.addWidget(QLabel("Iq:"), 0, 2)
        vg.addWidget(self.sp_iq, 0, 3)
        vg.addWidget(QLabel("Ud:"), 1, 0)
        vg.addWidget(self.sp_ud, 1, 1)
        vg.addWidget(QLabel("Uq:"), 1, 2)
        vg.addWidget(self.sp_uq, 1, 3)
        btn_vec = QPushButton("原子提交 Idq + Udq")
        btn_vec.clicked.connect(self._on_send_vectors)
        vg.addWidget(btn_vec, 2, 0, 1, 4)
        self.vec_box.setVisible(False)
        self.btn_vec_fold.toggled.connect(self._on_toggle_vec_fold)
        lay.addWidget(self.vec_box)

        lay.addStretch(1)
        return rail

    def _on_toggle_vec_fold(self, checked: bool) -> None:
        self.vec_box.setVisible(checked)
        self.btn_vec_fold.setText(("▾ " if checked else "▸ ") + "矢量给定 (Idq / Udq)")
        if checked and self.modbus.is_connected():
            self._poll_force_page = True

    def _setup_link_gates(self) -> None:
        """统一注册所有依赖通信通道的部件与子页面（未建链无条件禁用，建链/断线自动联动）。"""
        self._link_gate.bind(self.quick_rail, LINK_CMD, active_tooltip="")
        self._link_gate.bind_callback(self.scope_tab.set_link_state)
        self._link_gate.bind_callback(self.od_tab.set_link_state)
        self._link_gate.bind_callback(self.cli_widget.set_link_state)
        self._link_gate.bind_callback(self.studio_tab.set_link_state)
        self._link_gate.bind_callback(lambda mask: self.bench_tab.set_cmd_linked(bool(mask & LINK_CMD)))
        self._refresh_link_gates()

    def _current_link_mask(self) -> int:
        mask = LINK_NONE
        if self.modbus.is_connected():
            mask |= LINK_CMD
        if self.telem.is_connected():
            mask |= LINK_DATA
        if self.log_ser.is_connected():
            mask |= LINK_LOG
        return mask

    def _on_system_color_scheme_changed(self, scheme: Any) -> None:
        if scheme == Qt.ColorScheme.Dark:
            mode = "dark"
        elif scheme == Qt.ColorScheme.Light:
            mode = "light"
        else:
            mode = detect_system_theme()
        self.apply_theme(mode)

    def apply_theme(self, mode: str) -> None:
        """切换全软件深浅主题（macOS 系统切换深色/浅色外观时自动触发，无需重启）。"""
        t: ThemeTokens = set_current_theme(mode)
        app_inst = QApplication.instance()
        if isinstance(app_inst, QApplication):
            app_inst.setStyleSheet(build_app_stylesheet(t))

        self._lbl_dock_title.setStyleSheet(f"color:{t.text_muted}; font-size:11.5px;")
        dock_ss = (
            "QPushButton { padding: 1px 10px; font-size: 11.5px; }"
            f"QPushButton:checked {{ background-color:{t.btn_checked_bg}; border-color:{t.btn_checked_border}; color:{t.btn_checked_fg}; }}"
        )
        for b in (self.btn_tog_scope, self.btn_tog_quick, self.btn_tog_cli, self.btn_tog_log):
            b.setStyleSheet(dock_ss)
        self._empty_card.setStyleSheet(
            f"QFrame {{ background:{t.bg_card}; border:1px solid {t.border}; border-radius:8px; }}"
        )
        self._lbl_empty_title.setStyleSheet(
            f"font-size:15px; font-weight:700; color:{t.text_title}; background:transparent; border:none;"
        )
        self._lbl_empty_desc.setStyleSheet(
            f"font-size:12px; color:{t.text_muted}; background:transparent; border:none;"
        )
        self._lbl_empty_foot.setStyleSheet(
            f"font-size:11px; color:{t.text_muted}; background:transparent; border:none;"
        )
        self._btn_empty_auto.setStyleSheet(
            f"QPushButton {{ background-color:{t.btn_primary_bg}; color:{t.btn_primary_fg}; font-weight:600; padding:5px 18px; border-radius:5px; }}"
            f"QPushButton:hover {{ background-color:{t.btn_primary_hover}; }}"
        )

        self.btn_en.setStyleSheet(
            f"QPushButton {{ background-color:{t.btn_enable_bg}; color:#FFFFFF; font-weight:700; border:1px solid {t.btn_enable_bg}; }}"
            f"QPushButton:hover {{ background-color:{t.btn_enable_hover}; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self._lbl_spd_unit.setStyleSheet(f"color:{t.text_muted}; font-family:Menlo,monospace; font-size:11px;")
        self.btn_vec_fold.setStyleSheet(
            f"QPushButton {{ text-align:left; padding:4px 8px; color:{t.text_accent}; }}"
            f"QPushButton:disabled {{ color:{t.disabled_fg}; }}"
        )
        self._lbl_dbg_title.setStyleSheet(f"color:{t.accent_green}; font-weight:600;")

        self._refresh_status_pills_theme(t)
        self._refresh_update_button_theme(t)
        self._refilter_debug_log()
        self.scope_tab.apply_theme(t)
        self.cli_widget.apply_theme(t)
        self.od_tab.apply_theme(t)
        self.studio_tab.apply_theme(t)
        self.bench_tab.apply_theme(t)
        self.generic_tab.apply_theme(t)
        if self._active_update_dialog is not None:
            self._active_update_dialog.apply_theme(t)

    def _refresh_status_pills_theme(self, t: ThemeTokens) -> None:
        neutral = self._pill_style(t.pill_neutral_bg, t.pill_neutral_fg, t.pill_neutral_border)
        for w in (self.lbl_st_vbus, self.lbl_st_temp, self.lbl_st_spd, self.lbl_st_iq):
            w.setStyleSheet(neutral)
        if self._last_state is None:
            self.lbl_st_state.setStyleSheet(neutral)
            self.lbl_st_fault.setStyleSheet(neutral)
        else:
            if self._last_state == 5:
                bg, fg = t.pill_state_run_bg, t.pill_state_run_fg
            elif self._last_state == 7:
                bg, fg = t.pill_state_fault_bg, t.pill_state_fault_fg
            else:
                bg, fg = t.pill_state_idle_bg, t.pill_state_idle_fg
            self.lbl_st_state.setStyleSheet(self._pill_style(bg, fg, t.border_strong, bold=True))
            if (self._last_fault or 0) != 0:
                self.lbl_st_fault.setStyleSheet(
                    self._pill_style(t.pill_state_fault_bg, t.pill_state_fault_fg, t.err_border, bold=True)
                )
            else:
                self.lbl_st_fault.setStyleSheet(neutral)
        self._refresh_telem_pill(t)
        self._refresh_version_pill(t)

    def _refresh_version_pill(self, t: ThemeTokens | None = None) -> None:
        del t
        ident = self._board_identity
        if ident is None:
            self.conn_box.setTitle("通信连接")
            self.conn_box.setToolTip(self._conn_box_default_tip)
            return
        self.conn_box.setTitle(
            f"通信连接  ·  {ident.board_tag_str} | App {ident.fw_ver_str} · Core {ident.core_ver_str} · Proto {ident.proto_ver_str}"
        )
        s_name = mt.SENSOR_TYPE_NAMES.get(ident.sensor_type, str(ident.sensor_type))
        prof = self._board_profile
        prof_s = (
            f"{prof.source_path.name if prof.source_path else '已载入'} ({len(prof.objects)} 项)"
            if prof is not None
            else "未载入描述文件"
        )
        self.conn_box.setToolTip(
            f"当前板卡: {ident.board_tag_str} (UID32={ident.uid32_hex})\n"
            f"应用固件 (0xFE06): {ident.fw_ver_str} | 电机内核 (0xFE24): {ident.core_ver_str} | 通信协议 (0xFE02): {ident.proto_ver_str}\n"
            f"规格: {ident.foc_freq_hz // 1000} kHz · {ident.pole_pairs}pp · {s_name} · 0xFE22={ident.od_schema_hash_hex} ({prof_s})\n\n"
            f"{self._conn_box_default_tip}"
        )

    def _refresh_telem_pill(self, t: ThemeTokens | None = None) -> None:
        th = current_theme() if t is None else t
        st = self.telem.get_stats()
        if st.connected:
            if st.protocol == "off":
                self.lbl_st_telem.setText("Telem: 已关闭")
                self.lbl_st_telem.setStyleSheet(
                    self._pill_style(th.pill_telem_off_bg, th.pill_telem_off_fg, th.border_strong)
                )
            else:
                ok_stream = st.seq_drops == 0 and st.bad_crc == 0
                bg = th.pill_telem_ok_bg if ok_stream else th.pill_telem_warn_bg
                fg = th.pill_telem_ok_fg if ok_stream else th.pill_telem_warn_fg
                if ok_stream:
                    self.lbl_st_telem.setText(f"Telem: {st.eff_hz:.0f} Hz")
                else:
                    self.lbl_st_telem.setText(f"Telem: {st.eff_hz:.0f} Hz | D:{st.seq_drops} C:{st.bad_crc}")
                self.lbl_st_telem.setStyleSheet(self._pill_style(bg, fg, th.border_strong))
        else:
            self.lbl_st_telem.setText("Telem: 离线")
            self.lbl_st_telem.setStyleSheet(
                self._pill_style(th.pill_neutral_bg, th.pill_neutral_fg, th.pill_neutral_border)
            )

    def _reset_offline_status_pills(self) -> None:
        """CMD 断开时复位顶栏动态胶囊为离线态，防止旧数据误导为实时值。"""
        self._last_state = None
        self._last_quiescent = None
        self._last_fault = None
        self._last_sensor_type = None
        self._last_studio_epoch = None
        self._last_seen_epoch = None
        self._reboot_in_progress = False
        self._board_identity = None
        self._sync_mode_addr = None
        self._apply_channel_capabilities(None)
        self.lbl_st_state.setText("STATE: —")
        self.lbl_st_fault.setText("FAULT: —")
        self.lbl_st_vbus.setText("Vbus: —")
        self.lbl_st_temp.setText("Temp: —")
        self.lbl_st_spd.setText("Spd: —")
        self.lbl_st_iq.setText("Iq: —")
        self._refresh_status_pills_theme(current_theme())

    def _refresh_link_gates(self) -> None:
        mask = self._current_link_mask()
        self._link_gate.update(mask)
        if not (mask & LINK_CMD):
            self._reset_offline_status_pills()
        self._sync_channel_driven_ui()

    def _sync_channel_driven_ui(self) -> None:
        """按实际物理通道连接状态统一驱动顶栏、顶层标签页与实时监控子面板的自动显隐。"""
        has_cmd = self.modbus.is_connected()
        has_data = self.telem.is_connected()
        has_log = self.log_ser.is_connected()
        offline_scope = self.scope_tab.is_offline_mode()

        # 1. 顶部连接栏：当 CMD 已连且固件明确不具备 DATA / LOG 能力时隐藏对应通道入口
        ident = self._board_identity
        if has_cmd and ident is not None and ident.chan_caps != 0:
            self._chan_data_box.setVisible(ident.has_data_telem or has_data or self._data_connecting)
            self._chan_log_box.setVisible(ident.has_log_uart or has_log or self._log_connecting)
        else:
            self._chan_data_box.setVisible(True)
            self._chan_log_box.setVisible(True)

        # 2. 顶部实时状态栏：仅展示已连接通道对应的状态胶囊与急停按钮
        for w in self._cmd_status_widgets:
            w.setVisible(has_cmd)
        self.lbl_st_telem.setVisible(has_data)
        self._status_row_widget.setVisible(has_cmd or has_data)

        # 3. 顶层标签页：仅展示当前已连接通道支持的功能页（无外部工况插件时自动隐藏「自动化实验」）
        show_od = has_cmd
        show_studio = (has_cmd and has_data and self.studio_tab.has_experiments()) or self.studio_tab.is_running()
        show_bench = has_cmd or self.bench_tab.is_running()
        cur_w = self.tabs.currentWidget()
        if (
            (cur_w is self.od_tab and not show_od)
            or (cur_w is self.studio_tab and not show_studio)
            or (cur_w is self.bench_tab and not show_bench)
        ):
            self.tabs.setCurrentWidget(self.monitor_tab)
        self.tabs.setTabVisible(self.tabs.indexOf(self.od_tab), show_od)
        self.tabs.setTabVisible(self.tabs.indexOf(self.studio_tab), show_studio)
        self.tabs.setTabVisible(self.tabs.indexOf(self.bench_tab), show_bench)

        # 4. 实时监控页内 4 个子面板与切换开关：未连接通道直接隐出，新连入通道自动展开
        new_avail = {
            "scope": has_data or offline_scope,
            "quick": has_cmd,
            "cli": has_cmd,
            "log": has_log,
        }
        btn_map = {
            "scope": self.btn_tog_scope,
            "quick": self.btn_tog_quick,
            "cli": self.btn_tog_cli,
            "log": self.btn_tog_log,
        }
        for key, btn in btn_map.items():
            was_avail = self._avail_panels.get(key, False)
            is_avail = new_avail[key]
            btn.setVisible(is_avail)
            if is_avail and not was_avail:
                btn.blockSignals(True)
                btn.setChecked(True)
                btn.blockSignals(False)
        self._avail_panels = new_avail
        self.btn_tog_scope.setText("波形复盘" if (offline_scope and not has_data) else "实时波形")
        self._sync_monitor_panels()

    @staticmethod
    def _q16_spin(lo: float, hi: float, val: float) -> QDoubleSpinBox:
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setDecimals(4)
        sp.setSingleStep(0.01)
        sp.setValue(val)
        return sp

    def _build_readonly_log_panel(self) -> QWidget:
        """底栏右侧：纯只读 Debug 日志流（不发送任何命令，不连 LOG 串口时可折叠）。"""
        panel = QWidget()
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)

        bar = QHBoxLayout()
        bar.setSpacing(4)
        self._lbl_dbg_title = QLabel("调试日志")
        bar.addWidget(self._lbl_dbg_title)

        self.chk_dbg_ts = QCheckBox("时间")
        self.chk_dbg_ts.setChecked(True)
        self.chk_dbg_scroll = QCheckBox("滚屏")
        self.chk_dbg_scroll.setChecked(True)
        bar.addWidget(self.chk_dbg_ts)
        bar.addWidget(self.chk_dbg_scroll)

        self.ed_dbg_filter = QLineEdit()
        self.ed_dbg_filter.setPlaceholderText("过滤 (FSM/NVM/FAULT)...")
        self.ed_dbg_filter.textChanged.connect(self._refilter_debug_log)
        bar.addWidget(self.ed_dbg_filter, 1)

        btn_clr = QPushButton("清空")
        btn_clr.setMaximumHeight(22)
        btn_clr.setStyleSheet("QPushButton { padding:1px 7px; font-size:11px; }")
        btn_clr.clicked.connect(self._on_dbg_clear)
        btn_save = QPushButton("保存")
        btn_save.setMaximumHeight(22)
        btn_save.setStyleSheet("QPushButton { padding:1px 7px; font-size:11px; }")
        btn_save.clicked.connect(self._on_dbg_save_log)
        bar.addWidget(btn_clr)
        bar.addWidget(btn_save)
        lay.addLayout(bar)

        self.txt_dbg = QPlainTextEdit()
        self.txt_dbg.setReadOnly(True)
        self.txt_dbg.setMaximumBlockCount(4000)
        self.txt_dbg.setPlaceholderText("只读日志通道（可选连接顶部 LOG 串口查看启动/FSM/NVM/故障打印）...")
        lay.addWidget(self.txt_dbg, 1)
        return panel

    # =========================================================================
    # 后台热插拔串口自动发现 + 一键全连 + 拔线自恢复
    # =========================================================================
    def _active_port_owner(self, dev: str, exclude: str = "") -> str | None:
        if exclude != "modbus" and self.modbus.is_connected() and self.modbus.device == dev:
            return "CMD"
        if exclude != "usb" and self.telem.is_connected() and self.telem.device == dev:
            return "DATA"
        if exclude != "debug" and self.log_ser.is_connected() and self.log_ser.device == dev:
            return "LOG"
        if exclude != "generic" and hasattr(self, "generic_tab") and self.generic_tab.is_connected() and self.generic_tab.connected_device() == dev:
            return "串口终端"
        return None

    def _on_generic_conn_changed(self) -> None:
        self._last_port_sig = ()
        self._trigger_port_scan()

    def _trigger_port_scan(self) -> None:
        if self._scan_busy:
            return
        self._scan_busy = True

        def _worker() -> None:
            try:
                # Windows 无只读 lsof，后台轮询传 probe_busy=False 避免每 1.5 s open/close 串口惊扰硬件
                free_p, busy_p = list_serial_ports(include_non_usb=False, probe_busy=(os.name != "nt"))
                self.sig_ports_scanned.emit(free_p, busy_p)
            except Exception:
                pass
            finally:
                self._scan_busy = False

        threading.Thread(target=_worker, name="wb-port-scan", daemon=True).start()

    def _apply_scanned_ports(self, free_ports: list[Any], busy_ports: list[Any]) -> None:
        all_ports = [(p, False) for p in free_ports] + [(p, True) for p in busy_ports]
        present_devs = {p.device for p, _ in all_ports}

        # 检测已连接端口是否被热拔出或发生 I/O 断连（握手进行中或台架冷重启测试中跳过 CMD 强断）
        if (
            (not self._cmd_connecting)
            and (not self.bench_tab.is_running())
            and self.btn_mb_conn.isChecked()
            and ((not self.modbus.is_connected()) or (self.modbus.device not in present_devs))
        ):
            self._force_disconnect_modbus("检测到 CMD (Modbus) 串口断开或拔出")
        if (not self._data_connecting) and self.btn_usb_conn.isChecked() and ((not self.telem.is_connected()) or (self.telem.device not in present_devs)):
            self._force_disconnect_usb("检测到 DATA (USB遥测) 串口断开或拔出")
        if (not self._log_connecting) and self.btn_dbg_conn.isChecked() and ((not self.log_ser.is_connected()) or (self.log_ser.device not in present_devs)):
            self._force_disconnect_debug("检测到 LOG (Debug) 串口断开或拔出")

        sig = tuple((p.device, p.busy_by or "", busy, self._active_port_owner(p.device) or "") for p, busy in all_ports)
        if sig == self._last_port_sig:
            return
        self._last_port_sig = sig
        self.generic_tab.update_scanned_ports(all_ports)

        prev_mb = self.cb_mb_port.currentData()
        prev_usb = self.cb_usb_port.currentData()
        prev_dbg = self.cb_dbg_port.currentData()

        for cb, lock_dev in (
            (self.cb_mb_port, self.modbus.device if self.modbus.is_connected() else ""),
            (self.cb_usb_port, self.telem.device if self.telem.is_connected() else ""),
            (self.cb_dbg_port, self.log_ser.device if self.log_ser.is_connected() else ""),
        ):
            cb.blockSignals(True)
            cb.clear()
            for p, busy in all_ports:
                owner = self._active_port_owner(p.device)
                if owner:
                    tag = f" [已连:{owner}]"
                elif busy:
                    tag = f" [占用:{p.busy_by}]"
                else:
                    tag = ""
                cb.addItem(f"{Path(p.device).name} — {p.label_detail()}{tag}", p.device)
            if lock_dev:
                idx = cb.findData(lock_dev)
                if idx >= 0:
                    cb.setCurrentIndex(idx)
            cb.blockSignals(False)

        def _restore_or_hint(cb: QComboBox, prev: Any, keywords: tuple[str, ...], locked: bool) -> None:
            if locked:
                return
            if prev:
                idx = cb.findData(prev)
                if idx >= 0:
                    cb.setCurrentIndex(idx)
                    return
            for i in range(cb.count()):
                txt = cb.itemText(i).lower()
                if any(k in txt for k in keywords):
                    cb.setCurrentIndex(i)
                    return

        _restore_or_hint(self.cb_mb_port, prev_mb, ("ch340", "usbserial", "cp210", "ftdi"), self.modbus.is_connected())
        _restore_or_hint(self.cb_usb_port, prev_usb, ("pmsm", "vcp", "0483:5710", "stm32", "ch32"), self.telem.is_connected())
        _restore_or_hint(self.cb_dbg_port, prev_dbg, ("seekfree", "wireless", "daplink"), self.log_ser.is_connected())

    def _auto_stop_board_telem_on_data_disconnect(self, *, synchronous: bool = False) -> None:
        """DATA 通道断开时经 CMD 关闭板卡遥测 (0x0106=0)，避免 20 kHz ISR 持续采样与发波积压。"""
        if not self.modbus.is_connected() or self.modbus.experiment_active:
            return
        cur_data = self.scope_tab.cb_group.currentData()
        cur_gid = int(cur_data[1]) if (isinstance(cur_data, tuple) and len(cur_data) >= 2) else 0
        if cur_gid <= 0 and self.telem.protocol == "off":
            return

        def _stop_job() -> None:
            ok, _, _ = self.modbus.write_u32(mt.REG_TELEM_GROUP, 0)
            if ok:
                self.cli_widget.log_ui_action("telem 0  (DATA 断开自动关波)", True, "0x0106=0")

        self.scope_tab.sync_telem_ui(group_id=0, div=-1)
        if synchronous:
            _stop_job()
        else:
            threading.Thread(target=_stop_job, name="wb-stop-telem", daemon=True).start()

    def _apply_channel_capabilities(self, ident: bc.SysIdentity | None) -> None:
        """依据 0xFE00 能力掩码裁剪固件相关控件条目（控制模式/刹车/同步核/遥测协议），并同步通道显隐。"""
        # 1. 恢复或按 MOTOR_CAPS 裁剪运行控制模式/停机/同步核条目
        mode_model = self.cb_ctrl_mode.model()
        stop_model = self.cb_stop_mode.model()
        if ident is None or ident.caps == 0:
            for i in range(self.cb_ctrl_mode.count()):
                it = mode_model.item(i) if hasattr(mode_model, "item") else None
                if it is not None:
                    it.setEnabled(True)
            for i in range(self.cb_stop_mode.count()):
                it = stop_model.item(i) if hasattr(stop_model, "item") else None
                if it is not None:
                    it.setEnabled(True)
            self._sync_mode_addr = None
            self.cb_sync_mode.setEnabled(True)
            self.scope_tab.set_board_caps(
                foc_freq_hz=20000,
                has_bin32=True,
                has_jf4=True,
                sensor_type=None,
                has_adrc=True,
            )
        else:
            for i in range(self.cb_ctrl_mode.count()):
                m_val = int(self.cb_ctrl_mode.itemData(i))
                it = mode_model.item(i) if hasattr(mode_model, "item") else None
                if it is not None:
                    it.setEnabled(bool(ident.caps & (1 << (bc.CAP_MODE_BASE_SHIFT + m_val))))
            has_brake = bool(ident.caps & bc.CAP_HW_BRAKE)
            for i in range(self.cb_stop_mode.count()):
                s_val = int(self.cb_stop_mode.itemData(i))
                it = stop_model.item(i) if hasattr(stop_model, "item") else None
                if it is not None:
                    it.setEnabled(True if s_val == 0 else has_brake)
            is_hall = ident.sensor_type == mt.SENSOR_HALL
            has_adrc = ident.spd_reg_type == 4
            sync_obj = self._board_profile.find_by_role("spd_sync_mode") if self._board_profile is not None else None
            if self._board_profile is not None:
                has_sync = is_hall and (sync_obj is not None)
                self._sync_mode_addr = sync_obj.addr if sync_obj is not None else None
            else:
                has_sync = is_hall and has_adrc
                self._sync_mode_addr = mt.REG_SPD_SYNC_MODE if has_sync else None
            self.cb_sync_mode.setEnabled(has_sync)
            self.cb_sync_mode.setToolTip(
                f"选中经 CMD 下发 Hall 观测同步核 (0x{self._sync_mode_addr:04X})，仅非运行态允许切换"
                if (has_sync and self._sync_mode_addr is not None)
                else f"当前板卡 ({mt.SENSOR_TYPE_NAMES.get(ident.sensor_type, str(ident.sensor_type))}) 未启用 Hall 观测同步核"
            )
            self.scope_tab.set_board_caps(
                foc_freq_hz=ident.foc_freq_hz or 20000,
                has_bin32=ident.has_telem_bin32 if ident.chan_caps else True,
                has_jf4=ident.has_telem_jf4 if ident.chan_caps else True,
                sensor_type=ident.sensor_type,
                has_adrc=has_adrc,
            )

        # 2. 同步顶部通道入口（按 chan_caps 隐藏固件不存在的 DATA/LOG 入口）及面板/标签页显隐
        self._sync_channel_driven_ui()

    def _force_disconnect_modbus(self, reason: str) -> None:
        self._cmd_connecting = False
        self.modbus.disconnect()
        self.btn_mb_conn.blockSignals(True)
        self.btn_mb_conn.setChecked(False)
        self.btn_mb_conn.setText("连接")
        self.btn_mb_conn.setEnabled(True)
        self.btn_mb_conn.blockSignals(False)
        self.cb_mb_port.setEnabled(True)
        self.cb_mb_baud.setEnabled(True)
        self.sp_mb_id.setEnabled(True)
        self._board_profile = None
        self.cli_widget.apply_profile(None)
        self.od_tab.apply_profile(None)
        self._refresh_link_gates()
        self.statusBar().showMessage(f"⚠ {reason}")

    def _force_disconnect_usb(self, reason: str) -> None:
        was_conn = self.telem.is_connected()
        self._data_connecting = False
        self._data_chan_info = None
        self.telem.disconnect()
        self.btn_usb_conn.blockSignals(True)
        self.btn_usb_conn.setChecked(False)
        self.btn_usb_conn.setText("连接")
        self.btn_usb_conn.setEnabled(True)
        self.btn_usb_conn.blockSignals(False)
        self.cb_usb_port.setEnabled(True)
        if was_conn:
            self._auto_stop_board_telem_on_data_disconnect()
        self._refresh_link_gates()
        self.statusBar().showMessage(f"⚠ {reason}")

    def _force_disconnect_debug(self, reason: str) -> None:
        self._log_connecting = False
        self._log_chan_info = None
        self.log_ser.disconnect()
        self.btn_dbg_conn.blockSignals(True)
        self.btn_dbg_conn.setChecked(False)
        self.btn_dbg_conn.setText("连接")
        self.btn_dbg_conn.setEnabled(True)
        self.btn_dbg_conn.blockSignals(False)
        self.cb_dbg_port.setEnabled(True)
        self.cb_dbg_baud.setEnabled(True)
        self._refresh_link_gates()
        self.statusBar().showMessage(f"⚠ {reason}")

    def _on_toggle_modbus(self, checked: bool) -> None:
        if checked:
            dev = self.cb_mb_port.currentData()
            baud = int(self.cb_mb_baud.currentData() or 115200)
            slave_id = int(self.sp_mb_id.value())
            if not dev:
                self.btn_mb_conn.setChecked(False)
                return
            owner = self._active_port_owner(dev, exclude="modbus")
            if owner:
                self.btn_mb_conn.setChecked(False)
                QMessageBox.warning(self, "串口冲突", f"{dev} 已被本软件的 [{owner}] 占用。")
                return

            self._cmd_connecting = True
            self.btn_mb_conn.setEnabled(False)
            self.btn_mb_conn.setText("握手中...")
            self.cb_mb_port.setEnabled(False)
            self.cb_mb_baud.setEnabled(False)
            self.sp_mb_id.setEnabled(False)
            self.statusBar().showMessage(f"⏳ CMD (Modbus) 正在握手 {dev} @ {baud} (ID={slave_id})...")

            def _hs_worker() -> None:
                try:
                    ok, msg = self.modbus.connect(dev, baud, slave_id)
                    if not ok:
                        self.sig_cmd_handshake_done.emit(False, msg, None)
                        return
                    ok_id, ident, err_id = self.modbus.read_sys_identity()
                    if not ok_id or ident is None:
                        self.modbus.disconnect()
                        self.sig_cmd_handshake_done.emit(
                            False,
                            f"CMD 协议握手失败 (0xFE00): {err_id}\n\n"
                            f"请核对：\n• 串口是否接至板卡 Modbus 口 ({dev})\n"
                            f"• 波特率 ({baud}) 与从机号 (ID={slave_id}) 是否匹配\n"
                            "• 若需直连非 SDK 通用串口，请切至「串口终端」页。",
                            None,
                        )
                        return
                    self.sig_cmd_handshake_done.emit(True, dev, ident)
                except Exception as exc:
                    self.modbus.disconnect()
                    self.sig_cmd_handshake_done.emit(False, f"CMD 握手异常: {exc}", None)

            threading.Thread(target=_hs_worker, name="wb-cmd-hs", daemon=True).start()
        else:
            self._cmd_connecting = False
            self.modbus.disconnect()
            self.btn_mb_conn.setText("连接")
            self.cb_mb_port.setEnabled(True)
            self.cb_mb_baud.setEnabled(True)
            self.sp_mb_id.setEnabled(True)
            self._board_profile = None
            self.cli_widget.apply_profile(None)
            self.od_tab.apply_profile(None)
            self._refresh_link_gates()
            self.statusBar().showMessage("CMD (Modbus) 已断开")
            self._last_port_sig = ()

    def _on_od_profile_changed(self, prof: Any) -> None:
        """用户在 Tab 2 通过访达手动载入或卸载 od_profile.json 时，同步更新 CLI、驾驶舱与顶栏提示。"""
        self._board_profile = prof if isinstance(prof, op.OdProfile) else None
        evaluated = self.od_tab.current_evaluated_entries()
        self.cli_widget.apply_profile(self._board_profile, evaluated)
        self._apply_channel_capabilities(self._board_identity)
        self._refresh_version_pill()
        if self.modbus.is_connected():
            self._poll_force_page = True

    def _on_cmd_handshake_done(self, ok: bool, msg_or_dev: str, ident: Any) -> None:
        self._cmd_connecting = False
        self.btn_mb_conn.setEnabled(True)
        if not ok or not isinstance(ident, bc.SysIdentity):
            self.btn_mb_conn.blockSignals(True)
            self.btn_mb_conn.setChecked(False)
            self.btn_mb_conn.setText("连接")
            self.btn_mb_conn.blockSignals(False)
            self.cb_mb_port.setEnabled(True)
            self.cb_mb_baud.setEnabled(True)
            self.sp_mb_id.setEnabled(True)
            self._refresh_link_gates()
            self.statusBar().showMessage("✖ CMD (Modbus) 握手失败，已拒绝连接")
            QMessageBox.warning(self, "CMD (Modbus) 握手失败", msg_or_dev)
            return

        self._board_identity = ident
        self._last_sensor_type = ident.sensor_type
        self.btn_mb_conn.setText("断开")

        # 按 BOARD_TAG + 0xFE22 契约指纹自动发现匹配外部业务描述文件 (od_profile.json)
        prof = op.auto_discover_profile(ident.board_tag_str, ident.od_schema_hash)
        if prof is not None:
            allow, pkind, pmsg = op.verify_profile_against_board(
                prof,
                board_tag_str=ident.board_tag_str,
                fw_schema_hash=ident.od_schema_hash,
            )
            if not allow:
                prof = None
                pkind = "none"
                pmsg = f"未找到匹配 {ident.board_tag_str} ({ident.od_schema_hash_hex}) 的描述文件，请点击「载入描述文件」"
        else:
            pkind = "none"
            pmsg = f"未自动找到 {ident.board_tag_str} ({ident.od_schema_hash_hex}) 的 od_profile.json，请点击「载入描述文件」"

        self._board_profile = prof
        self.od_tab.apply_identity(ident)
        evaluated = self.od_tab.apply_profile(prof, status_kind=pkind, status_msg=pmsg)
        self.cli_widget.apply_profile(prof, evaluated)
        self._refresh_version_pill()
        self.bench_tab.apply_identity(ident)
        self._apply_channel_capabilities(ident)
        if ident.foc_freq_hz > 0:
            self.telem.configure_stream(fs_foc_hz=float(ident.foc_freq_hz), clear_ring=False)

        # 跨通道 UID32 一致性核验：若之前已连 DATA/LOG 属于另一块板卡，立即断开并告警
        mismatches: list[str] = []
        if self._data_chan_info is not None and ident.uid32 != 0 and self._data_chan_info.uid32 != ident.uid32:
            mismatches.append(f"DATA ({self._data_chan_info.board_tag} UID={self._data_chan_info.uid32_hex})")
            self._force_disconnect_usb("DATA 通道 UID32 与 CMD 板卡不匹配，已自动断开")
        if self._log_chan_info is not None and ident.uid32 != 0 and self._log_chan_info.uid32 != ident.uid32:
            mismatches.append(f"LOG ({self._log_chan_info.board_tag} UID={self._log_chan_info.uid32_hex})")
            self._force_disconnect_debug("LOG 通道 UID32 与 CMD 板卡不匹配，已自动断开")

        prof_note = (
            f"OD={len(prof.objects)}项({prof.source_path.name if prof.source_path else 'JSON'}"
            f"{'·仅读' if pkind == 'hash_mismatch' else ''})"
            if prof is not None
            else "未载入JSON"
        )
        self.statusBar().showMessage(
            f"✓ CMD 握手通过: {ident.board_tag_str} App {ident.fw_ver_str} · Core {ident.core_ver_str} · Proto {ident.proto_ver_str} (UID={ident.uid32_hex}, {prof_note})"
        )
        self._last_port_sig = ()
        self._poll_force_page = True
        self._refresh_link_gates()
        self._sync_board_controls_async()
        if mismatches:
            QMessageBox.warning(
                self,
                "跨通道板卡 UID 不一致",
                f"当前 CMD 板卡为 {ident.board_tag_str} (UID={ident.uid32_hex})，以下已连通道归属不同板卡并已自动断开：\n• "
                + "\n• ".join(mismatches),
            )

    def _open_verified_data_channel(self, dev: str, ch_info: tp.ChanIdInfo) -> tuple[bool, str]:
        """在完成 ?PMSM:ID 握手与 UID32 校验后打开 DATA 高速遥测流。"""
        if self._board_identity is not None and self._board_identity.uid32 != 0 and ch_info.uid32 != self._board_identity.uid32:
            return (
                False,
                f"UID32 不匹配：该 DATA 口属于 {ch_info.board_tag} (UID={ch_info.uid32_hex})，"
                f"与当前 CMD 板卡 ({self._board_identity.board_tag_str} UID={self._board_identity.uid32_hex}) 不是同一块板卡。",
            )
        proto, gid = self.scope_tab.cb_group.currentData()
        div = int(self.scope_tab.cb_div.currentData())
        if gid == 0:
            self.telem.configure_stream(protocol="off", schema_id=0, div=div, clear_ring=True)
        elif gid > 0:
            self.telem.configure_stream(schema_id=gid, div=div, clear_ring=True)
        else:
            self.telem.configure_stream(protocol=proto, schema_id=0, div=div, clear_ring=True)
        ok, msg = self.telem.connect(dev, 115200)
        if not ok:
            return False, msg
        self._data_chan_info = ch_info
        self.btn_usb_conn.blockSignals(True)
        self.btn_usb_conn.setChecked(True)
        self.btn_usb_conn.setText("断开")
        self.btn_usb_conn.setEnabled(True)
        self.btn_usb_conn.blockSignals(False)
        self.cb_usb_port.setEnabled(False)
        self._refresh_link_gates()
        self._last_port_sig = ()
        self.statusBar().showMessage(f"✓ DATA 握手通过: {ch_info.board_tag} {ch_info.fw_ver_str} (UID={ch_info.uid32_hex})")
        return True, ""

    def _on_toggle_usb(self, checked: bool) -> None:
        if checked:
            dev = self.cb_usb_port.currentData()
            if not dev:
                self.btn_usb_conn.setChecked(False)
                return
            owner = self._active_port_owner(dev, exclude="usb")
            if owner:
                self.btn_usb_conn.setChecked(False)
                QMessageBox.warning(self, "串口冲突", f"{dev} 已被本软件的 [{owner}] 占用。")
                return
            self._data_connecting = True
            self.btn_usb_conn.setEnabled(False)
            self.btn_usb_conn.setText("握手中...")
            self.cb_usb_port.setEnabled(False)
            self.statusBar().showMessage(f"⏳ DATA (遥测) 正在握手 {dev}...")

            def _hs_data() -> None:
                try:
                    ok_p, info, err_p = bc.probe_chan_id_port(
                        dev,
                        baudrate=115200,
                        timeout_s=0.32,
                        expected_role=tp.CHAN_ROLE_DATA,
                    )
                    self.sig_data_handshake_done.emit(ok_p, err_p, dev, info)
                except Exception as exc:
                    self.sig_data_handshake_done.emit(False, f"DATA 握手异常: {exc}", dev, None)

            threading.Thread(target=_hs_data, name="wb-data-hs", daemon=True).start()
        else:
            self._data_connecting = False
            self._data_chan_info = None
            self.telem.disconnect()
            self.btn_usb_conn.setText("连接")
            self.cb_usb_port.setEnabled(True)
            self._auto_stop_board_telem_on_data_disconnect()
            self._refresh_link_gates()
            self.statusBar().showMessage("DATA (遥测) 已断开（已同步关闭板卡遥测输出）")
            self._last_port_sig = ()

    def _on_data_handshake_done(self, ok: bool, err: str, dev: str, ch_info: Any) -> None:
        self._data_connecting = False
        self.btn_usb_conn.setEnabled(True)
        if not ok or not isinstance(ch_info, tp.ChanIdInfo):
            self.btn_usb_conn.blockSignals(True)
            self.btn_usb_conn.setChecked(False)
            self.btn_usb_conn.setText("连接")
            self.btn_usb_conn.blockSignals(False)
            self.cb_usb_port.setEnabled(True)
            self._refresh_link_gates()
            self.statusBar().showMessage("✖ DATA 握手失败，已拒绝连接")
            QMessageBox.warning(
                self,
                "DATA (遥测) 握手失败",
                f"{err}\n\n若需连接非 SDK 通用串口/VOFA+ 设备，请切至「串口终端」页。",
            )
            return
        ok_open, open_err = self._open_verified_data_channel(dev, ch_info)
        if not ok_open:
            self.btn_usb_conn.blockSignals(True)
            self.btn_usb_conn.setChecked(False)
            self.btn_usb_conn.setText("连接")
            self.btn_usb_conn.blockSignals(False)
            self.cb_usb_port.setEnabled(True)
            self._refresh_link_gates()
            QMessageBox.warning(self, "DATA (遥测) 连接失败", open_err)

    def _open_verified_log_channel(self, dev: str, baud: int, ch_info: tp.ChanIdInfo) -> tuple[bool, str]:
        """在完成 ?PMSM:ID 握手与 UID32 校验后打开 LOG 只读日志口。"""
        if self._board_identity is not None and self._board_identity.uid32 != 0 and ch_info.uid32 != self._board_identity.uid32:
            return (
                False,
                f"UID32 不匹配：该 LOG 口属于 {ch_info.board_tag} (UID={ch_info.uid32_hex})，"
                f"与当前 CMD 板卡 ({self._board_identity.board_tag_str} UID={self._board_identity.uid32_hex}) 不是同一块板卡。",
            )
        ok, msg = self.log_ser.connect(dev, baud)
        if not ok:
            return False, msg
        self._log_chan_info = ch_info
        self.btn_dbg_conn.blockSignals(True)
        self.btn_dbg_conn.setChecked(True)
        self.btn_dbg_conn.setText("断开")
        self.btn_dbg_conn.setEnabled(True)
        self.btn_dbg_conn.blockSignals(False)
        self.cb_dbg_port.setEnabled(False)
        self.cb_dbg_baud.setEnabled(False)
        self._refresh_link_gates()
        self._last_port_sig = ()
        self.statusBar().showMessage(f"✓ LOG 握手通过: {ch_info.board_tag} {ch_info.fw_ver_str} (UID={ch_info.uid32_hex}) @ {baud}")
        return True, ""

    def _on_toggle_debug(self, checked: bool) -> None:
        if checked:
            dev = self.cb_dbg_port.currentData()
            baud = int(self.cb_dbg_baud.currentData() or 115200)
            if not dev:
                self.btn_dbg_conn.setChecked(False)
                return
            owner = self._active_port_owner(dev, exclude="debug")
            if owner:
                self.btn_dbg_conn.setChecked(False)
                QMessageBox.warning(self, "串口冲突", f"{dev} 已被本软件的 [{owner}] 占用。")
                return
            self._log_connecting = True
            self.btn_dbg_conn.setEnabled(False)
            self.btn_dbg_conn.setText("握手中...")
            self.cb_dbg_port.setEnabled(False)
            self.cb_dbg_baud.setEnabled(False)
            self.statusBar().showMessage(f"⏳ LOG (只读日志) 正在握手 {dev} @ {baud}...")

            def _hs_log() -> None:
                try:
                    ok_p, info, err_p = bc.probe_chan_id_port(
                        dev,
                        baudrate=baud,
                        timeout_s=0.28,
                        expected_role=tp.CHAN_ROLE_LOG,
                    )
                    self.sig_log_handshake_done.emit(ok_p, err_p, dev, baud, info)
                except Exception as exc:
                    self.sig_log_handshake_done.emit(False, f"LOG 握手异常: {exc}", dev, baud, None)

            threading.Thread(target=_hs_log, name="wb-log-hs", daemon=True).start()
        else:
            self._log_connecting = False
            self._log_chan_info = None
            self.log_ser.disconnect()
            self.btn_dbg_conn.setText("连接")
            self.cb_dbg_port.setEnabled(True)
            self.cb_dbg_baud.setEnabled(True)
            self._refresh_link_gates()
            self.statusBar().showMessage("LOG (只读日志) 已断开")
            self._last_port_sig = ()

    def _on_log_handshake_done(self, ok: bool, err: str, dev: str, baud: int, ch_info: Any) -> None:
        self._log_connecting = False
        self.btn_dbg_conn.setEnabled(True)
        if not ok or not isinstance(ch_info, tp.ChanIdInfo):
            self.btn_dbg_conn.blockSignals(True)
            self.btn_dbg_conn.setChecked(False)
            self.btn_dbg_conn.setText("连接")
            self.btn_dbg_conn.blockSignals(False)
            self.cb_dbg_port.setEnabled(True)
            self.cb_dbg_baud.setEnabled(True)
            self._refresh_link_gates()
            self.statusBar().showMessage("✖ LOG 握手失败，已拒绝连接")
            QMessageBox.warning(
                self,
                "LOG (只读日志) 握手失败",
                f"{err}\n\n请检查串口与波特率 ({baud})；若需连接通用串口，请切至「串口终端」页。",
            )
            return
        ok_open, open_err = self._open_verified_log_channel(dev, baud, ch_info)
        if not ok_open:
            self.btn_dbg_conn.blockSignals(True)
            self.btn_dbg_conn.setChecked(False)
            self.btn_dbg_conn.setText("连接")
            self.btn_dbg_conn.blockSignals(False)
            self.cb_dbg_port.setEnabled(True)
            self.cb_dbg_baud.setEnabled(True)
            self._refresh_link_gates()
            QMessageBox.warning(self, "LOG (只读日志) 连接失败", open_err)

    def _on_auto_discover(self) -> None:
        """并发探测所有空闲 USB 串口（不碰外部占用与通用串口），按 UID32 自动配对并连接同板三口。"""
        if self._discover_busy or self._cmd_connecting or self._data_connecting or self._log_connecting:
            return
        self._discover_busy = True
        self.btn_conn_all.setEnabled(False)
        self.btn_conn_all.setText("探测中...")
        self._btn_empty_auto.setEnabled(False)
        self._btn_empty_auto.setText("探测中...")
        cur_baud = int(self.cb_mb_baud.currentData() or 115200)
        log_baud = int(self.cb_dbg_baud.currentData() or 115200)
        slave_id = int(self.sp_mb_id.value())
        cmd_bauds = tuple(dict.fromkeys((cur_baud, 115200, 38400)))
        self.statusBar().showMessage(f"正在并发探测空闲 USB 串口 (CMD 候选波特率={cmd_bauds}, ID={slave_id})...")

        def _worker() -> None:
            try:
                res, busy = bc.discover_sdk_ports(
                    cmd_baudrates=cmd_bauds,
                    log_baudrate=log_baud,
                    slave_id=slave_id,
                    include_non_usb=False,
                    timeout_s=0.25,
                )
            except Exception:
                res, busy = [], []
            self.sig_discover_done.emit(res, busy)

        threading.Thread(target=_worker, name="wb-auto-discover", daemon=True).start()

    def _on_discover_done(self, results: list[Any], _busy: list[Any]) -> None:
        self._discover_busy = False
        self.btn_conn_all.setEnabled(True)
        self.btn_conn_all.setText("自动连接")
        self._btn_empty_auto.setEnabled(True)
        self._btn_empty_auto.setText("自动连接")

        by_uid: dict[int, list[bc.PortProbeResult]] = {}
        for r in results:
            if isinstance(r, bc.PortProbeResult) and r.role in ("CMD", "DATA", "LOG") and r.uid32 != 0:
                by_uid.setdefault(r.uid32, []).append(r)

        if not by_uid:
            self.statusBar().showMessage("未发现可配对的空闲 PMSM SDK 自描述串口（已连接或外部占用的串口未触碰）")
            return

        # 优先匹配当前已连 CMD 板卡的 UID32；否则优先选带 CMD 口的板卡
        target_uid: int | None = None
        if self._board_identity is not None and self._board_identity.uid32 in by_uid:
            target_uid = self._board_identity.uid32
        else:
            for uid, items in by_uid.items():
                if any(x.role == "CMD" for x in items):
                    target_uid = uid
                    break
            if target_uid is None:
                target_uid = next(iter(by_uid))

        group = by_uid[target_uid]
        cmd_r = next((x for x in group if x.role == "CMD"), None)
        data_r = next((x for x in group if x.role == "DATA"), None)
        log_r = next((x for x in group if x.role == "LOG"), None)

        def _select_combo(cb: QComboBox, dev: str) -> None:
            idx = cb.findData(dev)
            if idx < 0:
                cb.addItem(f"{Path(dev).name} (自动发现)", dev)
                idx = cb.findData(dev)
            if idx >= 0:
                cb.setCurrentIndex(idx)

        paired_tags: list[str] = []
        if cmd_r is not None and not self.modbus.is_connected():
            _select_combo(self.cb_mb_port, cmd_r.device)
            b_idx = self.cb_mb_baud.findData(cmd_r.baudrate)
            if b_idx >= 0:
                self.cb_mb_baud.setCurrentIndex(b_idx)
            self.btn_mb_conn.blockSignals(True)
            self.btn_mb_conn.setChecked(True)
            self.btn_mb_conn.blockSignals(False)
            self._on_toggle_modbus(True)
            paired_tags.append(f"CMD:{Path(cmd_r.device).name}@{cmd_r.baudrate}")

        if data_r is not None and data_r.chan_info is not None and not self.telem.is_connected():
            _select_combo(self.cb_usb_port, data_r.device)
            ok_d, err_d = self._open_verified_data_channel(data_r.device, data_r.chan_info)
            if ok_d:
                paired_tags.append(f"DATA:{Path(data_r.device).name}")
            elif err_d:
                self.statusBar().showMessage(f"⚠ DATA 自动配对跳过: {err_d}")

        if log_r is not None and log_r.chan_info is not None and not self.log_ser.is_connected():
            _select_combo(self.cb_dbg_port, log_r.device)
            log_baud = int(self.cb_dbg_baud.currentData() or 115200)
            ok_l, err_l = self._open_verified_log_channel(log_r.device, log_baud, log_r.chan_info)
            if ok_l:
                paired_tags.append(f"LOG:{Path(log_r.device).name}")
            elif err_l:
                self.statusBar().showMessage(f"⚠ LOG 自动配对跳过: {err_l}")

        head = cmd_r or group[0]
        extra_note = f"（另有 {len(by_uid) - 1} 块板卡未选）" if len(by_uid) > 1 else ""
        if paired_tags:
            self.statusBar().showMessage(
                f"✓ 自动配对 {head.board_tag} {head.fw_ver_str} (UID=0x{target_uid:08X}): {' + '.join(paired_tags)}{extra_note}"
            )

    def _on_disconnect_all(self) -> None:
        # 先断 DATA 并同步经 CMD 关遥测，再断 CMD 与 LOG
        if self.btn_usb_conn.isChecked():
            self._data_connecting = False
            self._data_chan_info = None
            self.telem.disconnect()
            self.btn_usb_conn.blockSignals(True)
            self.btn_usb_conn.setChecked(False)
            self.btn_usb_conn.setText("连接")
            self.btn_usb_conn.setEnabled(True)
            self.btn_usb_conn.blockSignals(False)
            self.cb_usb_port.setEnabled(True)
            self._auto_stop_board_telem_on_data_disconnect(synchronous=True)
        if self.btn_mb_conn.isChecked():
            self.btn_mb_conn.setChecked(False)
            self._on_toggle_modbus(False)
        if self.btn_dbg_conn.isChecked():
            self.btn_dbg_conn.setChecked(False)
            self._on_toggle_debug(False)
        self._refresh_link_gates()
        self.statusBar().showMessage("SDK 三通道已全部断开")

    def _on_studio_finished(self) -> None:
        self._sync_channel_driven_ui()
        self._sync_board_controls_async()

    def _on_bench_finished(self, _all_ok: bool, _summary: str) -> None:
        self._poll_force_page = True
        self._sync_channel_driven_ui()
        if self.modbus.is_connected():
            self._sync_board_controls_async()

    def _on_estop(self) -> None:
        if self.studio_tab.is_running():
            self.studio_tab.abort_running()
        if self.bench_tab.is_running():
            self.bench_tab.abort_running("全局急停 E-STOP")
        if self.modbus.is_connected():
            ok, msg = self.modbus.emergency_stop()
            self.cli_widget.log_ui_action("dis ; spd 0  (E-STOP)", ok, msg)
            if ok:
                self.sp_spd_target.sync_confirmed(0.0, force=True)
                self.sl_spd.sync_confirmed(0, force=True)
            self.statusBar().showMessage(f"⛔ 急停触发: {msg}")
            if not ok:
                QMessageBox.critical(self, "急停通信异常", msg)
        else:
            self.statusBar().showMessage("⛔ 急停触发（CMD 未连接，已中止实验）")

    # =========================================================================
    # 按可见页动态调度轮询 & 控件权威同步 (Page-Aware Polling)
    # =========================================================================
    def _on_status_tick(self) -> None:
        self._refresh_telem_pill()

        if (
            self.modbus.is_connected()
            and not self._cmd_connecting
            and not self.modbus.experiment_active
            and not self._poll_busy
            and not self._reboot_in_progress
        ):
            self._poll_busy = True
            self._poll_tick_cnt += 1
            tick_n = self._poll_tick_cnt
            force_page = self._poll_force_page
            self._poll_force_page = False
            cur_w = self.tabs.currentWidget()
            if cur_w is self.monitor_tab:
                active_tab = "monitor"
            elif cur_w is self.od_tab:
                active_tab = "od"
            elif cur_w is self.studio_tab:
                active_tab = "studio"
            else:
                active_tab = "other"
            vec_visible = self.vec_box.isVisible()
            sync_addr = self._sync_mode_addr
            prof = self._board_profile
            acc_obj = prof.find_by_role("spd_acc") if prof is not None else None
            dec_obj = prof.find_by_role("spd_dec") if prof is not None else None
            acc_addr = acc_obj.addr if acc_obj is not None else mt.REG_SPD_ACC_STEP
            dec_addr = dec_obj.addr if dec_obj is not None else mt.REG_SPD_DEC_STEP
            od_plan = self.od_tab.build_live_read_plan() if active_tab == "od" else {}
            od_synced_epoch = self.od_tab.last_synced_epoch if active_tab == "od" else None
            studio_synced_epoch = self._last_studio_epoch if active_tab == "studio" else None

            def _poll() -> None:
                bundle: dict[str, Any] = {"tab": active_tab}
                try:
                    ok_z0, sample, _ = self.modbus.read_zone0()
                    if not ok_z0 or sample is None:
                        return
                    bundle["zone0"] = sample

                    if active_tab == "monitor":
                        # 实时监控页：200 ms 高频读 0x0104..0x0109 (模式/遥测组/速度目标，仅 1 帧)
                        cockpit: dict[str, Any] = {}
                        ok_c, regs_c, _, _ = self.modbus.read_regs(mt.REG_CTRL_MODE, 6)
                        if ok_c and regs_c is not None and len(regs_c) >= 6:
                            cockpit["ctrl_mode"] = mt.regs_to_u32(regs_c[0], regs_c[1])
                            cockpit["telem_group"] = mt.regs_to_u32(regs_c[2], regs_c[3])
                            cockpit["spd_target"] = mt.regs_to_u32(regs_c[4], regs_c[5])
                        # 600 ms 错峰读准静态命令项 + 按需读已展开的矢量影子
                        if force_page or (tick_n % 3 == 0):
                            ok_st, regs_st, _, _ = self.modbus.read_regs(mt.REG_STOP_MODE, 4)
                            if ok_st and regs_st is not None and len(regs_st) >= 4:
                                cockpit["stop_mode"] = mt.regs_to_u32(regs_st[0], regs_st[1])
                                cockpit["telem_div"] = mt.regs_to_u32(regs_st[2], regs_st[3])
                            if sync_addr is not None:
                                ok_sm, sm_u32, _, _ = self.modbus.read_u32(sync_addr)
                                if ok_sm and sm_u32 is not None:
                                    cockpit["sync_mode"] = sm_u32
                            if vec_visible:
                                ok_v, regs_v, _, _ = self.modbus.read_regs(mt.REG_ID_SHADOW, 8)
                                if ok_v and regs_v is not None and len(regs_v) >= 8:
                                    cockpit["vectors"] = (
                                        mt.u32_to_s32(mt.regs_to_u32(regs_v[0], regs_v[1])) / 65536.0,
                                        mt.u32_to_s32(mt.regs_to_u32(regs_v[2], regs_v[3])) / 65536.0,
                                        mt.u32_to_s32(mt.regs_to_u32(regs_v[4], regs_v[5])) / 65536.0,
                                        mt.u32_to_s32(mt.regs_to_u32(regs_v[6], regs_v[7])) / 65536.0,
                                    )
                        if cockpit:
                            bundle["cockpit"] = cockpit

                    elif active_tab == "od":
                        # 参数配置页：以 OD_EPOCH 变更驱动按需拉取，并按外部描述文件地址列表自动合并连续块
                        epoch_changed = (sample.od_epoch > 0 and sample.od_epoch != od_synced_epoch)
                        fallback_tick = (sample.od_epoch == 0 and (tick_n % 5 == 0))
                        if force_page or epoch_changed or fallback_tick:
                            od_vals: dict[int, int] = {}
                            addrs: list[int] = list(od_plan.get("addrs", []))
                            runs: list[list[int]] = []
                            for a in addrs:
                                if runs and a == runs[-1][-1] + 2 and len(runs[-1]) < 15:
                                    runs[-1].append(a)
                                else:
                                    runs.append([a])
                            for run in runs:
                                if len(run) > 1 and hasattr(self.modbus, "read_regs"):
                                    ok_b, regs_b, _, _ = self.modbus.read_regs(run[0], len(run) * 2)
                                    if ok_b and regs_b is not None and len(regs_b) == len(run) * 2:
                                        for idx_w, r_addr in enumerate(run):
                                            od_vals[r_addr] = mt.regs_to_u32(regs_b[idx_w * 2], regs_b[idx_w * 2 + 1])
                                        continue
                                for r_addr in run:
                                    ok_r, v_r, _, _ = self.modbus.read_u32(r_addr)
                                    if ok_r and v_r is not None:
                                        od_vals[r_addr] = v_r
                            bundle["od_live"] = {"values": od_vals, "epoch": sample.od_epoch}

                    elif active_tab == "studio":
                        # 自动化实验页空闲期：仅当 OD_EPOCH 变更或切入时回读 Acc/Dec 更新推荐栏
                        epoch_changed = (sample.od_epoch > 0 and sample.od_epoch != studio_synced_epoch)
                        fallback_tick = (sample.od_epoch == 0 and (tick_n % 5 == 0))
                        if force_page or epoch_changed or fallback_tick:
                            if dec_addr == acc_addr + 2:
                                ok_ad, regs_ad, _, _ = self.modbus.read_regs(acc_addr, 4)
                                if ok_ad and regs_ad is not None and len(regs_ad) >= 4:
                                    bundle["studio_acc_dec"] = (
                                        mt.u32_to_s32(mt.regs_to_u32(regs_ad[0], regs_ad[1])) / 65536.0,
                                        mt.u32_to_s32(mt.regs_to_u32(regs_ad[2], regs_ad[3])) / 65536.0,
                                        sample.od_epoch,
                                    )
                            else:
                                ok_a, va, _, _ = self.modbus.read_u32(acc_addr)
                                ok_d, vd, _, _ = self.modbus.read_u32(dec_addr)
                                if ok_a and ok_d and va is not None and vd is not None:
                                    bundle["studio_acc_dec"] = (
                                        mt.u32_to_s32(va) / 65536.0,
                                        mt.u32_to_s32(vd) / 65536.0,
                                        sample.od_epoch,
                                    )

                    self.sig_poll_bundle.emit(bundle)
                finally:
                    self._poll_busy = False

            threading.Thread(target=_poll, daemon=True).start()

    def _on_poll_bundle(self, bundle: dict[str, Any]) -> None:
        if not self.modbus.is_connected():
            return
        sample: bc.Zone0Sample | None = bundle.get("zone0")
        if sample is not None:
            # 检测外部硬复位（OD_EPOCH 回落）：立即清空旧缓存并重同步控制态与调参表
            if sample.od_epoch > 0 and self._last_seen_epoch is not None and sample.od_epoch < self._last_seen_epoch:
                self.od_tab.prepare_for_reboot()
                self._last_studio_epoch = None
                self._poll_force_page = True
                self._sync_board_controls_async()
            if sample.od_epoch > 0:
                self._last_seen_epoch = sample.od_epoch

            self._last_state = sample.state
            self._last_quiescent = sample.quiescent
            self._last_fault = sample.fault
            self.od_tab.update_live_gate(
                state=sample.state,
                quiescent=sample.quiescent,
                fault=sample.fault,
                sensor_type=self._last_sensor_type,
                od_epoch=sample.od_epoch if sample.od_epoch > 0 else None,
                nvm_state=sample.nvm_state if sample.od_epoch > 0 else None,
            )

            st_name = tp.MAIN_STATE_NAMES.get(sample.state, str(sample.state))
            self.lbl_st_state.setText(f"STATE: {st_name}")
            self.lbl_st_fault.setText(f"FAULT: 0x{sample.fault:X}")
            self.lbl_st_vbus.setText(f"Vbus: {sample.vbus_pu:.3f} PU")
            self.lbl_st_temp.setText(f"Temp: {sample.temp_c:.1f}°C")
            self.lbl_st_spd.setText(f"Spd: {sample.spd_pu:+.4f} PU")
            self.lbl_st_iq.setText(f"Iq: {sample.iq_pu:+.4f} PU")
            self._refresh_status_pills_theme(current_theme())

        cockpit = bundle.get("cockpit")
        if isinstance(cockpit, dict):
            self._apply_cockpit_mirror(cockpit)

        od_live = bundle.get("od_live")
        if isinstance(od_live, dict):
            all_applied = self.od_tab.apply_live_values(od_live.get("values", {}))
            ep = od_live.get("epoch")
            if all_applied and isinstance(ep, int) and ep > 0:
                self.od_tab.mark_synced_epoch(ep)

        acc_dec = bundle.get("studio_acc_dec")
        if isinstance(acc_dec, tuple) and len(acc_dec) >= 2:
            self.studio_tab.apply_live_acc_dec(float(acc_dec[0]), float(acc_dec[1]))
            if len(acc_dec) >= 3 and isinstance(acc_dec[2], int) and acc_dec[2] > 0:
                self._last_studio_epoch = acc_dec[2]

    def _apply_cockpit_mirror(self, cfg: dict[str, Any]) -> None:
        """将板卡真实命令态静默镜像到驾驶舱各控件（严格遵守编辑/展开/拖动防抢焦）。"""
        if "sensor_type" in cfg:
            self._last_sensor_type = int(cfg["sensor_type"])
        if "ctrl_mode" in cfg:
            self.cb_ctrl_mode.sync_confirmed(int(cfg["ctrl_mode"]))
        if "stop_mode" in cfg:
            self.cb_stop_mode.sync_confirmed(int(cfg["stop_mode"]))
        if "sync_mode" in cfg:
            self.cb_sync_mode.sync_confirmed(int(cfg["sync_mode"]))
        if "spd_target" in cfg:
            spd_pu = max(-1.0, min(1.0, mt.u32_to_s32(int(cfg["spd_target"])) / 65536.0))
            if not self.sl_spd.isSliderDown():
                self.sp_spd_target.sync_confirmed(spd_pu)
            if not self.sp_spd_target.is_editing():
                self.sl_spd.sync_confirmed(int(round(spd_pu * 100)))
        if "vectors" in cfg:
            id_v, iq_v, ud_v, uq_v = cfg["vectors"]
            for sp, val in ((self.sp_id, id_v), (self.sp_iq, iq_v), (self.sp_ud, ud_v), (self.sp_uq, uq_v)):
                if not sp.hasFocus():
                    sp.blockSignals(True)
                    sp.setValue(max(sp.minimum(), min(sp.maximum(), float(val))))
                    sp.blockSignals(False)
        tg = int(cfg["telem_group"]) if "telem_group" in cfg else -1
        td = int(cfg["telem_div"]) if "telem_div" in cfg else -1
        if tg >= 0 or td >= 1:
            self.scope_tab.sync_telem_ui(group_id=tg, div=td)

    def _sync_board_controls_async(self) -> None:
        """连接 CMD 或实验结束后异步读取板卡当前模式/停机/同步核/目标速/遥测配置并回填界面。"""
        if not self.modbus.is_connected():
            return
        sync_addr = self._sync_mode_addr

        def _worker() -> None:
            out: dict[str, Any] = {}
            ok_z4, ident, _ = self.modbus.read_zone4()
            if ok_z4 and ident is not None:
                out["identity"] = ident
                out["sensor_type"] = ident.sensor_type
            targets: list[tuple[str, int]] = [
                ("ctrl_mode", mt.REG_CTRL_MODE),
                ("stop_mode", mt.REG_STOP_MODE),
                ("spd_target", mt.REG_SPD_TARGET),
                ("telem_group", mt.REG_TELEM_GROUP),
                ("telem_div", mt.REG_TELEM_DIV),
            ]
            if sync_addr is not None:
                targets.append(("sync_mode", sync_addr))
            for key, addr in targets:
                ok, u32, _, _ = self.modbus.read_u32(addr)
                if ok and u32 is not None:
                    out[key] = u32
            if out:
                self.sig_board_synced.emit(out)

        threading.Thread(target=_worker, name="wb-sync-cfg", daemon=True).start()

    def _apply_board_sync(self, cfg: dict[str, Any]) -> None:
        ident = cfg.get("identity")
        if isinstance(ident, bc.SysIdentity):
            self._board_identity = ident
            self._last_sensor_type = ident.sensor_type
            self._refresh_version_pill()
            self.od_tab.apply_identity(ident)
            self._apply_channel_capabilities(ident)
            if ident.foc_freq_hz > 0:
                self.telem.configure_stream(fs_foc_hz=float(ident.foc_freq_hz), clear_ring=False)
        self._apply_cockpit_mirror(cfg)
        tg = int(cfg["telem_group"]) if "telem_group" in cfg else -1
        tag = f"{ident.board_tag_str} {ident.fw_ver_str} ({ident.foc_freq_hz // 1000} kHz)" if isinstance(ident, bc.SysIdentity) else "板卡"
        if tg == 0:
            self.statusBar().showMessage(f"✓ 已同步 {tag} 状态（板卡遥测当前为 0:OFF，可在示波器「遥测源」下拉框开启）")
        else:
            self.statusBar().showMessage(f"✓ 已从 {tag} 同步当前运行模式、同步核与遥测配置")

    def _on_tab_changed(self, _idx: int) -> None:
        if not self.modbus.is_connected() or self.studio_tab.is_running():
            return
        self._poll_force_page = True
        cur_w = self.tabs.currentWidget()
        if cur_w is self.od_tab:
            self.od_tab.refresh_all_params(silent=True)
        elif cur_w is self.studio_tab:
            self.studio_tab.probe_and_recommend(silent=True)

    def _commit_scope_telem(self, group_id: int, div: int, write_group: bool, write_div: bool) -> bool:
        """示波器遥测源/分频的同步提交器：先校验 CMD、发令，仅收到固件 ACK 才返回 True。"""
        if not self.modbus.is_connected():
            QMessageBox.warning(self, "CMD (Modbus) 未连接", "无法切换板卡遥测配置：请先连接顶部 CMD 串口。")
            return False
        if self.studio_tab.is_running():
            QMessageBox.warning(self, "实验运行中", "科研实验队列正在运行，暂不允许手动修改遥测配置。")
            return False

        ok1, exc1, m1 = (True, None, "")
        ok2, exc2, m2 = (True, None, "")
        if write_div:
            ok1, exc1, m1 = self.modbus.write_u32(mt.REG_TELEM_DIV, div)
        if ok1 and write_group:
            ok2, exc2, m2 = self.modbus.write_u32(mt.REG_TELEM_GROUP, group_id)

        if ok1 and ok2:
            if write_group and write_div:
                gname = mt.TELEM_GROUP_NAMES.get(group_id, "")
                self.cli_widget.log_ui_action(f"telem {group_id} ; div {div}", True, f"遥测组={group_id}({gname}), 分频={div}")
                self.statusBar().showMessage(f"✓ 板卡已切至遥测组 {group_id} ({gname}), div={div}")
            elif write_group:
                gname = mt.TELEM_GROUP_NAMES.get(group_id, "")
                self.cli_widget.log_ui_action(f"telem {group_id}", True, f"遥测组={group_id}({gname})")
                self.statusBar().showMessage(
                    "✓ 已关闭板卡遥测输出 (0x0106=0)" if group_id == 0 else f"✓ 板卡已切至遥测组 {group_id} ({gname})"
                )
            elif write_div:
                self.cli_widget.log_ui_action(f"div {div}", True, f"遥测分频={div}")
                self.statusBar().showMessage(f"✓ 板卡遥测分频已设为 div={div}")
            return True

        bad_addr = mt.REG_TELEM_DIV if not ok1 else mt.REG_TELEM_GROUP
        bad_exc = exc1 if not ok1 else exc2
        bad_msg = m1 if not ok1 else m2
        cmd_str = f"div {div}" if (write_div and not write_group) else (f"telem {group_id}" if not write_div else f"telem {group_id} ; div {div}")
        self.cli_widget.log_ui_action(cmd_str, False, bad_msg or (f"异常 0x{bad_exc:02X}" if bad_exc is not None else "通信失败"))
        QMessageBox.warning(
            self,
            "遥测配置未生效",
            diagnose_write_rejection(
                bad_addr,
                bad_exc,
                bad_msg,
                state=self._last_state,
                quiescent=self._last_quiescent,
                fault=self._last_fault,
                profile=self._board_profile,
            ),
        )
        return False

    def _on_cli_telem_changed(self, group_id: int, div: int) -> None:
        self.scope_tab.sync_telem_ui(group_id=group_id, div=div)

    def _on_od_sys_action(self, cmd: str, ok: bool, detail: str) -> None:
        self.cli_widget.log_ui_action(cmd, ok, detail)
        if cmd == "reset" and ok:
            self._start_post_reboot_resync()

    def _start_post_reboot_resync(self) -> None:
        """软复位指令 ACK 后暂停常规轮询，等待 MCU 完成延迟复位与上电初始化，再全量重同步 UI。"""
        if self._reboot_in_progress or not self.modbus.is_connected():
            return
        self._reboot_in_progress = True
        self.od_tab.prepare_for_reboot()
        self._last_studio_epoch = None
        self._last_seen_epoch = None
        self.statusBar().showMessage("⏳ 板卡正在软复位，等待重启并重新同步参数...")

        def _wait_worker() -> None:
            # 越过固件 15 ms 应答排空与片上启动窗，避免误采复位前的旧 RAM 状态
            time.sleep(0.18)
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                if not self.modbus.is_connected():
                    self.sig_reboot_completed.emit(False, "CMD 串口已断开")
                    return
                ok_z0, sample, _ = self.modbus.read_zone0()
                if ok_z0 and sample is not None and sample.state in (3, 4, 7):
                    st_name = tp.MAIN_STATE_NAMES.get(sample.state, str(sample.state))
                    self.sig_reboot_completed.emit(True, st_name)
                    return
                time.sleep(0.08)
            self.sig_reboot_completed.emit(False, "等待板卡软复位就绪超时")

        threading.Thread(target=_wait_worker, name="wb-wait-reboot", daemon=True).start()

    def _on_reboot_completed(self, ok: bool, detail: str) -> None:
        self._reboot_in_progress = False
        self._poll_force_page = True
        if not self.modbus.is_connected():
            return
        self._sync_board_controls_async()
        cur_w = self.tabs.currentWidget()
        if cur_w is self.od_tab:
            self.od_tab.refresh_all_params(silent=True)
        elif cur_w is self.studio_tab:
            self.studio_tab.probe_and_recommend(silent=True)
        if ok:
            self.statusBar().showMessage(f"✓ 板卡软复位完成 ({detail})，已重新同步对象字典与控制态")
        else:
            self.statusBar().showMessage(f"⚠ {detail}，已恢复常规轮询")

    def _on_board_reg_written(self, addr: int, val32: Any) -> None:
        """CLI 或 OD 调参台成功写板卡寄存器后，零延迟同步驾驶舱镜像控件。"""
        u32 = int(val32) & 0xFFFFFFFF
        if addr == mt.REG_SYS_CMD and u32 == mt.SYSCMD_SOFT_RESET:
            self._start_post_reboot_resync()
            return
        if addr == mt.REG_CTRL_MODE:
            self.cb_ctrl_mode.sync_confirmed(u32, force=True)
        elif addr == mt.REG_STOP_MODE:
            self.cb_stop_mode.sync_confirmed(u32, force=True)
        elif self._sync_mode_addr is not None and addr == self._sync_mode_addr:
            self.cb_sync_mode.sync_confirmed(u32, force=True)
        elif addr == mt.REG_SPD_TARGET:
            spd_pu = max(-1.0, min(1.0, mt.u32_to_s32(u32) / 65536.0))
            self.sp_spd_target.sync_confirmed(spd_pu, force=True)
            self.sl_spd.sync_confirmed(int(round(spd_pu * 100)), force=True)

    def _on_open_npz_in_cockpit(self, npz_path: str) -> None:
        self.scope_tab.load_npz_file(npz_path)
        self.btn_tog_scope.setChecked(True)
        self._sync_channel_driven_ui()
        self.tabs.setCurrentWidget(self.monitor_tab)
        self.statusBar().showMessage(f"已在波形示波器加载复盘数据: {Path(npz_path).name}")

    def _commit_sync_mode(self, val: Any, txt: str) -> bool:
        if self._sync_mode_addr is None:
            return False
        return self._mb_write(self._sync_mode_addr, int(val), f"Hall 同步核 ({txt})")

    def _cli_equiv_for_write(self, addr: int, val32: int) -> str:
        if addr == mt.REG_RUN_CMD:
            return "en" if val32 else "dis"
        if addr == mt.REG_FAULT_CLR:
            return "clr"
        if addr == mt.REG_CTRL_MODE:
            return f"mode {val32}"
        if addr == mt.REG_STOP_MODE:
            return f"stopmode {val32}"
        if self._sync_mode_addr is not None and addr == self._sync_mode_addr:
            return f"sync {val32}"
        if addr == mt.REG_SPD_TARGET:
            return f"spd {mt.u32_to_s32(val32) / 65536.0:+.3f}"
        return f"w32 0x{addr:04X} {val32}"

    def _mb_write(self, addr: int, val32: int, label: str) -> bool:
        cli_cmd = self._cli_equiv_for_write(addr, val32)
        if not self.modbus.is_connected():
            self.cli_widget.log_ui_action(cli_cmd, False, "CMD 串口未连接")
            QMessageBox.warning(self, "CMD (Modbus) 未连接", f"无法下发 {label}：请先连接顶部 CMD 串口。")
            return False
        if self.studio_tab.is_running() and addr != mt.REG_RUN_CMD:
            self.cli_widget.log_ui_action(cli_cmd, False, "科研实验运行中已拦截")
            QMessageBox.warning(self, "实验运行中", f"科研实验队列正在运行，已拦截 {label}（按 Space 可立即急停）。")
            return False
        ok, exc, msg = self.modbus.write_u32(addr, val32)
        if ok:
            self.cli_widget.log_ui_action(cli_cmd, True, label)
            self.statusBar().showMessage(f"✓ 已下发 {label}")
            return True
        err_short = f"异常 0x{exc:02X}" if exc is not None else (msg or "通信失败")
        self.cli_widget.log_ui_action(cli_cmd, False, f"{label} ({err_short})")
        diag = diagnose_write_rejection(
            addr,
            exc,
            msg,
            state=self._last_state,
            quiescent=self._last_quiescent,
            fault=self._last_fault,
            profile=self._board_profile,
        )
        QMessageBox.warning(self, f"命令未生效 — {label}", diag)
        return False

    def _commit_spd_target(self, val_pu: float) -> bool:
        ok = self._mb_write(mt.REG_SPD_TARGET, mt.float_to_q16(val_pu), f"速度目标 {val_pu:+.3f} PU")
        if ok:
            self.sl_spd.sync_confirmed(int(round(max(-1.0, min(1.0, val_pu)) * 100)), force=True)
        return ok

    def _on_slider_preview(self, v: int) -> None:
        self.sp_spd_target.blockSignals(True)
        self.sp_spd_target.setValue(v / 100.0)
        self.sp_spd_target.blockSignals(False)

    def _on_slider_revert(self, confirmed_slider_val: int) -> None:
        self.sp_spd_target.sync_confirmed(confirmed_slider_val / 100.0, force=True)

    def _commit_spd_slider(self, slider_val: int) -> bool:
        val_pu = float(slider_val) / 100.0
        ok = self._mb_write(mt.REG_SPD_TARGET, mt.float_to_q16(val_pu), f"速度目标 {val_pu:+.2f} PU")
        if ok:
            self.sp_spd_target.sync_confirmed(val_pu, force=True)
        return ok

    def _quick_spd(self, val: float) -> None:
        if self._commit_spd_target(val):
            self.sp_spd_target.sync_confirmed(val, force=True)

    def _on_send_vectors(self) -> None:
        id_v, iq_v = float(self.sp_id.value()), float(self.sp_iq.value())
        ud_v, uq_v = float(self.sp_ud.value()), float(self.sp_uq.value())
        cmd_s = f"idq {id_v:+.4f} {iq_v:+.4f} ; udq {ud_v:+.4f} {uq_v:+.4f}"
        if not self.modbus.is_connected():
            self.cli_widget.log_ui_action(cmd_s, False, "CMD 串口未连接")
            QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口。")
            return
        ok, msg = self.modbus.write_vectors(id_v, iq_v, ud_v, uq_v)
        if ok:
            self.cli_widget.log_ui_action(cmd_s, True, "原子提交 Idq + Udq")
            self.statusBar().showMessage("✓ 已原子提交 Idq + Udq 影子给定")
        else:
            self.cli_widget.log_ui_action(cmd_s, False, msg)
            QMessageBox.warning(self, "矢量下发失败", msg)

    # =========================================================================
    # 只读 Debug 日志处理
    # =========================================================================
    def _append_colored_line(self, level: str, text: str) -> None:
        flt = self.ed_dbg_filter.text().strip().lower()
        if flt and flt not in text.lower():
            return
        t = current_theme()
        fmt = QTextCharFormat()
        colors = {"E": t.log_e, "W": t.log_w, "I": t.log_i, "RAW": t.log_raw}
        fmt.setForeground(QColor(colors.get(level, t.log_raw)))
        cur = self.txt_dbg.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.insertText(text + "\n", fmt)
        if self.chk_dbg_scroll.isChecked():
            self.txt_dbg.setTextCursor(cur)
            self.txt_dbg.ensureCursorVisible()

    def _on_debug_rx(self, data: bytes) -> None:
        ts_prefix = f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] " if self.chk_dbg_ts.isChecked() else ""
        self._debug_buf.extend(data)
        while True:
            nl = self._debug_buf.find(b"\n")
            if nl < 0:
                if len(self._debug_buf) > 4096:
                    self._debug_buf.clear()
                break
            raw_line = bytes(self._debug_buf[:nl]).rstrip(b"\r")
            del self._debug_buf[: nl + 1]
            txt = raw_line.decode("utf-8", errors="replace")
            if not txt:
                continue
            lvl = "E" if "[E]" in txt else ("W" if "[W]" in txt else ("I" if "[I]" in txt else "RAW"))
            full_line = ts_prefix + txt
            self._debug_all_lines.append((lvl, full_line))
            if len(self._debug_all_lines) > 4000:
                self._debug_all_lines = self._debug_all_lines[-3000:]
            self._append_colored_line(lvl, full_line)

    def _on_debug_err(self, err: str) -> None:
        self._append_colored_line("E", f"[LOG SERIAL ERR] {err}")

    def _on_debug_unplugged(self, err: str) -> None:
        self._force_disconnect_debug(f"LOG 串口断开 ({err})")

    def _refilter_debug_log(self) -> None:
        self.txt_dbg.clear()
        for lvl, line in self._debug_all_lines[-1500:]:
            self._append_colored_line(lvl, line)

    def _on_dbg_clear(self) -> None:
        self._debug_all_lines.clear()
        self.txt_dbg.clear()

    def _on_dbg_save_log(self) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fn, _ = QFileDialog.getSaveFileName(self, "保存只读 Debug 日志", f"pmsm_log_{stamp}.log", "Log Files (*.log *.txt)")
        if fn:
            Path(fn).write_text("\n".join(line for _, line in self._debug_all_lines) + "\n", encoding="utf-8")

    # =========================================================================
    # 软件 OTA 检查更新与安全交接升级
    # =========================================================================
    def _refresh_update_button_theme(self, t: ThemeTokens | None = None) -> None:
        th = current_theme() if t is None else t
        has_new = (
            self._ota_latest_result is not None
            and self._ota_latest_result.status == "update_available"
            and self._ota_latest_result.info is not None
        )
        if has_new and self._ota_latest_result is not None and self._ota_latest_result.info is not None:
            ver = self._ota_latest_result.info.latest_version
            self.btn_update.setText(f"发现新版 v{ver}")
            self.btn_update.setStyleSheet(
                f"QPushButton {{ background-color:{th.btn_primary_bg}; color:{th.btn_primary_fg}; "
                f"font-weight:700; font-size:11px; padding:1px 10px; border-radius:4px; border:none; }}"
                f"QPushButton:hover {{ background-color:{th.btn_primary_hover}; }}"
            )
        else:
            self.btn_update.setText(f"v{ap.APP_VERSION} · 关于与更新")
            self.btn_update.setStyleSheet(
                f"QPushButton {{ background:transparent; color:{th.text_muted}; "
                f"font-size:11px; padding:1px 8px; border:1px solid {th.border}; border-radius:4px; }}"
                f"QPushButton:hover {{ color:{th.text_primary}; border-color:{th.border_strong}; }}"
            )

    def _start_silent_ota_check(self) -> None:
        prefs = ap.load_ota_prefs()
        if not prefs.get("auto_check", True):
            return
        if self._ota_worker is not None and self._ota_worker.isRunning():
            return
        w = OtaCheckWorker(
            manifest_url=str(prefs.get("manifest_url", "")),
            mirror_prefix=str(prefs.get("mirror_prefix", "")),
            timeout_s=6.0,
            parent=self,
        )
        w.sig_checked.connect(self._on_silent_ota_checked)
        self._ota_worker = w
        w.start()

    def _on_silent_ota_checked(self, res: ota.UpdateCheckResult) -> None:
        if res.status == "update_available" and res.info is not None:
            self._ota_latest_result = res
            self._refresh_update_button_theme()
            skipped = str(ap.load_ota_prefs().get("skipped_version", "")).strip()
            if skipped == res.info.latest_version:
                return
            self.statusBar().showMessage(
                f"检测到 PMSM Workbench 新版本 v{res.info.latest_version}",
                8000,
            )
            if not self._update_dialog_open and self.isVisible():
                self._open_update_dialog(auto_prompt=True)

    def _open_update_dialog(self, _checked: bool = False, *, auto_prompt: bool = False) -> None:
        if self._update_dialog_open:
            return
        self._update_dialog_open = True
        try:
            dlg = UpdateDialog(
                self,
                initial_result=self._ota_latest_result,
                auto_prompt=auto_prompt,
            )
            self._active_update_dialog = dlg
            dlg.sig_check_completed.connect(self._on_manual_ota_checked)
            dlg.sig_install_requested.connect(self._on_ota_install_requested)
            dlg.exec()
        finally:
            self._active_update_dialog = None
            self._update_dialog_open = False

    def _on_manual_ota_checked(self, res: ota.UpdateCheckResult) -> None:
        if res.status in ("update_available", "up_to_date"):
            self._ota_latest_result = res
            self._refresh_update_button_theme()

    def _on_ota_install_requested(self, installer_path: str, kind: str) -> None:
        """先复用 closeEvent() 的电机安全停机与串口释放护栏，确认安全退出后再拉起安装程序。"""
        self._pending_ota_install = (Path(installer_path), kind)
        self.close()

    # =========================================================================
    # 退出清理（非停机态弹出不可关闭的安全停机进度窗，确认停稳或掉电后再退出）
    # =========================================================================
    def _needs_safe_exit_guard(self) -> bool:
        if not self.modbus.is_connected():
            return False
        if self.studio_tab.is_running() or self.bench_tab.is_running():
            return True
        if self._last_quiescent == 0:
            return True
        if self._last_state is not None and self._last_state not in (0, 3, 4, 7):  # 非 UNINIT/IDLE/READY/FAULT
            return True
        return False

    def _on_safe_exit_finished(self, _reason: str) -> None:
        if self._safe_exit_dialog is not None:
            self._safe_exit_dialog.finish_and_close()
            self._safe_exit_dialog = None
        self._safe_exit_done = True
        self.close()

    def closeEvent(self, event: Any) -> None:
        if not self._safe_exit_done and self._needs_safe_exit_guard():
            event.ignore()
            if self._safe_exit_worker is not None and self._safe_exit_worker.isRunning():
                return
            self._port_timer.stop()
            self._status_timer.stop()
            dlg = _SafeExitDialog(self)
            worker = _SafeExitWorker(self.modbus, self.studio_tab, self.bench_tab)
            worker.sig_step.connect(dlg.update_progress)
            worker.sig_done.connect(self._on_safe_exit_finished)
            self._safe_exit_dialog = dlg
            self._safe_exit_worker = worker
            worker.start()
            dlg.show()
            return

        app_inst = QApplication.instance()
        if isinstance(app_inst, QApplication):
            app_inst.removeEventFilter(self._no_wheel_filter)
            if self._theme_hooked and hasattr(app_inst.styleHints(), "colorSchemeChanged"):
                try:
                    app_inst.styleHints().colorSchemeChanged.disconnect(self._on_system_color_scheme_changed)
                except Exception:
                    pass
                self._theme_hooked = False
        self._port_timer.stop()
        self._status_timer.stop()
        self.scope_tab.stop_timer()
        self.cli_widget.shutdown()
        self.generic_tab.shutdown()
        self.bench_tab.wait_stop(1500)
        self.studio_tab.wait_stop(1500)
        if not self._safe_exit_done and self.modbus.is_connected():
            self.modbus.safe_detach()
        if self._ota_worker is not None and self._ota_worker.isRunning():
            self._ota_worker.quit()
            self._ota_worker.wait(500)
        self.modbus.disconnect()
        self.telem.disconnect()
        self.log_ser.disconnect()

        if self._pending_ota_install is not None:
            pkg_path, pkg_kind = self._pending_ota_install
            self._pending_ota_install = None
            try:
                ota.launch_installer(pkg_path, pkg_kind)
            except Exception as exc:
                QMessageBox.warning(self, "启动安装程序失败", f"请手动运行已下载的安装包：\n{pkg_path}\n\n原因：{exc}")
        super().closeEvent(event)
