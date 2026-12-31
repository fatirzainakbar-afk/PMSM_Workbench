#!/usr/bin/env python3
"""
PMSM Workbench — 跨平台通用电机调试与分析上位机主窗体 (PySide6 + pyqtgraph)
==========================================================================
三通道职责正交解耦，页面与功能面板按实际连接状态自动显隐：
  - CMD  (Modbus RTU) : 双向主交互通道（运行监控快捷控制、命令终端、参数配置、标定与验收）
  - DATA (USB-CDC)    : 单向高速遥测通道（实时波形/FFT/双光标，联合 CMD 启用自动化实验）
  - LOG  (Debug UART) : 只读调试日志通道（连入自动展开调试日志面板）
  - 串口终端          : 零握手独立通用串口与通用波形页，常驻可用

子模块拆分：
  - workbench/channel_controller.py : 顶部三通道连接控制栏、智能零 lsof 风暴热插拔扫描、持久化后台池与状态胶囊
  - workbench/monitor_panels.py     : 实时监控页三大子面板（快捷控制栏 / 只读调试日志 / 空态引导卡）
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import os
from pathlib import Path
import sys
import threading
import time
from typing import Any

from PySide6.QtCore import Qt, QThread, QTimer, Signal
from PySide6.QtGui import QGuiApplication, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QDialog,
    QDoubleSpinBox,
    QFileDialog,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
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
import _transport as tr  # noqa: E402
from workbench.bench_widget import BenchWidget  # noqa: E402
from workbench.capabilities import (  # noqa: E402
    LinkSnapshot,
    SessionCapabilities,
    default_offline_capabilities,
    resolve_session_capabilities,
)
from workbench.channel_controller import ChannelBarController  # noqa: E402
from workbench.cli_widget import ModbusCliWidget  # noqa: E402
from workbench.comm_hub import ModbusService, ReadOnlyLogService  # noqa: E402
from workbench.experiment_studio import ExperimentStudioWidget  # noqa: E402
from workbench.generic_serial_widget import GenericSerialWidget  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.monitor_panels import (  # noqa: E402
    DebugLogPanel,
    DisconnectedWelcomeCard,
    QuickControlRail,
)
from workbench.od_widget import OdParamsWidget  # noqa: E402
from workbench.scope_widget import ScopeWidget  # noqa: E402
from workbench.theme import (  # noqa: E402
    DARK_THEME,
    ThemeTokens,
    build_app_stylesheet,
    current_theme,
    detect_system_theme,
    set_current_theme,
)
from workbench.trust_cache import DeviceTrustCache  # noqa: E402
from workbench.ui_utils import (  # noqa: E402
    NoWheelFilter,
    diagnose_write_rejection,
)
from workbench.update_dialog import OtaCheckWorker, UpdateDialog  # noqa: E402

APP_STYLESHEET = build_app_stylesheet(DARK_THEME)


class _SafeExitWorker(QThread):
    """非停机态关窗时的安全停机后台工作线程：停机 → 轮询确认停稳(含掉电容错) → 关遥测 → 安全软复位。"""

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
        caps = self._modbus.capabilities()
        allow_vec = True if caps is None else bool(caps.engine.fw_has_vector_ctrl)
        allow_telem = True if caps is None else bool(caps.engine.fw_has_data_telem)
        allow_reset = True if caps is None else bool(caps.engine.fw_has_reset)
        total_steps = 3 + int(allow_telem) + int(allow_reset)

        self.sig_step.emit(15, f"1/{total_steps} 正在中止后台科研实验/台架验收并接管总线...")
        if self._studio.is_running():
            self._studio.wait_stop(1500)
        if self._bench is not None and self._bench.is_running():
            self._bench.wait_stop(1500)

        stop_msg = "下发安全停机指令 (RUN_CMD=0, Idq/Udq=0)..." if allow_vec else "下发安全停机指令 (RUN_CMD=0)..."
        self.sig_step.emit(30, f"2/{total_steps} {stop_msg}")
        ok_run, _, _ = self._modbus.write_u32(mt.REG_RUN_CMD, 0)
        if allow_vec:
            self._modbus.write_vectors(0.0, 0.0, 0.0, 0.0)
        if not ok_run and not self._modbus.is_connected():
            self.sig_step.emit(100, "检测到板卡已掉电或串口断开，立即退出。")
            self.sig_done.emit("power_lost")
            return

        self.sig_step.emit(40, f"3/{total_steps} 等待电机减速停稳进入安全待机态 (QUIESCENT=1)...")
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
                    f"3/{total_steps} 通信无应答 ({fail_streak}/3) — 若系统已断电将自动退出...",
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
                    f"3/{total_steps} 等待停稳：STATE={st_name}, Spd={sample.spd_pu:+.3f} PU, QUIESCENT={sample.quiescent}",
                )
                if sample.state == 7:  # FAULT 态固件已硬关断 PWM 且 QUIESCENT 恒为 0，直接结束等待并保留故障锁存
                    reason = "fault"
                    break
                if sample.quiescent == 1 and sample.state in (3, 4):  # IDLE / READY
                    reason = "quiescent"
                    break
            if elapsed >= max_wait_s:
                reason = "timeout"
                break
            time.sleep(0.10)

        step_idx = 3
        if reason != "power_lost" and self._modbus.is_connected():
            if allow_telem:
                step_idx += 1
                self.sig_step.emit(88, f"{step_idx}/{total_steps} 正在关闭高频遥测流 (TELEM_GROUP=0)...")
                self._modbus.write_u32(mt.REG_TELEM_GROUP, 0)

            if allow_reset and reason != "fault":
                step_idx += 1
                self.sig_step.emit(92, f"{step_idx}/{total_steps} 正在执行安全软复位并等待板卡回到 READY...")
                ok_rst, _, _ = self._modbus.soft_reset()
                if ok_rst:
                    time.sleep(0.35)
                    rst_deadline = time.monotonic() + 2.5
                    while time.monotonic() < rst_deadline:
                        ok_r, s_r, _ = self._modbus.read_zone0()
                        if ok_r and s_r is not None:
                            if s_r.state == 4 and s_r.quiescent == 1:
                                reason = "reset_ready"
                                break
                            if s_r.state == 7:
                                reason = "fault"
                                break
                        if not self._modbus.is_connected():
                            break
                        time.sleep(0.08)

        if reason == "fault":
            self.sig_step.emit(100, "驱动器处于 FAULT 态（PWM 已关断），已关闭遥测并退出上位机...")
        else:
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
    """PMSM SDK 多页一体化桌面上位机主窗体。"""

    sig_debug_rx = Signal(bytes)
    sig_debug_err = Signal(str)
    sig_debug_unplugged = Signal(str)
    sig_telem_unplugged = Signal(str)
    sig_cmd_unplugged = Signal(str)
    sig_poll_bundle = Signal(object)            # page-aware live poll bundle
    sig_board_synced = Signal(object)           # initial board state sync
    sig_reboot_completed = Signal(bool, str)    # post soft-reset readiness notify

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

        # 自动探测并同步操作系统深浅外观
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

        self.trust_cache = DeviceTrustCache()
        self.modbus = ModbusService()
        self.modbus.set_link_lost_handler(lambda err: self.sig_cmd_unplugged.emit(err))
        self.telem = LiveTelemetryEngine(
            ring_capacity=200_000,
            on_disconnected=lambda err: self.sig_telem_unplugged.emit(err),
        )
        self.telem.configure_stream(protocol="off", schema_id=0, clear_ring=True)
        self.log_ser = ReadOnlyLogService(
            on_rx=lambda data: self.sig_debug_rx.emit(data),
            on_error=lambda err: self.sig_debug_err.emit(err),
            on_disconnected=lambda err: self.sig_debug_unplugged.emit(err),
        )

        self._poll_busy = False
        self._poll_tick_cnt = 0
        self._poll_force_page = False
        self._tab_epoch = 0
        self._reboot_in_progress = False
        self._reboot_reconn_ctx: tuple[int, bool, bool] | None = None
        self._reboot_reconn_deadline: float = 0.0
        self._last_seen_epoch: int | None = None
        self._safe_exit_done = False
        self._safe_exit_worker: _SafeExitWorker | None = None
        self._safe_exit_dialog: _SafeExitDialog | None = None
        self._last_state: int | None = None
        self._last_quiescent: int | None = None
        self._last_fault: int | None = None
        self._last_sensor_type: int | None = None
        self._last_studio_epoch: int | None = None
        self._telem_dormant_group: int | None = None
        self._telem_dormant_div: int = 1
        self._board_identity: bc.SysIdentity | None = None
        self._board_profile: op.OdProfile | None = None
        self._board_profile_status_kind: str = "none"
        self._session_caps: SessionCapabilities = default_offline_capabilities()
        self._avail_panels: dict[str, bool] = {"scope": False, "quick": False, "cli": False, "log": False}

        self._ota_worker: OtaCheckWorker | None = None
        self._ota_latest_result: ota.UpdateCheckResult | None = None
        self._pending_ota_install: tuple[Path, str] | None = None
        self._update_dialog_open: bool = False
        self._active_update_dialog: UpdateDialog | None = None

        self.sig_debug_rx.connect(self._on_debug_rx)
        self.sig_debug_err.connect(self._on_debug_err)
        self.sig_debug_unplugged.connect(self._on_debug_unplugged)
        self.sig_telem_unplugged.connect(self._on_telem_unplugged)
        self.sig_cmd_unplugged.connect(self._on_cmd_unplugged)
        self.sig_poll_bundle.connect(self._on_poll_bundle)
        self.sig_board_synced.connect(self._apply_board_sync)
        self.sig_reboot_completed.connect(self._on_reboot_completed)

        # 按需周期状态轮询定时器 (CoarseTimer 200 ms：仅 CMD/DATA 任一已连时运行，空闲零唤醒)
        self._status_timer = QTimer(self)
        self._status_timer.setTimerType(Qt.TimerType.CoarseTimer)
        self._status_timer.setInterval(200)
        self._status_timer.timeout.connect(self._on_status_tick)

        self._build_ui()
        self._refresh_link_gates()
        self._setup_shortcuts()
        self.apply_theme(current_theme().mode)

        # 启动后延迟 1.8 s 后台自动检查更新（无网静默跳过；发现新版自动弹出更新提示窗）
        if os.environ.get("QT_QPA_PLATFORM", "").lower() != "offscreen":
            QTimer.singleShot(1800, self._start_silent_ota_check)

    # =========================================================================
    # 主窗体布局装配
    # =========================================================================
    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        # 1. 顶部全局三通道串口控制栏 + 实时状态胶囊 + 急停
        self.channel_bar = ChannelBarController(
            modbus=self.modbus,
            telem=self.telem,
            log_ser=self.log_ser,
            extra_owner_lookup=self._generic_port_owner,
            is_bench_running_fn=lambda: hasattr(self, "bench_tab") and self.bench_tab.is_running(),
            scope_stream_cfg_fn=self._read_scope_stream_cfg,
        )
        self.channel_bar.sig_status_msg.connect(lambda m: self.statusBar().showMessage(m))
        self.channel_bar.sig_links_changed.connect(self._refresh_link_gates)
        self.channel_bar.sig_cmd_connected.connect(self._on_cmd_connected)
        self.channel_bar.sig_cmd_disconnected.connect(self._on_cmd_disconnected)
        self.channel_bar.sig_data_connected.connect(self._on_data_connected)
        self.channel_bar.sig_data_disconnected.connect(self._on_data_disconnected)
        self.channel_bar.sig_estop_clicked.connect(self._on_estop)
        self.channel_bar.sig_ports_updated.connect(self._on_ports_updated)
        self.channel_bar.sig_discover_busy_changed.connect(self._on_discover_busy_changed)
        self.channel_bar.sig_trust_badge_clicked.connect(self._on_trust_badge_clicked)
        root.addWidget(self.channel_bar)

        # 兼容既有属性别名（方便测试脚本与外部调用直接访问）
        self.conn_box = self.channel_bar
        self.cb_mb_port = self.channel_bar.cb_mb_port
        self.cb_mb_baud = self.channel_bar.cb_mb_baud
        self.sp_mb_id = self.channel_bar.sp_mb_id
        self.btn_mb_conn = self.channel_bar.btn_mb_conn
        self.cb_usb_port = self.channel_bar.cb_usb_port
        self.btn_usb_conn = self.channel_bar.btn_usb_conn
        self.cb_dbg_port = self.channel_bar.cb_dbg_port
        self.cb_dbg_baud = self.channel_bar.cb_dbg_baud
        self.btn_dbg_conn = self.channel_bar.btn_dbg_conn
        self.btn_conn_all = self.channel_bar.btn_conn_all
        self.btn_disc_all = self.channel_bar.btn_disc_all
        self.btn_estop = self.channel_bar.btn_estop
        self.lbl_st_state = self.channel_bar.lbl_st_state
        self.lbl_st_fault = self.channel_bar.lbl_st_fault
        self.lbl_st_vbus = self.channel_bar.lbl_st_vbus
        self.lbl_st_temp = self.channel_bar.lbl_st_temp
        self.lbl_st_spd = self.channel_bar.lbl_st_spd
        self.lbl_st_iq = self.channel_bar.lbl_st_iq
        self.lbl_st_telem = self.channel_bar.lbl_st_telem

        # 2. 主功能标签页（按物理连接状态动态显隐）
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
        self.studio_tab.sig_plugins_changed.connect(lambda _n: self._recompute_capabilities())
        self.studio_tab.sig_request_trust_hw.connect(self._on_global_trust_hw_enable)
        self.studio_tab.sig_jump_to_bench.connect(lambda: self._on_trust_badge_clicked("bench"))
        self.tabs.addTab(self.studio_tab, "自动化实验")

        self.bench_tab = BenchWidget(self.modbus, self.telem, trust_cache=self.trust_cache)
        self.bench_tab.sig_status.connect(lambda m: self.statusBar().showMessage(m))
        self.bench_tab.sig_finished.connect(self._on_bench_finished)
        self.bench_tab.sig_running_changed.connect(lambda _r: self._recompute_capabilities())
        self.bench_tab.sig_trust_changed.connect(self._recompute_capabilities)
        self.tabs.addTab(self.bench_tab, "标定与验收")

        self.generic_tab = GenericSerialWidget(owner_lookup=self.channel_bar.active_port_owner)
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
        self.statusBar().showMessage(
            "就绪 — 点击「自动连接」自动识别配对同板通道，或切至「串口终端」直连普通串口（全局急停: Space / Esc / Ctrl+Space）"
        )

    def _generic_port_owner(self, dev: str) -> str | None:
        if hasattr(self, "generic_tab") and self.generic_tab.is_connected() and self.generic_tab.connected_device() == dev:
            return "串口终端"
        return None

    def _read_scope_stream_cfg(self) -> tuple[str, int, int]:
        if not hasattr(self, "scope_tab"):
            return "off", 0, 1
        div = int(self.scope_tab.cb_div.currentData() or 1)
        if self._reboot_in_progress:
            return "off", 0, div
        if (
            hasattr(self, "tabs")
            and self.tabs.currentWidget() is not self.monitor_tab
            and not (hasattr(self, "studio_tab") and self.studio_tab.is_running())
            and not (hasattr(self, "bench_tab") and self.bench_tab.is_running())
        ):
            return "off", 0, div
        data = self.scope_tab.cb_group.confirmed_data() or self.scope_tab.cb_group.currentData()
        proto, gid = data if (isinstance(data, tuple) and len(data) >= 2) else ("off", 0)
        return str(proto), int(gid), div

    def _on_ports_updated(self, all_ports: list[Any]) -> None:
        if hasattr(self, "generic_tab"):
            import _transport as _tr

            serial_only = [(p, busy) for p, busy in all_ports if not _tr.is_rtt_endpoint(p.device)]
            self.generic_tab.update_scanned_ports(serial_only)

    def _on_discover_busy_changed(self, busy: bool) -> None:
        if hasattr(self, "_welcome_card"):
            self._welcome_card.set_discover_busy(busy)

    def _on_generic_conn_changed(self) -> None:
        self.channel_bar.invalidate_port_cache(rescan=True, probe_busy=False)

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
    # Tab 1: 实时监控 (实时波形 + 快捷控制 + 命令终端 + 调试日志)
    # =========================================================================
    def _build_monitor_tab(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(4)

        self._monitor_tbar_widget = QWidget()
        tbar = QHBoxLayout(self._monitor_tbar_widget)
        tbar.setContentsMargins(0, 0, 0, 0)
        tbar.setSpacing(6)
        self._lbl_dock_title = QLabel("视图面板:")
        tbar.addWidget(self._lbl_dock_title)

        self.btn_tog_scope = QPushButton("实时波形")
        self.btn_tog_quick = QPushButton("快捷控制")
        self.btn_tog_cli = QPushButton("命令终端")
        self.btn_tog_log = QPushButton("调试日志")
        for b in (self.btn_tog_scope, self.btn_tog_quick, self.btn_tog_cli, self.btn_tog_log):
            b.setCheckable(True)
            b.setChecked(True)
            b.setMaximumHeight(23)
            b.toggled.connect(self._sync_monitor_panels)
            tbar.addWidget(b)

        self.btn_open_offline_npz = QPushButton("载入 .npz 复盘")
        self.btn_open_offline_npz.setMaximumHeight(23)
        self.btn_open_offline_npz.setToolTip("打开历史录波 .npz 文件并在波形示波器中离线复盘分析（无需连接 DATA 串口）")
        self.btn_open_offline_npz.clicked.connect(self._on_pick_offline_npz)
        self.btn_open_offline_npz.setVisible(False)
        tbar.addWidget(self.btn_open_offline_npz)
        tbar.addStretch(1)
        lay.addWidget(self._monitor_tbar_widget)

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

        self.log_panel = DebugLogPanel()
        self.txt_dbg = self.log_panel.txt_dbg
        self.bottom_hsplit.addWidget(self.log_panel)
        self.bottom_hsplit.setSizes([640, 420])
        self.left_vsplit.addWidget(self.bottom_hsplit)
        self.left_vsplit.setSizes([480, 235])
        self.monitor_hsplit.addWidget(self.left_vsplit)

        self.quick_rail = QuickControlRail(
            write_reg_fn=self._mb_write,
            write_vectors_fn=self._on_send_vectors,
        )
        self.quick_rail.sig_vec_fold_changed.connect(self._on_vec_fold_changed)
        # 兼容快捷控制栏常用子控件别名
        self.btn_en = self.quick_rail.btn_en
        self.cb_ctrl_mode = self.quick_rail.cb_ctrl_mode
        self.cb_stop_mode = self.quick_rail.cb_stop_mode
        self.cb_sync_mode = self.quick_rail.cb_sync_mode
        self.sp_spd_target = self.quick_rail.sp_spd_target
        self.sl_spd = self.quick_rail.sl_spd
        self.vec_box = self.quick_rail.vec_box
        self.monitor_hsplit.addWidget(self.quick_rail)
        self.monitor_hsplit.setSizes([1060, 285])
        lay.addWidget(self.monitor_hsplit, 1)

        self._welcome_card = DisconnectedWelcomeCard()
        self._welcome_card.sig_auto_discover.connect(self.channel_bar.start_auto_discover)
        self._welcome_card.sig_pick_npz.connect(self._on_pick_offline_npz)
        lay.addWidget(self._welcome_card, 1)
        return page

    def _on_vec_fold_changed(self, checked: bool) -> None:
        if checked and self.modbus.is_connected():
            self._poll_force_page = True

    def _on_scope_offline_changed(self, _active: bool) -> None:
        self._sync_channel_driven_ui()

    def _sync_monitor_panels(self) -> None:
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

        self._welcome_card.setVisible(not any_visible)
        if not any_visible:
            self._welcome_card.set_collapsed_mode(any_avail)

    def _on_pick_offline_npz(self) -> None:
        ident = self._board_identity
        btag = ident.board_tag_str if (ident is not None and ident.board_tag_str) else ""
        bdir = ap.board_archive_dir(btag, create=False) if btag else ap.measurements_dir()
        default_dir = str(bdir if bdir.is_dir() else ap.measurements_dir())
        fn, _ = QFileDialog.getOpenFileName(self, "载入历史录波 .npz 离线复盘", default_dir, "NumPy Archive (*.npz)")
        if fn:
            self.scope_tab.load_npz_file(fn)
            self.btn_tog_scope.setChecked(True)
            self._sync_channel_driven_ui()
            self.statusBar().showMessage(f"已在波形示波器加载离线复盘数据: {Path(fn).name}")

    # =========================================================================
    # 通道门控、主题切换与动态界面显隐
    # =========================================================================
    def _on_trust_badge_clicked(self, target_tab: str) -> None:
        if target_tab == "od" and self.tabs.isTabVisible(self.tabs.indexOf(self.od_tab)):
            self.tabs.setCurrentWidget(self.od_tab)
        elif self.tabs.isTabVisible(self.tabs.indexOf(self.bench_tab)):
            self.bench_tab.sub_tabs.setCurrentIndex(0)
            self.tabs.setCurrentWidget(self.bench_tab)

    def _on_global_trust_hw_enable(self) -> None:
        self.trust_cache.set_hw_trusted_override(True)
        self._recompute_capabilities()
        self.statusBar().showMessage("✓ 已开启「信任已标定硬件」（熟台架模式），Tab 3/4 实证信任门禁已放行")

    def _sync_status_timer(self) -> None:
        """按需启停 200 ms 状态轮询定时器（CMD 与 DATA 均离线时彻底停止，零后台唤醒）。"""
        want = self.modbus.is_connected() or self.telem.is_connected()
        if want:
            if not self._status_timer.isActive():
                self._status_timer.start()
        elif self._status_timer.isActive():
            self._status_timer.stop()

    def _refresh_link_gates(self) -> None:
        if not self.modbus.is_connected():
            self._reset_offline_state()
        self._recompute_capabilities()
        self._sync_status_timer()

    def _reset_offline_state(self) -> None:
        self._last_state = None
        self._last_quiescent = None
        self._last_fault = None
        self._last_sensor_type = None
        self._last_studio_epoch = None
        self._last_seen_epoch = None
        self._reboot_in_progress = False
        self._board_identity = None
        self._board_profile_status_kind = "none"
        self.trust_cache.on_disconnected()
        self.channel_bar.reset_offline_pills()
        self.quick_rail.set_fault_active(False)

    def _recompute_capabilities(self) -> SessionCapabilities:
        """五源统一全局策略解析与广播中枢：同时驱动 L1 总线硬门控与 L3 全部视图组件显隐。"""
        links = LinkSnapshot(
            cmd_connected=self.modbus.is_connected(),
            data_connected=self.telem.is_connected(),
            log_connected=self.log_ser.is_connected(),
            data_connecting=self.channel_bar.data_connecting,
            log_connecting=self.channel_bar.log_connecting,
            offline_scope=self.scope_tab.is_offline_mode(),
            has_experiments=self.studio_tab.has_experiments(),
            studio_running=self.studio_tab.is_running(),
            bench_running=self.bench_tab.is_running(),
        )
        caps = resolve_session_capabilities(
            links,
            self._board_identity,
            self._board_profile,
            profile_status_kind=self._board_profile_status_kind,
            trust_cache=self.trust_cache,
            experiments=self.studio_tab.experiments(),
            live_state=self._last_state,
            live_quiescent=self._last_quiescent,
            live_fault=self._last_fault,
        )
        self._session_caps = caps

        # 1. 注入 L1 通信引擎全局硬门控（未声明能力 / 0U 闭环 / OD 指纹只读在发帧前直接拦截）
        self.modbus.apply_capabilities(caps)

        # 2. 单源广播投影至顶栏、Tab 1/2/3/4 全部组件（已撤除双轨 LinkGateManager）
        ui = caps.ui
        self.channel_bar.apply_capabilities(caps)
        self.quick_rail.apply_capabilities(caps)
        self.cli_widget.apply_capabilities(caps)
        self.od_tab.apply_capabilities(caps)
        self.scope_tab.apply_capabilities(caps)
        self.studio_tab.apply_capabilities(caps, self._board_profile)
        self.bench_tab.apply_capabilities(caps)

        cur_w = self.tabs.currentWidget()
        if (
            (cur_w is self.od_tab and not ui.show_tab_od)
            or (cur_w is self.studio_tab and not ui.show_tab_studio)
            or (cur_w is self.bench_tab and not ui.show_tab_bench)
        ):
            self.tabs.setCurrentWidget(self.monitor_tab)
        self.tabs.setTabVisible(self.tabs.indexOf(self.od_tab), ui.show_tab_od)
        self.tabs.setTabVisible(self.tabs.indexOf(self.studio_tab), ui.show_tab_studio)
        self.tabs.setTabVisible(self.tabs.indexOf(self.bench_tab), ui.show_tab_bench)

        new_avail = {
            "scope": ui.avail_scope,
            "quick": ui.avail_quick,
            "cli": ui.avail_cli,
            "log": ui.avail_log,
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
        self.btn_tog_scope.setText("波形复盘" if (links.offline_scope and not links.data_connected) else "实时波形")
        self._sync_monitor_panels()
        return caps

    def _sync_channel_driven_ui(self) -> None:
        self._recompute_capabilities()

    def _on_system_color_scheme_changed(self, scheme: Any) -> None:
        if scheme == Qt.ColorScheme.Dark:
            mode = "dark"
        elif scheme == Qt.ColorScheme.Light:
            mode = "light"
        else:
            mode = detect_system_theme()
        self.apply_theme(mode)

    def apply_theme(self, mode: str) -> None:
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

        self.channel_bar.apply_theme(t)
        self.quick_rail.apply_theme(t)
        self.log_panel.apply_theme(t)
        self._welcome_card.apply_theme(t)
        self._refresh_update_button_theme(t)
        self.scope_tab.apply_theme(t)
        self.cli_widget.apply_theme(t)
        self.od_tab.apply_theme(t)
        self.studio_tab.apply_theme(t)
        self.bench_tab.apply_theme(t)
        self.generic_tab.apply_theme(t)
        if self._active_update_dialog is not None:
            self._active_update_dialog.apply_theme(t)

    # =========================================================================
    # 三通道建链/断链与能力适配回调
    # =========================================================================
    def _apply_channel_capabilities(self, ident: bc.SysIdentity | None) -> None:
        self._board_identity = ident
        self._recompute_capabilities()

    def _on_cmd_connected(self, ident: Any) -> None:
        if not isinstance(ident, bc.SysIdentity):
            return
        self._board_identity = ident
        self._last_sensor_type = ident.sensor_type

        allow_ext_od = (not ident.has_ext_manifest) or ident.has_ext_od_profile
        prof = (
            op.auto_discover_profile(
                ident.board_tag_str,
                ident.od_schema_hash,
                ext_profile_id=ident.ext_profile_id_str,
            )
            if allow_ext_od
            else None
        )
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
        elif not allow_ext_od:
            pkind = "none"
            pmsg = "当前固件未声明外部对象字典扩展 (0xFE2E bit0=0)，以纯固定核心模式运行"
        else:
            pkind = "none"
            pmsg = f"未自动找到 {ident.board_tag_str} ({ident.od_schema_hash_hex}) 的 od_profile.json，请点击「载入描述文件」"

        self._board_profile = prof
        self._board_profile_status_kind = pkind
        self.od_tab.apply_identity(ident)
        evaluated = self.od_tab.apply_profile(prof, status_kind=pkind, status_msg=pmsg)
        self.cli_widget.apply_profile(prof, evaluated)
        self.channel_bar.refresh_identity_header(ident, prof)
        self.bench_tab.on_cmd_connected(ident)
        self.bench_tab.apply_identity(ident)
        self._apply_channel_capabilities(ident)
        if ident.foc_freq_hz > 0:
            self.telem.configure_stream(fs_foc_hz=float(ident.foc_freq_hz), clear_ring=False)

        prof_note = (
            f"OD={len(prof.objects)}项({prof.source_path.name if prof.source_path else 'JSON'}"
            f"{'·仅读' if pkind == 'hash_mismatch' else ''})"
            if prof is not None
            else "未载入JSON"
        )
        self.statusBar().showMessage(
            f"✓ CMD 握手通过: {ident.board_tag_str} App {ident.fw_ver_str} · Core {ident.core_ver_str} · Proto {ident.proto_ver_str} (UID={ident.uid32_hex}, {prof_note})"
        )
        self._poll_force_page = True
        self._sync_board_controls_async()

    def _clear_telem_dormant(self) -> None:
        self._telem_dormant_group = None
        self._telem_dormant_div = 1
        self.channel_bar.set_telem_dormant(False)

    def _sleep_page_telem(
        self,
        *,
        group_override: int | None = None,
        div_override: int | None = None,
    ) -> bool:
        """切离「实时监控」页且顶部 DATA 已连接时，向板卡源头关波 (0x0106=0) 释放 SWD/USB 总线与 CPU。"""
        if (
            self._telem_dormant_group is not None
            or not self.modbus.is_connected()
            or not self.telem.is_connected()
            or not self._session_caps.engine.allow_telem_write
            or self.studio_tab.is_running()
            or self.bench_tab.is_running()
            or self._reboot_in_progress
        ):
            return False
        if group_override is not None and group_override > 0:
            cur_gid = int(group_override)
        else:
            cur_data = self.scope_tab.cb_group.confirmed_data() or self.scope_tab.cb_group.currentData()
            cur_gid = int(cur_data[1]) if (isinstance(cur_data, tuple) and len(cur_data) >= 2) else 0
            if cur_gid <= 0 and self.telem.protocol != "off":
                cur_gid = int(self.telem.schema_id)
        if cur_gid <= 0:
            return False
        if div_override is not None and div_override >= 1:
            cur_div = int(div_override)
        else:
            cur_div_raw = self.scope_tab.cb_div.confirmed_data() or self.scope_tab.cb_div.currentData() or self.telem.div or 1
            cur_div = max(1, int(cur_div_raw))

        self.telem.begin_reconfig()
        ok, _, _ = self.modbus.write_u32(mt.REG_TELEM_GROUP, 0)
        if not ok:
            self.telem.cancel_reconfig()
            return False
        self._telem_dormant_group = cur_gid
        self._telem_dormant_div = cur_div
        self.telem.flush_rx()
        self.telem.configure_stream(protocol="off", schema_id=0, div=cur_div, clear_ring=True)
        self.scope_tab.stop_timer()
        self.channel_bar.set_telem_dormant(True, cur_gid)
        return True

    def _wake_page_telem(self) -> bool:
        """切回「实时监控」页时，将页外休眠的遥测组写回板卡并无损重置序列基准。"""
        if self._telem_dormant_group is None:
            return False
        if (
            self.studio_tab.is_running()
            or self.bench_tab.is_running()
            or self._reboot_in_progress
            or getattr(self.scope_tab, "_offline_mode", False)
        ):
            return False
        gid = self._telem_dormant_group
        div = self._telem_dormant_div
        self._clear_telem_dormant()
        if (
            not self.modbus.is_connected()
            or not self.telem.is_connected()
            or not self._session_caps.engine.allow_telem_write
        ):
            self.scope_tab.sync_telem_ui(group_id=0, div=-1)
            return False
        self.telem.ensure_dtr()
        self.telem.begin_reconfig()
        ok, _, _ = self.modbus.write_u32(mt.REG_TELEM_GROUP, gid)
        if not ok:
            self.telem.cancel_reconfig()
            self.scope_tab.sync_telem_ui(group_id=0, div=-1)
            return False
        self.telem.flush_rx()
        # 无条件重组流并退出 begin_reconfig 静默期，杜绝引擎 _reconfig_active 残留导致 0 Hz
        self.telem.configure_stream(schema_id=gid, div=div, clear_ring=True)
        self.scope_tab.sync_telem_ui(group_id=gid, div=div)
        self.channel_bar.refresh_telem_pill()
        return True

    def _on_cmd_disconnected(self) -> None:
        if not self._reboot_in_progress and time.monotonic() >= self._reboot_reconn_deadline:
            self._reboot_reconn_ctx = None
            self._reboot_reconn_deadline = 0.0
            self.channel_bar.cancel_post_reboot_reconnect()
        self._clear_telem_dormant()
        self._board_profile = None
        self._board_profile_status_kind = "none"
        self.cli_widget.apply_profile(None)
        self.od_tab.apply_profile(None)
        self.bench_tab.on_cmd_disconnected()

    def _on_data_connected(self) -> None:
        if self.modbus.is_connected() and not self._reboot_in_progress:
            self._sync_board_controls_async()

    def _trigger_post_reboot_reconnect_if_armed(self) -> None:
        ctx = self._reboot_reconn_ctx
        if ctx is None or self._reboot_in_progress:
            return
        if time.monotonic() >= self._reboot_reconn_deadline:
            self._reboot_reconn_ctx = None
            self._reboot_reconn_deadline = 0.0
            return
        uid32, want_data, want_log = ctx
        self.channel_bar.start_post_reboot_reconnect(
            target_uid32=uid32,
            want_cmd=True,
            want_data=want_data,
            want_log=want_log,
        )

    def _on_cmd_unplugged(self, err: str) -> None:
        if self._reboot_in_progress:
            return
        if self.studio_tab.is_running():
            self.studio_tab.abort_running()
        if self.bench_tab.is_running():
            self.bench_tab.abort_running("CMD (Modbus) 通信无响应已断开")
        self.channel_bar.force_disconnect_modbus(err)
        self._trigger_post_reboot_reconnect_if_armed()

    def _on_telem_unplugged(self, err: str) -> None:
        self.channel_bar.force_disconnect_usb(f"检测到 DATA (USB遥测) 串口断开 ({err})")
        self._trigger_post_reboot_reconnect_if_armed()

    def _on_data_disconnected(self, synchronous: bool) -> None:
        was_dormant = self._telem_dormant_group is not None
        self._clear_telem_dormant()
        if was_dormant or self._reboot_in_progress:
            # 页外休眠或软复位期间板卡遥测已为 0:OFF，仅同步示波器下拉框回 0:OFF 即可
            self.scope_tab.sync_telem_ui(group_id=0, div=-1)
            return
        self._auto_stop_board_telem_on_data_disconnect(synchronous=synchronous)

    def _on_od_profile_changed(self, prof: Any) -> None:
        self._board_profile = prof if isinstance(prof, op.OdProfile) else None
        self._board_profile_status_kind = str(getattr(self.od_tab, "_profile_status_kind", "ok" if self._board_profile is not None else "none"))
        evaluated = self.od_tab.current_evaluated_entries()
        self.cli_widget.apply_profile(self._board_profile, evaluated)
        self._apply_channel_capabilities(self._board_identity)
        self.channel_bar.refresh_identity_header(self._board_identity, self._board_profile)
        if self.modbus.is_connected():
            self._poll_force_page = True

    def _auto_stop_board_telem_on_data_disconnect(self, *, synchronous: bool = False) -> None:
        if (
            not self.modbus.is_connected()
            or self.modbus.experiment_active
            or not self._session_caps.engine.allow_telem_write
        ):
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
            self.channel_bar.submit_bg(_stop_job)

    def _on_studio_finished(self) -> None:
        self._sync_channel_driven_ui()
        if self.tabs.currentWidget() is self.monitor_tab and self._telem_dormant_group is not None:
            self._wake_page_telem()
        self._sync_board_controls_async()
        self.channel_bar.refresh_telem_pill()

    def _on_bench_finished(self, _all_ok: bool, _summary: str) -> None:
        self._poll_force_page = True
        self._sync_channel_driven_ui()
        if self.telem.is_connected():
            self.telem.arm_skip_next_drop()
        if self.tabs.currentWidget() is self.monitor_tab and self._telem_dormant_group is not None:
            self._wake_page_telem()
        if self.modbus.is_connected():
            self._sync_board_controls_async()
        self.channel_bar.refresh_telem_pill()

    def _on_estop(self) -> None:
        if self.studio_tab.is_running():
            self.studio_tab.abort_running()
        if self.bench_tab.is_running():
            self.bench_tab.abort_running("全局急停 E-STOP")
        if self.modbus.is_connected() or self.modbus.driver() is not None:
            ok, msg = self.modbus.emergency_stop()
            self.cli_widget.log_ui_action("dis ; spd 0  (E-STOP)", ok, msg)
            if ok:
                self.quick_rail.sync_estop_zero()
            self.statusBar().showMessage(f"⛔ 急停触发: {msg}")
            if not ok and self.isVisible():
                QMessageBox.critical(self, "急停通信异常", msg)
        else:
            self.statusBar().showMessage("⛔ 急停触发（CMD 未连接，已中止实验）")

    # =========================================================================
    # 按可见页动态调度轮询 & 控件权威同步 (复用持久化后台线程池)
    # =========================================================================
    def _on_status_tick(self) -> None:
        self.channel_bar.refresh_telem_pill()

        if (
            self.modbus.is_connected()
            and not self.channel_bar.cmd_connecting
            and not self.modbus.experiment_active
            and not self._poll_busy
            and not self._reboot_in_progress
        ):
            self._poll_busy = True
            self._poll_tick_cnt += 1
            tick_n = self._poll_tick_cnt
            tab_epoch = self._tab_epoch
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
            eng_caps = self._session_caps.engine
            vec_visible = self.quick_rail.vec_box.isVisible() and eng_caps.poll_vectors_allowed
            fast_regs = eng_caps.monitor_fast_regs
            slow_regs = eng_caps.monitor_slow_regs
            prof = self._board_profile
            acc_obj = prof.find_by_role("spd_acc") if prof is not None else None
            dec_obj = prof.find_by_role("spd_dec") if prof is not None else None
            acc_addr = acc_obj.addr if acc_obj is not None else mt.REG_SPD_ACC_STEP
            dec_addr = dec_obj.addr if dec_obj is not None else mt.REG_SPD_DEC_STEP
            od_plan = self.od_tab.build_live_read_plan() if active_tab == "od" else {}
            od_synced_epoch = self.od_tab.last_synced_epoch if active_tab == "od" else None
            studio_synced_epoch = self._last_studio_epoch if active_tab == "studio" else None
            last_seen_epoch = self._last_seen_epoch
            cur_ident = self._board_identity
            cur_reg_types_raw = cur_ident.reg_types_raw if cur_ident is not None else None
            cur_sensor_type = cur_ident.sensor_type if cur_ident is not None else self._last_sensor_type

            def _poll() -> None:
                bundle: dict[str, Any] = {"tab": active_tab, "tab_epoch": tab_epoch}
                try:
                    ok_z0, sample, _ = self.modbus.read_zone0()
                    if not ok_z0 or sample is None:
                        return
                    bundle["zone0"] = sample

                    any_epoch_changed = (
                        sample.od_epoch > 0
                        and last_seen_epoch is not None
                        and sample.od_epoch != last_seen_epoch
                    )
                    od_epoch_changed = (
                        active_tab == "od"
                        and sample.od_epoch > 0
                        and sample.od_epoch != od_synced_epoch
                    )
                    fresh_reg_types: int | None = None
                    if cur_reg_types_raw is not None and (
                        any_epoch_changed or (active_tab == "od" and (force_page or od_epoch_changed))
                    ):
                        ok_rt, rt_u32, _, _ = self.modbus.read_u32(mt.REG_SYS_REG_TYPES)
                        if ok_rt and rt_u32 is not None:
                            fresh_reg_types = int(rt_u32) & 0xFFFFFFFF
                            bundle["reg_types_raw"] = fresh_reg_types

                    if active_tab == "monitor":
                        cockpit: dict[str, Any] = {}
                        # 按当前会话能力动态拼装读取列表：连续项自动单帧合批，未声明能力绝对零访问
                        targets: list[tuple[str, int]] = list(fast_regs)
                        if force_page or (tick_n % 3 == 0):
                            targets.extend(slow_regs)
                        if targets:
                            batch_c = self.modbus.read_u32_batch([a for _, a in targets])
                            for key, addr in targets:
                                ok_r, val_r, _, _ = batch_c.get(addr, (False, None, None, ""))
                                if ok_r and val_r is not None:
                                    cockpit[key] = val_r
                        if (force_page or (tick_n % 3 == 0)) and vec_visible:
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
                        epoch_changed = (sample.od_epoch > 0 and sample.od_epoch != od_synced_epoch)
                        fallback_tick = (sample.od_epoch == 0 and (tick_n % 5 == 0))
                        reg_types_changed = (
                            fresh_reg_types is not None
                            and cur_reg_types_raw is not None
                            and fresh_reg_types != cur_reg_types_raw
                        )
                        if force_page or epoch_changed or fallback_tick or reg_types_changed:
                            if reg_types_changed and prof is not None:
                                ev_fresh = prof.evaluate(
                                    sensor_type=cur_sensor_type,
                                    spd_reg_type=(fresh_reg_types >> 16) & 0xFF,
                                    pos_reg_type=(fresh_reg_types >> 24) & 0xFF,
                                )
                                addrs = sorted(e.addr for e in ev_fresh if e.active and e.readable)
                            else:
                                addrs = list(od_plan.get("addrs", []))
                            batch = self.modbus.read_u32_batch(addrs) if addrs else {}
                            od_vals = {a: u32 for a, (ok_r, u32, _, _) in batch.items() if ok_r and u32 is not None}
                            bundle["od_live"] = {"values": od_vals, "epoch": sample.od_epoch}

                    elif active_tab == "studio":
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

                    try:
                        self.sig_poll_bundle.emit(bundle)
                    except RuntimeError:
                        pass
                finally:
                    self._poll_busy = False

            if not self.channel_bar.submit_bg(_poll):
                self._poll_busy = False

    def _on_poll_bundle(self, bundle: dict[str, Any]) -> None:
        if not self.modbus.is_connected():
            return
        sample: bc.Zone0Sample | None = bundle.get("zone0")
        if sample is not None:
            policy_dirty = False
            if sample.od_epoch > 0 and self._last_seen_epoch is not None and sample.od_epoch != self._last_seen_epoch:
                if sample.od_epoch < self._last_seen_epoch:
                    self.od_tab.prepare_for_reboot()
                    self._last_studio_epoch = None
                    self._poll_force_page = True
                    self._sync_board_controls_async()
                    if not self.bench_tab.is_running():
                        self.bench_tab.invalidate_closed_loop_state("检测到板卡复位重启")
                        self.bench_tab.on_od_epoch_changed(sample.od_epoch)
                        policy_dirty = True
                elif not self.bench_tab.is_running():
                    self.bench_tab.invalidate_closed_loop_state("检测到固件对象字典参数修改")
                    self.bench_tab.on_od_epoch_changed(sample.od_epoch)
                    policy_dirty = True
            if sample.od_epoch > 0:
                self._last_seen_epoch = sample.od_epoch

            self._last_state = sample.state
            self._last_quiescent = sample.quiescent
            self._last_fault = sample.fault
            if self.trust_cache.update_live_status_flags(sample.status_flags):
                policy_dirty = True
            if policy_dirty:
                self._recompute_capabilities()
            self.od_tab.update_live_gate(
                state=sample.state,
                quiescent=sample.quiescent,
                fault=sample.fault,
                sensor_type=self._last_sensor_type,
                od_epoch=sample.od_epoch if sample.od_epoch > 0 else None,
                nvm_state=sample.nvm_state if (sample.od_epoch > 0 and self._session_caps.engine.poll_nvm_state) else None,
            )
            self.channel_bar.update_live_sample(sample)
            self.quick_rail.set_fault_active(sample.fault != 0)

        cockpit = bundle.get("cockpit")
        if (
            isinstance(cockpit, dict)
            and bundle.get("tab_epoch") == self._tab_epoch
            and self.tabs.currentWidget() is self.monitor_tab
        ):
            self._apply_cockpit_mirror(cockpit)

        reg_types_raw = bundle.get("reg_types_raw")
        if isinstance(reg_types_raw, int):
            self._apply_live_reg_types(reg_types_raw)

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
        if "sensor_type" in cfg:
            self._last_sensor_type = int(cfg["sensor_type"])
        self.quick_rail.sync_mirror(cfg)
        tg = int(cfg["telem_group"]) if "telem_group" in cfg else -1
        td = int(cfg["telem_div"]) if "telem_div" in cfg else -1
        if self._telem_dormant_group is not None:
            # 页外休眠态下不覆盖示波器记住的遥测组，仅同步分频，并兜底纠偏板卡与本地引擎脱节
            if td >= 1:
                self.scope_tab.sync_telem_ui(group_id=-1, div=td)
            if tg == 0:
                if self.telem.protocol != "off":
                    self.telem.configure_stream(protocol="off", schema_id=0, clear_ring=False)
                self.channel_bar.refresh_telem_pill()
            elif (
                tg > 0
                and self.tabs.currentWidget() is not self.monitor_tab
                and not self.studio_tab.is_running()
                and not self.bench_tab.is_running()
                and not self.modbus.experiment_active
                and not self._reboot_in_progress
            ):
                if self.modbus.is_connected() and self._session_caps.engine.allow_telem_write:
                    self.telem.begin_reconfig()
                    ok_off, _, _ = self.modbus.write_u32(mt.REG_TELEM_GROUP, 0)
                    if ok_off:
                        self.telem.flush_rx()
                        self.telem.configure_stream(protocol="off", schema_id=0, clear_ring=False)
                        if getattr(self.telem, "_reconfig_active", False):
                            self.telem.cancel_reconfig()
                        self.channel_bar.set_telem_dormant(True, self._telem_dormant_group)
                    else:
                        self.telem.cancel_reconfig()
            return
        if self.tabs.currentWidget() is not self.monitor_tab:
            if td >= 1:
                self.scope_tab.sync_telem_ui(group_id=-1, div=td)
            if tg == 0:
                self.scope_tab.sync_telem_ui(group_id=0, div=-1)
                self.channel_bar.refresh_telem_pill()
            elif tg > 0:
                # 当前位于非实时监控页但板卡仍在发波：直接转入页外休眠，绝不把协议切为 bin32 造成绿色 0 Hz 假象
                if not self._sleep_page_telem(group_override=tg, div_override=(td if td >= 1 else None)):
                    self.scope_tab.sync_telem_ui(group_id=tg, div=-1)
            return
        if tg >= 0 or td >= 1:
            self.scope_tab.sync_telem_ui(group_id=tg, div=td)

    def _sync_board_controls_async(self) -> None:
        if not self.modbus.is_connected():
            return
        targets = list(self._session_caps.engine.board_sync_regs)

        def _worker() -> None:
            out: dict[str, Any] = {}
            ok_z4, ident, _ = self.modbus.read_zone4()
            if ok_z4 and ident is not None:
                out["identity"] = ident
                out["sensor_type"] = ident.sensor_type
            batch_addrs = [a for _, a in targets]
            if mt.REG_IQ_PULL_LIM not in batch_addrs:
                batch_addrs.append(mt.REG_IQ_PULL_LIM)
            if batch_addrs:
                batch = self.modbus.read_u32_batch(batch_addrs)
                for key, addr in targets:
                    ok, u32, _, _ = batch.get(addr, (False, None, None, ""))
                    if ok and u32 is not None:
                        out[key] = u32
                ok_iq, u32_iq, _, _ = batch.get(mt.REG_IQ_PULL_LIM, (False, None, None, ""))
                if ok_iq and u32_iq is not None:
                    out["iq_pull_lim_pu"] = mt.u32_to_s32(u32_iq) / 65536.0
            if out:
                try:
                    self.sig_board_synced.emit(out)
                except RuntimeError:
                    pass

        self.channel_bar.submit_bg(_worker)

    def _apply_live_reg_types(self, reg_types_raw: int) -> bool:
        """响应 0xFE1C 运行期调节器架构变化（如在线切换速度环 PI / LSEF），全链路重求值并同步视图。"""
        ident = self._board_identity
        val = int(reg_types_raw) & 0xFFFFFFFF
        if ident is None or ident.reg_types_raw == val:
            return False
        from dataclasses import replace

        new_ident = replace(ident, reg_types_raw=val)
        self._board_identity = new_ident
        self.od_tab.apply_identity(new_ident)
        self.cli_widget.apply_profile(self._board_profile, self.od_tab.current_evaluated_entries())
        self.bench_tab.apply_identity(new_ident)
        self.channel_bar.refresh_identity_header(new_ident, self._board_profile)
        self._recompute_capabilities()
        spd_name = mt.REG_TYPE_NAMES.get(new_ident.spd_reg_type, str(new_ident.spd_reg_type))
        algo_s = "LSEF (ADRC)" if new_ident.spd_reg_type == 4 else spd_name
        self.statusBar().showMessage(f"✓ 检测到板卡速度环切换为 {algo_s}，已动态更新参数激活项与能力视图")
        return True

    def _apply_board_sync(self, cfg: dict[str, Any]) -> None:
        ident = cfg.get("identity")
        if isinstance(ident, bc.SysIdentity):
            self._board_identity = ident
            self._last_sensor_type = ident.sensor_type
            self.channel_bar.refresh_identity_header(ident, self._board_profile)
            self.od_tab.apply_identity(ident)
            self.cli_widget.apply_profile(self._board_profile, self.od_tab.current_evaluated_entries())
            self.bench_tab.apply_identity(ident)
            self._recompute_capabilities()
            if ident.foc_freq_hz > 0:
                self.telem.configure_stream(fs_foc_hz=float(ident.foc_freq_hz), clear_ring=False)
        if "iq_pull_lim_pu" in cfg:
            self.bench_tab.set_iq_pull_lim_pu(float(cfg["iq_pull_lim_pu"]))
        self._apply_cockpit_mirror(cfg)
        tg = int(cfg["telem_group"]) if "telem_group" in cfg else -1
        tag = f"{ident.board_tag_str} {ident.fw_ver_str} ({ident.foc_freq_hz // 1000} kHz)" if isinstance(ident, bc.SysIdentity) else "板卡"
        if not self._session_caps.engine.fw_has_data_telem:
            self.statusBar().showMessage(f"✓ 已从 {tag} 同步当前运行状态与对象字典")
        elif tg == 0:
            self.statusBar().showMessage(f"✓ 已同步 {tag} 状态（板卡遥测当前为 0:OFF，可在示波器「遥测源」下拉框开启）")
        else:
            self.statusBar().showMessage(f"✓ 已从 {tag} 同步当前运行模式、同步核与遥测配置")

    def _on_tab_changed(self, _idx: int) -> None:
        self._tab_epoch += 1
        if not self.modbus.is_connected() or self.studio_tab.is_running():
            return
        self._poll_force_page = True
        cur_w = self.tabs.currentWidget()
        if cur_w is self.monitor_tab:
            self._wake_page_telem()
        else:
            self._sleep_page_telem()
        if cur_w is self.od_tab:
            self.od_tab.refresh_all_params(silent=True)
        elif cur_w is self.studio_tab:
            self.studio_tab.probe_and_recommend(silent=True)

    # =========================================================================
    # 板卡写入命令分发与软复位重同步
    # =========================================================================
    def _commit_scope_telem(self, group_id: int, div: int, write_group: bool, write_div: bool) -> bool:
        if not self.modbus.is_connected():
            QMessageBox.warning(self, "CMD (Modbus) 未连接", "无法切换板卡遥测配置：请先连接顶部 CMD 串口。")
            return False
        if not self._session_caps.engine.allow_telem_write:
            return False
        if self.studio_tab.is_running():
            QMessageBox.warning(self, "实验运行中", "科研实验队列正在运行，暂不允许手动修改遥测配置。")
            return False

        if write_group and group_id > 0:
            self.telem.ensure_dtr()
        ok1, exc1, m1 = (True, None, "")
        ok2, exc2, m2 = (True, None, "")
        if write_div:
            ok1, exc1, m1 = self.modbus.write_u32(mt.REG_TELEM_DIV, div)
        if ok1 and write_group:
            ok2, exc2, m2 = self.modbus.write_u32(mt.REG_TELEM_GROUP, group_id)

        if ok1 and ok2:
            if write_group and write_div:
                gname = tp.describe_telem_group(group_id, profile=self._board_profile)
                self.cli_widget.log_ui_action(f"telem {group_id} ; div {div}", True, f"遥测组={group_id}({gname}), 分频={div}")
                self.statusBar().showMessage(f"✓ 板卡已切至遥测组 {group_id} ({gname}), div={div}")
            elif write_group:
                gname = tp.describe_telem_group(group_id, profile=self._board_profile)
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
        self._clear_telem_dormant()
        self.scope_tab.sync_telem_ui(group_id=group_id, div=div)

    def _on_od_sys_action(self, cmd: str, ok: bool, detail: str) -> None:
        self.cli_widget.log_ui_action(cmd, ok, detail)
        if cmd == "reset" and ok:
            self._start_post_reboot_resync()

    def _start_post_reboot_resync(self) -> None:
        if self._reboot_in_progress or not self.modbus.is_connected():
            return
        uid32 = self._board_identity.uid32 if self._board_identity is not None else 0
        want_data = bool(self._session_caps.engine.fw_has_data_telem)
        want_log = bool(self._session_caps.engine.fw_has_log_uart)
        self._reboot_reconn_ctx = (uid32, want_data, want_log)
        self._reboot_reconn_deadline = time.monotonic() + 3.5
        self._clear_telem_dormant()
        self.scope_tab.sync_telem_ui(group_id=0, div=-1)
        self._reboot_in_progress = True
        self.od_tab.prepare_for_reboot()
        self.bench_tab.invalidate_closed_loop_state("检测到板卡软复位")
        self.bench_tab.on_soft_reset()
        self._recompute_capabilities()
        self._last_studio_epoch = None
        self._last_seen_epoch = None
        self.statusBar().showMessage("⏳ 板卡正在软复位，等待重启并重新同步参数...")

        def _wait_worker() -> None:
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
            if self.channel_bar.btn_mb_conn.isChecked():
                self.channel_bar.force_disconnect_modbus("检测到 CMD (Modbus) 串口在软复位中断开")
            self._trigger_post_reboot_reconnect_if_armed()
            return
        self._sync_board_controls_async()
        self._trigger_post_reboot_reconnect_if_armed()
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
        u32 = int(val32) & 0xFFFFFFFF
        if addr == mt.REG_SYS_CMD and u32 == mt.SYSCMD_SOFT_RESET:
            self._start_post_reboot_resync()
            return
        if addr == mt.REG_TELEM_GROUP:
            self._clear_telem_dormant()
        self.quick_rail.sync_written_reg(addr, u32)

    def _on_open_npz_in_cockpit(self, npz_path: str) -> None:
        self._clear_telem_dormant()
        self.scope_tab.load_npz_file(npz_path)
        self.btn_tog_scope.setChecked(True)
        self._sync_channel_driven_ui()
        self.tabs.setCurrentWidget(self.monitor_tab)
        self.statusBar().showMessage(f"已在波形示波器加载复盘数据: {Path(npz_path).name}")

    def _cli_equiv_for_write(self, addr: int, val32: int) -> str:
        if addr == mt.REG_RUN_CMD:
            return "en" if val32 else "dis"
        if addr == mt.REG_FAULT_CLR:
            return "clr"
        if addr == mt.REG_CTRL_MODE:
            return f"mode {val32}"
        if addr == mt.REG_STOP_MODE:
            return f"stopmode {val32}"
        sync_addr = self.quick_rail.sync_mode_addr
        if sync_addr is not None and addr == sync_addr:
            return f"sync {val32}"
        if addr == mt.REG_SPD_TARGET:
            return f"spd {mt.u32_to_s32(val32) / 65536.0:+.3f}"
        if addr == mt.REG_OPEN_STEP:
            return f"w32 0x0118 {mt.u32_to_s32(val32)}"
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

    def _on_send_vectors(self, id_v: float, iq_v: float, ud_v: float, uq_v: float) -> None:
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
    # 只读 Debug 日志转发
    # =========================================================================
    def _on_debug_rx(self, data: bytes) -> None:
        self.log_panel.feed_rx_bytes(data)

    def _on_debug_err(self, err: str) -> None:
        self.log_panel.append_error(err)

    def _on_debug_unplugged(self, err: str) -> None:
        self.channel_bar.force_disconnect_debug(f"LOG 串口断开 ({err})")
        self._trigger_post_reboot_reconnect_if_armed()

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
        if self._last_state == 7:
            # FAULT 态下固件已硬关断 PWM 且 QUIESCENT 恒为 0，直接经 safe_detach 快速退出并保留故障现场
            return False
        if self._last_quiescent == 0:
            return True
        if self._last_state is not None and self._last_state not in (0, 3, 4):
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
            self.channel_bar.stop_timers()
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

        self._status_timer.stop()
        self.channel_bar.stop_timers()
        self.log_panel.stop_timers()
        self.scope_tab.stop_timer()
        self.cli_widget.shutdown()
        self.generic_tab.shutdown()
        self.bench_tab.wait_stop(1500)
        self.studio_tab.wait_stop(1500)
        # 先在 RTT/串口链路仍存活时执行安全停机与关波，再断开各客户端，最后释放 SWD RTT 桥接
        if not self._safe_exit_done and self.modbus.is_connected():
            self.modbus.safe_detach()
        if self._ota_worker is not None:
            self._ota_worker.detach()
            self._ota_worker = None
        self.modbus.disconnect()
        self.telem.disconnect()
        self.log_ser.disconnect()
        self.channel_bar.shutdown()

        if self._pending_ota_install is not None:
            pkg_path, pkg_kind = self._pending_ota_install
            self._pending_ota_install = None
            try:
                ota.launch_installer(pkg_path, pkg_kind)
            except Exception as exc:
                QMessageBox.warning(self, "启动安装程序失败", f"请手动运行已下载的安装包：\n{pkg_path}\n\n原因：{exc}")
        super().closeEvent(event)
