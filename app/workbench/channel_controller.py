#!/usr/bin/env python3
"""
PMSM Workbench — 三通道通信连接控制条、智能串口扫描器与顶部实时状态胶囊
========================================================================
从原 main_window.py 拆出的独立控制器组件，集中承担：
  - CMD / DATA / LOG 三通道连接按钮、波特率/站号选择、自动配对发现与全部断开；
  - 零空闲 lsof 风暴的智能热插拔串口扫描：
      周期扫描默认 `probe_busy=False` (纯 IOKit/sysfs 枚举 ~0.5 ms)，
      仅当物理 USB 设备集合真实变化或主动触发时执行一次 `lsof` 占用探测并缓存结果；
  - 持久化 2 线程 `ThreadPoolExecutor` 供串口扫描与 200 ms 页面轮询复用，杜绝每小时上万次线程创建；
  - 顶部 7 枚实时状态胶囊使用 `set_style_cached` 样式键缓存，200 ms 轮询零冗余 QSS 重解析。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QComboBox,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402
import _transport as tr  # noqa: E402
from workbench.comm_hub import ModbusService, ReadOnlyLogService, list_serial_ports  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import set_style_cached  # noqa: E402


class ChannelBarController(QGroupBox):
    """顶部三通道通信连接栏 + 智能热插拔串口扫描 + 实时状态胶囊与急停条。"""

    sig_status_msg = Signal(str)
    sig_links_changed = Signal()
    sig_cmd_connected = Signal(object)       # bc.SysIdentity
    sig_cmd_disconnected = Signal()
    sig_data_connected = Signal()
    sig_data_disconnected = Signal(bool)     # synchronous: bool
    sig_estop_clicked = Signal()
    sig_ports_updated = Signal(object)       # list[tuple[SerialPortInfo, bool]]
    sig_discover_busy_changed = Signal(bool)
    sig_trust_badge_clicked = Signal(str)    # target_tab: "bench" | "od"

    # 内部后台线程 → Qt 主线程信号
    _sig_ports_scanned = Signal(int, object, object)
    _sig_cmd_hs_done = Signal(bool, str, object)
    _sig_data_hs_done = Signal(bool, str, str, object)
    _sig_reconn_hit = Signal(object, str, object)
    _sig_log_hs_done = Signal(bool, str, str, int, object)
    _sig_discover_done = Signal(object, object)

    def __init__(
        self,
        *,
        modbus: ModbusService,
        telem: LiveTelemetryEngine,
        log_ser: ReadOnlyLogService,
        extra_owner_lookup: Callable[[str], str | None] | None = None,
        is_bench_running_fn: Callable[[], bool] | None = None,
        scope_stream_cfg_fn: Callable[[], tuple[str, int, int]] | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__("通信连接", parent)
        self.modbus = modbus
        self.telem = telem
        self.log_ser = log_ser
        self._extra_owner_lookup = extra_owner_lookup
        self._is_bench_running_fn = is_bench_running_fn
        self._scope_stream_cfg_fn = scope_stream_cfg_fn

        self._default_tip = (
            "CMD (Modbus RTU, 0xFE00 握手) · DATA (高速遥测) · LOG (只读调试日志)，"
            "自动统一支持串口 / USB-CDC / 三线 SWD RTT 并按芯片 UID32 配对。\n"
            "若需零握手连接普通串口或 VOFA+ 设备，请切至「串口终端」页。"
        )
        self.setToolTip(self._default_tip)

        # 持久后台线程池（供周期串口扫描与主窗体 200 ms 轮询复用，零瞬态线程开销）
        self._bg_pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix="wb-bg")
        self._pool_closed = False

        self._scan_busy = False
        self._scan_pending = False
        self._scan_pending_force_busy = False
        self._port_scan_epoch = 0
        self._last_raw_devs: frozenset[str] = frozenset()
        self._cached_busy_by: dict[str, str] = {}
        self._last_port_sig: tuple[tuple[str, str, bool, str], ...] = ()

        self._board_identity: bc.SysIdentity | None = None
        self._board_profile: op.OdProfile | None = None
        self._data_chan_info: tp.ChanIdInfo | None = None
        self._log_chan_info: tp.ChanIdInfo | None = None
        self._discover_busy = False
        self._cmd_connecting = False
        self._data_connecting = False
        self._log_connecting = False
        self._reconn_running = False
        self._reconn_cancel = threading.Event()

        self._last_state: int | None = None
        self._last_fault: int | None = None
        self._telem_prev_drops: int = 0
        self._telem_prev_crc: int = 0
        self._telem_warn_until: float = 0.0
        self._telem_warn_kind: str = "丢帧"
        self._telem_dormant: bool = False
        self._telem_dormant_gid: int = 0
        self._trust_header: Any = None

        self._sig_ports_scanned.connect(self._apply_scanned_ports)
        self._sig_cmd_hs_done.connect(self._on_cmd_handshake_done)
        self._sig_data_hs_done.connect(self._on_data_handshake_done)
        self._sig_reconn_hit.connect(self._on_post_reboot_reconn_hit)
        self._sig_log_hs_done.connect(self._on_log_handshake_done)
        self._sig_discover_done.connect(self._on_discover_done)

        self._build_ui()

        # 后台热插拔串口扫描 (CoarseTimer 1500 ms；默认 probe_busy=False 零 lsof 开销)
        self._port_timer = QTimer(self)
        self._port_timer.setTimerType(Qt.TimerType.CoarseTimer)
        self._port_timer.setInterval(1500)
        self._port_timer.timeout.connect(self.trigger_port_scan)
        self._port_timer.start()
        self.trigger_port_scan()

    # =========================================================================
    # 对外状态属性与后台池提交入口
    # =========================================================================
    @property
    def cmd_connecting(self) -> bool:
        return self._cmd_connecting

    @property
    def data_connecting(self) -> bool:
        return self._data_connecting

    @property
    def log_connecting(self) -> bool:
        return self._log_connecting

    def submit_bg(self, fn: Callable[[], None]) -> bool:
        """向共享 2 线程后台执行池提交短周期任务（供主窗体 200 ms 轮询复用）。"""
        if self._pool_closed:
            return False
        try:
            self._bg_pool.submit(fn)
            return True
        except RuntimeError:
            return False

    def stop_timers(self) -> None:
        self._port_timer.stop()

    def shutdown(self) -> None:
        self._port_timer.stop()
        self._reconn_cancel.set()
        tr.stop_all_rtt_bridges()
        if not self._pool_closed:
            self._pool_closed = True
            self._bg_pool.shutdown(wait=False, cancel_futures=True)

    def _release_rtt_if_unused(self) -> None:
        active: list[str] = []
        if self.modbus.is_connected() and self.modbus.device:
            active.append(self.modbus.device)
        elif self._cmd_connecting:
            dev = self.cb_mb_port.currentData()
            if dev:
                active.append(str(dev))
        if self.telem.is_connected() and self.telem.device:
            active.append(self.telem.device)
        elif self._data_connecting:
            dev = self.cb_usb_port.currentData()
            if dev:
                active.append(str(dev))
        if self.log_ser.is_connected() and self.log_ser.device:
            active.append(self.log_ser.device)
        elif self._log_connecting:
            dev = self.cb_dbg_port.currentData()
            if dev:
                active.append(str(dev))
        tr.release_rtt_if_unused(active)

    def set_board_identity(self, ident: bc.SysIdentity | None) -> None:
        self._board_identity = ident

    def invalidate_port_cache(self, *, rescan: bool = False, probe_busy: bool = False) -> None:
        self._port_scan_epoch += 1
        self._last_port_sig = ()
        if rescan:
            self.trigger_port_scan(force_busy_probe=probe_busy)

    # =========================================================================
    # UI 构建
    # =========================================================================
    @staticmethod
    def _pill_style(bg: str, fg: str, border: str, *, bold: bool = False) -> str:
        wt = " font-weight:600;" if bold else ""
        return (
            f"background-color:{bg}; color:{fg}; border:1px solid {border}; border-radius:4px; "
            f"padding:2px 6px; font-family:Menlo,monospace; font-size:11px;{wt}"
        )

    @classmethod
    def _make_pill(cls, text: str) -> QLabel:
        t = current_theme()
        lbl = QLabel(text)
        set_style_cached(
            lbl,
            (t.mode, "neutral"),
            cls._pill_style(t.pill_neutral_bg, t.pill_neutral_fg, t.pill_neutral_border),
        )
        return lbl

    def _build_ui(self) -> None:
        clay = QVBoxLayout(self)
        clay.setContentsMargins(8, 5, 8, 5)
        clay.setSpacing(4)

        def _make_port_combo(min_w: int = 96) -> QComboBox:
            cb = QComboBox()
            cb.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
            cb.setMinimumContentsLength(8)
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
        self.cb_mb_port.currentIndexChanged.connect(lambda _i: self._sync_baud_visibility())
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
        self.cb_dbg_port.currentIndexChanged.connect(lambda _i: self._sync_baud_visibility())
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
        self.btn_conn_all.setToolTip("并发探测空闲 USB 串口与 SWD RTT 通道，按 UID32 自动配对并连接同板 CMD / DATA / LOG")
        self.btn_conn_all.clicked.connect(self.start_auto_discover)
        row1.addWidget(self.btn_conn_all)
        self.btn_disc_all = QPushButton("全部断开")
        self.btn_disc_all.setToolTip("一键断开当前已连接的全部 SDK 通道并释放串口 / SWD 桥接")
        self.btn_disc_all.clicked.connect(self.disconnect_all)
        row1.addWidget(self.btn_disc_all)
        clay.addLayout(row1)

        self._status_row_widget = QWidget()
        row2 = QHBoxLayout(self._status_row_widget)
        row2.setContentsMargins(0, 0, 0, 0)
        row2.setSpacing(6)
        self.lbl_st_state = self._make_pill("STATE: —")
        self.lbl_st_fault = self._make_pill("FAULT: —")
        self.lbl_st_vbus = self._make_pill("Vbus: —")
        self.lbl_st_temp = self._make_pill("Temp: —")
        self.lbl_st_spd = self._make_pill("Spd: —")
        self.lbl_st_iq = self._make_pill("Iq: —")
        self.lbl_st_telem = self._make_pill("Telem: 离线")
        self.btn_st_trust = QPushButton("")
        self.btn_st_trust.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_st_trust.setVisible(False)
        self.btn_st_trust.setMaximumHeight(24)
        self.btn_st_trust.clicked.connect(self._on_trust_badge_clicked)
        for w in (
            self.lbl_st_state,
            self.lbl_st_fault,
            self.lbl_st_vbus,
            self.lbl_st_temp,
            self.lbl_st_spd,
            self.lbl_st_iq,
            self.lbl_st_telem,
            self.btn_st_trust,
        ):
            row2.addWidget(w)

        row2.addStretch(1)
        self.btn_estop = QPushButton("⛔ 急停 (Space)")
        self.btn_estop.setMinimumHeight(27)
        self.btn_estop.setStyleSheet(
            "QPushButton { background-color:#B91C1C; color:#FFFFFF; font-weight:700; border:1px solid #F87171; border-radius:5px; padding:3px 12px; }"
            "QPushButton:hover { background-color:#DC2626; }"
            "QPushButton:pressed { background-color:#7F1D1D; }"
        )
        self.btn_estop.clicked.connect(self.sig_estop_clicked.emit)
        row2.addWidget(self.btn_estop)
        self._cmd_core_status_widgets = (
            self.lbl_st_state,
            self.lbl_st_fault,
            self.lbl_st_vbus,
            self.lbl_st_spd,
            self.btn_estop,
        )
        clay.addWidget(self._status_row_widget)
        self._sync_connect_controls()

    def _sync_connect_controls(self) -> None:
        """统一维护顶栏连接类与断开类按钮互斥显隐及探测/握手期防并发锁定。"""
        cmd_conn = self.modbus.is_connected()
        data_conn = self.telem.is_connected()
        log_conn = self.log_ser.is_connected()
        any_connected = cmd_conn or data_conn or log_conn
        any_connecting = self._cmd_connecting or self._data_connecting or self._log_connecting

        # 全局右侧槽位严格互斥：未连显示「自动连接」，已连显示「全部断开」
        if self._discover_busy:
            self.btn_conn_all.setText("探测中...")
            self.btn_conn_all.setEnabled(False)
            self.btn_conn_all.setVisible(True)
            self.btn_disc_all.setVisible(False)
        elif any_connected:
            self.btn_conn_all.setText("自动连接")
            self.btn_conn_all.setEnabled(False)
            self.btn_conn_all.setVisible(False)
            self.btn_disc_all.setVisible(True)
            self.btn_disc_all.setEnabled(not any_connecting)
        else:
            self.btn_conn_all.setText("自动连接")
            self.btn_conn_all.setEnabled(not any_connecting)
            self.btn_conn_all.setVisible(True)
            self.btn_disc_all.setVisible(False)

        # 单通道控件在自动探测或自身握手中临时锁定，杜绝手动与自动并发抢占串口
        cmd_free = (not self._discover_busy) and (not self._cmd_connecting)
        self.btn_mb_conn.setEnabled(cmd_free)
        self.cb_mb_port.setEnabled(cmd_free and (not cmd_conn))
        self.cb_mb_baud.setEnabled(cmd_free and (not cmd_conn))
        self.sp_mb_id.setEnabled(cmd_free and (not cmd_conn))

        data_free = (not self._discover_busy) and (not self._data_connecting)
        self.btn_usb_conn.setEnabled(data_free)
        self.cb_usb_port.setEnabled(data_free and (not data_conn))

        log_free = (not self._discover_busy) and (not self._log_connecting)
        self.btn_dbg_conn.setEnabled(log_free)
        self.cb_dbg_port.setEnabled(log_free and (not log_conn))
        self.cb_dbg_baud.setEnabled(log_free and (not log_conn))

    # =========================================================================
    # 状态胶囊与通道显隐（全部由 SessionCapabilities 统一投影，样式采用 state-key 缓存）
    # =========================================================================
    def apply_capabilities(self, caps: Any) -> None:
        """按统一 SessionCapabilities 投影顶栏通道入口与实时状态胶囊的显隐。"""
        ui = caps.ui
        self._chan_data_box.setVisible(ui.show_data_channel)
        self._chan_log_box.setVisible(ui.show_log_channel)
        for w in self._cmd_core_status_widgets:
            w.setVisible(ui.show_pill_cmd_core)
        self.lbl_st_iq.setVisible(ui.show_pill_iq)
        self.lbl_st_temp.setVisible(ui.show_pill_temp)
        self.lbl_st_telem.setVisible(ui.show_pill_telem)
        self._trust_header = getattr(caps, "trust_header", None)
        self._refresh_trust_pill()
        self._status_row_widget.setVisible(ui.show_status_row)
        self._sync_connect_controls()

    def _on_trust_badge_clicked(self) -> None:
        th = self._trust_header
        target = getattr(th, "target_tab", "bench") if th is not None else "bench"
        self.sig_trust_badge_clicked.emit(str(target))

    def _refresh_trust_pill(self, t: ThemeTokens | None = None) -> None:
        th_tok = current_theme() if t is None else t
        hdr = self._trust_header
        if hdr is None or not getattr(hdr, "visible", False):
            self.btn_st_trust.setVisible(False)
            return
        self.btn_st_trust.setVisible(True)
        self.btn_st_trust.setText(str(hdr.badge_text))
        self.btn_st_trust.setToolTip(str(hdr.tooltip))
        kind = str(getattr(hdr, "badge_kind", "info"))
        if kind == "ok":
            bg, fg, bdr = th_tok.ok_bg, th_tok.ok_fg, th_tok.ok_border
        elif kind == "warn":
            bg, fg, bdr = th_tok.warn_bg, th_tok.warn_fg, th_tok.warn_border
        elif kind == "err":
            bg, fg, bdr = th_tok.err_bg, th_tok.err_fg, th_tok.err_border
        else:
            bg, fg, bdr = th_tok.info_bg, th_tok.info_fg, th_tok.info_border
        set_style_cached(
            self.btn_st_trust,
            (th_tok.mode, kind),
            f"QPushButton {{ background-color:{bg}; color:{fg}; border:1px solid {bdr}; "
            f"border-radius:4px; padding:1px 8px; font-size:11px; font-weight:700; }}"
            f"QPushButton:hover {{ border-color:{th_tok.border_strong}; }}",
        )

    def refresh_identity_header(
        self,
        ident: bc.SysIdentity | None,
        profile: op.OdProfile | None,
    ) -> None:
        self._board_identity = ident
        self._board_profile = profile
        if ident is None:
            self.setTitle("通信连接")
            self.setToolTip(self._default_tip)
            return
        self.setTitle(
            f"通信连接  ·  {ident.board_tag_str} | App {ident.fw_ver_str} · Core {ident.core_ver_str} · Proto {ident.proto_ver_str}"
        )
        s_name = mt.SENSOR_TYPE_NAMES.get(ident.sensor_type, str(ident.sensor_type))
        prof_s = (
            f"{profile.source_path.name if profile.source_path else '已载入'} ({len(profile.objects)} 项)"
            if profile is not None
            else "未载入描述文件"
        )
        self.setToolTip(
            f"当前板卡: {ident.board_tag_str} (UID32={ident.uid32_hex})\n"
            f"应用固件 (0xFE06): {ident.fw_ver_str} | 电机内核 (0xFE24): {ident.core_ver_str} | 通信协议 (0xFE02): {ident.proto_ver_str}\n"
            f"规格: {ident.foc_freq_hz // 1000} kHz · {ident.pole_pairs}pp · {s_name} · 0xFE22={ident.od_schema_hash_hex} ({prof_s})\n\n"
            f"{self._default_tip}"
        )

    def apply_theme(self, t: ThemeTokens) -> None:
        self.refresh_status_pills_style(t)

    def refresh_status_pills_style(self, t: ThemeTokens | None = None) -> None:
        th = current_theme() if t is None else t
        neutral = self._pill_style(th.pill_neutral_bg, th.pill_neutral_fg, th.pill_neutral_border)
        for w in (self.lbl_st_vbus, self.lbl_st_temp, self.lbl_st_spd, self.lbl_st_iq):
            set_style_cached(w, (th.mode, "neutral"), neutral)

        if self._last_state is None:
            set_style_cached(self.lbl_st_state, (th.mode, "neutral"), neutral)
            set_style_cached(self.lbl_st_fault, (th.mode, "neutral"), neutral)
        else:
            if self._last_state == 5:
                st_key, bg, fg = "run", th.pill_state_run_bg, th.pill_state_run_fg
            elif self._last_state == 7:
                st_key, bg, fg = "fault", th.pill_state_fault_bg, th.pill_state_fault_fg
            else:
                st_key, bg, fg = "idle", th.pill_state_idle_bg, th.pill_state_idle_fg
            set_style_cached(
                self.lbl_st_state,
                (th.mode, st_key),
                self._pill_style(bg, fg, th.border_strong, bold=True),
            )
            if (self._last_fault or 0) != 0:
                set_style_cached(
                    self.lbl_st_fault,
                    (th.mode, "fault"),
                    self._pill_style(th.pill_state_fault_bg, th.pill_state_fault_fg, th.err_border, bold=True),
                )
            else:
                set_style_cached(self.lbl_st_fault, (th.mode, "neutral"), neutral)
        self.refresh_telem_pill(th)
        self._refresh_trust_pill(th)

    def set_telem_dormant(self, dormant: bool, group_id: int = 0) -> None:
        """设置顶部遥测胶囊的页外休眠提示态，并立即刷新展示。"""
        self._telem_dormant = bool(dormant)
        self._telem_dormant_gid = int(group_id) if dormant else 0
        self.refresh_telem_pill()

    def refresh_telem_pill(self, t: ThemeTokens | None = None) -> None:
        th = current_theme() if t is None else t
        st = self.telem.get_stats()
        if st.connected:
            if st.protocol == "off":
                self._telem_prev_drops = 0
                self._telem_prev_crc = 0
                self._telem_warn_until = 0.0
                if self._telem_dormant:
                    gname = tp.describe_telem_group(self._telem_dormant_gid, profile=self._board_profile)
                    self.lbl_st_telem.setText("Telem: 页外休眠")
                    self.lbl_st_telem.setToolTip(
                        f"当前不在「实时监控」页，已向板卡临时关波 (0x0106=0) 以释放总线带宽；\n"
                        f"切回「实时监控」页将自动恢复遥测组 {self._telem_dormant_gid} ({gname})。"
                    )
                else:
                    self.lbl_st_telem.setText("Telem: 已关闭")
                    self.lbl_st_telem.setToolTip("DATA 通道已连接，板卡当前遥测组为 0:OFF")
                set_style_cached(
                    self.lbl_st_telem,
                    (th.mode, "off"),
                    self._pill_style(th.pill_telem_off_bg, th.pill_telem_off_fg, th.border_strong),
                )
            else:
                now = time.monotonic()
                if st.seq_drops < self._telem_prev_drops or st.bad_crc < self._telem_prev_crc:
                    # 清屏 / 切遥测组 / 重发 ↻ 清零计数时同步清除告警窗
                    self._telem_warn_until = 0.0
                else:
                    drop_inc = st.seq_drops > self._telem_prev_drops
                    crc_inc = st.bad_crc > self._telem_prev_crc
                    if drop_inc or crc_inc:
                        self._telem_warn_until = now + 2.0
                        if drop_inc and crc_inc:
                            self._telem_warn_kind = "丢帧/CRC"
                        elif crc_inc:
                            self._telem_warn_kind = "CRC错"
                        else:
                            self._telem_warn_kind = "丢帧"
                self._telem_prev_drops = st.seq_drops
                self._telem_prev_crc = st.bad_crc

                self.lbl_st_telem.setToolTip(
                    f"遥测协议: {st.schema_code} · 实时速率: {st.eff_hz:.0f} Hz\n"
                    f"本会话累计: 有效帧 {st.total_frames} · 丢帧 {st.seq_drops} · CRC错 {st.bad_crc} · 重同步 {st.resync_bytes} B\n"
                    "顶栏仅在最近 2 秒内正在发生丢帧/CRC错时短暂提示，恢复无损后自动回绿；\n"
                    "自动化实验结果表与录波报告仍严格记录本次录波区间内的真实丢帧数。"
                )

                if now < self._telem_warn_until:
                    self.lbl_st_telem.setText(f"Telem: {st.eff_hz:.0f} Hz · {self._telem_warn_kind}")
                    set_style_cached(
                        self.lbl_st_telem,
                        (th.mode, "warn"),
                        self._pill_style(th.pill_telem_warn_bg, th.pill_telem_warn_fg, th.border_strong),
                    )
                else:
                    self.lbl_st_telem.setText(f"Telem: {st.eff_hz:.0f} Hz")
                    set_style_cached(
                        self.lbl_st_telem,
                        (th.mode, "ok"),
                        self._pill_style(th.pill_telem_ok_bg, th.pill_telem_ok_fg, th.border_strong),
                    )
        else:
            self._telem_prev_drops = 0
            self._telem_prev_crc = 0
            self._telem_warn_until = 0.0
            self.lbl_st_telem.setText("Telem: 离线")
            self.lbl_st_telem.setToolTip("DATA 高频遥测通道未连接")
            set_style_cached(
                self.lbl_st_telem,
                (th.mode, "offline"),
                self._pill_style(th.pill_neutral_bg, th.pill_neutral_fg, th.pill_neutral_border),
            )

    def update_live_sample(self, sample: bc.Zone0Sample) -> None:
        self._last_state = sample.state
        self._last_fault = sample.fault
        st_name = tp.MAIN_STATE_NAMES.get(sample.state, str(sample.state))
        self.lbl_st_state.setText(f"STATE: {st_name}")
        self.lbl_st_fault.setText(f"FAULT: 0x{sample.fault:X}")
        if sample.fault != 0:
            tip = f"故障位详情: {mt.decode_fault_bits(sample.fault)}"
            if sample.fault_snap is not None and sample.fault_snap.valid:
                tip += f"\n首因黑匣子 (0xFE30): {mt.format_fault_snapshot(sample.fault_snap)}"
            self.lbl_st_fault.setToolTip(tip)
        else:
            self.lbl_st_fault.setToolTip("无锁存故障")
        self.lbl_st_vbus.setText(f"Vbus: {sample.vbus_pu:.3f} PU")
        self.lbl_st_temp.setText(f"Temp: {sample.temp_c:.1f}°C")
        self.lbl_st_spd.setText(f"Spd: {sample.spd_pu:+.4f} PU")
        self.lbl_st_iq.setText(f"Iq: {sample.iq_pu:+.4f} PU")
        self.refresh_status_pills_style(current_theme())

    def reset_offline_pills(self) -> None:
        self._last_state = None
        self._last_fault = None
        self._board_identity = None
        self.refresh_identity_header(None, None)
        self.lbl_st_state.setText("STATE: —")
        self.lbl_st_fault.setText("FAULT: —")
        self.lbl_st_fault.setToolTip("")
        self.lbl_st_vbus.setText("Vbus: —")
        self.lbl_st_temp.setText("Temp: —")
        self.lbl_st_spd.setText("Spd: —")
        self.lbl_st_iq.setText("Iq: —")
        self.refresh_status_pills_style(current_theme())

    # =========================================================================
    # 串口归属查询与智能零 lsof 风暴热插拔扫描
    # =========================================================================
    def active_port_owner(self, dev: str, exclude: str = "") -> str | None:
        if exclude != "modbus" and self.modbus.is_connected() and self.modbus.device == dev:
            return "CMD"
        if exclude != "usb" and self.telem.is_connected() and self.telem.device == dev:
            return "DATA"
        if exclude != "debug" and self.log_ser.is_connected() and self.log_ser.device == dev:
            return "LOG"
        if exclude != "generic" and self._extra_owner_lookup is not None:
            return self._extra_owner_lookup(dev)
        return None

    def trigger_port_scan(self, *, force_busy_probe: bool = False) -> None:
        """热插拔串口扫描：周期枚举默认 probe_busy=False (0.5 ms 零 lsof)，仅设备集合变化时探测一次占用。"""
        if self._pool_closed:
            return
        if self._scan_busy:
            self._scan_pending = True
            self._scan_pending_force_busy = self._scan_pending_force_busy or bool(force_busy_probe)
            return
        self._scan_busy = True
        self._scan_pending = False
        self._scan_pending_force_busy = False
        scan_epoch = self._port_scan_epoch
        prev_devs = self._last_raw_devs
        cached_busy = dict(self._cached_busy_by)

        def _worker() -> None:
            try:
                # 第 1 步：纯系统串口枚举（无 lsof 子进程，耗时 ~0.5 ms）
                raw_free, _ = list_serial_ports(include_non_usb=False, probe_busy=False)
                cur_devs = frozenset(p.device for p in raw_free)

                # 第 2 步：仅在 USB 设备集合发生变化或显式强制探测、且存在至少 1 个串口时调用一次占用探测
                if (cur_devs != prev_devs or force_busy_probe) and cur_devs and (os.name != "nt"):
                    free_p, busy_p = list_serial_ports(include_non_usb=False, probe_busy=True)
                    self._last_raw_devs = cur_devs
                    self._cached_busy_by = {p.device: (p.busy_by or "busy") for p in busy_p}
                else:
                    self._last_raw_devs = cur_devs
                    if not cur_devs:
                        self._cached_busy_by = {}
                    free_p = []
                    busy_p = []
                    for p in raw_free:
                        b_by = cached_busy.get(p.device, "")
                        if b_by:
                            p.busy_by = b_by
                            busy_p.append(p)
                        else:
                            free_p.append(p)
                rtt_eps = tr.list_active_rtt_endpoints()
                if rtt_eps:
                    free_p = list(free_p) + list(rtt_eps)
                try:
                    self._sig_ports_scanned.emit(scan_epoch, free_p, busy_p)
                except RuntimeError:
                    pass
            except Exception:
                pass
            finally:
                self._scan_busy = False

        if not self.submit_bg(_worker):
            self._scan_busy = False

    def _schedule_pending_scan_if_needed(self) -> None:
        if self._scan_pending and not self._pool_closed:
            fb = self._scan_pending_force_busy
            self._scan_pending = False
            self._scan_pending_force_busy = False
            QTimer.singleShot(0, lambda f=fb: self.trigger_port_scan(force_busy_probe=f))

    def _apply_scanned_ports(self, epoch: int, free_ports: list[Any], busy_ports: list[Any]) -> None:
        if epoch != self._port_scan_epoch:
            # 丢弃建链/断链之前发出的过期快照，防止 USB-CDC 软复位瞬间旧快照误杀刚回连的通道
            self._schedule_pending_scan_if_needed()
            return
        all_ports = [(p, False) for p in free_ports] + [(p, True) for p in busy_ports]
        present_devs = {p.device for p, _ in all_ports}
        bench_running = bool(self._is_bench_running_fn()) if self._is_bench_running_fn is not None else False

        # 检测已连接端口是否被热拔出或发生 I/O 断连
        if (
            (not self._cmd_connecting)
            and (not bench_running)
            and self.btn_mb_conn.isChecked()
            and ((not self.modbus.is_connected()) or (self.modbus.device not in present_devs))
        ):
            self.force_disconnect_modbus("检测到 CMD (Modbus) 串口断开或拔出")
        if (
            (not self._data_connecting)
            and self.btn_usb_conn.isChecked()
            and ((not self.telem.is_connected()) or (self.telem.device not in present_devs))
        ):
            self.force_disconnect_usb("检测到 DATA (USB遥测) 串口断开或拔出")
        if (
            (not self._log_connecting)
            and self.btn_dbg_conn.isChecked()
            and ((not self.log_ser.is_connected()) or (self.log_ser.device not in present_devs))
        ):
            self.force_disconnect_debug("检测到 LOG (Debug) 串口断开或拔出")

        sig = tuple((p.device, p.busy_by or "", busy, self.active_port_owner(p.device) or "") for p, busy in all_ports)
        if sig == self._last_port_sig:
            self._schedule_pending_scan_if_needed()
            return
        self._last_port_sig = sig
        self.sig_ports_updated.emit(all_ports)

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
                owner = self.active_port_owner(p.device)
                if owner:
                    tag = f" [已连:{owner}]"
                elif busy:
                    tag = f" [占用:{p.busy_by}]"
                else:
                    tag = ""
                cb.addItem(f"{tr.endpoint_short_name(p.device)} — {p.label_detail()}{tag}", p.device)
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

        _restore_or_hint(self.cb_mb_port, prev_mb, ("rtt-ch0", "ch340", "usbserial", "cp210", "ftdi"), self.modbus.is_connected())
        _restore_or_hint(self.cb_usb_port, prev_usb, ("rtt-ch1", "pmsm", "vcp", "0483:5710", "stm32", "ch32"), self.telem.is_connected())
        _restore_or_hint(self.cb_dbg_port, prev_dbg, ("rtt-ch2", "seekfree", "wireless", "daplink"), self.log_ser.is_connected())
        self._sync_baud_visibility()
        self._schedule_pending_scan_if_needed()

    def _sync_baud_visibility(self) -> None:
        """选中或已连接 SWD RTT 端点时自动隐藏无意义的串口波特率下拉框，切回物理串口自动恢复。"""
        cmd_dev = self.modbus.device if self.modbus.is_connected() else str(self.cb_mb_port.currentData() or "")
        log_dev = self.log_ser.device if self.log_ser.is_connected() else str(self.cb_dbg_port.currentData() or "")
        self.cb_mb_baud.setVisible(not tr.is_rtt_endpoint(cmd_dev))
        self.cb_dbg_baud.setVisible(not tr.is_rtt_endpoint(log_dev))

    # =========================================================================
    # 三通道手动连接 / 强制断开 / 自动发现配对
    # =========================================================================
    def force_disconnect_modbus(self, reason: str) -> None:
        self._port_scan_epoch += 1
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
        self._release_rtt_if_unused()
        self._sync_baud_visibility()
        self._sync_connect_controls()
        self._last_port_sig = ()
        self.sig_cmd_disconnected.emit()
        self.sig_links_changed.emit()
        self.sig_status_msg.emit(f"⚠ {reason}")
        self.trigger_port_scan()

    def force_disconnect_usb(self, reason: str) -> None:
        was_active = self.telem.is_connected() or self.btn_usb_conn.isChecked()
        self._port_scan_epoch += 1
        self._data_connecting = False
        self._data_chan_info = None
        self.telem.disconnect()
        self.btn_usb_conn.blockSignals(True)
        self.btn_usb_conn.setChecked(False)
        self.btn_usb_conn.setText("连接")
        self.btn_usb_conn.setEnabled(True)
        self.btn_usb_conn.blockSignals(False)
        self.cb_usb_port.setEnabled(True)
        self._release_rtt_if_unused()
        self._sync_connect_controls()
        self._last_port_sig = ()
        if was_active:
            self.sig_data_disconnected.emit(False)
        self.sig_links_changed.emit()
        self.sig_status_msg.emit(f"⚠ {reason}")
        self.trigger_port_scan()

    def force_disconnect_debug(self, reason: str) -> None:
        self._port_scan_epoch += 1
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
        self._release_rtt_if_unused()
        self._sync_baud_visibility()
        self._sync_connect_controls()
        self._last_port_sig = ()
        self.sig_links_changed.emit()
        self.sig_status_msg.emit(f"⚠ {reason}")
        self.trigger_port_scan()

    def _on_toggle_modbus(self, checked: bool) -> None:
        if checked:
            dev = self.cb_mb_port.currentData()
            baud = int(self.cb_mb_baud.currentData() or 115200)
            slave_id = int(self.sp_mb_id.value())
            if not dev:
                self.btn_mb_conn.setChecked(False)
                return
            owner = self.active_port_owner(dev, exclude="modbus")
            if owner:
                self.btn_mb_conn.setChecked(False)
                QMessageBox.warning(self, "串口冲突", f"{dev} 已被本软件的 [{owner}] 占用。")
                return

            self._cmd_connecting = True
            self.btn_mb_conn.setText("握手中...")
            self._sync_connect_controls()
            self.sig_status_msg.emit(f"⏳ CMD (Modbus) 正在握手 {dev} @ {baud} (ID={slave_id})...")

            def _hs_worker() -> None:
                try:
                    ok, msg = self.modbus.connect(dev, baud, slave_id)
                    if not ok:
                        self._sig_cmd_hs_done.emit(False, msg, None)
                        return
                    ok_id, ident, err_id = self.modbus.read_sys_identity()
                    if not ok_id or ident is None:
                        self.modbus.disconnect()
                        self._sig_cmd_hs_done.emit(
                            False,
                            f"CMD 协议握手失败 (0xFE00): {err_id}\n\n"
                            f"请核对：\n• 串口是否接至板卡 Modbus 口 ({dev})\n"
                            f"• 波特率 ({baud}) 与从机号 (ID={slave_id}) 是否匹配\n"
                            "• 若需直连非 SDK 通用串口，请切至「串口终端」页。",
                            None,
                        )
                        return
                    self._sig_cmd_hs_done.emit(True, dev, ident)
                except Exception as exc:
                    self.modbus.disconnect()
                    self._sig_cmd_hs_done.emit(False, f"CMD 握手异常: {exc}", None)

            threading.Thread(target=_hs_worker, name="wb-cmd-hs", daemon=True).start()
        else:
            self.cancel_post_reboot_reconnect()
            self._port_scan_epoch += 1
            self._cmd_connecting = False
            self.modbus.disconnect()
            self.btn_mb_conn.setText("连接")
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self._last_port_sig = ()
            self.sig_cmd_disconnected.emit()
            self.sig_links_changed.emit()
            self.sig_status_msg.emit("CMD (Modbus) 已断开")
            self.trigger_port_scan()

    def _on_cmd_handshake_done(self, ok: bool, msg_or_dev: str, ident: Any) -> None:
        self._cmd_connecting = False
        if not ok or not isinstance(ident, bc.SysIdentity):
            self.btn_mb_conn.blockSignals(True)
            self.btn_mb_conn.setChecked(False)
            self.btn_mb_conn.setText("连接")
            self.btn_mb_conn.blockSignals(False)
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self.sig_links_changed.emit()
            self.sig_status_msg.emit("✖ CMD (Modbus) 握手失败，已拒绝连接")
            QMessageBox.warning(self, "CMD (Modbus) 握手失败", msg_or_dev)
            return

        self._board_identity = ident
        self.btn_mb_conn.setText("断开")
        self._sync_connect_controls()

        # 跨通道 UID32 一致性核验
        mismatches: list[str] = []
        if self._data_chan_info is not None and ident.uid32 != 0 and self._data_chan_info.uid32 != ident.uid32:
            mismatches.append(f"DATA ({self._data_chan_info.board_tag} UID={self._data_chan_info.uid32_hex})")
            self.force_disconnect_usb("DATA 通道 UID32 与 CMD 板卡不匹配，已自动断开")
        if self._log_chan_info is not None and ident.uid32 != 0 and self._log_chan_info.uid32 != ident.uid32:
            mismatches.append(f"LOG ({self._log_chan_info.board_tag} UID={self._log_chan_info.uid32_hex})")
            self.force_disconnect_debug("LOG 通道 UID32 与 CMD 板卡不匹配，已自动断开")

        self._port_scan_epoch += 1
        self._last_port_sig = ()
        self.sig_cmd_connected.emit(ident)
        self.sig_links_changed.emit()
        if mismatches:
            QMessageBox.warning(
                self,
                "跨通道板卡 UID 不一致",
                f"当前 CMD 板卡为 {ident.board_tag_str} (UID={ident.uid32_hex})，以下已连通道归属不同板卡并已自动断开：\n• "
                + "\n• ".join(mismatches),
            )

    def _open_verified_data_channel(self, dev: str, ch_info: tp.ChanIdInfo) -> tuple[bool, str]:
        if self._board_identity is not None and self._board_identity.uid32 != 0 and ch_info.uid32 != self._board_identity.uid32:
            return (
                False,
                f"UID32 不匹配：该 DATA 口属于 {ch_info.board_tag} (UID={ch_info.uid32_hex})，"
                f"与当前 CMD 板卡 ({self._board_identity.board_tag_str} UID={self._board_identity.uid32_hex}) 不是同一块板卡。",
            )
        if self._scope_stream_cfg_fn is not None:
            proto, gid, div = self._scope_stream_cfg_fn()
        else:
            proto, gid, div = "off", 0, 1
        if gid == 0:
            self.telem.configure_stream(protocol="off", schema_id=0, div=div, clear_ring=True)
        elif gid > 0:
            self.telem.configure_stream(schema_id=gid, div=div, clear_ring=True)
        else:
            self.telem.configure_stream(protocol=proto, schema_id=0, div=div, clear_ring=True)
        ok, msg = self.telem.connect(dev, 115200)
        if not ok:
            return False, msg
        self._port_scan_epoch += 1
        self._data_chan_info = ch_info
        self.btn_usb_conn.blockSignals(True)
        self.btn_usb_conn.setChecked(True)
        self.btn_usb_conn.setText("断开")
        self.btn_usb_conn.blockSignals(False)
        self._sync_connect_controls()
        self._last_port_sig = ()
        self.sig_data_connected.emit()
        self.sig_links_changed.emit()
        self.sig_status_msg.emit(f"✓ DATA 握手通过: {ch_info.board_tag} {ch_info.fw_ver_str} (UID={ch_info.uid32_hex})")
        self.trigger_port_scan()
        return True, ""

    @staticmethod
    def _select_port_in_combo(
        cb: QComboBox,
        dev: str,
        *,
        label_detail: str = "",
        owner: str = "",
    ) -> None:
        """按正常通道格式选中或补录串口条目（严禁写入「自动回连/自动发现」等特殊后缀）。"""
        short = tr.endpoint_short_name(dev)
        base = f"{short} — {label_detail}" if label_detail else short
        txt = f"{base} [已连:{owner}]" if owner else base
        idx = cb.findData(dev)
        cb.blockSignals(True)
        if idx < 0:
            cb.addItem(txt, dev)
            idx = cb.findData(dev)
        elif label_detail:
            cb.setItemText(idx, txt)
        if idx >= 0:
            cb.setCurrentIndex(idx)
        cb.blockSignals(False)

    def cancel_post_reboot_reconnect(self) -> None:
        """中止软复位后的全通道后台补连任务。"""
        self._reconn_cancel.set()

    def start_post_reboot_reconnect(
        self,
        *,
        target_uid32: int,
        want_cmd: bool = True,
        want_data: bool = True,
        want_log: bool = True,
    ) -> None:
        """软复位后统一巡检 CMD / DATA / LOG：将当前固件支持且未连接的同板通道在后台静默补连。"""
        need_cmd = want_cmd and (not self.modbus.is_connected()) and (not self._cmd_connecting)
        need_data = want_data and (not self.telem.is_connected()) and (not self._data_connecting)
        need_log = want_log and (not self.log_ser.is_connected()) and (not self._log_connecting)
        if not (need_cmd or need_data or need_log):
            return
        if self._reconn_running or self._discover_busy or self._pool_closed:
            return

        self._reconn_running = True
        self._reconn_cancel.clear()
        cur_baud = int(self.cb_mb_baud.currentData() or 115200)
        log_baud = int(self.cb_dbg_baud.currentData() or 115200)
        slave_id = int(self.sp_mb_id.value())
        cmd_bauds = tuple(dict.fromkeys((cur_baud, 115200, 38400)))

        def _reconn_worker() -> None:
            try:
                deadline = time.monotonic() + 2.6
                prev_raw_devs: frozenset[str] = frozenset()
                probed_skip: set[str] = set()
                while time.monotonic() < deadline and not self._reconn_cancel.is_set():
                    cur_need_cmd = want_cmd and (not self.modbus.is_connected()) and (not self._cmd_connecting)
                    cur_need_data = want_data and (not self.telem.is_connected()) and (not self._data_connecting)
                    cur_need_log = want_log and (not self.log_ser.is_connected()) and (not self._log_connecting)
                    if not (cur_need_cmd or cur_need_data or cur_need_log):
                        break

                    try:
                        raw_ports, _ = list_serial_ports(include_non_usb=False, probe_busy=False)
                    except Exception:
                        raw_ports = []
                    cur_raw_devs = frozenset(p.device for p in raw_ports)
                    # 若有串口先消失再重新枚举出现，将其移出跳过集合以便重新握手
                    probed_skip &= cur_raw_devs

                    if cur_raw_devs and (cur_raw_devs != prev_raw_devs) and (os.name != "nt"):
                        try:
                            free_ports, _ = list_serial_ports(include_non_usb=False, probe_busy=True)
                        except Exception:
                            free_ports = raw_ports
                        prev_raw_devs = cur_raw_devs
                    else:
                        free_ports = raw_ports

                    probed_any = False
                    for p in free_ports:
                        if self._reconn_cancel.is_set():
                            break
                        if self.active_port_owner(p.device) is not None:
                            continue
                        if p.device in probed_skip:
                            continue
                        probed_any = True

                        if cur_need_cmd:
                            res = bc.probe_single_port(
                                p,
                                cmd_baudrates=cmd_bauds,
                                log_baudrate=log_baud,
                                slave_id=slave_id,
                                timeout_s=0.24,
                            )
                            hit_ok = (
                                res.role in ("CMD", "DATA", "LOG")
                                and (target_uid32 == 0 or res.uid32 == target_uid32)
                            )
                            if hit_ok:
                                if (
                                    (res.role == "CMD" and cur_need_cmd)
                                    or (res.role == "DATA" and cur_need_data and res.chan_info is not None)
                                    or (res.role == "LOG" and cur_need_log and res.chan_info is not None)
                                ):
                                    try:
                                        self._sig_reconn_hit.emit(p, res.role, res)
                                    except RuntimeError:
                                        return
                                    time.sleep(0.06)
                                    continue
                            probed_skip.add(p.device)
                        else:
                            ok_ch, ch_info, _err = bc.probe_chan_id_port(
                                p.device,
                                baudrate=log_baud,
                                timeout_s=0.25,
                            )
                            if ok_ch and ch_info is not None and (target_uid32 == 0 or ch_info.uid32 == target_uid32):
                                role = ch_info.role_name
                                if (role == "DATA" and cur_need_data) or (role == "LOG" and cur_need_log):
                                    try:
                                        self._sig_reconn_hit.emit(p, role, ch_info)
                                    except RuntimeError:
                                        return
                                    time.sleep(0.06)
                                    continue
                            probed_skip.add(p.device)

                    if not probed_any:
                        time.sleep(0.15)
            finally:
                self._reconn_running = False

        threading.Thread(target=_reconn_worker, name="wb-post-reboot-reconn", daemon=True).start()

    def _on_post_reboot_reconn_hit(self, port_info: Any, role: str, payload: Any) -> None:
        if self._reconn_cancel.is_set():
            return
        dev = str(getattr(port_info, "device", "") or "")
        label = port_info.label_detail() if hasattr(port_info, "label_detail") else ""
        if not dev:
            return

        if role == "CMD" and isinstance(payload, bc.PortProbeResult) and not self.modbus.is_connected() and not self._cmd_connecting:
            self._select_port_in_combo(self.cb_mb_port, dev, label_detail=label)
            b_idx = self.cb_mb_baud.findData(payload.baudrate)
            if b_idx >= 0:
                self.cb_mb_baud.setCurrentIndex(b_idx)
            self.btn_mb_conn.blockSignals(True)
            self.btn_mb_conn.setChecked(True)
            self.btn_mb_conn.blockSignals(False)
            self._on_toggle_modbus(True)
        elif role == "DATA" and not self.telem.is_connected() and not self._data_connecting:
            ch_info = payload.chan_info if isinstance(payload, bc.PortProbeResult) else payload
            if isinstance(ch_info, tp.ChanIdInfo):
                self._select_port_in_combo(self.cb_usb_port, dev, label_detail=label, owner="DATA")
                ok_d, _ = self._open_verified_data_channel(dev, ch_info)
                if ok_d:
                    self._sync_baud_visibility()
        elif role == "LOG" and not self.log_ser.is_connected() and not self._log_connecting:
            ch_info = payload.chan_info if isinstance(payload, bc.PortProbeResult) else payload
            if isinstance(ch_info, tp.ChanIdInfo):
                self._select_port_in_combo(self.cb_dbg_port, dev, label_detail=label, owner="LOG")
                log_baud = int(self.cb_dbg_baud.currentData() or 115200)
                ok_l, _ = self._open_verified_log_channel(dev, log_baud, ch_info)
                if ok_l:
                    self._sync_baud_visibility()

    def _on_toggle_usb(self, checked: bool) -> None:
        if checked:
            dev = self.cb_usb_port.currentData()
            if not dev:
                self.btn_usb_conn.setChecked(False)
                return
            owner = self.active_port_owner(dev, exclude="usb")
            if owner:
                self.btn_usb_conn.setChecked(False)
                QMessageBox.warning(self, "串口冲突", f"{dev} 已被本软件的 [{owner}] 占用。")
                return
            self._data_connecting = True
            self.btn_usb_conn.setText("握手中...")
            self._sync_connect_controls()
            self.sig_status_msg.emit(f"⏳ DATA (遥测) 正在握手 {dev}...")

            def _hs_data() -> None:
                try:
                    ok_p, info, err_p = bc.probe_chan_id_port(
                        dev,
                        baudrate=115200,
                        timeout_s=0.32,
                        expected_role=tp.CHAN_ROLE_DATA,
                    )
                    self._sig_data_hs_done.emit(ok_p, err_p, dev, info)
                except Exception as exc:
                    self._sig_data_hs_done.emit(False, f"DATA 握手异常: {exc}", dev, None)

            threading.Thread(target=_hs_data, name="wb-data-hs", daemon=True).start()
        else:
            self.cancel_post_reboot_reconnect()
            self._port_scan_epoch += 1
            self._data_connecting = False
            self._data_chan_info = None
            self.telem.disconnect()
            self.btn_usb_conn.setText("连接")
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self._last_port_sig = ()
            self.sig_data_disconnected.emit(False)
            self.sig_links_changed.emit()
            self.sig_status_msg.emit("DATA (遥测) 已断开（已同步关闭板卡遥测输出）")
            self.trigger_port_scan()

    def _on_data_handshake_done(self, ok: bool, err: str, dev: str, ch_info: Any) -> None:
        self._data_connecting = False
        if not ok or not isinstance(ch_info, tp.ChanIdInfo):
            self.btn_usb_conn.blockSignals(True)
            self.btn_usb_conn.setChecked(False)
            self.btn_usb_conn.setText("连接")
            self.btn_usb_conn.blockSignals(False)
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self.sig_links_changed.emit()
            self.sig_status_msg.emit("✖ DATA 握手失败，已拒绝连接")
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
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self.sig_links_changed.emit()
            QMessageBox.warning(self, "DATA (遥测) 连接失败", open_err)

    def _open_verified_log_channel(self, dev: str, baud: int, ch_info: tp.ChanIdInfo) -> tuple[bool, str]:
        if self._board_identity is not None and self._board_identity.uid32 != 0 and ch_info.uid32 != self._board_identity.uid32:
            return (
                False,
                f"UID32 不匹配：该 LOG 口属于 {ch_info.board_tag} (UID={ch_info.uid32_hex})，"
                f"与当前 CMD 板卡 ({self._board_identity.board_tag_str} UID={self._board_identity.uid32_hex}) 不是同一块板卡。",
            )
        ok, msg = self.log_ser.connect(dev, baud)
        if not ok:
            return False, msg
        self._port_scan_epoch += 1
        self._log_chan_info = ch_info
        self.btn_dbg_conn.blockSignals(True)
        self.btn_dbg_conn.setChecked(True)
        self.btn_dbg_conn.setText("断开")
        self.btn_dbg_conn.blockSignals(False)
        self._sync_connect_controls()
        self._last_port_sig = ()
        self.sig_links_changed.emit()
        self.sig_status_msg.emit(f"✓ LOG 握手通过: {ch_info.board_tag} {ch_info.fw_ver_str} (UID={ch_info.uid32_hex}) @ {baud}")
        self.trigger_port_scan()
        return True, ""

    def _on_toggle_debug(self, checked: bool) -> None:
        if checked:
            dev = self.cb_dbg_port.currentData()
            baud = int(self.cb_dbg_baud.currentData() or 115200)
            if not dev:
                self.btn_dbg_conn.setChecked(False)
                return
            owner = self.active_port_owner(dev, exclude="debug")
            if owner:
                self.btn_dbg_conn.setChecked(False)
                QMessageBox.warning(self, "串口冲突", f"{dev} 已被本软件的 [{owner}] 占用。")
                return
            self._log_connecting = True
            self.btn_dbg_conn.setText("握手中...")
            self._sync_connect_controls()
            self.sig_status_msg.emit(f"⏳ LOG (只读日志) 正在握手 {dev} @ {baud}...")

            def _hs_log() -> None:
                try:
                    ok_p, info, err_p = bc.probe_chan_id_port(
                        dev,
                        baudrate=baud,
                        timeout_s=0.28,
                        expected_role=tp.CHAN_ROLE_LOG,
                    )
                    self._sig_log_hs_done.emit(ok_p, err_p, dev, baud, info)
                except Exception as exc:
                    self._sig_log_hs_done.emit(False, f"LOG 握手异常: {exc}", dev, baud, None)

            threading.Thread(target=_hs_log, name="wb-log-hs", daemon=True).start()
        else:
            self.cancel_post_reboot_reconnect()
            self._port_scan_epoch += 1
            self._log_connecting = False
            self._log_chan_info = None
            self.log_ser.disconnect()
            self.btn_dbg_conn.setText("连接")
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self._last_port_sig = ()
            self.sig_links_changed.emit()
            self.sig_status_msg.emit("LOG (只读日志) 已断开")
            self.trigger_port_scan()

    def _on_log_handshake_done(self, ok: bool, err: str, dev: str, baud: int, ch_info: Any) -> None:
        self._log_connecting = False
        if not ok or not isinstance(ch_info, tp.ChanIdInfo):
            self.btn_dbg_conn.blockSignals(True)
            self.btn_dbg_conn.setChecked(False)
            self.btn_dbg_conn.setText("连接")
            self.btn_dbg_conn.blockSignals(False)
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self.sig_links_changed.emit()
            self.sig_status_msg.emit("✖ LOG 握手失败，已拒绝连接")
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
            self._release_rtt_if_unused()
            self._sync_connect_controls()
            self.sig_links_changed.emit()
            QMessageBox.warning(self, "LOG (只读日志) 连接失败", open_err)

    def start_auto_discover(self) -> None:
        """并发探测所有空闲 USB 串口（不碰外部占用与通用串口），按 UID32 自动配对并连接同板三口。"""
        if self._discover_busy or self._cmd_connecting or self._data_connecting or self._log_connecting:
            return
        # 若底层读线程已异常断链而按钮尚未刷新，先即时对齐 UI 再启动发现
        if self.btn_mb_conn.isChecked() and not self.modbus.is_connected():
            self.force_disconnect_modbus("检测到 CMD (Modbus) 串口已断开")
        if self.btn_usb_conn.isChecked() and not self.telem.is_connected():
            self.force_disconnect_usb("检测到 DATA (USB遥测) 串口已断开")
        if self.btn_dbg_conn.isChecked() and not self.log_ser.is_connected():
            self.force_disconnect_debug("检测到 LOG (Debug) 串口已断开")
        self._discover_busy = True
        self._sync_connect_controls()
        self.sig_discover_busy_changed.emit(True)
        cur_baud = int(self.cb_mb_baud.currentData() or 115200)
        log_baud = int(self.cb_dbg_baud.currentData() or 115200)
        slave_id = int(self.sp_mb_id.value())
        cmd_bauds = tuple(dict.fromkeys((cur_baud, 115200, 38400)))
        self.sig_status_msg.emit(f"正在并发探测空闲串口与 SWD RTT 通道 (CMD 候选波特率={cmd_bauds}, ID={slave_id})...")

        def _worker() -> None:
            try:
                res, busy = bc.discover_sdk_ports(
                    cmd_baudrates=cmd_bauds,
                    log_baudrate=log_baud,
                    slave_id=slave_id,
                    include_non_usb=False,
                    timeout_s=0.25,
                    include_rtt=True,
                    keep_rtt_bridge=True,
                )
            except Exception:
                res, busy = [], []
            try:
                self._sig_discover_done.emit(res, busy)
            except RuntimeError:
                pass

        threading.Thread(target=_worker, name="wb-auto-discover", daemon=True).start()

    def _on_discover_done(self, results: list[Any], _busy: list[Any]) -> None:
        self._discover_busy = False
        self._sync_connect_controls()
        self.sig_discover_busy_changed.emit(False)

        by_uid: dict[int, list[bc.PortProbeResult]] = {}
        for r in results:
            if isinstance(r, bc.PortProbeResult) and r.role in ("CMD", "DATA", "LOG") and r.uid32 != 0:
                by_uid.setdefault(r.uid32, []).append(r)

        if not by_uid:
            self._release_rtt_if_unused()
            rtt_note = tr.get_rtt_manager().last_discover_detail
            suffix = f"；RTT 状态: {rtt_note}" if rtt_note else ""
            self.sig_status_msg.emit(
                f"未发现可配对的空闲 PMSM SDK 串口或 SWD RTT 通道（已连接或外部占用的串口未触碰{suffix}）"
            )
            return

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

        paired_tags: list[str] = []
        if cmd_r is not None and not self.modbus.is_connected():
            self._select_port_in_combo(self.cb_mb_port, cmd_r.device, label_detail=cmd_r.port_label)
            b_idx = self.cb_mb_baud.findData(cmd_r.baudrate)
            if b_idx >= 0:
                self.cb_mb_baud.setCurrentIndex(b_idx)
            self.btn_mb_conn.blockSignals(True)
            self.btn_mb_conn.setChecked(True)
            self.btn_mb_conn.blockSignals(False)
            self._on_toggle_modbus(True)
            cmd_tag = (
                f"CMD:{tr.endpoint_short_name(cmd_r.device)}"
                if tr.is_rtt_endpoint(cmd_r.device)
                else f"CMD:{tr.endpoint_short_name(cmd_r.device)}@{cmd_r.baudrate}"
            )
            paired_tags.append(cmd_tag)

        if data_r is not None and data_r.chan_info is not None and not self.telem.is_connected():
            self._select_port_in_combo(self.cb_usb_port, data_r.device, label_detail=data_r.port_label, owner="DATA")
            ok_d, err_d = self._open_verified_data_channel(data_r.device, data_r.chan_info)
            if ok_d:
                paired_tags.append(f"DATA:{tr.endpoint_short_name(data_r.device)}")
            elif err_d:
                self.sig_status_msg.emit(f"⚠ DATA 自动配对跳过: {err_d}")

        if log_r is not None and log_r.chan_info is not None and not self.log_ser.is_connected():
            self._select_port_in_combo(self.cb_dbg_port, log_r.device, label_detail=log_r.port_label, owner="LOG")
            log_baud = int(self.cb_dbg_baud.currentData() or 115200)
            ok_l, err_l = self._open_verified_log_channel(log_r.device, log_baud, log_r.chan_info)
            if ok_l:
                paired_tags.append(f"LOG:{tr.endpoint_short_name(log_r.device)}")
            elif err_l:
                self.sig_status_msg.emit(f"⚠ LOG 自动配对跳过: {err_l}")

        self._release_rtt_if_unused()
        self._sync_connect_controls()
        self.invalidate_port_cache(rescan=True, probe_busy=False)

        head = cmd_r or group[0]
        extra_note = f"（另有 {len(by_uid) - 1} 块板卡未选）" if len(by_uid) > 1 else ""
        if paired_tags:
            self.sig_status_msg.emit(
                f"✓ 自动配对 {head.board_tag} {head.fw_ver_str} (UID=0x{target_uid:08X}): {' + '.join(paired_tags)}{extra_note}"
            )

    def disconnect_all(self) -> None:
        self.cancel_post_reboot_reconnect()
        had_any = (
            self.modbus.is_connected()
            or self.telem.is_connected()
            or self.log_ser.is_connected()
            or self.btn_mb_conn.isChecked()
            or self.btn_usb_conn.isChecked()
            or self.btn_dbg_conn.isChecked()
        )
        if not had_any:
            self._sync_connect_controls()
            return
        self._port_scan_epoch += 1
        if self.btn_usb_conn.isChecked() or self.telem.is_connected():
            self._data_connecting = False
            self._data_chan_info = None
            self.telem.disconnect()
            self.btn_usb_conn.blockSignals(True)
            self.btn_usb_conn.setChecked(False)
            self.btn_usb_conn.setText("连接")
            self.btn_usb_conn.blockSignals(False)
            self.sig_data_disconnected.emit(True)
        if self.btn_mb_conn.isChecked() or self.modbus.is_connected():
            self.btn_mb_conn.blockSignals(True)
            self.btn_mb_conn.setChecked(False)
            self.btn_mb_conn.blockSignals(False)
            self._on_toggle_modbus(False)
        if self.btn_dbg_conn.isChecked() or self.log_ser.is_connected():
            self.btn_dbg_conn.blockSignals(True)
            self.btn_dbg_conn.setChecked(False)
            self.btn_dbg_conn.blockSignals(False)
            self._on_toggle_debug(False)
        self._release_rtt_if_unused()
        self._sync_connect_controls()
        self.invalidate_port_cache(rescan=True, probe_busy=False)
        self.sig_links_changed.emit()
        self.sig_status_msg.emit("SDK 通道已全部断开")
