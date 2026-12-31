#!/usr/bin/env python3
"""
PMSM Workbench — Tab 4 台架标定与分级功能验收台 (默认单口 CMD 模式)
================================================================================
零算法重复：直接经薄层 `BenchUIAdapter` 复用 `_bench_suite.py` 的全套 L0~L5 验收、
电流极性诊断、霍尔六扇区代数求解、ABZ/ABS 零偏标定与 `.h` 宏汇总能力。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import deque
from datetime import datetime
import math
from pathlib import Path
import sys
import threading
import traceback
from typing import Any

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QShowEvent, QTextCursor
from PySide6.QtWidgets import (
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSplitter,
    QTabWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
from workbench.capabilities import SessionCapabilities, default_offline_capabilities  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.param_ident_widget import ParamIdentWidget  # noqa: E402
from workbench.pipeline_pane import CommissionPipelinePane  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.trust_cache import DeviceTrustCache  # noqa: E402
from workbench.ui_utils import (  # noqa: E402
    FlowLayout,
    ManualNumberEdit,
    ThreadStdoutRouter,
    configure_wrap_table,
)


# =============================================================================
# 预设说明与 Qt UI 适配桥
# =============================================================================
_PRESET_ITEMS: tuple[tuple[str, str, str], ...] = (
    ("static", "static — 纯静态协议/基线/压测自检（零发波，~4 s）", "static"),
    ("dryrun", "dryrun — 全套无发波验收（静态 + 手盘/NTC/刹车 + NVM）", "static -> passive -> nvm"),
    ("commission", "commission — 新板/新电机纯开环极性核验与传感器标定（输出 .h 宏，0U 可跑）", "calib"),
    ("full", "full — 完整台架分级验收（静态 → 无发波 → NVM → 开环 → 闭环）", "static -> passive -> nvm -> openloop -> closedloop"),
    ("drive", "drive — 驱动全链路复测（开环认证 → 双向转矩 → 速度/位置闭环）", "openloop -> closedloop"),
    ("fault", "fault — 外部故障注入与冷却复位监听（无发波）", "fault"),
    ("custom", "custom — 自定义逗号分隔分组（如 static,nvm 或 calib,closedloop）", ""),
)


class _QtBenchUIAdapter:
    """将 _bench_suite.BenchRunner 的阻塞询问与进度回调安全桥接到 Qt 主线程。"""

    def __init__(self, widget: _BenchSuitePane) -> None:
        self._w = widget
        self._runner_ref: Any = None
        self._abort_evt = threading.Event()
        self._abort_reason = "用户触发急停/中止"
        self._early_done_evt = threading.Event()
        self._prompt_evt = threading.Event()
        self._prompt_answer = "q"
        self._prompt_lock = threading.Lock()

    def attach_runner(self, runner: Any) -> None:
        self._runner_ref = runner

    def trigger_abort(self, reason: str = "用户触发急停/中止") -> None:
        self._abort_reason = reason
        self._abort_evt.set()
        self._early_done_evt.set()
        self.resolve_prompt("q")

    def trigger_early_done(self) -> None:
        self._early_done_evt.set()

    def resolve_prompt(self, key: str) -> None:
        with self._prompt_lock:
            self._prompt_answer = key
            self._prompt_evt.set()

    def on_stage(self, group: str) -> None:
        self._w.sig_stage.emit(group)

    def on_case_start(self, case_id: str, group: str, title: str) -> None:
        self._early_done_evt.clear()
        self._w.sig_case_start.emit(case_id, group, title)

    def on_case_done(self, res: bc.CaseResult) -> None:
        meta: dict[str, Any] = {}
        r = self._runner_ref
        if r is not None:
            meta = {
                "probed_u_safe_pu": getattr(r, "probed_u_safe_pu", None),
                "open_curr_verified": getattr(r, "open_curr_verified", None),
                "dir_sign": getattr(r, "dir_sign", None),
                "measured_pole_ratio": getattr(r, "measured_pole_ratio", None),
                "calib_macros_text": getattr(r, "calib_macros_text", ""),
            }
        self._w.sig_case_done.emit(res)
        self._w.sig_case_trust_meta.emit(res, meta)

    def on_live_status(self, text: str) -> None:
        self._w.sig_live_status.emit(text)

    def on_calib_macros(self, macros_text: str) -> None:
        self._w.sig_calib_macros.emit(macros_text)

    def on_passive_monitor(self, active: bool, hint: str = "") -> None:
        if active:
            self._early_done_evt.clear()
        self._w.sig_passive_monitor.emit(active, hint)

    def check_abort(self) -> str | None:
        if self._abort_evt.is_set():
            return self._abort_reason
        return None

    def consume_early_done(self) -> bool:
        if self._early_done_evt.is_set():
            self._early_done_evt.clear()
            return True
        return False

    def prompt_choice(
        self,
        title: str,
        lines: list[str],
        choices: list[tuple[str, str]],
        *,
        is_motion: bool = False,
        default_key: str = "",
    ) -> str:
        if self._abort_evt.is_set():
            return "q"
        with self._prompt_lock:
            self._prompt_evt.clear()
            self._prompt_answer = default_key or "q"
        self._w.sig_prompt_req.emit(title, list(lines), list(choices), is_motion)
        while not self._prompt_evt.wait(timeout=0.05):
            if self._abort_evt.is_set():
                return "q"
        with self._prompt_lock:
            return self._prompt_answer


# =============================================================================
# Tab 4 子视图 1: _BenchSuitePane（台架标定与分级功能验收）
# =============================================================================
class _BenchSuitePane(QWidget):
    """台架标定与分级功能验收面板（默认单口 CMD，直接驱动 `_bench_suite.BenchRunner`）。"""

    sig_status = Signal(str)
    sig_finished = Signal(bool, str)  # all_ok, summary
    sig_running_changed = Signal(bool)
    sig_case_trust_meta = Signal(object, object)          # CaseResult, meta dict
    sig_gate_mirror = Signal(bool, str, str, object, bool)  # active, title, body, choices, is_motion
    sig_passive_mirror = Signal(bool, str)
    sig_live_mirror = Signal(str)
    sig_macros_mirror = Signal(str)

    # 内部工作线程 → UI 线程信号
    sig_log = Signal(str)
    sig_stage = Signal(str)
    sig_case_start = Signal(str, str, str)
    sig_case_done = Signal(object)  # bc.CaseResult
    sig_live_status = Signal(str)
    sig_calib_macros = Signal(str)
    sig_passive_monitor = Signal(bool, str)
    sig_prompt_req = Signal(str, object, object, bool)
    sig_run_done = Signal(bool, str)

    def __init__(
        self,
        modbus: ModbusService,
        telem: LiveTelemetryEngine | None = None,
        parent: QWidget | None = None,
        *,
        trust_cache: DeviceTrustCache | None = None,
    ) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._telem = telem
        self._trust_cache = trust_cache
        self._caps: SessionCapabilities | None = None
        self._cmd_linked = False
        self._ident: bc.SysIdentity | None = None
        self._manual_pp_board_key: tuple[int, int] | None = None
        self._prompted_pp_board_key: tuple[int, int] | None = None
        self._running = False
        self._worker: threading.Thread | None = None
        self._adapter: _QtBenchUIAdapter | None = None
        self._row_by_case: dict[str, int] = {}
        self._results: list[bc.CaseResult] = []
        self._gate_buttons: list[QPushButton] = []
        self._gate_is_motion = False
        self._log_chunks: deque[str] = deque(maxlen=4000)
        self._log_pending: list[str] = []
        self._log_flush_timer = QTimer(self)
        self._log_flush_timer.setSingleShot(True)
        self._log_flush_timer.setInterval(50)
        self._log_flush_timer.timeout.connect(self._flush_log_pending)

        self.sig_log.connect(self._on_log_text)
        self.sig_stage.connect(self._on_stage_changed)
        self.sig_case_start.connect(self._on_case_start)
        self.sig_case_done.connect(self._on_case_done)
        self.sig_live_status.connect(self._on_live_status)
        self.sig_calib_macros.connect(self._on_calib_macros)
        self.sig_passive_monitor.connect(self._on_passive_monitor)
        self.sig_prompt_req.connect(self._on_prompt_req)
        self.sig_run_done.connect(self._on_run_done)

        self._build_ui()
        self.apply_theme(current_theme())

    # =========================================================================
    # 对外状态与联动接口
    # =========================================================================
    def is_running(self) -> bool:
        return self._running

    def set_cmd_linked(self, linked: bool) -> None:
        self._cmd_linked = linked
        if not linked:
            self._prompted_pp_board_key = None
        self._refresh_fw_info_banner()
        self._refresh_action_buttons()

    def apply_identity(self, ident: bc.SysIdentity | None) -> None:
        """依据 0xFE00 系统自描述块展示单行只读参数；仅当固件未提供极对数时标红提示手动填入。"""
        self._ident = ident
        if ident is not None:
            board_key = (int(ident.board_tag), int(ident.uid32))
            if ident.pole_pairs > 0:
                self.ed_manual_pp.blockSignals(True)
                self.ed_manual_pp.clear_value()
                self.ed_manual_pp.blockSignals(False)
                self._manual_pp_board_key = board_key
                self._prompted_pp_board_key = None
            elif self._manual_pp_board_key != board_key:
                self.ed_manual_pp.blockSignals(True)
                self.ed_manual_pp.clear_value()
                self.ed_manual_pp.blockSignals(False)
                self._manual_pp_board_key = board_key
                self._prompted_pp_board_key = None
        self._refresh_fw_info_banner()
        QTimer.singleShot(0, self._maybe_prompt_missing_pp)

    def showEvent(self, event: QShowEvent) -> None:
        super().showEvent(event)
        QTimer.singleShot(0, self._maybe_prompt_missing_pp)

    def _effective_pole_pairs(self) -> int:
        if self._ident is not None and self._ident.pole_pairs > 0:
            return int(self._ident.pole_pairs)
        return self.ed_manual_pp.int_value() if self.ed_manual_pp.has_valid_value() else 0

    def _maybe_prompt_missing_pp(self) -> None:
        if not self.isVisible() or (not self._cmd_linked) or self._ident is None:
            return
        if self._ident.pole_pairs > 0 or self.ed_manual_pp.has_valid_value():
            return
        board_key = (int(self._ident.board_tag), int(self._ident.uid32))
        if self._prompted_pp_board_key == board_key:
            return
        self._prompted_pp_board_key = board_key
        QMessageBox.warning(
            self,
            "未从固件读到电机极对数",
            "当前固件未通过 0xFE16 提供电机转子极对数 p。\n\n"
            "已在页面顶部参数栏标红提示，请手动填入电机极对数后再执行传感器标定与动态验收。",
        )
        self.ed_manual_pp.setFocus()
        self.ed_manual_pp.selectAll()

    def _refresh_fw_info_banner(self) -> None:
        t = current_theme()
        if (not self._cmd_linked) or self._ident is None:
            self.manual_pp_box.setVisible(False)
            self.fw_info_frame.setStyleSheet("")
            self.lbl_fw_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
            self.lbl_fw_info.setText("固件物理参数: 未连接板卡（连接 CMD 后自动从固件自描述区读取）")
            return

        ident = self._ident
        scale_extra = ""
        if ident.has_base_scale:
            dt_txt = f" | 硬件死区 {ident.pwm_deadtime_ns} ns" if ident.pwm_deadtime_ns > 0 else ""
            scale_extra = (
                f" | 额定母压 ≈ {ident.vbase_v * math.sqrt(3.0):.2f} V (相电压量程 {ident.vbase_v:.2f} V)"
                f" | 相电流量程 {ident.ibase_a:.2f} A{dt_txt}"
            )

        if ident.pole_pairs > 0:
            self.manual_pp_box.setVisible(False)
            self.fw_info_frame.setStyleSheet("")
            self.lbl_fw_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
            self.lbl_fw_info.setText(
                f"固件物理参数 (固件自描述): 控制频率 {ident.foc_freq_hz} Hz | 极对数 p = {ident.pole_pairs} | "
                f"转速量程 {ident.spd_base_rpm} rpm{scale_extra}"
            )
            return

        self.manual_pp_box.setVisible(True)
        missing_pp = not self.ed_manual_pp.has_valid_value()
        self.lbl_manual_pp.setStyleSheet(
            f"color:{t.err_fg if missing_pp else t.text_primary}; font-weight:700; font-size:11.5px; border:none;"
        )
        self.ed_manual_pp.apply_alert_style(t, missing=missing_pp)
        if missing_pp:
            self.fw_info_frame.setStyleSheet(
                f"QFrame#BenchFwInfoFrame {{ background-color:{t.err_bg}; border:2px solid {t.err_border}; border-radius:6px; }}"
            )
            self.lbl_fw_info.setStyleSheet(f"color:{t.err_fg}; font-size:11.5px; font-weight:700; border:none;")
            self.lbl_fw_info.setText(
                f"⚠ 固件未提供 [极对数 p]：请在右侧标红框手动填入！（已读固件: 控制频率 {ident.foc_freq_hz} Hz | "
                f"转速量程 {ident.spd_base_rpm} rpm{scale_extra}）"
            )
        else:
            self.fw_info_frame.setStyleSheet("")
            self.lbl_fw_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
            self.lbl_fw_info.setText(
                f"固件物理参数 (已手动补齐): 控制频率 {ident.foc_freq_hz} Hz | 极对数 p = {self.ed_manual_pp.int_value()} | "
                f"转速量程 {ident.spd_base_rpm} rpm{scale_extra}"
            )

    def abort_running(self, reason: str = "用户触发急停/中止") -> None:
        if not self._running:
            return
        if self._adapter is not None:
            self._adapter.trigger_abort(reason)
        self._hide_gate_bar()
        self.passive_bar.setVisible(False)
        self.sig_status.emit(f"⛔ 正在安全中止台架验收: {reason}")

    def wait_stop(self, timeout_ms: int = 2500) -> None:
        if self._running:
            self.abort_running("上位机退出中止")
        th = self._worker
        if th is not None and th.is_alive() and threading.current_thread() is not th:
            th.join(timeout=max(0.2, timeout_ms / 1000.0))

    # =========================================================================
    # UI 构建
    # =========================================================================
    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        # --- 1. 顶部模式选择与启停栏（流式折行）---
        top = FlowLayout(margin=0, h_spacing=6, v_spacing=4)

        top.addWidget(QLabel("验收模式:"))
        self.cb_preset = QComboBox()
        self.cb_preset.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cb_preset.setMinimumContentsLength(20)
        self.cb_preset.setMinimumWidth(215)
        for key, label, _ in _PRESET_ITEMS:
            self.cb_preset.addItem(label, key)
        self.cb_preset.currentIndexChanged.connect(self._on_preset_changed)
        top.addWidget(self.cb_preset)

        self.ed_custom = QLineEdit("static,nvm")
        self.ed_custom.setPlaceholderText("逗号分组: static,passive,nvm,openloop,calib,torque,closedloop,fault")
        self.ed_custom.setMinimumWidth(150)
        self.ed_custom.setVisible(False)
        self.ed_custom.textChanged.connect(lambda _t: self._refresh_action_buttons())
        top.addWidget(self.ed_custom)

        self.btn_params = QPushButton("测试参数")
        self.btn_params.setCheckable(True)
        self.btn_params.toggled.connect(lambda c: self.params_frame.setVisible(c))
        top.addWidget(self.btn_params)

        self.lbl_mode_hint = QLabel("单口 CMD 模式")
        top.addWidget(self.lbl_mode_hint)

        self.lbl_trust_hint = QLabel("")
        self.lbl_trust_hint.setVisible(False)
        top.addWidget(self.lbl_trust_hint)

        self.btn_start = QPushButton("▶ 开始验收")
        self.btn_start.setMinimumWidth(94)
        self.btn_start.clicked.connect(self._on_start_clicked)
        top.addWidget(self.btn_start)

        self.btn_abort = QPushButton("⛔ 急停/中止")
        self.btn_abort.setMinimumWidth(94)
        self.btn_abort.setEnabled(False)
        self.btn_abort.setVisible(False)
        self.btn_abort.clicked.connect(lambda: self.abort_running("点击台架中止按钮"))
        top.addWidget(self.btn_abort)

        self.btn_export = QPushButton("导出报告")
        self.btn_export.setEnabled(False)
        self.btn_export.setVisible(False)
        self.btn_export.clicked.connect(self._on_export_report)
        top.addWidget(self.btn_export)
        root.addLayout(top)

        # --- 1b. 固件物理参数展示条（允许自动折行）---
        self.fw_info_frame = QFrame()
        self.fw_info_frame.setObjectName("BenchFwInfoFrame")
        self.fw_info_frame.setFrameShape(QFrame.Shape.StyledPanel)
        flay = QHBoxLayout(self.fw_info_frame)
        flay.setContentsMargins(8, 4, 8, 4)
        flay.setSpacing(10)
        self.lbl_fw_info = QLabel("固件物理参数: 未连接板卡（连接 CMD 后自动从固件自描述区读取）")
        self.lbl_fw_info.setWordWrap(True)
        flay.addWidget(self.lbl_fw_info, 1)

        self.manual_pp_box = QWidget()
        pplay = QHBoxLayout(self.manual_pp_box)
        pplay.setContentsMargins(0, 0, 0, 0)
        pplay.setSpacing(6)
        self.lbl_manual_pp = QLabel("极对数 p:")
        self.ed_manual_pp = ManualNumberEdit(
            min_val=1.0,
            max_val=128.0,
            placeholder="待填入",
            is_int=True,
            width=64,
        )
        self.ed_manual_pp.setToolTip("固件未提供 0xFE16 时必填：电机转子极对数 p")
        self.ed_manual_pp.valueChanged.connect(lambda _v: self._refresh_fw_info_banner())
        pplay.addWidget(self.lbl_manual_pp)
        pplay.addWidget(self.ed_manual_pp)
        self.manual_pp_box.setVisible(False)
        flay.addWidget(self.manual_pp_box)
        root.addWidget(self.fw_info_frame)

        # --- 2. 可折叠安全激励参数条（流式折行）---
        self.params_frame = QFrame()
        self.params_frame.setFrameShape(QFrame.Shape.StyledPanel)
        self.params_frame.setVisible(False)
        play = FlowLayout(self.params_frame, margin=6, h_spacing=10, v_spacing=4)

        def _dspin(lo: float, hi: float, val: float, step: float, dec: int = 3) -> QDoubleSpinBox:
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setDecimals(dec)
            sp.setSingleStep(step)
            sp.setValue(val)
            sp.setMaximumWidth(80)
            return sp

        def _add_p_pair(text: str, sp: QDoubleSpinBox) -> None:
            w = QWidget()
            hl = QHBoxLayout(w)
            hl.setContentsMargins(0, 0, 0, 0)
            hl.setSpacing(4)
            hl.addWidget(QLabel(text))
            hl.addWidget(sp)
            play.addWidget(w)

        self.cb_open_drive = QComboBox()
        self.cb_open_drive.addItem("自动 (优先 I/F OPEN_CURR)", "auto")
        self.cb_open_drive.addItem("OPEN_CURR (I/F 恒流强拖)", "curr")
        self.cb_open_drive.addItem("OPEN_VOLT (开环旋转电压)", "volt")
        self.cb_open_drive.setToolTip(
            "auto: 先以 0.25 s 静止 OPEN_CURR 验稳电流内环，通过则启用 I/F 恒流强拖；否则自动回退 OPEN_VOLT (U_safe)"
        )
        w_drv = QWidget()
        hl_drv = QHBoxLayout(w_drv)
        hl_drv.setContentsMargins(0, 0, 0, 0)
        hl_drv.setSpacing(4)
        hl_drv.addWidget(QLabel("开环驱动:"))
        hl_drv.addWidget(self.cb_open_drive)
        play.addWidget(w_drv)

        self.sp_i_drag = _dspin(0.02, 0.25, 0.06, 0.01)
        self.sp_i_drag.setToolTip("O01 自适应探压目标电流 & OPEN_CURR (I/F) 强拖 D 轴电流 (PU)")
        _add_p_pair("强拖/探流 I_drag(PU):", self.sp_i_drag)

        self.sp_u_open = _dspin(0.02, 0.25, 0.08, 0.01)
        self.sp_u_open.setToolTip("OPEN_VOLT 回退初值 / 无电流板开环电压 (有相电流时 O01 将自动按 I_drag 探得 U_safe)")
        _add_p_pair("开环电压 U_open(PU):", self.sp_u_open)

        self.sp_iq_test = _dspin(0.005, 0.20, 0.015, 0.005)
        _add_p_pair("转矩验证 Iq(PU):", self.sp_iq_test)

        self.sp_vel_pu = _dspin(0.05, 0.60, 0.20, 0.05, 2)
        _add_p_pair("速度闭环 Vel(PU):", self.sp_vel_pu)

        self.sp_spd_guard = _dspin(0.20, 1.20, 0.60, 0.05, 2)
        _add_p_pair("超速护栏(PU):", self.sp_spd_guard)

        self.sp_iq_guard = _dspin(0.05, 1.00, 0.30, 0.05, 2)
        _add_p_pair("过流护栏(PU):", self.sp_iq_guard)
        root.addWidget(self.params_frame)

        # --- 2b. 全局策略门控提示条（当前所选预设被 0U/能力策略锁定时高亮提示）---
        self.policy_banner = QFrame()
        self.policy_banner.setObjectName("BenchPolicyBanner")
        self.policy_banner.setVisible(False)
        pbl = QHBoxLayout(self.policy_banner)
        pbl.setContentsMargins(10, 5, 10, 5)
        self.lbl_policy_banner = QLabel("")
        self.lbl_policy_banner.setWordWrap(True)
        pbl.addWidget(self.lbl_policy_banner, 1)
        root.addWidget(self.policy_banner)

        # --- 3. 非阻塞页内安全门控确认条（默认隐藏，等待人工确认时亮起）---
        self.gate_bar = QFrame()
        self.gate_bar.setObjectName("BenchGateBar")
        self.gate_bar.setVisible(False)
        glay = QVBoxLayout(self.gate_bar)
        glay.setContentsMargins(10, 8, 10, 8)
        glay.setSpacing(5)

        self.lbl_gate_title = QLabel("")
        glay.addWidget(self.lbl_gate_title)

        self.lbl_gate_body = QLabel("")
        self.lbl_gate_body.setWordWrap(True)
        glay.addWidget(self.lbl_gate_body)

        self.gate_btn_row = QHBoxLayout()
        self.gate_btn_row.setSpacing(8)
        self.gate_btn_row.addStretch(1)
        glay.addLayout(self.gate_btn_row)
        root.addWidget(self.gate_bar)

        # --- 4. 无发波交互监测条（手盘 / NTC / 外部故障监听期间显示「提前结束」按钮）---
        self.passive_bar = QFrame()
        self.passive_bar.setVisible(False)
        psl = QHBoxLayout(self.passive_bar)
        psl.setContentsMargins(10, 5, 10, 5)
        psl.setSpacing(8)
        self.lbl_passive_hint = QLabel("")
        psl.addWidget(self.lbl_passive_hint, 1)
        self.btn_passive_done = QPushButton("✓ 结束当前监测")
        self.btn_passive_done.clicked.connect(self._on_passive_early_done)
        psl.addWidget(self.btn_passive_done)
        root.addWidget(self.passive_bar)

        # --- 5. 状态汇总与实时单行遥测条 ---
        stat_row = QHBoxLayout()
        stat_row.setSpacing(10)
        self.lbl_stage_badge = QLabel("就绪 — 请选择验收模式并点击「▶ 开始验收」")
        stat_row.addWidget(self.lbl_stage_badge)
        self.lbl_live_status = QLabel("")
        stat_row.addWidget(self.lbl_live_status, 1)
        self.lbl_summary_counts = QLabel("PASS: 0  WARN: 0  FAIL: 0  SKIP: 0  BLOCKED: 0")
        stat_row.addWidget(self.lbl_summary_counts)
        root.addLayout(stat_row)

        # --- 6. 主工作区：上表（实时用例表）+ 下双栏（实时终端日志 + .h 宏复制框）---
        vsplit = QSplitter(Qt.Orientation.Vertical)

        self.tbl_cases = QTableWidget(0, 6)
        self.tbl_cases.setHorizontalHeaderLabels(["用例编号", "阶段", "测试项目", "结果", "耗时", "实测详情"])
        self.tbl_cases.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_cases.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_cases.verticalHeader().setVisible(False)
        self._cases_tbl_adapter = configure_wrap_table(
            self.tbl_cases,
            [(72, 9), (74, 9), (150, 22), (62, 8), (58, 7), (200, 45)],
            min_row_h=26,
        )
        vsplit.addWidget(self.tbl_cases)

        bottom_split = QSplitter(Qt.Orientation.Horizontal)

        log_pane = QWidget()
        llay = QVBoxLayout(log_pane)
        llay.setContentsMargins(0, 0, 0, 0)
        llay.setSpacing(4)
        lbar = QHBoxLayout()
        lbar.addWidget(QLabel("实时执行日志"))
        lbar.addStretch(1)
        self.btn_clear_log = QPushButton("清空日志")
        self.btn_clear_log.clicked.connect(self._on_clear_log)
        lbar.addWidget(self.btn_clear_log)
        llay.addLayout(lbar)

        mono_font = QFont("Menlo" if sys.platform == "darwin" else "Consolas", 10 if sys.platform == "win32" else 11)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(4000)
        self.txt_log.setFont(mono_font)
        llay.addWidget(self.txt_log, 1)
        bottom_split.addWidget(log_pane)

        self.macro_pane = QFrame()
        self.macro_pane.setFrameShape(QFrame.Shape.StyledPanel)
        self.macro_pane.setVisible(False)
        mlay = QVBoxLayout(self.macro_pane)
        mlay.setContentsMargins(8, 6, 8, 6)
        mlay.setSpacing(6)
        mbar = QHBoxLayout()
        self.lbl_macro_title = QLabel("标定结果 C 宏")
        mbar.addWidget(self.lbl_macro_title, 1)
        self.btn_copy_macros = QPushButton("复制 C 宏")
        self.btn_copy_macros.clicked.connect(self._on_copy_macros)
        mbar.addWidget(self.btn_copy_macros)
        mlay.addLayout(mbar)

        self.txt_macros = QPlainTextEdit()
        self.txt_macros.setReadOnly(True)
        self.txt_macros.setFont(mono_font)
        mlay.addWidget(self.txt_macros, 1)
        bottom_split.addWidget(self.macro_pane)

        bottom_split.setSizes([860, 420])
        vsplit.addWidget(bottom_split)
        vsplit.setSizes([340, 280])
        root.addWidget(vsplit, 1)

        self._refresh_action_buttons()

    # =========================================================================
    # 主题与按钮门禁
    # =========================================================================
    def apply_theme(self, t: ThemeTokens) -> None:
        self.lbl_mode_hint.setStyleSheet(f"color:{t.text_muted}; font-size:11.5px;")
        self.lbl_stage_badge.setStyleSheet(f"font-weight:700; color:{t.text_accent};")
        self.lbl_live_status.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_primary};")
        self.lbl_summary_counts.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_muted};")
        self.lbl_macro_title.setStyleSheet(f"font-weight:700; color:{t.ok_fg};")
        self.btn_start.setStyleSheet(
            f"QPushButton {{ background-color:{t.ok_bg}; color:{t.ok_fg}; font-weight:700; "
            f"border:1px solid {t.ok_border}; border-radius:5px; padding:4px 12px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.btn_abort.setStyleSheet(
            f"QPushButton {{ background-color:{t.err_bg}; color:{t.err_fg}; font-weight:700; "
            f"border:1px solid {t.err_border}; border-radius:5px; padding:4px 12px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.passive_bar.setStyleSheet(
            f"QFrame {{ background-color:{t.info_bg}; border:1px solid {t.info_border}; border-radius:6px; }}"
        )
        self.lbl_passive_hint.setStyleSheet(f"font-weight:700; color:{t.info_fg}; border:none;")
        self._style_gate_bar(self._gate_is_motion)
        self._refresh_fw_info_banner()
        # 重绘已有用例状态颜色
        for r in self._results:
            row = self._row_by_case.get(r.case_id)
            if row is not None:
                self._apply_row_status_style(row, r.status)

    def _style_gate_bar(self, is_motion: bool) -> None:
        t = current_theme()
        if is_motion:
            bg, fg, bdr = t.warn_bg, t.warn_fg, t.warn_border
        else:
            bg, fg, bdr = t.info_bg, t.info_fg, t.info_border
        self.gate_bar.setStyleSheet(
            f"QFrame#BenchGateBar {{ background-color:{bg}; border:2px solid {bdr}; border-radius:6px; }}"
        )
        self.lbl_gate_title.setStyleSheet(f"font-weight:700; font-size:13px; color:{fg}; border:none;")
        self.lbl_gate_body.setStyleSheet(f"color:{t.text_primary}; font-size:12px; border:none;")

    def apply_capabilities(self, caps: SessionCapabilities) -> None:
        """消费五源统一策略快照：同步连接态、预设门禁（0U/无感拦截）与缓存状态提示。"""
        self._caps = caps
        self.set_cmd_linked(bool(caps.links.cmd_connected))
        if caps.identity is not None:
            self.apply_identity(caps.identity)
        self._refresh_preset_labels()
        self._refresh_action_buttons()

    def _refresh_preset_labels(self) -> None:
        presets = self._caps.bench_presets if self._caps is not None else {}
        model = self.cb_preset.model()
        for i, (key, base_lbl, _desc) in enumerate(_PRESET_ITEMS):
            if i >= self.cb_preset.count():
                break
            pa = presets.get(key)
            if pa is not None and (not pa.allowed) and self._cmd_linked:
                self.cb_preset.setItemText(i, f"{base_lbl}  [🔒已锁定]")
                self.cb_preset.setItemData(i, pa.reason, Qt.ItemDataRole.ToolTipRole)
            else:
                self.cb_preset.setItemText(i, base_lbl)
                self.cb_preset.setItemData(i, pa.reason if pa is not None else "", Qt.ItemDataRole.ToolTipRole)
            if model is not None and hasattr(model, "item"):
                it = model.item(i)
                if it is not None:
                    it.setEnabled(True)

    def _current_preset_allowed(self) -> tuple[bool, str]:
        if not self._cmd_linked:
            return False, "请先连接顶部 CMD (Modbus) 串口"
        if self._caps is None:
            return True, ""
        key = str(self.cb_preset.currentData() or "static")
        if key == "custom":
            raw_tokens = [x.strip() for x in self.ed_custom.text().split(",") if x.strip()]
            return self._caps.check_bench_groups(raw_tokens)
        pa = self._caps.bench_presets.get(key)
        if pa is not None and not pa.allowed:
            return False, pa.reason
        return True, ""

    def _refresh_action_buttons(self) -> None:
        t = current_theme()
        preset_ok, preset_reason = self._current_preset_allowed()
        can_start = self._cmd_linked and preset_ok and (not self._running)
        self.btn_start.setVisible(not self._running)
        self.btn_start.setEnabled(can_start)
        self.btn_start.setToolTip("" if can_start else preset_reason)
        self.btn_abort.setVisible(self._running)
        self.btn_abort.setEnabled(self._running)
        has_report = bool(self._results or self._log_chunks)
        self.btn_export.setVisible(has_report and (not self._running))
        self.btn_export.setEnabled(has_report and (not self._running))
        self.cb_preset.setEnabled(not self._running)
        self.ed_custom.setEnabled(not self._running)
        self.params_frame.setEnabled(not self._running)
        self.manual_pp_box.setEnabled(not self._running)

        if self._cmd_linked and (not preset_ok) and preset_reason:
            self.policy_banner.setVisible(True)
            self.lbl_policy_banner.setText(f"🔒 {preset_reason}")
            self.policy_banner.setStyleSheet(
                f"QFrame#BenchPolicyBanner {{ background-color:{t.warn_bg}; border:1px solid {t.warn_border}; border-radius:6px; }}"
            )
            self.lbl_policy_banner.setStyleSheet(f"color:{t.warn_fg}; font-size:11.5px; font-weight:600; border:none; background:transparent;")
        else:
            self.policy_banner.setVisible(False)

        if self._cmd_linked and self._caps is not None and self._caps.trust_header.visible:
            hdr = self._caps.trust_header
            seed = self._trust_cache.export_bench_seed() if self._trust_cache is not None else {}
            u_s = f" · U_safe={seed['probed_u_safe_pu']:.3f} PU" if seed.get("probed_u_safe_pu") else ""
            self.lbl_trust_hint.setText(f"{hdr.badge_text}{u_s}")
            self.lbl_trust_hint.setToolTip(hdr.tooltip)
            self.lbl_trust_hint.setStyleSheet(
                f"background-color:{t.info_bg}; color:{t.info_fg}; border:1px solid {t.info_border}; "
                f"border-radius:4px; padding:1px 7px; font-size:11px; font-weight:600;"
            )
            self.lbl_trust_hint.setVisible(True)
        else:
            self.lbl_trust_hint.setVisible(False)

    def _on_preset_changed(self) -> None:
        key = str(self.cb_preset.currentData() or "static")
        self.ed_custom.setVisible(key == "custom")
        self._refresh_action_buttons()

    # =========================================================================
    # 启动与后台执行
    # =========================================================================
    def _on_start_clicked(self) -> None:
        if self._running:
            return
        import _bench_suite as bs  # 按需延迟导入，降低软件冷启动开销

        key = str(self.cb_preset.currentData() or "static")
        spec = self.ed_custom.text().strip() if key == "custom" else key
        try:
            groups, auto_prepended = bs.parse_groups_spec(spec)
        except ValueError as exc:
            QMessageBox.warning(self, "分组参数错误", str(exc))
            return
        if self._caps is not None:
            ok_g, err_g = self._caps.check_bench_groups(groups)
            if not ok_g:
                QMessageBox.warning(self, "受设备能力策略拦截", err_g)
                return
        self._launch_bench_worker(groups=groups, pipeline_targets=None, auto_prepended=auto_prepended)

    def start_pipeline_targets(self, targets: list[str], *, title: str = "") -> bool:
        """供 Tab 4 自适应向导按单步/子链启动台架用例，自动注入会话信任缓存。"""
        if self._running or not targets:
            return False
        return self._launch_bench_worker(groups=[], pipeline_targets=list(targets), auto_prepended=False, title_override=title)

    def resolve_external_gate(self, key: str) -> None:
        self._on_gate_button_clicked(key)

    def trigger_external_passive_done(self) -> None:
        self._on_passive_early_done()

    def _launch_bench_worker(
        self,
        *,
        groups: list[str],
        pipeline_targets: list[str] | None,
        auto_prepended: bool,
        title_override: str = "",
    ) -> bool:
        if self._running:
            return False
        if not self._modbus.is_connected():
            QMessageBox.warning(self, "未连接 CMD", "请先在顶部连接 CMD (Modbus) 串口。")
            return False
        if self._modbus.experiment_active:
            QMessageBox.warning(self, "总线占用", "自动化实验正在执行队列，请等待其结束或急停后再启动标定与验收。")
            return False

        drv = self._modbus.driver()
        if drv is None:
            QMessageBox.warning(self, "驱动未就绪", "Modbus 驱动实例为空，请重新连接 CMD 串口。")
            return False

        import _bench_suite as bs  # 按需延迟导入，降低软件冷启动开销

        pp_val = self._effective_pole_pairs()
        need_pp_groups = {"passive", "openloop", "calib", "torque", "closedloop"}
        need_pp_targets = {"passive_nvm", "o01_polarity", "o02_wiring", "o03_calib", "o03_o04_sym", "torque", "closedloop"}
        needs_pp = (
            any(g in need_pp_groups for g in groups)
            or (pipeline_targets is not None and any(t in need_pp_targets for t in pipeline_targets))
        )
        if pp_val <= 0 and needs_pp:
            err_msg = "固件未提供电机极对数 p (0xFE16)，请先在顶部标红输入框手动填入极对数后再启动标定与验收。"
            self.lbl_stage_badge.setText(f"⚠ {err_msg}")
            self.sig_status.emit(f"⚠ {err_msg}")
            if self.isVisible():
                QMessageBox.warning(self, "缺少电机极对数参数", err_msg)
            self.ed_manual_pp.setFocus()
            self.ed_manual_pp.selectAll()
            return False

        trust_seed = self._trust_cache.export_bench_seed() if self._trust_cache is not None else {}
        args = bs.make_default_args(
            u_open=self.sp_u_open.value(),
            i_drag=self.sp_i_drag.value(),
            open_drive=str(self.cb_open_drive.currentData() or "auto"),
            iq_test=self.sp_iq_test.value(),
            vel_pu=self.sp_vel_pu.value(),
            pole_pairs=pp_val,
            spd_guard=self.sp_spd_guard.value(),
            iq_guard=self.sp_iq_guard.value(),
            unsafe_skip_hw_gate=bool(trust_seed.get("hw_gate_bypassed", False)),
        )

        # 清空上轮 UI 状态
        self._running = True
        self._modbus.experiment_active = True
        self.sig_running_changed.emit(True)
        self._row_by_case.clear()
        self._results.clear()
        self._log_chunks.clear()
        self._log_pending.clear()
        self._log_flush_timer.stop()
        self.tbl_cases.setRowCount(0)
        self.txt_log.clear()
        self.txt_macros.clear()
        self.macro_pane.setVisible(False)
        self._hide_gate_bar()
        self.passive_bar.setVisible(False)
        self._update_summary_counts()
        self.lbl_live_status.setText("")
        chain_txt = title_override or (" -> ".join(pipeline_targets if pipeline_targets is not None else groups))
        self.lbl_stage_badge.setText(f"执行中: {chain_txt}")
        self._refresh_action_buttons()

        adapter = _QtBenchUIAdapter(self)
        self._adapter = adapter

        has_data = self._telem is not None and self._telem.is_connected()
        mode_txt = "CMD + DATA 遥测模式 (支持纯开环扫沿)" if has_data else "单口 CMD 模式"
        self.lbl_mode_hint.setText(mode_txt)
        if auto_prepended:
            self._on_log_text("[门禁] 检测到闭环分组，已自动前置 L3 开环只读认证 (openloop)。\n")
        self._on_log_text(f"=== 台架验收启动 ({mode_txt}): {chain_txt} ===\n")
        self.sig_status.emit(f"⏳ 台架验收运行中: {chain_txt}")

        def _worker() -> None:
            all_ok = False
            summary_msg = ""
            runner: Any = None
            try:
                with ThreadStdoutRouter.capture(lambda s: self.sig_log.emit(s)):
                    runner = bs.BenchRunner(drv, None, args, ui=adapter, telem=self._telem)
                    adapter.attach_runner(runner)
                    runner.seed_from_trust(trust_seed)
                    ok_snap, msg_snap = runner.capture_snapshot()
                    if not ok_snap:
                        print(f"[FAIL] 入口快照失败: {msg_snap}")
                        summary_msg = f"入口快照失败: {msg_snap}"
                    else:
                        if (
                            runner.snap is not None
                            and runner.snap.telem_group is not None
                            and runner.snap.telem_group > 0
                        ):
                            ok_t0, _, _ = drv.write_u32(mt.REG_TELEM_GROUP, 0)
                            if ok_t0:
                                print("[门禁] 验收期间已自动暂停板卡高速遥测 (0x0106=0)，结束后自动恢复。")
                        runner.print_identity_card()
                        try:
                            if pipeline_targets is not None:
                                runner.run_pipeline_targets(pipeline_targets)
                            else:
                                runner.run_groups(groups)
                            runner.finalize_calibration()
                        except bc.UserQuitError:
                            print("\n[INFO] 用户中止，准备执行退出前安全收口...")
                        all_ok = runner.print_summary()
                        summary_msg = "全部通过" if all_ok else "存在未通过/中止/阻断项"
            except Exception as exc:
                tb = traceback.format_exc()
                self.sig_log.emit(f"\n[ERROR] 台架执行异常: {exc}\n{tb}\n")
                summary_msg = f"执行异常: {exc}"
            finally:
                if runner is not None and runner.snap is not None:
                    try:
                        with ThreadStdoutRouter.capture(lambda s: self.sig_log.emit(s)):
                            runner.restore_snapshot()
                    except Exception:
                        pass
                self._modbus.experiment_active = False
                self.sig_run_done.emit(all_ok, summary_msg)

        self._worker = threading.Thread(target=_worker, name="wb-bench-suite", daemon=True)
        self._worker.start()
        return True

    # =========================================================================
    # UI 槽函数（运行于 Qt 主线程）
    # =========================================================================
    def _on_log_text(self, text: str) -> None:
        if not text:
            return
        self._log_chunks.append(text)
        self._log_pending.append(text)
        if not self._log_flush_timer.isActive():
            self._log_flush_timer.start()

    def _flush_log_pending(self) -> None:
        if not self._log_pending:
            return
        batch = "".join(self._log_pending)
        self._log_pending.clear()
        cur = self.txt_log.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.insertText(batch)
        self.txt_log.setTextCursor(cur)
        self.txt_log.ensureCursorVisible()

    def _on_stage_changed(self, group: str) -> None:
        self.lbl_stage_badge.setText(f"当前阶段: {group.upper()}")

    def _on_case_start(self, case_id: str, group: str, title: str) -> None:
        row = self._row_by_case.get(case_id)
        if row is None:
            row = self.tbl_cases.rowCount()
            self.tbl_cases.insertRow(row)
            self._row_by_case[case_id] = row
        self.tbl_cases.setItem(row, 0, QTableWidgetItem(case_id))
        self.tbl_cases.setItem(row, 1, QTableWidgetItem(group.upper()))
        self.tbl_cases.setItem(row, 2, QTableWidgetItem(title))
        self.tbl_cases.setItem(row, 3, QTableWidgetItem("RUNNING"))
        self.tbl_cases.setItem(row, 4, QTableWidgetItem("..."))
        self.tbl_cases.setItem(row, 5, QTableWidgetItem("执行中..."))
        self._apply_row_status_style(row, "RUNNING")
        self._cases_tbl_adapter.schedule_reflow()
        self.tbl_cases.scrollToItem(self.tbl_cases.item(row, 0))

    def _on_case_done(self, res: Any) -> None:
        if not isinstance(res, bc.CaseResult):
            return
        self._results.append(res)
        row = self._row_by_case.get(res.case_id)
        if row is None:
            row = self.tbl_cases.rowCount()
            self.tbl_cases.insertRow(row)
            self._row_by_case[res.case_id] = row
        self.tbl_cases.setItem(row, 0, QTableWidgetItem(res.case_id))
        self.tbl_cases.setItem(row, 1, QTableWidgetItem(res.group.upper()))
        self.tbl_cases.setItem(row, 2, QTableWidgetItem(res.title))
        self.tbl_cases.setItem(row, 3, QTableWidgetItem(res.status))
        self.tbl_cases.setItem(row, 4, QTableWidgetItem(f"{res.elapsed_s:.2f} s"))
        self.tbl_cases.setItem(row, 5, QTableWidgetItem(res.detail))
        self._apply_row_status_style(row, res.status)
        self._cases_tbl_adapter.schedule_reflow()
        self.tbl_cases.scrollToItem(self.tbl_cases.item(row, 0))
        self._update_summary_counts()

    def _apply_row_status_style(self, row: int, status: str) -> None:
        it = self.tbl_cases.item(row, 3)
        if it is None:
            return
        t = current_theme()
        if status == "PASS":
            it.setForeground(QColor(t.ok_fg))
            it.setBackground(QColor(t.ok_bg))
        elif status == "WARN":
            it.setForeground(QColor(t.warn_fg))
            it.setBackground(QColor(t.warn_bg))
        elif status in ("FAIL", "ABORT"):
            it.setForeground(QColor(t.err_fg))
            it.setBackground(QColor(t.err_bg))
        elif status == "RUNNING":
            it.setForeground(QColor(t.info_fg))
            it.setBackground(QColor(t.info_bg))
        else:
            it.setForeground(QColor(t.text_muted))
            it.setBackground(QColor(t.bg_surface))

    def _update_summary_counts(self) -> None:
        cnt = {"PASS": 0, "WARN": 0, "FAIL": 0, "SKIP": 0, "ABORT": 0, "BLOCKED": 0}
        for r in self._results:
            cnt[r.status] = cnt.get(r.status, 0) + 1
        fail_total = cnt["FAIL"] + cnt["ABORT"]
        self.lbl_summary_counts.setText(
            f"PASS: {cnt['PASS']}  WARN: {cnt['WARN']}  FAIL: {fail_total}  SKIP: {cnt['SKIP']}  BLOCKED: {cnt['BLOCKED']}"
        )

    def _on_live_status(self, text: str) -> None:
        self.lbl_live_status.setText(text)
        self.sig_live_mirror.emit(text)

    def _on_calib_macros(self, macros_text: str) -> None:
        if not macros_text.strip():
            return
        self.txt_macros.setPlainText(macros_text.strip() + "\n")
        self.macro_pane.setVisible(True)
        self.sig_macros_mirror.emit(macros_text.strip())

    def _on_passive_monitor(self, active: bool, hint: str) -> None:
        self.lbl_passive_hint.setText(hint)
        self.passive_bar.setVisible(active)
        self.sig_passive_mirror.emit(bool(active), hint)

    def _on_passive_early_done(self) -> None:
        if self._adapter is not None:
            self._adapter.trigger_early_done()

    def _clear_gate_buttons(self) -> None:
        for btn in self._gate_buttons:
            btn.setParent(None)
            btn.deleteLater()
        self._gate_buttons.clear()

    def _hide_gate_bar(self) -> None:
        self._clear_gate_buttons()
        self.gate_bar.setVisible(False)
        self.sig_gate_mirror.emit(False, "", "", (), False)

    def _on_prompt_req(self, title: str, lines: list[Any], choices: list[Any], is_motion: bool) -> None:
        self._clear_gate_buttons()
        self._gate_is_motion = bool(is_motion)
        prefix = "⚠ [会启动电机发波]" if is_motion else "[人工确认 / 无发波]"
        body = "\n".join(str(x) for x in lines)
        self.lbl_gate_title.setText(f"{prefix}  {title}")
        self.lbl_gate_body.setText(body)
        self._style_gate_bar(self._gate_is_motion)
        self._refresh_fw_info_banner()

        for key, label in choices:
            btn = QPushButton(str(label))
            btn.setMinimumHeight(28)
            k_str = str(key)
            btn.clicked.connect(lambda _chk=False, val=k_str: self._on_gate_button_clicked(val))
            self.gate_btn_row.insertWidget(self.gate_btn_row.count() - 1, btn)
            self._gate_buttons.append(btn)
        self.gate_bar.setVisible(True)
        self.sig_gate_mirror.emit(
            True,
            str(title),
            body,
            tuple((str(k), str(l)) for k, l in choices),
            self._gate_is_motion,
        )

    def _on_gate_button_clicked(self, key: str) -> None:
        self._hide_gate_bar()
        if self._adapter is not None:
            self._adapter.resolve_prompt(key)

    def _on_run_done(self, all_ok: bool, summary_msg: str) -> None:
        self._log_flush_timer.stop()
        self._flush_log_pending()
        self._running = False
        self._adapter = None
        self._hide_gate_bar()
        self.passive_bar.setVisible(False)
        self.lbl_live_status.setText("")
        icon = "✓" if all_ok else "⚠"
        self.lbl_stage_badge.setText(f"{icon} 已完成: {summary_msg}")
        self._refresh_action_buttons()
        self.sig_running_changed.emit(False)
        self.sig_status.emit(f"{icon} 台架验收结束: {summary_msg}")
        self.sig_finished.emit(all_ok, summary_msg)

    def _on_clear_log(self) -> None:
        self._log_flush_timer.stop()
        self._log_pending.clear()
        self._log_chunks.clear()
        self.txt_log.clear()
        self._refresh_action_buttons()

    def _on_copy_macros(self) -> None:
        txt = self.txt_macros.toPlainText().strip()
        if not txt:
            return
        cb = QApplication.clipboard()
        if cb is not None:
            cb.setText(txt)
        self.sig_status.emit("✓ 已复制传感器标定 C 宏到剪贴板")

    def _on_export_report(self) -> None:
        if not self._results and not self._log_chunks:
            QMessageBox.information(self, "无报告数据", "尚未执行台架验收，无日志可导出。")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fn, _ = QFileDialog.getSaveFileName(self, "导出台架验收报告", f"pmsm_bench_{stamp}.log", "Log Files (*.log *.txt)")
        if not fn:
            return
        lines: list[str] = ["".join(self._log_chunks)]
        macros = self.txt_macros.toPlainText().strip()
        if macros:
            lines.append("\n=== 标定 C 宏汇总 ===\n" + macros + "\n")
        Path(fn).write_text("\n".join(lines), encoding="utf-8")
        self.sig_status.emit(f"✓ 已导出台架验收报告: {fn}")


# =============================================================================
# Tab 4 顶层三子视图容器: BenchWidget (自适应向导 | 台架验收明细 | 电机参数辨识)
# =============================================================================
class BenchWidget(QWidget):
    """Tab 4 统一宿主容器：以会话级 DeviceTrustCache 统筹 5 阶段自适应向导与两大详细引擎视图。"""

    sig_status = Signal(str)
    sig_finished = Signal(bool, str)
    sig_running_changed = Signal(bool)
    sig_trust_changed = Signal()

    def __init__(
        self,
        modbus: ModbusService,
        telem: LiveTelemetryEngine | None = None,
        parent: QWidget | None = None,
        *,
        trust_cache: DeviceTrustCache | None = None,
    ) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._telem = telem
        self.trust_cache = trust_cache if trust_cache is not None else DeviceTrustCache()
        self._caps: SessionCapabilities = default_offline_capabilities()
        self._pipeline_queue: list[str] = []
        self._active_pipeline_step: str | None = None
        self._active_gate_owner: str = ""  # "bench" | "ident" | ""
        self._abort_pipeline_flag: bool = False

        root = QVBoxLayout(self)
        root.setContentsMargins(4, 4, 4, 4)
        root.setSpacing(4)

        self.sub_tabs = QTabWidget()
        self.pipeline_pane = CommissionPipelinePane(self)
        self.suite_pane = _BenchSuitePane(modbus, telem, self, trust_cache=self.trust_cache)
        self.ident_pane = ParamIdentWidget(modbus, telem, self)

        self.sub_tabs.addTab(self.pipeline_pane, "标定与验收向导")
        self.sub_tabs.addTab(self.suite_pane, "验收用例与日志")
        self.sub_tabs.addTab(self.ident_pane, "辨识曲线与对比")
        root.addWidget(self.sub_tabs, 1)

        # 向导控制信号
        self.pipeline_pane.sig_run_step.connect(self._on_pipeline_run_step)
        self.pipeline_pane.sig_run_sequence.connect(self._on_pipeline_run_sequence)
        self.pipeline_pane.sig_abort_requested.connect(lambda: self.abort_running("点击向导急停/中止按钮"))
        self.pipeline_pane.sig_trust_hw_toggled.connect(self._on_trust_hw_toggled)
        self.pipeline_pane.sig_reset_cache.connect(self._on_reset_trust_cache)
        self.pipeline_pane.sig_open_detail_tab.connect(self._on_open_detail_tab)
        self.pipeline_pane.sig_gate_answered.connect(self._on_pipeline_gate_answered)
        self.pipeline_pane.sig_passive_done.connect(self.suite_pane.trigger_external_passive_done)
        self.pipeline_pane.sig_status.connect(self.sig_status.emit)

        # 子引擎状态、信任回灌与门控镜像信号
        self.suite_pane.sig_status.connect(self.sig_status.emit)
        self.ident_pane.sig_status.connect(self.sig_status.emit)
        self.suite_pane.sig_finished.connect(self._on_suite_finished)
        self.ident_pane.sig_finished.connect(self._on_ident_finished)
        self.suite_pane.sig_running_changed.connect(self._on_sub_running_changed)
        self.ident_pane.sig_running_changed.connect(self._on_sub_running_changed)
        self.suite_pane.sig_case_trust_meta.connect(self._on_bench_case_trust_meta)
        self.ident_pane.sig_ident_step_updated.connect(self._on_ident_step_updated)
        self.ident_pane.sig_request_trust_hw.connect(lambda: self._on_trust_hw_toggled(True))
        self.ident_pane.sig_jump_to_wizard.connect(lambda: self._on_open_detail_tab(0))

        self.suite_pane.sig_gate_mirror.connect(self._on_suite_gate_mirror)
        self.suite_pane.sig_passive_mirror.connect(self.pipeline_pane.set_passive_mirror)
        self.suite_pane.sig_live_mirror.connect(self.pipeline_pane.set_live_status)
        self.suite_pane.sig_macros_mirror.connect(self.pipeline_pane.show_calib_macros)
        self.ident_pane.sig_gate_mirror.connect(self._on_ident_gate_mirror)
        self.ident_pane.sig_live_mirror.connect(self.pipeline_pane.set_live_status)

        self._refresh_pipeline_view()

    # =========================================================================
    # 生命周期与 DeviceTrustCache 同步入口（由 MainWindow 驱动）
    # =========================================================================
    def on_cmd_connected(self, ident: bc.SysIdentity) -> None:
        ev, note = self.trust_cache.on_connected(ident, status_flags=None, od_epoch=ident.od_epoch)
        rec = self.trust_cache.active_record
        if rec is not None and rec.calib_macros_text:
            self.pipeline_pane.show_calib_macros(rec.calib_macros_text)
        else:
            self.pipeline_pane.show_calib_macros("")
        if ev in ("reflash_0u_to_1u", "reflash_same_sensor", "reflash_sensor_changed", "reboot_detected", "epoch_bumped"):
            self.ident_pane.invalidate_closed_loop_state(note)
        self._refresh_pipeline_view()

    def on_cmd_disconnected(self) -> None:
        self.trust_cache.on_disconnected()
        self._refresh_pipeline_view()

    def update_live_status_flags(self, status_flags: int) -> None:
        if self.trust_cache.update_live_status_flags(status_flags):
            self._refresh_pipeline_view()

    def on_od_epoch_changed(self, new_epoch: int) -> None:
        kind = self.trust_cache.on_od_epoch_changed(new_epoch)
        if kind is not None:
            self._refresh_pipeline_view()

    def on_soft_reset(self) -> None:
        self.trust_cache.on_soft_reset()
        self._refresh_pipeline_view()

    def _refresh_pipeline_view(self) -> None:
        view = self._caps.pipeline if (self._caps.pipeline is not None) else self.trust_cache.resolve_pipeline(self._caps)
        self.pipeline_pane.render_pipeline(
            view,
            active_step_id=self._active_pipeline_step,
            busy=self.is_running() or bool(self._pipeline_queue),
        )

    # =========================================================================
    # 自适应流水线单步 / 跨引擎一键顺序调度
    # =========================================================================
    def _on_trust_hw_toggled(self, checked: bool) -> None:
        self.trust_cache.set_hw_trusted_override(checked)
        self._refresh_pipeline_view()
        self.sig_trust_changed.emit()

    def _on_reset_trust_cache(self) -> None:
        if self.is_running():
            return
        self.trust_cache.reset_active_board()
        self.pipeline_pane.show_calib_macros("")
        self.sig_status.emit("✓ 已重置当前板卡信任缓存至固件初始声明态")
        self._refresh_pipeline_view()
        self.sig_trust_changed.emit()

    def _on_open_detail_tab(self, tab_idx: int) -> None:
        if 0 <= tab_idx < self.sub_tabs.count() and self.sub_tabs.isTabEnabled(tab_idx):
            self.sub_tabs.setCurrentIndex(tab_idx)

    def _on_pipeline_run_step(self, step_id: str) -> None:
        if self.is_running():
            return
        self._abort_pipeline_flag = False
        self._pipeline_queue = [step_id]
        self._dispatch_next_pipeline_step()

    def _on_pipeline_run_sequence(self) -> None:
        if self.is_running():
            return
        view = self.trust_cache.resolve_pipeline(self._caps)
        if not view.recommended_queue:
            self._refresh_pipeline_view()
            return
        self._abort_pipeline_flag = False
        self._pipeline_queue = list(view.recommended_queue)
        self._dispatch_next_pipeline_step()

    def _dispatch_next_pipeline_step(self) -> None:
        if self._abort_pipeline_flag or not self._pipeline_queue:
            self._pipeline_queue.clear()
            self._active_pipeline_step = None
            self._refresh_pipeline_view()
            return

        view = self.trust_cache.resolve_pipeline(self._caps)
        step_id = self._pipeline_queue.pop(0)
        sv = view.step_by_id(step_id)
        if sv is None or not sv.can_run:
            reason = sv.reason_text if sv is not None else "未知步骤"
            self._pipeline_queue.clear()
            self._active_pipeline_step = None
            self.pipeline_pane.set_live_status("")
            self.sig_status.emit(f"⚠ 流水线暂停于 {step_id}: {reason}")
            self._refresh_pipeline_view()
            return

        self._active_pipeline_step = step_id
        self._refresh_pipeline_view()
        if sv.engine == "bench":
            started = self.suite_pane.start_pipeline_targets([sv.target_id], title=sv.title)
        else:
            started = self.ident_pane.run_pipeline_task(sv.target_id)
        if not started:
            self._pipeline_queue.clear()
            self._active_pipeline_step = None
            self._refresh_pipeline_view()

    # =========================================================================
    # 子引擎回灌与门控镜像
    # =========================================================================
    def _on_bench_case_trust_meta(self, res: Any, meta: Any) -> None:
        if not isinstance(res, bc.CaseResult):
            return
        md = meta if isinstance(meta, dict) else {}
        self.trust_cache.record_bench_case(
            res,
            probed_u_safe_pu=md.get("probed_u_safe_pu"),
            open_curr_verified=md.get("open_curr_verified"),
            dir_sign=md.get("dir_sign"),
            measured_pole_ratio=md.get("measured_pole_ratio"),
            calib_macros_text=str(md.get("calib_macros_text") or ""),
        )
        self._refresh_pipeline_view()
        self.sig_trust_changed.emit()

    def _on_ident_step_updated(self, step_id: str, ok: bool, summary: str, meta: Any) -> None:
        md = meta if isinstance(meta, dict) else {}
        self.trust_cache.record_ident_update(
            step_id,
            ok=ok,
            summary=summary,
            has_rs=md.get("has_rs"),
            has_elec=md.get("has_elec"),
            has_mech=md.get("has_mech"),
            has_cl_verify=md.get("has_cl_verify"),
        )
        self._refresh_pipeline_view()
        self.sig_trust_changed.emit()

    def _on_suite_gate_mirror(self, active: bool, title: str, body: str, choices: Any, is_motion: bool) -> None:
        self._active_gate_owner = "bench" if active else ""
        self.pipeline_pane.set_gate_mirror(active, title, body, choices, is_motion=is_motion)

    def _on_ident_gate_mirror(self, active: bool, title: str, body: str, choices: Any) -> None:
        self._active_gate_owner = "ident" if active else ""
        self.pipeline_pane.set_gate_mirror(active, title, body, choices, is_motion=True)

    def _on_pipeline_gate_answered(self, key: str) -> None:
        owner = self._active_gate_owner
        self._active_gate_owner = ""
        if owner == "bench":
            self.suite_pane.resolve_external_gate(key)
        elif owner == "ident":
            self.ident_pane.resolve_external_gate(key)

    def _on_suite_finished(self, all_ok: bool, summary: str) -> None:
        was_step = self._active_pipeline_step
        self._active_pipeline_step = None
        self.pipeline_pane.set_live_status("")
        if was_step is not None and all_ok and (not self._abort_pipeline_flag) and self._pipeline_queue:
            self._refresh_pipeline_view()
            QTimer.singleShot(80, self._dispatch_next_pipeline_step)
            return
        self._pipeline_queue.clear()
        self._refresh_pipeline_view()
        self.sig_finished.emit(all_ok, summary)

    def _on_ident_finished(self, ok: bool, summary: str) -> None:
        was_step = self._active_pipeline_step
        self._active_pipeline_step = None
        self.pipeline_pane.set_live_status("")
        if was_step == "s4_cl_verify_compare" and ok:
            self.ident_pane.run_compare_if_ready()
        if was_step is not None and ok and (not self._abort_pipeline_flag) and self._pipeline_queue:
            self._refresh_pipeline_view()
            QTimer.singleShot(80, self._dispatch_next_pipeline_step)
            return
        self._pipeline_queue.clear()
        self._refresh_pipeline_view()
        self.sig_finished.emit(ok, summary)

    def _on_sub_running_changed(self, _active: bool) -> None:
        busy = self.is_running()
        # 运行期间保持「向导页 (0)」与当前运行引擎明细页可切换查看，仅禁用另一空闲引擎页防争抢总线
        suite_busy = self.suite_pane.is_running()
        ident_busy = self.ident_pane.is_running()
        self.sub_tabs.setTabEnabled(0, True)
        self.sub_tabs.setTabEnabled(1, (not busy) or suite_busy)
        self.sub_tabs.setTabEnabled(2, (not busy) or ident_busy)
        self._refresh_pipeline_view()
        self.sig_running_changed.emit(busy)

    def is_running(self) -> bool:
        return self.suite_pane.is_running() or self.ident_pane.is_running()

    def set_cmd_linked(self, linked: bool) -> None:
        self.suite_pane.set_cmd_linked(linked)
        self.ident_pane.set_cmd_linked(linked)
        if not linked:
            self.trust_cache.on_disconnected()
        self._refresh_pipeline_view()

    def invalidate_closed_loop_state(self, reason: str) -> None:
        self.ident_pane.invalidate_closed_loop_state(reason)

    def apply_identity(self, ident: bc.SysIdentity | None) -> None:
        self.suite_pane.apply_identity(ident)
        self.ident_pane.apply_identity(ident)
        self._refresh_pipeline_view()

    def set_iq_pull_lim_pu(self, iq_pull_lim_pu: float) -> None:
        self.ident_pane.set_iq_pull_lim_pu(iq_pull_lim_pu)

    def apply_capabilities(self, caps: SessionCapabilities) -> None:
        self._caps = caps
        self.suite_pane.apply_capabilities(caps)
        self.ident_pane.apply_capabilities(caps)
        self._refresh_pipeline_view()

    def apply_theme(self, t: ThemeTokens) -> None:
        self.pipeline_pane.apply_theme(t)
        self.suite_pane.apply_theme(t)
        self.ident_pane.apply_theme(t)

    def abort_running(self, reason: str = "用户触发急停/中止") -> None:
        self._abort_pipeline_flag = True
        self._pipeline_queue.clear()
        if self.suite_pane.is_running():
            self.suite_pane.abort_running(reason)
        if self.ident_pane.is_running():
            self.ident_pane.abort_running(reason)
        self._refresh_pipeline_view()

    def wait_stop(self, timeout_ms: int = 2500) -> None:
        self._abort_pipeline_flag = True
        self._pipeline_queue.clear()
        self.suite_pane.wait_stop(timeout_ms)
        self.ident_pane.wait_stop(timeout_ms)
