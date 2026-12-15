#!/usr/bin/env python3
"""
PMSM Workbench — Tab 4 台架标定与分级功能验收台 (默认单口 CMD 模式)
================================================================================
零算法重复：直接经薄层 `BenchUIAdapter` 复用 `_bench_suite.py` 的全套 L0~L5 验收、
电流极性诊断、霍尔六扇区代数求解、ABZ/ABS 零偏标定与 `.h` 宏汇总能力。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from contextlib import contextmanager
from datetime import datetime
from pathlib import Path
import sys
import threading
import traceback
from typing import Any, Callable, Iterator

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor, QFont, QTextCursor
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
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _bench_suite as bs  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402


# =============================================================================
# 线程隔离 stdout 路由（仅捕获台架工作线程内的 print，零干扰主线程与其他模块）
# =============================================================================
class _ThreadStdoutRouter:
    _lock = threading.Lock()
    _installed = False
    _orig_stdout: Any = None
    _local = threading.local()

    @classmethod
    def _ensure_installed(cls) -> None:
        with cls._lock:
            if not cls._installed:
                cls._orig_stdout = sys.stdout
                sys.stdout = cls()  # type: ignore[assignment]
                cls._installed = True

    def write(self, data: str) -> int:
        sink: Callable[[str], None] | None = getattr(self._local, "sink", None)
        if sink is not None:
            sink(data)
            return len(data)
        if self._orig_stdout is not None:
            return int(self._orig_stdout.write(data))
        return len(data)

    def flush(self) -> None:
        sink: Callable[[str], None] | None = getattr(self._local, "sink", None)
        if sink is None and self._orig_stdout is not None:
            self._orig_stdout.flush()

    def isatty(self) -> bool:
        return False

    @classmethod
    @contextmanager
    def capture(cls, sink: Callable[[str], None]) -> Iterator[None]:
        cls._ensure_installed()
        prev = getattr(cls._local, "sink", None)
        cls._local.sink = sink
        try:
            yield
        finally:
            cls._local.sink = prev


# =============================================================================
# 预设说明与 Qt UI 适配桥
# =============================================================================
_PRESET_ITEMS: tuple[tuple[str, str, str], ...] = (
    ("static", "static — 纯静态协议/基线/压测自检（零发波，~4 s）", "static"),
    ("dryrun", "dryrun — 全套无发波验收（静态 + 手盘/NTC/刹车 + NVM）", "static -> passive -> nvm"),
    ("commission", "commission — 新板/新电机极性核验与传感器标定（输出 .h 宏）", "calib -> torque"),
    ("full", "full — 完整台架分级验收（静态 → 无发波 → NVM → 开环 → 闭环）", "static -> passive -> nvm -> openloop -> closedloop"),
    ("drive", "drive — 驱动全链路复测（开环认证 → 双向转矩 → 速度/位置闭环）", "openloop -> closedloop"),
    ("fault", "fault — 外部故障注入与冷却复位监听（无发波）", "fault"),
    ("custom", "custom — 自定义逗号分隔分组（如 static,nvm 或 calib,closedloop）", ""),
)


class _QtBenchUIAdapter(bs.BenchUIAdapter):
    """将 _bench_suite.BenchRunner 的阻塞询问与进度回调安全桥接到 Qt 主线程。"""

    def __init__(self, widget: BenchWidget) -> None:
        self._w = widget
        self._abort_evt = threading.Event()
        self._abort_reason = "用户触发急停/中止"
        self._early_done_evt = threading.Event()
        self._prompt_evt = threading.Event()
        self._prompt_answer = "q"
        self._prompt_lock = threading.Lock()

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
        self._w.sig_case_done.emit(res)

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
# Tab 4 主控件: BenchWidget
# =============================================================================
class BenchWidget(QWidget):
    """台架标定与分级功能验收面板（默认单口 CMD，直接驱动 `_bench_suite.BenchRunner`）。"""

    sig_status = Signal(str)
    sig_finished = Signal(bool, str)  # all_ok, summary

    # 内部工作线程 → UI 线程信号
    sig_log = Signal(str)
    sig_stage = Signal(str)
    sig_case_start = Signal(str, str, str)
    sig_case_done = Signal(object)  # bc.CaseResult
    sig_live_status = Signal(str)
    sig_calib_macros = Signal(str)
    sig_passive_monitor = Signal(bool, str)
    sig_prompt_req = Signal(str, list, list, bool)
    sig_run_done = Signal(bool, str)

    def __init__(self, modbus: ModbusService, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._cmd_linked = False
        self._running = False
        self._worker: threading.Thread | None = None
        self._adapter: _QtBenchUIAdapter | None = None
        self._row_by_case: dict[str, int] = {}
        self._results: list[bc.CaseResult] = []
        self._gate_buttons: list[QPushButton] = []
        self._gate_is_motion = False
        self._log_chunks: list[str] = []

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
        self._refresh_action_buttons()

    def apply_identity(self, ident: bc.SysIdentity | None) -> None:
        """依据 0xFE00 系统自描述块自动同步电机极对数等台架默认参数。"""
        if ident is not None and ident.pole_pairs > 0:
            self.sp_pole_pairs.setValue(int(ident.pole_pairs))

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

        # --- 1. 顶部模式选择与启停栏 ---
        top = QHBoxLayout()
        top.setSpacing(6)

        top.addWidget(QLabel("验收模式:"))
        self.cb_preset = QComboBox()
        self.cb_preset.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cb_preset.setMinimumContentsLength(22)
        self.cb_preset.setMinimumWidth(230)
        self.cb_preset.view().setMinimumWidth(420)
        for key, label, _ in _PRESET_ITEMS:
            self.cb_preset.addItem(label, key)
        self.cb_preset.currentIndexChanged.connect(self._on_preset_changed)
        top.addWidget(self.cb_preset)

        self.ed_custom = QLineEdit("static,nvm")
        self.ed_custom.setPlaceholderText("逗号分组: static,passive,nvm,openloop,calib,torque,closedloop,fault")
        self.ed_custom.setMinimumWidth(150)
        self.ed_custom.setVisible(False)
        top.addWidget(self.ed_custom)

        self.btn_params = QPushButton("测试参数")
        self.btn_params.setCheckable(True)
        self.btn_params.toggled.connect(lambda c: self.params_frame.setVisible(c))
        top.addWidget(self.btn_params)

        top.addStretch(1)

        self.lbl_mode_hint = QLabel("单口 CMD 模式")
        top.addWidget(self.lbl_mode_hint)

        self.btn_start = QPushButton("▶ 开始验收")
        self.btn_start.setMinimumWidth(98)
        self.btn_start.clicked.connect(self._on_start_clicked)
        top.addWidget(self.btn_start)

        self.btn_abort = QPushButton("⛔ 急停/中止")
        self.btn_abort.setMinimumWidth(98)
        self.btn_abort.setEnabled(False)
        self.btn_abort.clicked.connect(lambda: self.abort_running("点击台架中止按钮"))
        top.addWidget(self.btn_abort)

        self.btn_export = QPushButton("导出报告")
        self.btn_export.clicked.connect(self._on_export_report)
        top.addWidget(self.btn_export)
        root.addLayout(top)

        # --- 2. 可折叠安全激励参数条 ---
        self.params_frame = QFrame()
        self.params_frame.setFrameShape(QFrame.Shape.StyledPanel)
        self.params_frame.setVisible(False)
        play = QHBoxLayout(self.params_frame)
        play.setContentsMargins(8, 5, 8, 5)
        play.setSpacing(8)

        def _dspin(lo: float, hi: float, val: float, step: float, dec: int = 3) -> QDoubleSpinBox:
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setDecimals(dec)
            sp.setSingleStep(step)
            sp.setValue(val)
            sp.setMaximumWidth(80)
            return sp

        play.addWidget(QLabel("开环电压 U_open(PU):"))
        self.sp_u_open = _dspin(0.02, 0.25, 0.08, 0.01)
        play.addWidget(self.sp_u_open)

        play.addWidget(QLabel("转矩验证 Iq(PU):"))
        self.sp_iq_test = _dspin(0.005, 0.20, 0.015, 0.005)
        play.addWidget(self.sp_iq_test)

        play.addWidget(QLabel("速度闭环 Vel(PU):"))
        self.sp_vel_pu = _dspin(0.05, 0.60, 0.20, 0.05, 2)
        play.addWidget(self.sp_vel_pu)

        play.addWidget(QLabel("极对数 pp:"))
        self.sp_pole_pairs = QSpinBox()
        self.sp_pole_pairs.setRange(0, 64)
        self.sp_pole_pairs.setValue(7)
        self.sp_pole_pairs.setMaximumWidth(58)
        self.sp_pole_pairs.setToolTip("默认随 0xFE00 极对数自动同步；填 0 跳过电/机比核验")
        play.addWidget(self.sp_pole_pairs)

        play.addWidget(QLabel("超速护栏(PU):"))
        self.sp_spd_guard = _dspin(0.20, 1.20, 0.60, 0.05, 2)
        play.addWidget(self.sp_spd_guard)

        play.addWidget(QLabel("过流护栏(PU):"))
        self.sp_iq_guard = _dspin(0.05, 1.00, 0.30, 0.05, 2)
        play.addWidget(self.sp_iq_guard)
        play.addStretch(1)
        root.addWidget(self.params_frame)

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
        hdr = self.tbl_cases.horizontalHeader()
        hdr.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(3, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(4, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(5, QHeaderView.ResizeMode.Stretch)
        vsplit.addWidget(self.tbl_cases)

        bottom_split = QSplitter(Qt.Orientation.Horizontal)

        log_pane = QWidget()
        llay = QVBoxLayout(log_pane)
        llay.setContentsMargins(0, 0, 0, 0)
        llay.setSpacing(4)
        lbar = QHBoxLayout()
        lbar.addWidget(QLabel("实时执行日志（复用 _bench_suite.py）"))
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
        self.lbl_macro_title = QLabel("标定结果 C 宏 (Config/motor_preset_profile_a.h)")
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

    def _refresh_action_buttons(self) -> None:
        can_start = self._cmd_linked and (not self._running)
        self.btn_start.setEnabled(can_start)
        self.btn_abort.setEnabled(self._running)
        self.cb_preset.setEnabled(not self._running)
        self.ed_custom.setEnabled(not self._running)
        self.params_frame.setEnabled(not self._running)

    def _on_preset_changed(self) -> None:
        key = str(self.cb_preset.currentData() or "static")
        self.ed_custom.setVisible(key == "custom")

    # =========================================================================
    # 启动与后台执行
    # =========================================================================
    def _on_start_clicked(self) -> None:
        if self._running:
            return
        if not self._modbus.is_connected():
            QMessageBox.warning(self, "未连接 CMD", "请先在顶部连接 CMD (Modbus) 串口。")
            return
        if self._modbus.experiment_active:
            QMessageBox.warning(self, "总线占用", "自动化实验正在执行队列，请等待其结束或急停后再启动标定与验收。")
            return

        drv = self._modbus.driver()
        if drv is None:
            QMessageBox.warning(self, "驱动未就绪", "Modbus 驱动实例为空，请重新连接 CMD 串口。")
            return

        key = str(self.cb_preset.currentData() or "static")
        spec = self.ed_custom.text().strip() if key == "custom" else key
        try:
            groups, auto_prepended = bs.parse_groups_spec(spec)
        except ValueError as exc:
            QMessageBox.warning(self, "分组参数错误", str(exc))
            return

        args = bs.make_default_args(
            u_open=self.sp_u_open.value(),
            iq_test=self.sp_iq_test.value(),
            vel_pu=self.sp_vel_pu.value(),
            pole_pairs=self.sp_pole_pairs.value(),
            spd_guard=self.sp_spd_guard.value(),
            iq_guard=self.sp_iq_guard.value(),
        )

        # 清空上轮 UI 状态
        self._running = True
        self._modbus.experiment_active = True
        self._row_by_case.clear()
        self._results.clear()
        self._log_chunks.clear()
        self.tbl_cases.setRowCount(0)
        self.txt_log.clear()
        self.txt_macros.clear()
        self.macro_pane.setVisible(False)
        self._hide_gate_bar()
        self.passive_bar.setVisible(False)
        self._update_summary_counts()
        self.lbl_live_status.setText("")
        chain_txt = " -> ".join(groups)
        self.lbl_stage_badge.setText(f"执行中: {chain_txt}")
        self._refresh_action_buttons()

        adapter = _QtBenchUIAdapter(self)
        self._adapter = adapter

        if auto_prepended:
            self._on_log_text("[门禁] 检测到闭环分组，已自动前置 L3 开环只读认证 (openloop)。\n")
        self._on_log_text(f"=== 台架验收启动 (默认单口 CMD 模式): {chain_txt} ===\n")
        self.sig_status.emit(f"⏳ 台架验收运行中: {chain_txt}")

        def _worker() -> None:
            all_ok = False
            summary_msg = ""
            runner: bs.BenchRunner | None = None
            try:
                with _ThreadStdoutRouter.capture(lambda s: self.sig_log.emit(s)):
                    runner = bs.BenchRunner(drv, None, args, ui=adapter)
                    ok_snap, msg_snap = runner.capture_snapshot()
                    if not ok_snap:
                        print(f"[FAIL] 入口快照失败: {msg_snap}")
                        summary_msg = f"入口快照失败: {msg_snap}"
                    else:
                        runner.print_identity_card()
                        try:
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
                        with _ThreadStdoutRouter.capture(lambda s: self.sig_log.emit(s)):
                            runner.restore_snapshot()
                    except Exception:
                        pass
                self._modbus.experiment_active = False
                self.sig_run_done.emit(all_ok, summary_msg)

        self._worker = threading.Thread(target=_worker, name="wb-bench-suite", daemon=True)
        self._worker.start()

    # =========================================================================
    # UI 槽函数（运行于 Qt 主线程）
    # =========================================================================
    def _on_log_text(self, text: str) -> None:
        if not text:
            return
        self._log_chunks.append(text)
        cur = self.txt_log.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.insertText(text)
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

    def _on_calib_macros(self, macros_text: str) -> None:
        if not macros_text.strip():
            return
        self.txt_macros.setPlainText(macros_text.strip() + "\n")
        self.macro_pane.setVisible(True)

    def _on_passive_monitor(self, active: bool, hint: str) -> None:
        self.lbl_passive_hint.setText(hint)
        self.passive_bar.setVisible(active)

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

    def _on_prompt_req(self, title: str, lines: list[Any], choices: list[Any], is_motion: bool) -> None:
        self._clear_gate_buttons()
        self._gate_is_motion = bool(is_motion)
        prefix = "⚠ [会启动电机发波]" if is_motion else "[人工确认 / 无发波]"
        self.lbl_gate_title.setText(f"{prefix}  {title}")
        self.lbl_gate_body.setText("\n".join(str(x) for x in lines))
        self._style_gate_bar(self._gate_is_motion)

        for key, label in choices:
            btn = QPushButton(str(label))
            btn.setMinimumHeight(28)
            k_str = str(key)
            btn.clicked.connect(lambda _chk=False, val=k_str: self._on_gate_button_clicked(val))
            self.gate_btn_row.insertWidget(self.gate_btn_row.count() - 1, btn)
            self._gate_buttons.append(btn)
        self.gate_bar.setVisible(True)

    def _on_gate_button_clicked(self, key: str) -> None:
        self._hide_gate_bar()
        if self._adapter is not None:
            self._adapter.resolve_prompt(key)

    def _on_run_done(self, all_ok: bool, summary_msg: str) -> None:
        self._running = False
        self._adapter = None
        self._hide_gate_bar()
        self.passive_bar.setVisible(False)
        self.lbl_live_status.setText("")
        icon = "✓" if all_ok else "⚠"
        self.lbl_stage_badge.setText(f"{icon} 已完成: {summary_msg}")
        self._refresh_action_buttons()
        self.sig_status.emit(f"{icon} 台架验收结束: {summary_msg}")
        self.sig_finished.emit(all_ok, summary_msg)

    def _on_clear_log(self) -> None:
        self._log_chunks.clear()
        self.txt_log.clear()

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
