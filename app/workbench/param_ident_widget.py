#!/usr/bin/env python3
"""
PMSM Workbench — Tab 4 子视图 2：半自动离线电机本体参数辨识台（纯物理量视图）
==============================================================================
职责与设计边界：
  - 面向用户纯粹展示电机本体参数的 **实际物理值（Ω / V / mH / Wb / kg·m² / N·m·s/rad / N·m）**
    与拟合优度 R²，隐去固件内部标幺化过渡量；
  - 激励限幅输入、过程日志与 4 张实测-拟合对比图统一采用直观物理单位（A / V / rpm）；
  - **零配置参数写回**（不修改固件 0x0200..0xFDFF 参数区、不触发 NVM 存盘、不计算 PI/ADRC 控制增益）；
  - 与「台架标定与验收」子视图共用页内非阻塞安全门控条与全局 `Space / Esc` 急停链路。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import deque
from datetime import datetime
import math
from pathlib import Path
import sys
import threading
from typing import Any

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QFont, QShowEvent, QTextCursor
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QSplitter,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _app_paths as ap  # noqa: E402
import _bench_comm as bc  # noqa: E402
import _param_ident as pi  # noqa: E402
from workbench.capabilities import SessionCapabilities  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.ident_runner import (  # noqa: E402
    IdentCallbacks,
    IdentRunConfig,
    IdentSessionState,
    ParamIdentRunner,
)
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import FlowContainer, FlowLayout, ManualNumberEdit, configure_wrap_table  # noqa: E402

# 固定展示的 8 项核心电机本体参数 + 2 项纯闭环动态测试槽位: (key, stage_label, name, symbol, si_unit)
_PARAM_SLOTS: tuple[tuple[str, str, str, str, str], ...] = (
    ("rs", "阶段1 · 静止电阻", "定子单相电阻", "Rs", "Ω"),
    ("v_dead", "阶段1 · 静止电阻", "逆变器等效死区压降", "Vdead", "V"),
    ("ld", "阶段2 · 静止电感", "直轴同步电感", "Ld", "mH"),
    ("lq", "阶段2 · 静止电感", "交轴同步电感", "Lq", "mH"),
    ("flux", "阶段3 · 旋转电磁与机械", "永磁体磁链", "ψf", "Wb"),
    ("inertia", "阶段3 · 旋转电磁与机械", "系统转动惯量", "J", "kg·m²"),
    ("viscous_b", "阶段3 · 旋转电磁与机械", "粘滞摩擦系数", "B", "N·m·s/rad"),
    ("coulomb_tc", "阶段3 · 旋转电磁与机械", "库仑摩擦转矩", "Tc", "N·m"),
    ("verify_cur", "阶段4 · 闭环动态测试", "电流内环带宽与零点", "fc_id", "Hz"),
    ("verify_spd", "阶段4 · 闭环动态测试", "速度外环跟踪与固件 b0", "b0_fw", "1/s"),
)


class ParamIdentWidget(QWidget):
    """半自动离线电机本体参数辨识子视图（纯展示实际物理值 SI，零参数写回）。"""

    sig_status = Signal(str)
    sig_finished = Signal(bool, str)
    sig_running_changed = Signal(bool)
    sig_ident_step_updated = Signal(str, bool, str, object)  # step_id, ok, summary, meta_dict
    sig_gate_mirror = Signal(bool, str, str, object)         # active, title, body, choices
    sig_live_mirror = Signal(str)
    sig_request_trust_hw = Signal()
    sig_jump_to_wizard = Signal()

    # 内部跨线程 Qt 信号
    _sig_log = Signal(str)
    _sig_stage_status = Signal(str)
    _sig_live_telem = Signal(str)
    _sig_gate_req = Signal(str, str, object)  # title, body, choices
    _sig_stage1_done = Signal(object)
    _sig_stage2_done = Signal(object, object)
    _sig_stage3_done = Signal(object)
    _sig_verify_cur_done = Signal(object)
    _sig_verify_spd_done = Signal(object)
    _sig_task_done = Signal(bool, str)

    def __init__(
        self,
        modbus: ModbusService,
        telem: LiveTelemetryEngine | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._telem = telem
        self._ident: bc.SysIdentity | None = None
        self._caps: SessionCapabilities | None = None
        self._iq_pull_lim_pu: float = 0.0
        self._last_synced_scale_sig: tuple[int, int, int, int] | None = None
        self._cmd_linked = False
        self._cmd_disconnected_since_verify = False
        self._last_ident_sig: tuple[int, int, int, int] | None = None
        self._manual_scale_board_key: tuple[int, int] | None = None
        self._prompted_scale_board_key: tuple[int, int] | None = None
        self._cmp_generated_at: str = ""

        self._running = False
        self._active_task: str = ""
        self._worker: threading.Thread | None = None
        self._abort_evt = threading.Event()

        # 非阻塞门控同步对象
        self._gate_evt = threading.Event()
        self._gate_ans = "q"
        self._gate_lock = threading.Lock()
        self._gate_buttons: list[QPushButton] = []

        # 会话辨识结果状态
        self._session = IdentSessionState()
        self._row_by_key: dict[str, int] = {}
        self._active_plot_mode = "rs"  # "rs" | "rl" | "flux" | "mech"

        # 50 ms 合批日志缓冲
        self._log_pending: deque[str] = deque()
        self._log_flush_timer = QTimer(self)
        self._log_flush_timer.setInterval(50)
        self._log_flush_timer.timeout.connect(self._flush_log_pending)

        self._build_ui()

        self._sig_log.connect(self._on_log_line)
        self._sig_stage_status.connect(self._on_stage_status)
        self._sig_live_telem.connect(self._on_live_telem)
        self._sig_gate_req.connect(self._on_gate_requested)
        self._sig_stage1_done.connect(self._on_stage1_result)
        self._sig_stage2_done.connect(self._on_stage2_result)
        self._sig_stage3_done.connect(self._on_stage3_result)
        self._sig_verify_cur_done.connect(self._on_verify_cur_result)
        self._sig_verify_spd_done.connect(self._on_verify_spd_result)
        self._sig_task_done.connect(self._on_task_finished)

        self._sync_cfg_spinboxes_to_scale(force=True)
        self.apply_theme(current_theme())
        self._refresh_scale_banner()
        self._refresh_buttons()

    # =========================================================================
    # 对外协同接口（由宿主 BenchWidget / MainWindow 统一调度）
    # =========================================================================
    def is_running(self) -> bool:
        return self._running

    def abort_running(self, reason: str = "用户触发急停/中止") -> None:
        if not self._running:
            return
        self._abort_evt.set()
        self._resolve_gate("q")
        self._hide_gate_bar()
        self.sig_status.emit(f"⛔ 正在安全中止参数辨识: {reason}")

    def wait_stop(self, timeout_ms: int = 2500) -> None:
        if self._running:
            self.abort_running("上位机退出中止")
        th = self._worker
        if th is not None and th.is_alive() and threading.current_thread() is not th:
            th.join(timeout=max(0.2, timeout_ms / 1000.0))

    def run_pipeline_task(self, task: str) -> bool:
        """供 Tab 4 统一向导调度器启动参数辨识或闭环动态测试，返回是否成功发起。"""
        if self._running:
            return False
        if task == "verify_compare":
            can_v_cur = True if self._caps is None else self._caps.ui.avail_verify_cur
            can_v_spd = True if self._caps is None else self._caps.ui.avail_verify_spd
            if can_v_cur and can_v_spd:
                self._start_task("verify")
            elif can_v_cur:
                self._start_task("verify_cur")
            elif can_v_spd:
                self._start_task("verify_spd")
            else:
                return False
            return self._running
        self._start_task(task)
        return self._running

    def run_compare_if_ready(self) -> bool:
        """若前置辨识与闭环结果已就绪，自动生成显式参数对比报告。"""
        can_cmp, _ = self._can_run_comparison()
        if not can_cmp:
            return False
        self._on_click_compare()
        return self._session.comparison is not None

    def resolve_external_gate(self, key: str) -> None:
        """允许 Tab 4 向导页镜像门控条直接响应确认按钮。"""
        self._on_gate_clicked(key)

    def set_cmd_linked(self, linked: bool) -> None:
        was_linked = self._cmd_linked
        self._cmd_linked = linked
        if was_linked and (not linked):
            if self._session.verify_cur is not None or self._session.verify_spd is not None:
                self._cmd_disconnected_since_verify = True
            self._iq_pull_lim_pu = 0.0
            self._prompted_scale_board_key = None
        self._refresh_scale_banner()
        self._refresh_buttons()

    def set_iq_pull_lim_pu(self, iq_pull_lim_pu: float) -> None:
        """同步板卡当前 0x020E 牵引电流限幅 (PU)，用于锚定默认辨识激励安全上限。"""
        val = float(iq_pull_lim_pu) if iq_pull_lim_pu > 0.0 else 0.0
        if abs(val - self._iq_pull_lim_pu) < 1e-4:
            return
        self._iq_pull_lim_pu = val
        self._sync_cfg_spinboxes_to_scale(force=False)

    def invalidate_closed_loop_state(self, reason: str = "检测到板卡参数环境变更") -> None:
        """板卡重连、软复位或对象字典修改时：保留电机本体辨识参数 (①~③)，清空旧固件闭环测试与对比报告。"""
        if self._running:
            return
        had_cl = (
            self._session.verify_cur is not None
            or self._session.verify_spd is not None
            or self._session.comparison is not None
        )
        self._session.verify_cur = None
        self._session.verify_spd = None
        if self._session.raw_archives is not None:
            self._session.raw_archives.pop("verify_cur_cl", None)
            self._session.raw_archives.pop("verify_spd_cl", None)
            self._clear_comparison_ui()
        if had_cl:
            self._reset_param_rows(("verify_cur", "verify_spd"), f"待重测（{reason}，请重新执行「④ 闭环动态测试」）")
            self._on_log_line(
                f"[状态同步] {reason}：已保留电机本体辨识参数 (①~③)，并重置旧固件闭环测试与对比结果；"
                f"请重新执行「④ 闭环动态测试」后再点击「⑤ 参数对比分析」。"
            )
            self._flush_log_pending()
            self.lbl_stage_status.setText(f"已保留电机辨识结果 — {reason}，请重跑「④ 闭环动态测试」后点击「⑤ 参数对比分析」")
        self._refresh_buttons()

    def apply_identity(self, ident: bc.SysIdentity | None) -> None:
        if ident is not None:
            new_sig = (int(ident.uid32), int(ident.od_schema_hash), int(ident.fw_ver), int(ident.pole_pairs))
            if self._cmd_disconnected_since_verify:
                self._cmd_disconnected_since_verify = False
                self.invalidate_closed_loop_state("检测到板卡重新连接")
            elif self._last_ident_sig is not None and self._last_ident_sig != new_sig:
                self.invalidate_closed_loop_state("检测到固件版本或字典变更")
            self._last_ident_sig = new_sig
        self._ident = ident
        if ident is not None:
            board_key = (int(ident.board_tag), int(ident.uid32))
            missing = pi.missing_fw_scale_fields(ident)
            if not missing:
                self._clear_all_manual_scale_edits()
                self._manual_scale_board_key = board_key
                self._prompted_scale_board_key = None
            elif self._manual_scale_board_key != board_key:
                self._clear_all_manual_scale_edits()
                self._manual_scale_board_key = board_key
                self._prompted_scale_board_key = None
        self._sync_cfg_spinboxes_to_scale(force=False)
        self._refresh_scale_banner()
        self._recompute_displayed_si()
        self._refresh_buttons()
        QTimer.singleShot(0, self._maybe_prompt_missing_scale)

    def showEvent(self, event: QShowEvent) -> None:
        super().showEvent(event)
        QTimer.singleShot(0, self._maybe_prompt_missing_scale)

    def apply_capabilities(self, caps: SessionCapabilities) -> None:
        self._caps = caps
        self.set_cmd_linked(bool(caps.links.cmd_connected))
        if caps.identity is not None:
            self._ident = caps.identity
            self._sync_cfg_spinboxes_to_scale(force=False)
        self._refresh_scale_banner()
        self._recompute_displayed_si()
        self._refresh_buttons()

    # =========================================================================
    # UI 构建
    # =========================================================================
    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # --- 1. 顶部操作栏（流式折行，窄屏零横向溢出）---
        top = FlowLayout(margin=0, h_spacing=6, v_spacing=4)

        self.btn_run_all = QPushButton("▶ 全流程向导辨识")
        self.btn_run_all.setMinimumWidth(126)
        self.btn_run_all.setToolTip("依次执行：阶段1(静止电阻) → 阶段2(静止电感) → 人工安全确认 → 阶段3(空载旋转磁链与惯量)")
        self.btn_run_all.clicked.connect(lambda: self._start_task("all"))
        top.addWidget(self.btn_run_all)

        self.btn_s1 = QPushButton("① 静止电阻 (Rs)")
        self.btn_s1.setToolTip("LOCK_AXIS (0°) 多台阶直流回归分离定子电阻 Rs (Ω) 与逆变器死区压降 Vdead (V)")
        self.btn_s1.clicked.connect(lambda: self._start_task("stage1"))
        top.addWidget(self.btn_s1)

        self.btn_s2 = QPushButton("② 静止电感 (Ld/Lq)")
        self.btn_s2.setToolTip("基于已测 Rs 施加欧姆自限流 D/Q 轴电压脉冲，20 kHz 暂态拟合 Ld 与 Lq (mH)")
        self.btn_s2.clicked.connect(lambda: self._start_task("stage2"))
        top.addWidget(self.btn_s2)

        self.btn_s3 = QPushButton("③ 旋转磁链与惯量 (ψf/J/B)")
        self.btn_s3.setToolTip("有角换相电压直驱 (MODE_VOLTAGE) 空载正向多台阶运行，辨识 ψf (Wb)、J (kg·m²)、B 与 Tc（需人工确认空载）")
        self.btn_s3.clicked.connect(lambda: self._start_task("stage3"))
        top.addWidget(self.btn_s3)

        self.btn_verify = QPushButton("④ 闭环动态测试")
        self.btn_verify.setToolTip(
            "零参数写回：依次以力矩闭环 (MODE_TORQUE) 与速度闭环 (MODE_VELOCITY) 实测当前固件闭环阶跃响应，\n"
            "并反解固件当前生效的电流环零点 τe_fw 与速度环机电增益 b0_fw（不做自动对比）"
        )
        self.btn_verify.clicked.connect(self._on_click_verify)
        top.addWidget(self.btn_verify)

        self.btn_compare = QPushButton("⑤ 参数对比分析")
        self.btn_compare.setEnabled(False)
        self.btn_compare.clicked.connect(self._on_click_compare)
        top.addWidget(self.btn_compare)

        self.btn_cfg = QPushButton("激励限幅")
        self.btn_cfg.setCheckable(True)
        self.btn_cfg.toggled.connect(lambda c: self.cfg_frame.setVisible(c))
        top.addWidget(self.btn_cfg)

        self.lbl_readonly_tag = QLabel("只读辨识 · 零参数写回")
        self.lbl_readonly_tag.setToolTip("全程仅通过域 1 运行指令采数拟合，不改写固件任何配置参数，亦不触发 NVM 脏态")
        top.addWidget(self.lbl_readonly_tag)

        self.btn_abort = QPushButton("⛔ 急停/中止")
        self.btn_abort.setMinimumWidth(94)
        self.btn_abort.setEnabled(False)
        self.btn_abort.setVisible(False)
        self.btn_abort.clicked.connect(lambda: self.abort_running("点击参数辨识中止按钮"))
        top.addWidget(self.btn_abort)

        self.btn_copy = QPushButton("复制结果表")
        self.btn_copy.setEnabled(False)
        self.btn_copy.setVisible(False)
        self.btn_copy.clicked.connect(self._on_copy_table)
        top.addWidget(self.btn_copy)

        self.btn_save_npz = QPushButton("保存录波 (.npz)")
        self.btn_save_npz.setEnabled(False)
        self.btn_save_npz.setVisible(False)
        self.btn_save_npz.clicked.connect(self._on_save_npz)
        top.addWidget(self.btn_save_npz)
        root.addLayout(top)

        # --- 2. 硬件物理量程展示条（允许自动折行）---
        self.scale_frame = QFrame()
        self.scale_frame.setObjectName("IdentScaleFrame")
        self.scale_frame.setFrameShape(QFrame.Shape.StyledPanel)
        slay = QVBoxLayout(self.scale_frame)
        slay.setContentsMargins(8, 4, 8, 4)
        slay.setSpacing(4)

        self.lbl_scale_info = QLabel("硬件物理量程: 等待连接 CMD + DATA 通道...")
        self.lbl_scale_info.setWordWrap(True)
        slay.addWidget(self.lbl_scale_info)

        self.manual_scale_box = QWidget()
        mlay = FlowLayout(self.manual_scale_box, margin=0, h_spacing=8, v_spacing=4)

        self._manual_field_widgets: dict[str, tuple[QLabel, ManualNumberEdit]] = {}

        def _add_manual_field(
            fkey: str,
            caption: str,
            min_v: float,
            max_v: float,
            tip: str,
            *,
            is_int: bool = False,
            width: int = 78,
        ) -> ManualNumberEdit:
            pair = QWidget()
            pl = QHBoxLayout(pair)
            pl.setContentsMargins(0, 0, 0, 0)
            pl.setSpacing(4)
            lbl = QLabel(caption)
            ed = ManualNumberEdit(
                min_val=min_v,
                max_val=max_v,
                placeholder="待填入",
                is_int=is_int,
                width=width,
            )
            ed.setToolTip(tip)
            ed.valueChanged.connect(lambda _v: self._on_manual_scale_live_banner())
            ed.editingFinished.connect(self._on_manual_scale_committed)
            pl.addWidget(lbl)
            pl.addWidget(ed)
            mlay.addWidget(pair)
            self._manual_field_widgets[fkey] = (lbl, ed)
            return ed

        self.sp_manual_foc = _add_manual_field(
            "foc_hz", "控制频率(Hz):", 500.0, 200000.0, "固件未提供 0xFE14 时必填：FOC 控制中断频率 (Hz)", is_int=True, width=76
        )
        self.sp_manual_pp = _add_manual_field(
            "pole_pairs", "极对数 p:", 1.0, 128.0, "固件未提供 0xFE16 时必填：电机转子极对数 p", is_int=True, width=62
        )
        self.sp_manual_vbus = _add_manual_field(
            "vbus", "额定母压(V):", 3.0, 1200.0, "固件未提供 0xFE26 时必填：板卡额定母线电压 (V)", width=78
        )
        self.sp_manual_ibase = _add_manual_field(
            "ibase", "电流量程(A):", 0.1, 2000.0, "固件未提供 0xFE28 时必填：板卡相电流标幺基准峰值 (A)", width=78
        )
        self.sp_manual_rpm = _add_manual_field(
            "spd_base", "转速量程(rpm):", 10.0, 100000.0, "固件未提供 0xFE18 时必填：机械转速标幺基准 (rpm)", is_int=True, width=76
        )

        self.manual_scale_box.setVisible(False)
        slay.addWidget(self.manual_scale_box)
        root.addWidget(self.scale_frame)

        # --- 3. 可折叠物理单位安全激励限幅配置条 (流式折行) ---
        self.cfg_frame = QFrame()
        self.cfg_frame.setFrameShape(QFrame.Shape.StyledPanel)
        self.cfg_frame.setVisible(False)
        clay = FlowLayout(self.cfg_frame, margin=6, h_spacing=10, v_spacing=4)

        def _dspin(lo: float, hi: float, val: float, step: float, dec: int = 2) -> QDoubleSpinBox:
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setDecimals(dec)
            sp.setSingleStep(step)
            sp.setValue(val)
            sp.setMaximumWidth(82)
            return sp

        def _add_cfg_pair(text: str, sp: QDoubleSpinBox) -> None:
            w = QWidget()
            hl = QHBoxLayout(w)
            hl.setContentsMargins(0, 0, 0, 0)
            hl.setSpacing(4)
            hl.addWidget(QLabel(text))
            hl.addWidget(sp)
            clay.addWidget(w)

        self.sp_target_i_a = _dspin(0.05, 500.0, 3.00, 0.25, 2)
        _add_cfg_pair("测试目标电流(A):", self.sp_target_i_a)

        self.sp_max_u_v = _dspin(0.20, 600.0, 5.00, 0.50, 2)
        _add_cfg_pair("静止相压上限(V):", self.sp_max_u_v)

        self.sp_max_spd_rpm = _dspin(30.0, 60000.0, 480.0, 50.0, 0)
        _add_cfg_pair("旋转最高转速(rpm):", self.sp_max_spd_rpm)

        self.sp_spd_guard_rpm = _dspin(50.0, 80000.0, 650.0, 50.0, 0)
        _add_cfg_pair("超速护栏(rpm):", self.sp_spd_guard_rpm)

        self.sp_i_guard_a = _dspin(0.10, 1000.0, 10.00, 0.50, 2)
        _add_cfg_pair("过流护栏(A):", self.sp_i_guard_a)

        self.chk_q_locked = QCheckBox("转轴已机械锁紧 (测 Lq 加长脉宽)")
        clay.addWidget(self.chk_q_locked)
        root.addWidget(self.cfg_frame)

        # --- 4. 非阻塞页内安全门控确认条（进入阶段 3 空载旋转前亮起）---
        self.gate_bar = QFrame()
        self.gate_bar.setObjectName("IdentGateBar")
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

        # --- 4b. 全局信任策略提示条（受 0U 硬锁或极性信任门控时显示）---
        self.policy_banner = QFrame()
        self.policy_banner.setObjectName("IdentPolicyBanner")
        self.policy_banner.setVisible(False)
        pbl = QHBoxLayout(self.policy_banner)
        pbl.setContentsMargins(10, 5, 10, 5)
        pbl.setSpacing(8)
        self.lbl_policy_banner = QLabel("")
        self.lbl_policy_banner.setWordWrap(True)
        pbl.addWidget(self.lbl_policy_banner, 1)
        self.btn_policy_trust = QPushButton("✓ 信任已标定硬件")
        self.btn_policy_trust.clicked.connect(self.sig_request_trust_hw.emit)
        pbl.addWidget(self.btn_policy_trust)
        self.btn_policy_wizard = QPushButton("前往向导 ↗")
        self.btn_policy_wizard.clicked.connect(self.sig_jump_to_wizard.emit)
        pbl.addWidget(self.btn_policy_wizard)
        root.addWidget(self.policy_banner)

        # --- 5. 实时执行阶段与物理遥测状态条 ---
        srow = QHBoxLayout()
        srow.setSpacing(10)
        self.lbl_stage_status = QLabel("就绪 — 连接 CMD + DATA 后可分步或一键辨识电机本体物理参数")
        self.lbl_stage_status.setWordWrap(True)
        srow.addWidget(self.lbl_stage_status, 1)
        self.lbl_live_telem = QLabel("")
        srow.addWidget(self.lbl_live_telem)
        root.addLayout(srow)

        # --- 6. 主工作区：上（双视图切换：实测参数表 / 显式对比分析表）+ 下（左物理单位检验图 + 右执行日志）---
        vsplit = QSplitter(Qt.Orientation.Vertical)

        upper_pane = QWidget()
        ulay = QVBoxLayout(upper_pane)
        ulay.setContentsMargins(0, 0, 0, 0)
        ulay.setSpacing(4)

        uhdr_box = FlowContainer(margin=0, h_spacing=6, v_spacing=4)
        uhdr = uhdr_box.flow
        uhdr.addWidget(QLabel("结果视图:"))
        self.btn_view_meas = QPushButton("📋 辨识与闭环实测 (10项)")
        self.btn_view_meas.setCheckable(True)
        self.btn_view_meas.setChecked(True)
        self.btn_view_meas.clicked.connect(lambda: self._switch_upper_view(0))
        uhdr.addWidget(self.btn_view_meas)

        self.btn_view_cmp = QPushButton("⚖ 固件 vs 辨识对比分析 (待点击⑤)")
        self.btn_view_cmp.setCheckable(True)
        self.btn_view_cmp.setEnabled(False)
        self.btn_view_cmp.clicked.connect(lambda: self._switch_upper_view(1))
        uhdr.addWidget(self.btn_view_cmp)

        self.lbl_cmp_hint = QLabel("完成 ①~③ 参数辨识与 ④ 闭环动态测试后，点击顶栏「⑤ 参数对比分析」显式生成对照报告")
        uhdr.addWidget(self.lbl_cmp_hint)
        ulay.addWidget(uhdr_box)

        self.upper_stack = QStackedWidget()
        self.upper_stack.setMinimumHeight(140)

        self.tbl_params = QTableWidget(len(_PARAM_SLOTS), 6)
        self.tbl_params.setHorizontalHeaderLabels(
            ["测试阶段", "参数 / 指标名称", "符号", "实际物理值", "拟合优度 R²", "实测说明"]
        )
        self.tbl_params.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_params.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_params.verticalHeader().setVisible(False)
        self.tbl_params.setMinimumHeight(0)
        self.tbl_params.cellClicked.connect(self._on_param_row_clicked)
        self._params_tbl_adapter = configure_wrap_table(
            self.tbl_params,
            [(112, 13), (120, 15), (48, 6), (98, 12), (72, 9), (220, 45)],
            min_row_h=26,
        )
        self._init_param_table_rows()
        self.upper_stack.addWidget(self.tbl_params)

        self.tbl_compare = QTableWidget(0, 6)
        self.tbl_compare.setHorizontalHeaderLabels(
            [
                "对比维度",
                "固件当前生效值 (闭环反解)",
                "电机辨识基准值 (开环实测)",
                "相对偏差",
                "闭环动态实测佐证",
                "评估结论与调参建议",
            ]
        )
        self.tbl_compare.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_compare.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_compare.verticalHeader().setVisible(False)
        self.tbl_compare.setMinimumHeight(0)
        self.tbl_compare.cellClicked.connect(self._on_compare_row_clicked)
        self._compare_tbl_adapter = configure_wrap_table(
            self.tbl_compare,
            [(125, 16), (135, 18), (135, 18), (64, 8), (145, 20), (150, 20)],
            min_row_h=34,
        )
        self.upper_stack.addWidget(self.tbl_compare)

        ulay.addWidget(self.upper_stack, 1)
        vsplit.addWidget(upper_pane)

        bsplit = QSplitter(Qt.Orientation.Horizontal)

        # 左下：实测 vs 物理模型拟合检验曲线（全物理单位坐标轴）
        plot_pane = QWidget()
        play = QVBoxLayout(plot_pane)
        play.setContentsMargins(0, 0, 0, 0)
        play.setSpacing(4)

        pbar = FlowLayout(margin=0, h_spacing=5, v_spacing=4)
        pbar.addWidget(QLabel("拟合检验视图:"))
        self._plot_btns: dict[str, QPushButton] = {}
        for pkey, plabel in (
            ("rs", "① Rs 直流回归"),
            ("rl", "② Ld/Lq 脉冲暂态"),
            ("flux", "③ ψf 反电势回归"),
            ("mech", "④ J/B 转速重构"),
            ("cl_cur", "⑤ 电流环闭环"),
            ("cl_spd", "⑥ 速度环/b0"),
        ):
            b = QPushButton(plabel)
            b.setCheckable(True)
            b.setChecked(pkey == "rs")
            b.clicked.connect(lambda _c=False, k=pkey: self._switch_plot_mode(k))
            pbar.addWidget(b)
            self._plot_btns[pkey] = b
        play.addLayout(pbar)

        self.plot_widget = pg.PlotWidget()
        self.plot_widget.setMenuEnabled(False)
        self.plot_widget.showGrid(x=True, y=True, alpha=0.25)
        self.plot_legend = self.plot_widget.addLegend(offset=(10, 8))
        play.addWidget(self.plot_widget, 1)
        bsplit.addWidget(plot_pane)

        # 右下：实时执行日志
        log_pane = QWidget()
        llay = QVBoxLayout(log_pane)
        llay.setContentsMargins(0, 0, 0, 0)
        llay.setSpacing(4)
        lbar = QHBoxLayout()
        lbar.addWidget(QLabel("辨识过程日志"))
        lbar.addStretch(1)
        self.btn_clear = QPushButton("清空")
        self.btn_clear.clicked.connect(self._on_clear_results)
        lbar.addWidget(self.btn_clear)
        llay.addLayout(lbar)

        mono_font = QFont("Menlo" if sys.platform == "darwin" else "Consolas", 10 if sys.platform == "win32" else 11)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(3000)
        self.txt_log.setFont(mono_font)
        llay.addWidget(self.txt_log, 1)
        bsplit.addWidget(log_pane)

        bsplit.setSizes([640, 520])
        vsplit.addWidget(bsplit)
        vsplit.setSizes([284, 310])
        root.addWidget(vsplit, 1)

    def _init_param_table_rows(self) -> None:
        self._row_by_key.clear()
        for row, (key, stage_lbl, name, sym, si_u) in enumerate(_PARAM_SLOTS):
            self._row_by_key[key] = row
            self.tbl_params.setItem(row, 0, QTableWidgetItem(stage_lbl))
            self.tbl_params.setItem(row, 1, QTableWidgetItem(name))
            self.tbl_params.setItem(row, 2, QTableWidgetItem(sym))
            self.tbl_params.setItem(row, 3, QTableWidgetItem(f"— ({si_u})"))
            self.tbl_params.setItem(row, 4, QTableWidgetItem("—"))
            wait_txt = "待测试（点击「④ 闭环动态测试」测量当前固件闭环响应）" if key.startswith("verify_") else "待辨识"
            self.tbl_params.setItem(row, 5, QTableWidgetItem(wait_txt))

    def _reset_param_rows(self, keys: tuple[str, ...], wait_txt: str | None = None) -> None:
        """将指定参数槽位的表格行恢复为空态占位显示（清除旧物理值、R² 着色与旧说明）。"""
        slot_by_key = {k: (stage_lbl, name, sym, si_u) for k, stage_lbl, name, sym, si_u in _PARAM_SLOTS}
        for key in keys:
            row = self._row_by_key.get(key)
            meta = slot_by_key.get(key)
            if row is None or meta is None:
                continue
            stage_lbl, name, sym, si_u = meta
            if wait_txt is None:
                txt = "待测试（点击「④ 闭环动态测试」测量当前固件闭环响应）" if key.startswith("verify_") else "待辨识"
            else:
                txt = wait_txt
            self.tbl_params.setItem(row, 0, QTableWidgetItem(stage_lbl))
            self.tbl_params.setItem(row, 1, QTableWidgetItem(name))
            self.tbl_params.setItem(row, 2, QTableWidgetItem(sym))
            self.tbl_params.setItem(row, 3, QTableWidgetItem(f"— ({si_u})"))
            self.tbl_params.setItem(row, 4, QTableWidgetItem("—"))
            self.tbl_params.setItem(row, 5, QTableWidgetItem(txt))

    def _prepare_session_for_task(self, task: str) -> None:
        """启动任务前按所选范围清空对应表格行、会话结果与原始录波缓存，杜绝新旧轮次数据混杂。"""
        self._clear_comparison_ui()
        arch = self._session.raw_archives

        if task == "all":
            self._session.stage1 = None
            self._session.stage2_d = None
            self._session.stage2_q = None
            self._session.stage3 = None
            if arch is not None:
                arch.pop("stage1_rs", None)
                arch.pop("stage2_rl", None)
                arch.pop("stage3_rot", None)
            self._reset_param_rows(("rs", "v_dead"), "辨识进行中...")
            self._reset_param_rows(("ld", "lq", "flux", "inertia", "viscous_b", "coulomb_tc"), "待辨识")
            self._switch_plot_mode("rs")

        elif task == "stage1":
            self._session.stage1 = None
            if arch is not None:
                arch.pop("stage1_rs", None)
            self._reset_param_rows(("rs", "v_dead"), "辨识进行中...")
            self._switch_plot_mode("rs")

        elif task == "stage1_2":
            self._session.stage1 = None
            self._session.stage2_d = None
            self._session.stage2_q = None
            if arch is not None:
                arch.pop("stage1_rs", None)
                arch.pop("stage2_rl", None)
            self._reset_param_rows(("rs", "v_dead"), "辨识进行中...")
            self._reset_param_rows(("ld", "lq"), "待辨识")
            self._switch_plot_mode("rs")

        elif task == "stage2":
            need_s1 = self._session.stage1 is None or (not self._session.stage1.ok)
            if need_s1:
                self._session.stage1 = None
                if arch is not None:
                    arch.pop("stage1_rs", None)
                self._reset_param_rows(("rs", "v_dead"), "辨识进行中...")
            self._session.stage2_d = None
            self._session.stage2_q = None
            if arch is not None:
                arch.pop("stage2_rl", None)
            self._reset_param_rows(("ld", "lq"), "待辨识" if need_s1 else "辨识进行中...")
            self._switch_plot_mode("rs" if need_s1 else "rl")

        elif task == "stage3":
            self._session.stage3 = None
            if arch is not None:
                arch.pop("stage3_rot", None)
            self._reset_param_rows(("flux", "inertia", "viscous_b", "coulomb_tc"), "辨识进行中...")
            self._switch_plot_mode("mech")

        elif task == "verify":
            self._session.verify_cur = None
            self._session.verify_spd = None
            if arch is not None:
                arch.pop("verify_cur_cl", None)
                arch.pop("verify_spd_cl", None)
            self._reset_param_rows(("verify_cur",), "测试进行中...")
            self._reset_param_rows(("verify_spd",), "待测试")
            self._switch_plot_mode("cl_cur")

        elif task == "verify_cur":
            self._session.verify_cur = None
            if arch is not None:
                arch.pop("verify_cur_cl", None)
            self._reset_param_rows(("verify_cur",), "测试进行中...")
            self._switch_plot_mode("cl_cur")

        elif task == "verify_spd":
            self._session.verify_spd = None
            if arch is not None:
                arch.pop("verify_spd_cl", None)
            self._reset_param_rows(("verify_spd",), "测试进行中...")
            self._switch_plot_mode("cl_spd")

    def _switch_upper_view(self, index: int) -> None:
        if index == 1 and self._session.comparison is None:
            index = 0
        self.upper_stack.setCurrentIndex(index)
        self.btn_view_meas.setChecked(index == 0)
        self.btn_view_cmp.setChecked(index == 1)

    def _clear_comparison_ui(self) -> None:
        self._session.comparison = None
        self._cmp_generated_at = ""
        self.tbl_compare.setRowCount(0)
        self.btn_view_cmp.setEnabled(False)
        self.btn_view_cmp.setText("⚖ 固件 vs 辨识对比分析 (待点击⑤)")
        self.lbl_cmp_hint.setText("完成 ①~③ 参数辨识与 ④ 闭环动态测试后，点击顶栏「⑤ 参数对比分析」显式生成对照报告")
        self._switch_upper_view(0)

    # =========================================================================
    # 硬件量程同步、主题与动态门控
    # =========================================================================
    def _clear_all_manual_scale_edits(self) -> None:
        for _lbl, ed in self._manual_field_widgets.values():
            ed.blockSignals(True)
            ed.clear_value()
            ed.blockSignals(False)

    def _unfilled_manual_scale_fields(self) -> list[tuple[str, str]]:
        """返回固件未提供且用户尚未手动填入合法数值的字段列表。"""
        if self._ident is None:
            return []
        unfilled: list[tuple[str, str]] = []
        for fkey, flabel in pi.missing_fw_scale_fields(self._ident):
            pair = self._manual_field_widgets.get(fkey)
            if pair is not None and (not pair[1].has_valid_value()):
                unfilled.append((fkey, flabel))
        return unfilled

    def _focus_first_unfilled_scale_edit(self) -> None:
        for fkey, _flabel in self._unfilled_manual_scale_fields():
            pair = self._manual_field_widgets.get(fkey)
            if pair is not None:
                pair[1].setFocus()
                pair[1].selectAll()
                return

    def _maybe_prompt_missing_scale(self) -> None:
        if not self.isVisible() or (not self._modbus.is_connected()) or self._ident is None:
            return
        unfilled = self._unfilled_manual_scale_fields()
        if not unfilled:
            return
        board_key = (int(self._ident.board_tag), int(self._ident.uid32))
        if self._prompted_scale_board_key == board_key:
            return
        self._prompted_scale_board_key = board_key
        names = "、".join(lbl for _, lbl in unfilled)
        QMessageBox.warning(
            self,
            "未从固件读到完整物理量程",
            f"当前固件未通过自描述寄存器提供：{names}。\n\n"
            f"已在页面顶部参数栏标红提示，请手动填入板卡真实物理量程后再执行参数辨识。",
        )
        self._focus_first_unfilled_scale_edit()

    def _current_scale(self) -> pi.BaseScale:
        vbase_manual = (self.sp_manual_vbus.value() / math.sqrt(3.0)) if self.sp_manual_vbus.has_valid_value() else 0.0
        ibase_manual = self.sp_manual_ibase.value() if self.sp_manual_ibase.has_valid_value() else 0.0
        rpm_manual = self.sp_manual_rpm.value() if self.sp_manual_rpm.has_valid_value() else 0.0
        pp_manual = self.sp_manual_pp.int_value() if self.sp_manual_pp.has_valid_value() else 0
        foc_manual = self.sp_manual_foc.value() if self.sp_manual_foc.has_valid_value() else 0.0
        return pi.BaseScale.from_identity(
            self._ident,
            manual_vbase_v=vbase_manual,
            manual_ibase_a=ibase_manual,
            manual_spd_base_rpm=rpm_manual,
            manual_pole_pairs=pp_manual,
            manual_foc_hz=foc_manual,
        )

    def _sync_cfg_spinboxes_to_scale(self, *, force: bool = False) -> None:
        """当板卡物理量程或牵引电流限幅变化时，按安全比例同步激励限幅框的物理上下限与默认值 (A / V / rpm)。"""
        sc = self._current_scale()
        if not sc.is_valid_si:
            return
        iq_lim_m = int(round(self._iq_pull_lim_pu * 1000))
        sig = (int(round(sc.vbase_v * 1000)), int(round(sc.ibase_a * 1000)), int(round(sc.spd_base_rpm)), iq_lim_m)
        if (not force) and self._last_synced_scale_sig == sig:
            return
        self._last_synced_scale_sig = sig

        ib = max(0.2, sc.ibase_a)
        vb = max(0.5, sc.vbase_v)
        nb = max(60.0, sc.spd_base_rpm)

        # 默认测试目标电流同时锚定 AFE 量程 (0.15*IBASE) 与板卡牵引电流限幅 (0.55*IQ_PULL_LIM，缺省封顶 3.0 A)，
        # 避免高量程板卡 (如 33.5 A 交叉带 / 100 A 逆变器) 把小功率台架直流电源拉入限流欠压。
        iq_lim_a = (self._iq_pull_lim_pu * ib) if self._iq_pull_lim_pu > 0.0 else 0.0
        lo_i = round(0.02 * ib, 3)
        hi_i = round(0.40 * ib, 2)
        cap_i = (0.55 * iq_lim_a) if iq_lim_a > 0.0 else 3.00
        def_i = max(lo_i, min(hi_i, min(0.15 * ib, cap_i)))
        self.sp_target_i_a.setRange(lo_i, hi_i)
        self.sp_target_i_a.setValue(round(def_i, 2))

        self.sp_max_u_v.setRange(round(0.04 * vb, 2), round(0.50 * vb, 2))
        self.sp_max_u_v.setValue(round(0.18 * vb, 2))

        self.sp_max_spd_rpm.setRange(round(0.18 * nb, 0), round(0.75 * nb, 0))
        self.sp_max_spd_rpm.setValue(round(0.48 * nb, 0))

        self.sp_spd_guard_rpm.setRange(round(0.25 * nb, 0), round(1.05 * nb, 0))
        self.sp_spd_guard_rpm.setValue(round(0.65 * nb, 0))

        lo_g = round(0.06 * ib, 2)
        hi_g = round(0.80 * ib, 2)
        cap_g = max(2.0 * iq_lim_a, 3.0 * def_i) if iq_lim_a > 0.0 else max(10.0, 3.0 * def_i)
        def_g = max(lo_g, min(hi_g, min(0.50 * ib, cap_g)))
        self.sp_i_guard_a.setRange(lo_g, hi_g)
        self.sp_i_guard_a.setValue(round(def_g, 2))

    def _refresh_scale_banner(self) -> None:
        t = current_theme()
        cmd_ok = self._modbus.is_connected()
        if not cmd_ok or self._ident is None:
            self.manual_scale_box.setVisible(False)
            self.scale_frame.setStyleSheet("")
            self.lbl_scale_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
            self.lbl_scale_info.setText("硬件物理量程: 未连接板卡（连接 CMD 后自动从固件自描述区读取）")
            return

        fw_missing = pi.missing_fw_scale_fields(self._ident)
        missing_keys = {k for k, _ in fw_missing}
        for fkey, (lbl_w, ed_w) in self._manual_field_widgets.items():
            need_manual = fkey in missing_keys
            lbl_w.setVisible(need_manual)
            ed_w.setVisible(need_manual)
            if need_manual:
                missing_val = not ed_w.has_valid_value()
                lbl_w.setStyleSheet(
                    f"color:{t.err_fg if missing_val else t.text_primary}; font-weight:700; font-size:11.5px; border:none;"
                )
                ed_w.apply_alert_style(t, missing=missing_val)

        sc = self._current_scale()
        dt_txt = f" | 硬件死区 {sc.pwm_deadtime_ns} ns" if sc.pwm_deadtime_ns > 0 else ""

        if not fw_missing:
            # 固件已完整提供全部基准参数：隐藏全部输入框，纯展示单行只读参数
            self.manual_scale_box.setVisible(False)
            self.scale_frame.setStyleSheet("")
            self.lbl_scale_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
            self.lbl_scale_info.setText(
                f"硬件物理量程 (固件自描述): 控制频率 {sc.foc_freq_hz:.0f} Hz | 极对数 p = {sc.pole_pairs} | "
                f"额定母压 ≈ {sc.v_rated_bus_v:.2f} V (相电压量程 {sc.vbase_v:.2f} V) | "
                f"相电流量程 {sc.ibase_a:.2f} A | 转速量程 {sc.spd_base_rpm:.0f} rpm{dt_txt}"
            )
            return

        self.manual_scale_box.setVisible(True)
        unfilled = self._unfilled_manual_scale_fields()
        if unfilled:
            miss_txt = "、".join(lbl for _, lbl in unfilled)
            fw_parts: list[str] = []
            if self._ident.foc_freq_hz > 0:
                fw_parts.append(f"控制频率 {self._ident.foc_freq_hz} Hz")
            if self._ident.pole_pairs > 0:
                fw_parts.append(f"极对数 p = {self._ident.pole_pairs}")
            if self._ident.vbase_mv > 0:
                fw_parts.append(f"额定母压 ≈ {self._ident.vbase_v * math.sqrt(3.0):.2f} V")
            if self._ident.ibase_ma > 0:
                fw_parts.append(f"相电流量程 {self._ident.ibase_a:.2f} A")
            if self._ident.spd_base_rpm > 0:
                fw_parts.append(f"转速量程 {self._ident.spd_base_rpm} rpm")
            fw_suffix = f"（已读固件: {' | '.join(fw_parts)}）" if fw_parts else ""
            self.scale_frame.setStyleSheet(
                f"QFrame#IdentScaleFrame {{ background-color:{t.err_bg}; border:2px solid {t.err_border}; border-radius:6px; }}"
            )
            self.lbl_scale_info.setStyleSheet(f"color:{t.err_fg}; font-size:11.5px; font-weight:700; border:none;")
            self.lbl_scale_info.setText(f"⚠ 固件未提供 [{miss_txt}]：请在右侧标红框手动填入后再启动辨识 {fw_suffix}")
        else:
            self.scale_frame.setStyleSheet("")
            self.lbl_scale_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
            self.lbl_scale_info.setText(
                f"硬件物理量程 (已手动补齐): 控制频率 {sc.foc_freq_hz:.0f} Hz | 极对数 p = {sc.pole_pairs} | "
                f"额定母压 ≈ {sc.v_rated_bus_v:.2f} V (相电压量程 {sc.vbase_v:.2f} V) | "
                f"相电流量程 {sc.ibase_a:.2f} A | 转速量程 {sc.spd_base_rpm:.0f} rpm{dt_txt}"
            )

    def _on_manual_scale_live_banner(self) -> None:
        self._refresh_scale_banner()
        if not self._unfilled_manual_scale_fields():
            self._sync_cfg_spinboxes_to_scale(force=False)
            self._recompute_displayed_si()

    def _on_manual_scale_committed(self) -> None:
        self._sync_cfg_spinboxes_to_scale(force=True)
        self._refresh_scale_banner()
        self._refresh_buttons()
        self._recompute_displayed_si()
        self._redraw_active_plot()

    def _recompute_displayed_si(self) -> None:
        """物理量程更新后，对已有辨识结果即时刷新实际物理值与折算说明，无需重测电机。"""
        sc = self._current_scale()
        self._session.scale = sc
        for p in self._session.all_params():
            if p.key in ("verify_cur", "verify_spd"):
                continue
            si_val: float | None = None
            note = p.note
            if sc.is_valid_si:
                if p.key == "rs":
                    si_val = p.pu_val * sc.z_base_ohm
                elif p.key == "v_dead":
                    si_val = p.pu_val * sc.vbase_v
                elif p.key in ("ld", "lq"):
                    si_val = p.pu_val * sc.l_base_h * 1000.0
                elif p.key == "flux":
                    si_val = p.pu_val * sc.flux_base_wb
                    ke_v_krpm = math.sqrt(1.5) * float(sc.pole_pairs) * (2000.0 * math.pi / 60.0) * si_val
                    r3 = self._session.stage3
                    if r3 is not None and len(r3.w_pts_pu) > 0:
                        note = (
                            f"{len(r3.w_pts_pu)} 稳速点线性回归 ({np.min(r3.w_pts_pu)*sc.spd_base_rpm:.0f} .. "
                            f"{np.max(r3.w_pts_pu)*sc.spd_base_rpm:.0f} rpm, 折合线反电势 Ke ≈ {ke_v_krpm:.2f} Vrms/krpm)"
                        )
                elif p.key in ("inertia", "viscous_b"):
                    si_val = p.pu_val * sc.mech_scale_nms_rad
                elif p.key == "coulomb_tc":
                    si_val = p.pu_val * sc.t_base_nm
            updated = pi.IdentifiedParam(
                key=p.key,
                stage=p.stage,
                name=p.name,
                symbol=p.symbol,
                pu_val=p.pu_val,
                pu_unit=p.pu_unit,
                si_val=si_val,
                si_unit=p.si_unit,
                r2=p.r2,
                quality=p.quality,
                note=note,
            )
            self._write_param_row(updated)

        # 仅在用户此前已主动点击过「⑤ 参数对比分析」时，才随手动量程变更同步重算已显示的对比表（绝不自动偷偷生成对比）
        if self._session.comparison is not None:
            self._session.comparison = pi.build_explicit_param_comparison(
                sc,
                stage1=self._session.stage1,
                stage2_d=self._session.stage2_d,
                stage2_q=self._session.stage2_q,
                stage3=self._session.stage3,
                verify_cur=self._session.verify_cur,
                verify_spd=self._session.verify_spd,
            )
            self._render_comparison_table(self._session.comparison)

    def apply_theme(self, t: ThemeTokens) -> None:
        self.lbl_readonly_tag.setStyleSheet(
            f"background-color:{t.info_bg}; color:{t.info_fg}; border:1px solid {t.info_border}; "
            f"border-radius:4px; padding:2px 8px; font-size:11.5px; font-weight:600;"
        )
        self.lbl_scale_info.setStyleSheet(f"color:{t.text_secondary}; font-size:11.5px;")
        self.lbl_stage_status.setStyleSheet(f"font-weight:700; color:{t.text_accent};")
        self.lbl_live_telem.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_primary};")

        self.btn_run_all.setStyleSheet(
            f"QPushButton {{ background-color:{t.ok_bg}; color:{t.ok_fg}; font-weight:700; "
            f"border:1px solid {t.ok_border}; border-radius:5px; padding:4px 12px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.btn_verify.setStyleSheet(
            f"QPushButton {{ background-color:{t.info_bg}; color:{t.info_fg}; font-weight:700; "
            f"border:1px solid {t.info_border}; border-radius:5px; padding:4px 10px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.btn_compare.setStyleSheet(
            f"QPushButton {{ background-color:{t.warn_bg}; color:{t.warn_fg}; font-weight:700; "
            f"border:1px solid {t.warn_border}; border-radius:5px; padding:4px 10px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        view_tab_ss = (
            "QPushButton { padding: 2px 10px; font-size: 11.5px; border-radius: 4px; }"
            f"QPushButton:checked {{ background-color:{t.btn_checked_bg}; border:1px solid {t.btn_checked_border}; color:{t.btn_checked_fg}; font-weight:700; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.btn_view_meas.setStyleSheet(view_tab_ss)
        self.btn_view_cmp.setStyleSheet(view_tab_ss)
        self.lbl_cmp_hint.setStyleSheet(f"color:{t.text_muted}; font-size:11.5px;")
        self.btn_abort.setStyleSheet(
            f"QPushButton {{ background-color:{t.err_bg}; color:{t.err_fg}; font-weight:700; "
            f"border:1px solid {t.err_border}; border-radius:5px; padding:4px 12px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.gate_bar.setStyleSheet(
            f"QFrame#IdentGateBar {{ background-color:{t.warn_bg}; border:2px solid {t.warn_border}; border-radius:6px; }}"
        )
        self.lbl_gate_title.setStyleSheet(f"font-weight:700; font-size:13px; color:{t.warn_fg}; border:none;")
        self.lbl_gate_body.setStyleSheet(f"color:{t.text_primary}; font-size:12px; border:none;")

        self.plot_widget.setBackground(t.bg_terminal)
        for ax_name in ("bottom", "left"):
            ax = self.plot_widget.getAxis(ax_name)
            ax.setPen(pg.mkPen(t.border_strong))
            ax.setTextPen(pg.mkPen(t.text_secondary))

        self._refresh_scale_banner()
        self._refresh_buttons()
        self._recompute_displayed_si()
        self._redraw_active_plot()

    def _can_run_comparison(self) -> tuple[bool, str]:
        """判断「⑤ 参数对比分析」按键是否满足前置条件（参数辨识已完成 + 闭环动态测试已完成）。"""
        if self._running:
            return False, "测试正在运行中，请等待当前阶段结束后再执行对比分析"

        s1_ok = self._session.stage1 is not None and self._session.stage1.ok
        s2_ok = (
            self._session.stage2_d is not None
            and self._session.stage2_d.ok
            and self._session.stage2_q is not None
            and self._session.stage2_q.ok
        )
        need_s3 = True
        need_vcur = True
        need_vspd = True
        if self._caps is not None and self._caps.links.cmd_connected:
            need_s3 = bool(self._caps.ui.avail_ident_rot)
            need_vcur = bool(self._caps.ui.avail_verify_cur)
            need_vspd = bool(self._caps.ui.avail_verify_spd)
        s3_ok = self._session.stage3 is not None and self._session.stage3.ok

        missing: list[str] = []
        if not s1_ok:
            missing.append("① 静止电阻")
        if not s2_ok:
            missing.append("② 静止电感")
        if need_s3 and not s3_ok:
            missing.append("③ 旋转磁链与惯量")

        vcur_ok = self._session.verify_cur is not None and self._session.verify_cur.ok
        vspd_ok = self._session.verify_spd is not None and self._session.verify_spd.ok
        verify_ready = (vcur_ok or (not need_vcur)) and (vspd_ok or (not need_vspd)) and (vcur_ok or vspd_ok)
        if not verify_ready:
            missing.append("④ 闭环动态测试")

        if missing:
            return False, "需先完成以下测试后才可点击生成对比分析：" + "、".join(missing)
        return (
            True,
            "点击将已完成的电机辨识参数 (①~③) 与固件闭环测试结果 (④) 做显式对比分析（纯本地计算，零串口发帧）",
        )

    def _refresh_buttons(self) -> None:
        t = current_theme()
        cmd_ok = self._modbus.is_connected()
        data_ok = self._telem is not None and self._telem.is_connected()
        idle = not self._running
        has_s1 = self._session.stage1 is not None and self._session.stage1.ok
        can_cmp, cmp_tip = self._can_run_comparison()

        ip = self._caps.ident_policy if self._caps is not None else None
        if ip is not None:
            can_all = ip.can_run_all
            can_s1 = ip.can_stage1
            can_s2 = ip.can_stage2
            can_s3 = ip.can_stage3 and has_s1
            can_v = ip.can_verify_cur or ip.can_verify_spd
            tip_all = ip.reason_all or "依次执行：阶段1(静止电阻) → 阶段2(静止电感) → 人工安全确认 → 阶段3(空载旋转磁链与惯量)"
            tip_s1 = ip.reason_stage1 or "LOCK_AXIS (0°) 多台阶直流回归分离定子电阻 Rs (Ω) 与逆变器死区压降 Vdead (V)"
            tip_s2 = ip.reason_stage2 or "基于已测 Rs 施加欧姆自限流 D/Q 轴电压脉冲，20 kHz 暂态拟合 Ld 与 Lq (mH)"
            if not has_s1 and (not ip.needs_reflash_1u) and (self._caps is not None and self._caps.ui.avail_ident_rot):
                tip_s3 = "请先执行阶段 ① 静止电阻辨识（阶段 ③ 需用 Rs 扣除定子欧姆压降），或直接点击「▶ 全流程向导辨识」"
            else:
                tip_s3 = ip.reason_stage3 or "有角换相电压直驱 (MODE_VOLTAGE) 空载正向多台阶运行，辨识 ψf (Wb)、J (kg·m²)、B 与 Tc"
            tip_v = ip.reason_verify or "零参数写回：实测当前固件电流环/速度环阶跃响应并反解 τe_fw 与 b0_fw"

            if ip.banner_text and cmd_ok and data_ok:
                self.policy_banner.setVisible(True)
                self.lbl_policy_banner.setText(ip.banner_text)
                self.btn_policy_trust.setVisible(bool(ip.needs_hw_trust))
                bg, fg, bdr = (
                    (t.warn_bg, t.warn_fg, t.warn_border)
                    if ip.banner_kind == "warn"
                    else (t.info_bg, t.info_fg, t.info_border)
                )
                self.policy_banner.setStyleSheet(
                    f"QFrame#IdentPolicyBanner {{ background-color:{bg}; border:1px solid {bdr}; border-radius:6px; }}"
                )
                self.lbl_policy_banner.setStyleSheet(f"color:{fg}; font-size:11.5px; font-weight:600; border:none; background:transparent;")
            else:
                self.policy_banner.setVisible(False)
        else:
            can_all = cmd_ok and data_ok
            can_s1 = cmd_ok and data_ok
            can_s2 = cmd_ok and data_ok
            can_s3 = cmd_ok and data_ok and has_s1
            can_v = cmd_ok and data_ok
            tip_all = tip_s1 = tip_s2 = tip_s3 = tip_v = ""
            self.policy_banner.setVisible(False)

        self.btn_run_all.setEnabled(idle and can_all)
        self.btn_s1.setEnabled(idle and can_s1)
        self.btn_s2.setEnabled(idle and can_s2)
        self.btn_s3.setEnabled(idle and can_s3)
        self.btn_verify.setEnabled(idle and can_v)
        if tip_all:
            self.btn_run_all.setToolTip(tip_all)
        if tip_s1:
            self.btn_s1.setToolTip(tip_s1)
        if tip_s2:
            self.btn_s2.setToolTip(tip_s2)
        if tip_s3:
            self.btn_s3.setToolTip(tip_s3)
        if tip_v:
            self.btn_verify.setToolTip(tip_v)

        self.btn_compare.setEnabled(can_cmp)
        self.btn_compare.setToolTip(cmp_tip)
        self.btn_abort.setVisible(self._running)
        self.btn_abort.setEnabled(self._running)
        has_params = bool(self._session.all_params())
        has_archives = bool(self._session.raw_archives)
        self.btn_copy.setVisible(idle and has_params)
        self.btn_copy.setEnabled(idle and has_params)
        self.btn_save_npz.setVisible(idle and has_archives)
        self.btn_save_npz.setEnabled(idle and has_archives)
        self.cfg_frame.setEnabled(idle)
        self.manual_scale_box.setEnabled(idle)

    def _on_click_verify(self) -> None:
        if self._caps is not None:
            can_v_cur = bool(self._caps.ident_policy.can_verify_cur)
            can_v_spd = bool(self._caps.ident_policy.can_verify_spd)
        else:
            can_v_cur = True
            can_v_spd = True
        if can_v_cur and can_v_spd:
            self._start_task("verify")
        elif can_v_cur:
            self._start_task("verify_cur")
        elif can_v_spd:
            self._start_task("verify_spd")

    def _on_click_compare(self) -> None:
        can_cmp, tip = self._can_run_comparison()
        if not can_cmp:
            QMessageBox.information(self, "暂未满足对比条件", tip)
            return
        sc = self._current_scale()
        report = pi.build_explicit_param_comparison(
            sc,
            stage1=self._session.stage1,
            stage2_d=self._session.stage2_d,
            stage2_q=self._session.stage2_q,
            stage3=self._session.stage3,
            verify_cur=self._session.verify_cur,
            verify_spd=self._session.verify_spd,
        )
        self._session.comparison = report
        self._cmp_generated_at = datetime.now().strftime("%H:%M:%S")
        self._render_comparison_table(report)
        self.btn_view_cmp.setEnabled(True)
        self.btn_view_cmp.setText(f"⚖ 固件 vs 辨识对比分析 [{report.overall_quality}]")
        self.lbl_cmp_hint.setText(f"对比报告生成于 {self._cmp_generated_at}（点击行可联动查看下方闭环曲线）")
        self._switch_upper_view(1)

        self._on_log_line(f"=== [阶段 5 · 显式参数对比分析 ({self._cmp_generated_at})] ===")
        for it in report.items:
            self._on_log_line(
                f"  · [{it.quality}] {it.dimension}: {it.fw_text} vs {it.ident_text} "
                f"(偏差 {it.mismatch_text}) -> {it.conclusion}"
            )
        for w in report.warnings:
            self._on_log_line(f"  [建议] {w}")
        self._flush_log_pending()

        icon = "✓" if report.overall_quality == "OK" else ("⚠" if report.overall_quality == "WARN" else "✗")
        self.lbl_stage_status.setText(f"{icon} {report.headline}")
        self.sig_status.emit(f"{icon} {report.headline}")

    # =========================================================================
    # 任务启动与跨线程事件消费
    # =========================================================================
    def _start_task(self, task: str) -> None:
        if self._running:
            return
        if not self._modbus.is_connected():
            QMessageBox.warning(self, "未连接 CMD", "请先在顶栏连接 CMD (Modbus) 控制通道。")
            return

        scale = self._current_scale()
        unfilled = self._unfilled_manual_scale_fields()
        if unfilled or (not scale.is_valid_si):
            miss_txt = "、".join(lbl for _, lbl in unfilled) if unfilled else "额定母压(V)、相电流量程(A)"
            err_msg = f"固件未提供 [{miss_txt}]，请先在顶部标红输入框手动填入真实硬件量程。"
            self.lbl_stage_status.setText(f"⚠ {err_msg}")
            self.sig_status.emit(f"⚠ {err_msg}")
            if self.isVisible():
                QMessageBox.warning(self, "缺少硬件物理量程参数", err_msg)
            self._focus_first_unfilled_scale_edit()
            return

        if self._telem is None or not self._telem.is_connected():
            QMessageBox.warning(self, "未连接 DATA", "离线参数辨识需要 20 kHz 二进制遥测波形，请同时连接顶栏 DATA 通道。")
            return
        if self._modbus.experiment_active:
            QMessageBox.warning(self, "总线占用", "另一个实验或台架验收正在占用控制总线，请等待其结束后再启动。")
            return

        ib = max(0.1, scale.ibase_a)
        vb = max(0.5, scale.vbase_v)
        nb = max(60.0, scale.spd_base_rpm)

        cfg = IdentRunConfig(
            target_i_pu=max(0.02, min(0.40, self.sp_target_i_a.value() / ib)),
            max_u_static_pu=max(0.04, min(0.50, self.sp_max_u_v.value() / vb)),
            max_spd_rot_pu=max(0.18, min(0.75, self.sp_max_spd_rpm.value() / nb)),
            spd_guard_pu=max(0.25, min(1.05, self.sp_spd_guard_rpm.value() / nb)),
            i_guard_pu=max(0.06, min(0.80, self.sp_i_guard_a.value() / ib)),
            q_axis_locked=self.chk_q_locked.isChecked(),
            spd_min_pu=float(self._ident.spd_min_pu) if self._ident is not None else 0.0,
            spd_max_pu=float(self._ident.spd_max_pu) if (self._ident is not None and self._ident.spd_max_pu > 0) else 1.0,
        )

        # 启动任务前按所选全流程或单阶段立即清空对应旧参数行、录波与对比视图
        self._active_task = task
        self._prepare_session_for_task(task)

        self._running = True
        self._abort_evt.clear()
        self._hide_gate_bar()
        self.lbl_live_telem.setText("")
        self._refresh_buttons()
        self.sig_running_changed.emit(True)

        cbs = IdentCallbacks(
            on_log=lambda s: self._sig_log.emit(s),
            on_stage_status=lambda s: self._sig_stage_status.emit(s),
            on_live_telemetry=lambda s: self._sig_live_telem.emit(s),
            on_confirm_gate=self._blocking_gate_from_worker,
            on_stage1_done=lambda r: self._sig_stage1_done.emit(r),
            on_stage2_done=lambda rd, rq: self._sig_stage2_done.emit(rd, rq),
            on_stage3_done=lambda r: self._sig_stage3_done.emit(r),
            on_verify_cur_done=lambda r: self._sig_verify_cur_done.emit(r),
            on_verify_spd_done=lambda r: self._sig_verify_spd_done.emit(r),
        )
        runner = ParamIdentRunner(
            modbus=self._modbus,
            telem=self._telem,
            scale=scale,
            cfg=cfg,
            session=self._session,
            callbacks=cbs,
            abort_evt=self._abort_evt,
        )

        self._on_log_line(f"=== 启动离线电机参数辨识 ({task}) · 零配置参数写回 ===")
        self.sig_status.emit(f"⏳ 电机参数辨识运行中 ({task})...")

        def _bg() -> None:
            ok, msg = runner.run_task(task)
            self._sig_task_done.emit(ok, msg)

        self._worker = threading.Thread(target=_bg, name="wb-param-ident", daemon=True)
        self._worker.start()

    def _blocking_gate_from_worker(
        self,
        title: str,
        body: str,
        choices: tuple[tuple[str, str], ...],
    ) -> str:
        with self._gate_lock:
            self._gate_evt.clear()
            self._gate_ans = "q"
        self._sig_gate_req.emit(title, body, choices)
        while not self._gate_evt.wait(timeout=0.05):
            if self._abort_evt.is_set():
                return "q"
        with self._gate_lock:
            return self._gate_ans

    def _resolve_gate(self, key: str) -> None:
        with self._gate_lock:
            self._gate_ans = key
            self._gate_evt.set()

    def _clear_gate_buttons(self) -> None:
        for b in self._gate_buttons:
            b.setParent(None)
            b.deleteLater()
        self._gate_buttons.clear()

    def _hide_gate_bar(self) -> None:
        self._clear_gate_buttons()
        self.gate_bar.setVisible(False)
        self.sig_gate_mirror.emit(False, "", "", ())

    def _on_gate_requested(self, title: str, body: str, choices: Any) -> None:
        self._clear_gate_buttons()
        self.lbl_gate_title.setText(title)
        self.lbl_gate_body.setText(body)
        for key, label in choices:
            btn = QPushButton(str(label))
            btn.setMinimumHeight(28)
            k_str = str(key)
            btn.clicked.connect(lambda _c=False, v=k_str: self._on_gate_clicked(v))
            self.gate_btn_row.insertWidget(self.gate_btn_row.count() - 1, btn)
            self._gate_buttons.append(btn)
        self.gate_bar.setVisible(True)
        self.sig_gate_mirror.emit(True, title, body, tuple((str(k), str(l)) for k, l in choices))

    def _on_gate_clicked(self, key: str) -> None:
        self._hide_gate_bar()
        self._resolve_gate(key)

    # =========================================================================
    # 结果写入纯物理量表格与 pyqtgraph 物理单位拟合检验绘图
    # =========================================================================
    def _write_param_row(self, p: pi.IdentifiedParam) -> None:
        row = self._row_by_key.get(p.key)
        if row is None:
            return
        t = current_theme()
        it_si = QTableWidgetItem(p.si_text)
        it_r2 = QTableWidgetItem(p.r2_text)
        it_note = QTableWidgetItem(f"[{p.quality}] {p.note}")

        bold = it_si.font()
        bold.setBold(True)
        it_si.setFont(bold)

        if p.quality == "OK":
            fg, bg = QColor(t.ok_fg), QColor(t.ok_bg)
        elif p.quality == "WARN":
            fg, bg = QColor(t.warn_fg), QColor(t.warn_bg)
        else:
            fg, bg = QColor(t.err_fg), QColor(t.err_bg)

        it_r2.setForeground(fg)
        it_r2.setBackground(bg)
        it_si.setForeground(QColor(t.text_accent))

        self.tbl_params.setItem(row, 2, QTableWidgetItem(p.symbol))
        self.tbl_params.setItem(row, 3, it_si)
        self.tbl_params.setItem(row, 4, it_r2)
        self.tbl_params.setItem(row, 5, it_note)
        self._params_tbl_adapter.schedule_reflow()

    def _on_stage1_result(self, res: Any) -> None:
        if not isinstance(res, pi.Stage1RsResult):
            return
        self._write_param_row(res.rs_param)
        self._write_param_row(res.vdead_param)
        if self._running and self._active_task in ("all", "stage1_2", "stage2") and self._session.stage2_d is None:
            self._reset_param_rows(("ld", "lq"), "辨识进行中...")
        self.sig_ident_step_updated.emit(
            "s1_elec_ident",
            bool(res.ok),
            f"{res.rs_param.symbol}={res.rs_param.si_text}, {res.vdead_param.symbol}={res.vdead_param.si_text}",
            {"has_rs": bool(res.ok), "has_elec": False},
        )
        self._switch_plot_mode("rs")

    def _on_stage2_result(self, res_d: Any, res_q: Any) -> None:
        if isinstance(res_d, pi.Stage2InductanceResult):
            self._write_param_row(res_d.l_param)
        if isinstance(res_q, pi.Stage2InductanceResult):
            self._write_param_row(res_q.l_param)
        if self._running and self._active_task == "all" and self._session.stage3 is None:
            self._reset_param_rows(("flux", "inertia", "viscous_b", "coulomb_tc"), "辨识进行中...")
        s1 = self._session.stage1
        ok_all = bool(
            (s1 is not None and s1.ok)
            and isinstance(res_d, pi.Stage2InductanceResult)
            and res_d.ok
            and isinstance(res_q, pi.Stage2InductanceResult)
            and res_q.ok
        )
        parts = []
        if s1 is not None:
            parts.append(f"Rs={s1.rs_param.si_text}")
        if isinstance(res_d, pi.Stage2InductanceResult):
            parts.append(f"Ld={res_d.l_param.si_text}")
        if isinstance(res_q, pi.Stage2InductanceResult):
            parts.append(f"Lq={res_q.l_param.si_text}")
        self.sig_ident_step_updated.emit(
            "s1_elec_ident",
            ok_all,
            ", ".join(parts),
            {"has_rs": bool(s1 is not None and s1.ok), "has_elec": ok_all},
        )
        self._switch_plot_mode("rl")

    def _on_stage3_result(self, res: Any) -> None:
        if not isinstance(res, pi.Stage3RotationalResult):
            return
        self._write_param_row(res.flux_param)
        self._write_param_row(res.inertia_param)
        self._write_param_row(res.viscous_param)
        self._write_param_row(res.coulomb_param)
        self.sig_ident_step_updated.emit(
            "s3_mech_ident",
            bool(res.ok),
            f"{res.flux_param.symbol}={res.flux_param.si_text}, {res.inertia_param.symbol}={res.inertia_param.si_text}",
            {"has_mech": bool(res.ok)},
        )
        self._switch_plot_mode("mech")

    def _on_verify_cur_result(self, res: Any) -> None:
        if not isinstance(res, pi.ClosedLoopCurVerifyResult):
            return
        self._write_param_row(res.row_item)
        if self._running and self._active_task == "verify" and self._session.verify_spd is None:
            self._reset_param_rows(("verify_spd",), "测试进行中...")
        if self._active_task == "verify_cur":
            self.sig_ident_step_updated.emit(
                "s4_cl_verify_compare",
                bool(res.ok),
                f"电流环 {res.row_item.si_text}",
                {"has_cl_verify": bool(res.ok)},
            )
        self._switch_plot_mode("cl_cur")

    def _on_verify_spd_result(self, res: Any) -> None:
        if not isinstance(res, pi.ClosedLoopSpdVerifyResult):
            return
        self._write_param_row(res.row_item)
        vc = self._session.verify_cur
        ok_all = bool(res.ok and (vc is None or vc.ok))
        parts = []
        if vc is not None:
            parts.append(f"fc_id={vc.row_item.si_text}")
        parts.append(f"{res.row_item.symbol}={res.row_item.si_text}")
        self.sig_ident_step_updated.emit(
            "s4_cl_verify_compare",
            ok_all,
            ", ".join(parts),
            {"has_cl_verify": ok_all},
        )
        self._switch_plot_mode("cl_spd")

    def _render_comparison_table(self, report: pi.ParamCompareReport) -> None:
        t = current_theme()
        self.tbl_compare.setRowCount(len(report.items))
        for row, it in enumerate(report.items):
            it_dim = QTableWidgetItem(it.dimension)
            it_fw = QTableWidgetItem(it.fw_text)
            it_ident = QTableWidgetItem(it.ident_text)
            it_mis = QTableWidgetItem(it.mismatch_text)
            it_dyn = QTableWidgetItem(it.dynamic_text)
            it_concl = QTableWidgetItem(f"[{it.quality}] {it.conclusion}")

            bold = it_mis.font()
            bold.setBold(True)
            it_mis.setFont(bold)
            it_fw.setFont(bold)

            if it.quality == "OK":
                fg, bg = QColor(t.ok_fg), QColor(t.ok_bg)
            elif it.quality == "WARN":
                fg, bg = QColor(t.warn_fg), QColor(t.warn_bg)
            else:
                fg, bg = QColor(t.err_fg), QColor(t.err_bg)

            it_mis.setForeground(fg)
            it_mis.setBackground(bg)
            it_mis.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            it_fw.setForeground(QColor(t.text_accent))

            self.tbl_compare.setItem(row, 0, it_dim)
            self.tbl_compare.setItem(row, 1, it_fw)
            self.tbl_compare.setItem(row, 2, it_ident)
            self.tbl_compare.setItem(row, 3, it_mis)
            self.tbl_compare.setItem(row, 4, it_dyn)
            self.tbl_compare.setItem(row, 5, it_concl)
        self._compare_tbl_adapter.schedule_reflow()

    def _on_compare_row_clicked(self, row: int, _col: int) -> None:
        rep = self._session.comparison
        if rep is None or row < 0 or row >= len(rep.items):
            return
        key = rep.items[row].key
        if key == "cmp_cur_tau":
            self._switch_plot_mode("cl_cur")
        elif key == "cmp_spd_b0":
            self._switch_plot_mode("cl_spd")

    def _on_param_row_clicked(self, row: int, _col: int) -> None:
        if row in (0, 1):
            self._switch_plot_mode("rs")
        elif row in (2, 3):
            self._switch_plot_mode("rl")
        elif row == 4:
            self._switch_plot_mode("flux")
        elif row in (5, 6, 7):
            self._switch_plot_mode("mech")
        elif row == 8:
            self._switch_plot_mode("cl_cur")
        elif row == 9:
            self._switch_plot_mode("cl_spd")

    def _switch_plot_mode(self, mode: str) -> None:
        self._active_plot_mode = mode
        for k, b in self._plot_btns.items():
            b.setChecked(k == mode)
        self._redraw_active_plot()

    def _redraw_active_plot(self) -> None:
        self.plot_widget.clear()
        if self.plot_legend is not None:
            self.plot_legend.clear()
        t = current_theme()
        sc = self._current_scale()
        ib = sc.ibase_a if sc.is_valid_si else 1.0
        vb = sc.vbase_v if sc.is_valid_si else 1.0
        nb = sc.spd_base_rpm if sc.is_valid_si else 1.0

        c_cyan = "#38bdf8" if t.mode == "dark" else "#0284c7"
        c_amber = "#fbbf24" if t.mode == "dark" else "#d97706"
        c_green = "#4ade80" if t.mode == "dark" else "#16a34a"
        c_purple = "#c084fc" if t.mode == "dark" else "#7e22ce"

        mode = self._active_plot_mode
        if mode == "rs":
            self.plot_widget.setTitle("阶段 1：静止锁轴 Ud-Id 直流线性回归", color=t.text_title, size="10pt")
            self.plot_widget.setLabel("bottom", "稳态直轴电流 Id (A)")
            self.plot_widget.setLabel("left", "施加直轴相电压 Ud (V)")
            r1 = self._session.stage1
            if r1 is not None and len(r1.i_pts_pu) > 0:
                if len(r1.i_fit_pu) > 0:
                    self.plot_widget.plot(
                        r1.i_fit_pu * ib,
                        r1.u_fit_pu * vb,
                        pen=pg.mkPen(c_amber, width=2.2),
                        name=f"回归直线 (Rs={r1.rs_param.si_text})",
                    )
                self.plot_widget.plot(
                    r1.i_pts_pu * ib,
                    r1.u_pts_pu * vb,
                    pen=None,
                    symbol="o",
                    symbolSize=8,
                    symbolBrush=c_cyan,
                    name="稳态实测台阶点",
                )

        elif mode == "rl":
            self.plot_widget.setTitle("阶段 2：20 kHz D/Q 轴脉冲电流暂态与 ZOH RL 拟合", color=t.text_title, size="10pt")
            self.plot_widget.setLabel("bottom", "脉冲相对时间 t (ms)")
            self.plot_widget.setLabel("left", "轴电流 Id / Iq (A)")
            rd = self._session.stage2_d
            rq = self._session.stage2_q
            if rd is not None and len(rd.t_ms) > 0:
                self.plot_widget.plot(rd.t_ms, rd.i_meas_pu * ib, pen=pg.mkPen(c_cyan, width=1.3), name="Id 实测")
                if len(rd.i_fit_pu) == len(rd.t_ms):
                    self.plot_widget.plot(
                        rd.t_ms,
                        rd.i_fit_pu * ib,
                        pen=pg.mkPen(c_amber, width=2.0, style=Qt.PenStyle.DashLine),
                        name=f"Id 拟合 (Ld={rd.l_param.si_text})",
                    )
            if rq is not None and len(rq.t_ms) > 0:
                self.plot_widget.plot(rq.t_ms, rq.i_meas_pu * ib, pen=pg.mkPen(c_green, width=1.3), name="Iq 实测")
                if len(rq.i_fit_pu) == len(rq.t_ms):
                    self.plot_widget.plot(
                        rq.t_ms,
                        rq.i_fit_pu * ib,
                        pen=pg.mkPen(c_purple, width=2.0, style=Qt.PenStyle.DashLine),
                        name=f"Iq 拟合 (Lq={rq.l_param.si_text})",
                    )

        elif mode == "flux":
            self.plot_widget.setTitle("阶段 3a：多稳速点相反电势 Eq-n 线性回归", color=t.text_title, size="10pt")
            self.plot_widget.setLabel("bottom", "稳态机械转速 n (rpm)")
            self.plot_widget.setLabel("left", "定子相反电势峰值 Eq (V)")
            r3 = self._session.stage3
            if r3 is not None and len(r3.w_pts_pu) > 0:
                if len(r3.w_fit_line_pu) > 0:
                    self.plot_widget.plot(
                        r3.w_fit_line_pu * nb,
                        r3.eq_fit_line_pu * vb,
                        pen=pg.mkPen(c_amber, width=2.2),
                        name=f"磁链回归 (ψf={r3.flux_param.si_text})",
                    )
                self.plot_widget.plot(
                    r3.w_pts_pu * nb,
                    r3.eq_pts_pu * vb,
                    pen=None,
                    symbol="o",
                    symbolSize=8,
                    symbolBrush=c_cyan,
                    name="稳速实测平台",
                )

        elif mode == "mech":
            self.plot_widget.setTitle("阶段 3b：实测转速节点 vs 辨识机械模型 (J/B/Tc) 重构轨迹", color=t.text_title, size="10pt")
            self.plot_widget.setLabel("bottom", "时间 t (s)")
            self.plot_widget.setLabel("left", "机械转速 n (rpm)")
            r3 = self._session.stage3
            if r3 is not None and len(r3.t_mech_s) > 0:
                self.plot_widget.plot(
                    r3.t_mech_s,
                    r3.w_meas_traj_pu * nb,
                    pen=pg.mkPen(c_cyan, width=1.6),
                    symbol="o",
                    symbolSize=4,
                    symbolBrush=c_cyan,
                    name="传感器实测转速",
                )
                if len(r3.w_sim_traj_pu) == len(r3.t_mech_s):
                    self.plot_widget.plot(
                        r3.t_mech_s,
                        r3.w_sim_traj_pu * nb,
                        pen=pg.mkPen(c_amber, width=2.2, style=Qt.PenStyle.DashLine),
                        name=f"模型重构转速 (J={r3.inertia_param.si_text})",
                    )

        elif mode == "cl_cur":
            self.plot_widget.setTitle("闭环核验 ①：力矩模式 D 轴电流阶跃响应 vs 一阶理想零极点对消模型", color=t.text_title, size="10pt")
            self.plot_widget.setLabel("bottom", "阶跃相对时间 t (ms)")
            self.plot_widget.setLabel("left", "直轴电流 Id (A)")
            vc = self._session.verify_cur
            if vc is not None and len(vc.t_ms) > 0:
                self.plot_widget.plot(
                    vc.t_ms,
                    vc.i_ref_pu * ib,
                    pen=pg.mkPen(c_purple, width=1.4, style=Qt.PenStyle.DotLine),
                    name="Id 闭环参考 (含斜坡)",
                )
                self.plot_widget.plot(
                    vc.t_ms,
                    vc.i_fbk_pu * ib,
                    pen=pg.mkPen(c_cyan, width=1.6),
                    name="Id 实测反馈",
                )
                if len(vc.i_ideal_pu) == len(vc.t_ms):
                    self.plot_widget.plot(
                        vc.t_ms,
                        vc.i_ideal_pu * ib,
                        pen=pg.mkPen(c_amber, width=2.1, style=Qt.PenStyle.DashLine),
                        name=f"一阶理想对消 (fc={vc.fc_meas_hz:.1f} Hz)",
                    )

        elif mode == "cl_spd":
            self.plot_widget.setTitle("闭环核验 ②：速度闭环加减速轨迹跟踪与 LESO2 观测响应", color=t.text_title, size="10pt")
            self.plot_widget.setLabel("bottom", "时间 t (s)")
            self.plot_widget.setLabel("left", "机械转速 n (rpm)")
            vs = self._session.verify_spd
            if vs is not None and len(vs.t_s) > 0:
                self.plot_widget.plot(
                    vs.t_s,
                    vs.w_fbk_pu * nb,
                    pen=pg.mkPen(c_cyan, width=1.1),
                    name="传感器原始测速",
                )
                obs_lbl = (
                    f"闭环观测转速 SpdObs (b0_fw={vs.b0_fw_per_s:.1f} 1/s)"
                    if vs.b0_fw_per_s is not None
                    else "闭环生效转速"
                )
                self.plot_widget.plot(
                    vs.t_s,
                    vs.w_obs_pu * nb,
                    pen=pg.mkPen(c_green, width=1.8),
                    name=obs_lbl,
                )
                self.plot_widget.plot(
                    vs.t_s,
                    vs.w_ref_pu * nb,
                    pen=pg.mkPen(c_amber, width=2.0, style=Qt.PenStyle.DashLine),
                    name="SpdRef 目标斜坡",
                )

        # 每次切换检验视图或更新辨识曲线后强制复位自动坐标轴缩放，防止鼠标滚轮误触导致曲线被压成水平线
        vb_box = self.plot_widget.getViewBox()
        vb_box.enableAutoRange(axis=pg.ViewBox.XYAxes, enable=True)
        self.plot_widget.autoRange(padding=0.08)

    # =========================================================================
    # 日志刷新与纯本地物理量复制/归档
    # =========================================================================
    def _on_log_line(self, line: str) -> None:
        if not line:
            return
        txt = line if line.endswith("\n") else (line + "\n")
        self._log_pending.append(txt)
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

    def _on_stage_status(self, text: str) -> None:
        self.lbl_stage_status.setText(text)
        self.sig_live_mirror.emit(text)

    def _on_live_telem(self, text: str) -> None:
        self.lbl_live_telem.setText(text)
        if text:
            self.sig_live_mirror.emit(text)

    def _on_task_finished(self, ok: bool, msg: str) -> None:
        self._log_flush_timer.stop()
        self._flush_log_pending()
        self._running = False
        self._active_task = ""
        self._hide_gate_bar()
        self.lbl_live_telem.setText("")
        # 若任意阶段中途被取消/中止，将尚未产生新结果的占位行从「进行中...」恢复为标准待测占位
        if self._session.stage1 is None:
            self._reset_param_rows(("rs", "v_dead"))
        if self._session.stage2_d is None:
            self._reset_param_rows(("ld",))
        if self._session.stage2_q is None:
            self._reset_param_rows(("lq",))
        if self._session.stage3 is None:
            self._reset_param_rows(("flux", "inertia", "viscous_b", "coulomb_tc"))
        if self._session.verify_cur is None:
            self._reset_param_rows(("verify_cur",))
        if self._session.verify_spd is None:
            self._reset_param_rows(("verify_spd",))
        self._refresh_buttons()

        can_cmp, _ = self._can_run_comparison()
        icon = "✓" if ok else "⚠"
        if ok and can_cmp and self._session.comparison is None:
            ready_hint = f"{msg} — 请点击顶栏「⑤ 参数对比分析」查看固件参数匹配报告"
            self.lbl_stage_status.setText(f"{icon} {ready_hint}")
            self._on_log_line("[就绪] 参数辨识与闭环动态测试均已完成，请点击顶栏「⑤ 参数对比分析」生成对比报告。")
            self._flush_log_pending()
        else:
            self.lbl_stage_status.setText(f"{icon} {msg}")
        self.sig_running_changed.emit(False)
        self.sig_status.emit(f"{icon} 参数辨识结束: {msg}")
        self.sig_finished.emit(ok, msg)

    def _on_clear_results(self) -> None:
        if self._running:
            return
        self._session = IdentSessionState()
        self._cmd_disconnected_since_verify = False
        self._clear_comparison_ui()
        self._init_param_table_rows()
        self.txt_log.clear()
        self._redraw_active_plot()
        self.lbl_stage_status.setText("已清空历史辨识结果")
        self._refresh_buttons()

    def _on_copy_table(self) -> None:
        params = self._session.all_params()
        if not params:
            QMessageBox.information(self, "暂无测试结果", "请先执行至少一个阶段的参数辨识或闭环测试。")
            return
        sc = self._current_scale()
        lines = [
            f"# PMSM 离线电机本体参数辨识与闭环实测结果 ({datetime.now().strftime('%Y-%m-%d %H:%M:%S')})",
            f"# 硬件量程: f_FOC={sc.foc_freq_hz:.0f}Hz, p={sc.pole_pairs}, "
            f"Vrated_bus≈{sc.v_rated_bus_v:.1f}V, Ibase={sc.ibase_a:.1f}A, SpdBase={sc.spd_base_rpm:.0f}rpm",
            "参数/指标名称\t符号\t实际物理值\tR²\t状态\t实测说明",
        ]
        for p in params:
            lines.append(f"{p.name}\t{p.symbol}\t{p.si_text}\t{p.r2_text}\t{p.quality}\t{p.note}")

        if self._session.comparison is not None:
            rep = self._session.comparison
            lines.append("")
            lines.append(f"# 固件当前生效参数 vs 电机开环辨识参数显式对比分析 [{rep.overall_quality}]")
            lines.append("对比维度\t固件当前生效值\t电机辨识基准值\t相对偏差\t闭环动态实测佐证\t状态\t评估结论与调参建议")
            for it in rep.items:
                lines.append(
                    f"{it.dimension}\t{it.fw_text}\t{it.ident_text}\t{it.mismatch_text}\t"
                    f"{it.dynamic_text}\t{it.quality}\t{it.conclusion}"
                )

        cb = QApplication.clipboard()
        if cb is not None:
            cb.setText("\n".join(lines) + "\n")
        extra = "（含显式对比分析报告）" if self._session.comparison is not None else "（纯实测结果）"
        self.sig_status.emit(f"✓ 已复制结果表到剪贴板{extra}")

    def _on_save_npz(self) -> None:
        archives = self._session.raw_archives or {}
        if not archives:
            QMessageBox.information(self, "暂无录波数据", "尚未采集任何参数辨识高速录波数据。")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        board_tag = self._ident.board_tag_str if (self._ident is not None and self._ident.board_tag_str) else "GENERIC"
        default_dir = ap.param_ident_archive_dir(board_tag, create=True)
        fn, _ = QFileDialog.getSaveFileName(
            self,
            "保存参数辨识原始录波",
            str(default_dir / f"pmsm_param_ident_{stamp}.npz"),
            "NumPy Archive (*.npz)",
        )
        if not fn:
            return
        payload: dict[str, Any] = {}
        for stage_key, pkg in archives.items():
            cols = pkg.get("cols", {})
            for cname, arr in cols.items():
                payload[f"{stage_key}__{cname}"] = arr
            if "phases" in pkg:
                payload[f"{stage_key}__phases"] = pkg["phases"]
        for p in self._session.all_params():
            if p.si_val is not None:
                payload[f"result__{p.key}_si"] = np.array(p.si_val, dtype=np.float64)
        if self._session.comparison is not None:
            for it in self._session.comparison.items:
                if it.mismatch_pct is not None:
                    payload[f"compare__{it.key}_mismatch_pct"] = np.array(it.mismatch_pct, dtype=np.float64)
        np.savez_compressed(fn, **payload)
        self.sig_status.emit(f"✓ 已保存参数辨识原始录波与物理结果: {fn}")
