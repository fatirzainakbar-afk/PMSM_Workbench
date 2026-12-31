#!/usr/bin/env python3
"""
PMSM Workbench — Tab 4 子视图 0：自适应 5 阶段标定与验收向导 (零横滚布局)
========================================================================
面向 13 寸窄屏与宽屏自适应设计：
  - 严格禁止横向滚动（全部工具栏采用 FlowLayout，主流水线采用纯纵向 QScrollArea）；
  - 实时消费 L1 `DeviceTrustCache.resolve_pipeline(caps)` 快照，动态随传感器类型
    (HALL / ABZ / ABS_RAW / NONE)、硬件能力位与 0x0014 对齐态调整 5 阶段 11 步视图；
  - 镜像呈现运行中引擎的非阻塞安全门控条、无发波交互监测条与标定 C 宏复制框，
    用户无需切换子页签即可完成一键顺序验收或单步复测。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from pathlib import Path
import sys
from typing import Any

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QApplication,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.trust_cache import (  # noqa: E402
    ALIGN_ABSOLUTE,
    ALIGN_NONE,
    ALIGN_ROUGH,
    AVAIL_BLOCKED_LINK,
    AVAIL_BLOCKED_PREREQ,
    AVAIL_BLOCKED_REFLASH_1U,
    AVAIL_NA,
    STAGES,
    STEP_SPECS,
    TRUST_DECLARED,
    TRUST_FAILED,
    TRUST_NA,
    TRUST_STALE,
    TRUST_VERIFIED,
    ResolvedPipelineView,
    ResolvedStepView,
)
from workbench.ui_utils import FlowLayout  # noqa: E402


class _StepRowWidget(QFrame):
    """单步骤自适应卡片行（零横向溢出，窄屏自动折行）。"""

    sig_run_clicked = Signal(str)
    sig_detail_clicked = Signal(int)

    def __init__(self, step_id: str, detail_tab: int, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.step_id = step_id
        self.detail_tab = detail_tab
        self.setObjectName("PipelineStepRow")
        self.setFrameShape(QFrame.Shape.StyledPanel)

        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 7, 10, 7)
        lay.setSpacing(10)

        left = QVBoxLayout()
        left.setContentsMargins(0, 0, 0, 0)
        left.setSpacing(3)

        head = QHBoxLayout()
        head.setContentsMargins(0, 0, 0, 0)
        head.setSpacing(7)

        self.lbl_badge = QLabel("待验证")
        self.lbl_badge.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.lbl_badge.setMinimumWidth(82)
        head.addWidget(self.lbl_badge, 0, Qt.AlignmentFlag.AlignTop)

        self.lbl_title = QLabel("")
        self.lbl_title.setWordWrap(True)
        head.addWidget(self.lbl_title, 1)
        left.addLayout(head)

        self.lbl_desc = QLabel("")
        self.lbl_desc.setWordWrap(True)
        left.addWidget(self.lbl_desc)

        self.lbl_summary = QLabel("")
        self.lbl_summary.setWordWrap(True)
        self.lbl_summary.setVisible(False)
        left.addWidget(self.lbl_summary)

        lay.addLayout(left, 1)

        right = QVBoxLayout()
        right.setContentsMargins(0, 0, 0, 0)
        right.setSpacing(4)
        right.setAlignment(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight)

        btn_box = QHBoxLayout()
        btn_box.setContentsMargins(0, 0, 0, 0)
        btn_box.setSpacing(5)

        self.btn_run = QPushButton("▶ 运行")
        self.btn_run.setMinimumWidth(68)
        self.btn_run.clicked.connect(lambda: self.sig_run_clicked.emit(self.step_id))
        btn_box.addWidget(self.btn_run)

        self.btn_detail = QPushButton("明细 ↗")
        self.btn_detail.setMinimumWidth(56)
        self.btn_detail.setToolTip("跳转到对应详细子页签查看完整用例表、拟合曲线或对比报告")
        self.btn_detail.clicked.connect(lambda: self.sig_detail_clicked.emit(self.detail_tab))
        btn_box.addWidget(self.btn_detail)

        right.addLayout(btn_box)
        lay.addLayout(right, 0)

        self._last_view: ResolvedStepView | None = None
        self._is_active_step = False
        self._busy_global = False

    def update_view(self, view: ResolvedStepView, *, is_active: bool, busy_global: bool) -> None:
        self._last_view = view
        self._is_active_step = is_active
        self._busy_global = busy_global
        self.detail_tab = view.detail_tab

        opt_suffix = "（可选）" if view.is_optional else ""
        self.lbl_title.setText(f"{view.title}{opt_suffix}")

        if is_active:
            self.lbl_badge.setText("⏳ 执行中")
        else:
            self.lbl_badge.setText(view.badge_text)

        if view.trust == TRUST_NA:
            self.lbl_desc.setText(view.reason_text or view.desc)
            self.lbl_summary.setVisible(False)
            self.btn_run.setVisible(False)
            self.btn_detail.setVisible(False)
        else:
            self.btn_run.setVisible(True)
            self.btn_detail.setVisible(True)
            if view.reason_text and view.availability != "READY":
                self.lbl_desc.setText(f"{view.desc}\n↳ {view.reason_text}")
            elif view.trust == TRUST_STALE and view.reason_text:
                self.lbl_desc.setText(f"{view.desc}\n↳ 失效原因: {view.reason_text}")
            else:
                self.lbl_desc.setText(view.desc)

            has_sum = bool(view.summary_text.strip())
            self.lbl_summary.setVisible(has_sum)
            if has_sum:
                self.lbl_summary.setText(f"实测记录: {view.summary_text}")

            if is_active:
                self.btn_run.setText("运行中...")
                self.btn_run.setEnabled(False)
            else:
                if view.trust == TRUST_VERIFIED:
                    self.btn_run.setText("↻ 重测")
                elif view.trust == TRUST_STALE:
                    self.btn_run.setText("↻ 复测")
                else:
                    self.btn_run.setText("▶ 运行")
                self.btn_run.setEnabled((not busy_global) and view.can_run)
                if view.reason_text and not view.can_run:
                    self.btn_run.setToolTip(view.reason_text)
                else:
                    self.btn_run.setToolTip(f"单独执行本步：{view.title}")

        self.apply_theme(current_theme())

    def apply_theme(self, t: ThemeTokens) -> None:
        v = self._last_view
        if v is None:
            return

        is_na = v.trust == TRUST_NA
        row_bg = t.bg_surface if is_na else t.bg_card
        row_bdr = t.info_border if self._is_active_step else t.border
        self.setStyleSheet(
            f"QFrame#PipelineStepRow {{ background-color:{row_bg}; border:1px solid {row_bdr}; border-radius:6px; }}"
        )

        # 状态徽章着色
        if self._is_active_step:
            b_bg, b_fg, b_bdr = t.info_bg, t.info_fg, t.info_border
        elif v.trust == TRUST_VERIFIED:
            b_bg, b_fg, b_bdr = t.ok_bg, t.ok_fg, t.ok_border
        elif v.trust == TRUST_DECLARED:
            b_bg, b_fg, b_bdr = t.info_bg, t.info_fg, t.info_border
        elif v.trust == TRUST_STALE or v.availability == AVAIL_BLOCKED_REFLASH_1U:
            b_bg, b_fg, b_bdr = t.warn_bg, t.warn_fg, t.warn_border
        elif v.trust == TRUST_FAILED:
            b_bg, b_fg, b_bdr = t.err_bg, t.err_fg, t.err_border
        elif v.availability in (AVAIL_BLOCKED_LINK, AVAIL_BLOCKED_PREREQ, AVAIL_NA):
            b_bg, b_fg, b_bdr = t.bg_surface, t.text_muted, t.border
        else:
            b_bg, b_fg, b_bdr = t.bg_surface, t.text_secondary, t.border_strong

        self.lbl_badge.setStyleSheet(
            f"background-color:{b_bg}; color:{b_fg}; border:1px solid {b_bdr}; "
            f"border-radius:4px; padding:2px 6px; font-size:11px; font-weight:700;"
        )
        title_color = t.text_muted if is_na else t.text_title
        self.lbl_title.setStyleSheet(f"color:{title_color}; font-weight:700; font-size:12.5px; border:none; background:transparent;")
        self.lbl_desc.setStyleSheet(f"color:{t.text_muted if is_na else t.text_secondary}; font-size:11.5px; border:none; background:transparent;")
        self.lbl_summary.setStyleSheet(
            f"color:{t.text_accent}; font-family:Menlo,monospace; font-size:11px; border:none; background:transparent;"
        )
        self.btn_detail.setStyleSheet(
            f"QPushButton {{ padding:3px 7px; font-size:11px; color:{t.text_secondary}; }}"
        )


class CommissionPipelinePane(QWidget):
    """Tab 4 子视图 0：自适应 5 阶段标定与验收流水线向导。"""

    sig_run_step = Signal(str)           # 单步运行 step_id
    sig_run_sequence = Signal()          # 一键按推荐链顺序运行
    sig_abort_requested = Signal()       # 急停/中止
    sig_trust_hw_toggled = Signal(bool)  # 切换「信任已标定硬件」
    sig_reset_cache = Signal()           # 重置当前板卡信任缓存
    sig_open_detail_tab = Signal(int)    # 跳转至明细子页签 (1=台架验收明细, 2=电机参数辨识)
    sig_gate_answered = Signal(str)      # 响应镜像门控按钮
    sig_passive_done = Signal()          # 响应镜像无发波提前结束按钮
    sig_status = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._last_pipeline: ResolvedPipelineView | None = None
        self._active_step_id: str | None = None
        self._busy: bool = False
        self._gate_is_motion: bool = False
        self._gate_buttons: list[QPushButton] = []
        self._stage_cards: dict[str, tuple[QFrame, QLabel, QLabel, QLabel]] = {}
        self._step_rows: dict[str, _StepRowWidget] = {}

        self._build_ui()
        self.apply_theme(current_theme())

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        # --- 1. 顶部设备信任总览卡（流式折行，零横向溢出）---
        self.header_card = QFrame()
        self.header_card.setObjectName("PipelineHeaderCard")
        self.header_card.setFrameShape(QFrame.Shape.StyledPanel)
        hlay = QVBoxLayout(self.header_card)
        hlay.setContentsMargins(10, 7, 10, 7)
        hlay.setSpacing(6)

        info_flow = FlowLayout(margin=0, h_spacing=8, v_spacing=4)
        self.lbl_board = QLabel("未连接板卡")
        info_flow.addWidget(self.lbl_board)
        self.lbl_sensor_pill = QLabel("传感: —")
        info_flow.addWidget(self.lbl_sensor_pill)
        self.lbl_align_pill = QLabel("对齐态: —")
        info_flow.addWidget(self.lbl_align_pill)
        self.lbl_progress_pill = QLabel("进度: 0/0")
        info_flow.addWidget(self.lbl_progress_pill)
        hlay.addLayout(info_flow)

        act_flow = FlowLayout(margin=0, h_spacing=6, v_spacing=4)
        self.btn_run_seq = QPushButton("▶ 一键顺序执行")
        self.btn_run_seq.setMinimumWidth(124)
        self.btn_run_seq.clicked.connect(self.sig_run_sequence.emit)
        act_flow.addWidget(self.btn_run_seq)

        self.btn_trust_hw = QPushButton("✓ 信任已标定硬件")
        self.btn_trust_hw.setCheckable(True)
        self.btn_trust_hw.setToolTip(
            "熟台架快捷开关：标记当前硬件极性与接线已可信，直接解锁 Stage 3/4 复测（0U 未标定硬锁不受影响）"
        )
        self.btn_trust_hw.toggled.connect(self.sig_trust_hw_toggled.emit)
        act_flow.addWidget(self.btn_trust_hw)

        self.btn_reset_cache = QPushButton("↺ 重置缓存")
        self.btn_reset_cache.setToolTip("清空当前板卡本会话的实测缓存，恢复至固件初始自声明状态")
        self.btn_reset_cache.clicked.connect(self.sig_reset_cache.emit)
        act_flow.addWidget(self.btn_reset_cache)

        self.btn_abort = QPushButton("⛔ 急停/中止")
        self.btn_abort.setMinimumWidth(94)
        self.btn_abort.setVisible(False)
        self.btn_abort.clicked.connect(self.sig_abort_requested.emit)
        act_flow.addWidget(self.btn_abort)

        self.lbl_live = QLabel("")
        self.lbl_live.setWordWrap(True)
        act_flow.addWidget(self.lbl_live)
        hlay.addLayout(act_flow)
        root.addWidget(self.header_card)

        # --- 2. 动态情境提示横幅（0U 引导 / 0U→1U 自动解锁 / 改参失效通知）---
        self.banner_frame = QFrame()
        self.banner_frame.setObjectName("PipelineBanner")
        self.banner_frame.setVisible(False)
        blay = QHBoxLayout(self.banner_frame)
        blay.setContentsMargins(10, 6, 10, 6)
        self.lbl_banner = QLabel("")
        self.lbl_banner.setWordWrap(True)
        blay.addWidget(self.lbl_banner, 1)
        root.addWidget(self.banner_frame)

        # --- 3. 镜像非阻塞安全门控条（执行带电步骤时原位弹出，无需切页签）---
        self.gate_bar = QFrame()
        self.gate_bar.setObjectName("PipelineGateBar")
        self.gate_bar.setVisible(False)
        glay = QVBoxLayout(self.gate_bar)
        glay.setContentsMargins(10, 8, 10, 8)
        glay.setSpacing(5)
        self.lbl_gate_title = QLabel("")
        self.lbl_gate_title.setWordWrap(True)
        glay.addWidget(self.lbl_gate_title)
        self.lbl_gate_body = QLabel("")
        self.lbl_gate_body.setWordWrap(True)
        glay.addWidget(self.lbl_gate_body)
        self._gate_btn_host = QWidget()
        self.gate_btn_flow = FlowLayout(self._gate_btn_host, margin=0, h_spacing=8, v_spacing=4)
        glay.addWidget(self._gate_btn_host)
        root.addWidget(self.gate_bar)

        # --- 4. 镜像无发波交互监测条（手盘 / NTC / 外部故障监听期间显示）---
        self.passive_bar = QFrame()
        self.passive_bar.setObjectName("PipelinePassiveBar")
        self.passive_bar.setVisible(False)
        play = QHBoxLayout(self.passive_bar)
        play.setContentsMargins(10, 5, 10, 5)
        play.setSpacing(8)
        self.lbl_passive_hint = QLabel("")
        self.lbl_passive_hint.setWordWrap(True)
        play.addWidget(self.lbl_passive_hint, 1)
        self.btn_passive_done = QPushButton("✓ 结束当前监测")
        self.btn_passive_done.clicked.connect(self.sig_passive_done.emit)
        play.addWidget(self.btn_passive_done)
        root.addWidget(self.passive_bar)

        # --- 5. 镜像标定 C 宏快捷复制条（Stage 2b 生成 C 宏后自动展示）---
        self.macro_card = QFrame()
        self.macro_card.setObjectName("PipelineMacroCard")
        self.macro_card.setVisible(False)
        mlay = QVBoxLayout(self.macro_card)
        mlay.setContentsMargins(10, 6, 10, 6)
        mlay.setSpacing(4)
        mhdr = QHBoxLayout()
        self.lbl_macro_title = QLabel("✓ 最新标定结果 C 宏（写入预设头文件并重烧 1U 后，重连自动解锁 Stage 3~4）")
        self.lbl_macro_title.setWordWrap(True)
        mhdr.addWidget(self.lbl_macro_title, 1)
        self.btn_copy_macros = QPushButton("复制 C 宏")
        self.btn_copy_macros.clicked.connect(self._on_copy_macros)
        mhdr.addWidget(self.btn_copy_macros)
        self.btn_hide_macros = QPushButton("收起")
        self.btn_hide_macros.clicked.connect(lambda: self.macro_card.setVisible(False))
        mhdr.addWidget(self.btn_hide_macros)
        mlay.addLayout(mhdr)

        mono = QFont("Menlo" if sys.platform == "darwin" else "Consolas", 10 if sys.platform == "win32" else 11)
        self.txt_macros = QPlainTextEdit()
        self.txt_macros.setReadOnly(True)
        self.txt_macros.setFont(mono)
        self.txt_macros.setMaximumHeight(82)
        mlay.addWidget(self.txt_macros)
        root.addWidget(self.macro_card)

        # --- 6. 5 阶段纯纵向滚动流水线 ---
        self.scroll_area = QScrollArea()
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setFrameShape(QFrame.Shape.NoFrame)
        self.scroll_area.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)

        content = QWidget()
        cl = QVBoxLayout(content)
        cl.setContentsMargins(0, 0, 4, 4)
        cl.setSpacing(8)

        steps_by_stage: dict[str, list[tuple[str, int]]] = {sid: [] for sid, _, _ in STAGES}
        for step_id, stage_id, _eng, _tgt, _title, _desc, detail_tab in STEP_SPECS:
            steps_by_stage[stage_id].append((step_id, detail_tab))

        for stage_id, stage_title, stage_desc in STAGES:
            card = QFrame()
            card.setObjectName("PipelineStageCard")
            card.setFrameShape(QFrame.Shape.StyledPanel)
            sl = QVBoxLayout(card)
            sl.setContentsMargins(10, 8, 10, 8)
            sl.setSpacing(6)

            shdr = QHBoxLayout()
            shdr.setContentsMargins(0, 0, 0, 0)
            lbl_st = QLabel(stage_title)
            shdr.addWidget(lbl_st)
            lbl_sd = QLabel(stage_desc)
            lbl_sd.setWordWrap(True)
            shdr.addWidget(lbl_sd, 1)
            lbl_sc = QLabel("")
            shdr.addWidget(lbl_sc)
            sl.addLayout(shdr)

            self._stage_cards[stage_id] = (card, lbl_st, lbl_sd, lbl_sc)

            for step_id, detail_tab in steps_by_stage[stage_id]:
                row = _StepRowWidget(step_id, detail_tab, card)
                row.sig_run_clicked.connect(self.sig_run_step.emit)
                row.sig_detail_clicked.connect(self.sig_open_detail_tab.emit)
                sl.addWidget(row)
                self._step_rows[step_id] = row

            cl.addWidget(card)

        cl.addStretch(1)
        self.scroll_area.setWidget(content)
        root.addWidget(self.scroll_area, 1)

    # =========================================================================
    # 状态刷新与镜像控制接口
    # =========================================================================
    def render_pipeline(
        self,
        view: ResolvedPipelineView,
        *,
        active_step_id: str | None = None,
        busy: bool = False,
    ) -> None:
        self._last_pipeline = view
        self._active_step_id = active_step_id
        self._busy = busy

        self.lbl_board.setText(view.board_label)
        self.lbl_sensor_pill.setText(f"传感: {view.sensor_label}")
        self.lbl_align_pill.setText(f"对齐: {view.align_label}")
        dec_txt = f" · 声明 {view.declared_count}" if view.declared_count > 0 else ""
        self.lbl_progress_pill.setText(f"已实测 {view.verified_count}/{view.applicable_count}{dec_txt}")

        self.btn_trust_hw.blockSignals(True)
        self.btn_trust_hw.setChecked(view.hw_trusted_override)
        self.btn_trust_hw.blockSignals(False)
        self.btn_trust_hw.setEnabled(view.connected and (not busy))
        self.btn_reset_cache.setEnabled(view.connected and (not busy))

        rem = len(view.recommended_queue)
        if busy:
            self.btn_run_seq.setVisible(False)
            self.btn_abort.setVisible(True)
            self.btn_abort.setEnabled(True)
        else:
            self.btn_abort.setVisible(False)
            self.btn_run_seq.setVisible(True)
            if not view.connected:
                self.btn_run_seq.setText("▶ 一键顺序执行")
                self.btn_run_seq.setEnabled(False)
            elif rem > 0:
                self.btn_run_seq.setText(f"▶ 一键顺序执行 ({rem} 步)")
                self.btn_run_seq.setEnabled(True)
            elif view.needs_reflash_1u:
                self.btn_run_seq.setText("✓ 0U 阶段已完成 (待重烧 1U)")
                self.btn_run_seq.setEnabled(False)
            else:
                self.btn_run_seq.setText("✓ 适用步骤已全部完成")
                self.btn_run_seq.setEnabled(False)

        if view.banner_text.strip():
            self.lbl_banner.setText(view.banner_text.strip())
            self.banner_frame.setVisible(True)
        else:
            self.banner_frame.setVisible(False)

        # 按阶段更新每行视图与阶段完成计数
        by_stage: dict[str, list[ResolvedStepView]] = {sid: [] for sid, _, _ in STAGES}
        for sv in view.steps:
            by_stage[sv.stage_id].append(sv)
            row = self._step_rows.get(sv.step_id)
            if row is not None:
                row.update_view(sv, is_active=(sv.step_id == active_step_id), busy_global=busy)

        for stage_id, (_card, _lbl_st, _lbl_sd, lbl_sc) in self._stage_cards.items():
            slist = [x for x in by_stage[stage_id] if x.trust != TRUST_NA]
            if not slist:
                lbl_sc.setText("已自动略过")
            else:
                done_n = sum(1 for x in slist if x.trust in (TRUST_VERIFIED, TRUST_DECLARED))
                lbl_sc.setText(f"{done_n}/{len(slist)}")

        self.apply_theme(current_theme())

    def set_live_status(self, text: str) -> None:
        self.lbl_live.setText(text)

    def show_calib_macros(self, macros_text: str) -> None:
        txt = macros_text.strip()
        if not txt:
            self.macro_card.setVisible(False)
            return
        self.txt_macros.setPlainText(txt + "\n")
        self.macro_card.setVisible(True)

    def set_gate_mirror(self, active: bool, title: str, body: str, choices: Any, *, is_motion: bool = True) -> None:
        for b in self._gate_buttons:
            b.setParent(None)
            b.deleteLater()
        self._gate_buttons.clear()
        if not active:
            self.gate_bar.setVisible(False)
            return
        self._gate_is_motion = bool(is_motion)
        prefix = "⚠ [会启动电机发波]" if is_motion else "[人工确认 / 无发波]"
        self.lbl_gate_title.setText(f"{prefix}  {title}")
        self.lbl_gate_body.setText(body)
        for key, label in choices:
            btn = QPushButton(str(label))
            btn.setMinimumHeight(28)
            k_str = str(key)
            btn.clicked.connect(lambda _c=False, val=k_str: self.sig_gate_answered.emit(val))
            self.gate_btn_flow.addWidget(btn)
            self._gate_buttons.append(btn)
        self._style_gate_bar(current_theme())
        self.gate_bar.setVisible(True)

    def set_passive_mirror(self, active: bool, hint: str = "") -> None:
        self.lbl_passive_hint.setText(hint)
        self.passive_bar.setVisible(bool(active))

    def _on_copy_macros(self) -> None:
        txt = self.txt_macros.toPlainText().strip()
        if not txt:
            return
        cb = QApplication.clipboard()
        if cb is not None:
            cb.setText(txt)
        self.sig_status.emit("✓ 已复制传感器标定 C 宏到剪贴板")

    # =========================================================================
    # 主题着色
    # =========================================================================
    def _style_gate_bar(self, t: ThemeTokens) -> None:
        if self._gate_is_motion:
            bg, fg, bdr = t.warn_bg, t.warn_fg, t.warn_border
        else:
            bg, fg, bdr = t.info_bg, t.info_fg, t.info_border
        self.gate_bar.setStyleSheet(
            f"QFrame#PipelineGateBar {{ background-color:{bg}; border:2px solid {bdr}; border-radius:6px; }}"
        )
        self.lbl_gate_title.setStyleSheet(f"font-weight:700; font-size:13px; color:{fg}; border:none; background:transparent;")
        self.lbl_gate_body.setStyleSheet(f"color:{t.text_primary}; font-size:12px; border:none; background:transparent;")

    def apply_theme(self, t: ThemeTokens) -> None:
        self.header_card.setStyleSheet(
            f"QFrame#PipelineHeaderCard {{ background-color:{t.bg_card}; border:1px solid {t.border}; border-radius:6px; }}"
        )
        self.lbl_board.setStyleSheet(f"font-weight:700; font-size:13px; color:{t.text_title}; border:none;")
        pill_base = "border-radius:4px; padding:2px 8px; font-size:11.5px; font-weight:600;"
        self.lbl_sensor_pill.setStyleSheet(
            f"background-color:{t.bg_surface}; color:{t.text_primary}; border:1px solid {t.border_strong}; {pill_base}"
        )
        self.lbl_progress_pill.setStyleSheet(
            f"background-color:{t.info_bg}; color:{t.info_fg}; border:1px solid {t.info_border}; {pill_base}"
        )

        v = self._last_pipeline
        if v is not None and v.connected:
            if v.needs_reflash_1u:
                a_bg, a_fg, a_bdr = t.warn_bg, t.warn_fg, t.warn_border
            elif v.align_level == ALIGN_ABSOLUTE:
                a_bg, a_fg, a_bdr = t.ok_bg, t.ok_fg, t.ok_border
            elif v.align_level == ALIGN_ROUGH:
                a_bg, a_fg, a_bdr = t.info_bg, t.info_fg, t.info_border
            else:
                a_bg, a_fg, a_bdr = t.bg_surface, t.text_secondary, t.border_strong
        else:
            a_bg, a_fg, a_bdr = t.bg_surface, t.text_muted, t.border
        self.lbl_align_pill.setStyleSheet(
            f"background-color:{a_bg}; color:{a_fg}; border:1px solid {a_bdr}; {pill_base}"
        )

        self.btn_run_seq.setStyleSheet(
            f"QPushButton {{ background-color:{t.ok_bg}; color:{t.ok_fg}; font-weight:700; "
            f"border:1px solid {t.ok_border}; border-radius:5px; padding:4px 12px; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.btn_trust_hw.setStyleSheet(
            "QPushButton { padding: 4px 10px; border-radius:5px; }"
            f"QPushButton:checked {{ background-color:{t.btn_checked_bg}; border:1px solid {t.btn_checked_border}; color:{t.btn_checked_fg}; font-weight:700; }}"
        )
        self.btn_abort.setStyleSheet(
            f"QPushButton {{ background-color:{t.err_bg}; color:{t.err_fg}; font-weight:700; "
            f"border:1px solid {t.err_border}; border-radius:5px; padding:4px 12px; }}"
        )
        self.lbl_live.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_accent}; border:none;")

        bkind = v.banner_kind if v is not None else "info"
        if bkind == "ok":
            bbg, bfg, bbdr = t.ok_bg, t.ok_fg, t.ok_border
        elif bkind == "warn":
            bbg, bfg, bbdr = t.warn_bg, t.warn_fg, t.warn_border
        else:
            bbg, bfg, bbdr = t.info_bg, t.info_fg, t.info_border
        self.banner_frame.setStyleSheet(
            f"QFrame#PipelineBanner {{ background-color:{bbg}; border:1px solid {bbdr}; border-radius:6px; }}"
        )
        self.lbl_banner.setStyleSheet(f"color:{bfg}; font-size:11.5px; font-weight:600; border:none; background:transparent;")

        self._style_gate_bar(t)
        self.passive_bar.setStyleSheet(
            f"QFrame#PipelinePassiveBar {{ background-color:{t.info_bg}; border:1px solid {t.info_border}; border-radius:6px; }}"
        )
        self.lbl_passive_hint.setStyleSheet(f"font-weight:700; color:{t.info_fg}; border:none; background:transparent;")

        self.macro_card.setStyleSheet(
            f"QFrame#PipelineMacroCard {{ background-color:{t.ok_bg}; border:1px solid {t.ok_border}; border-radius:6px; }}"
        )
        self.lbl_macro_title.setStyleSheet(f"font-weight:700; color:{t.ok_fg}; font-size:11.5px; border:none; background:transparent;")

        for card, lbl_st, lbl_sd, lbl_sc in self._stage_cards.values():
            card.setStyleSheet(
                f"QFrame#PipelineStageCard {{ background-color:{t.bg_surface}; border:1px solid {t.border}; border-radius:7px; }}"
            )
            lbl_st.setStyleSheet(f"font-weight:700; font-size:12.5px; color:{t.text_accent}; border:none; background:transparent;")
            lbl_sd.setStyleSheet(f"font-size:11px; color:{t.text_muted}; border:none; background:transparent;")
            lbl_sc.setStyleSheet(
                f"font-family:Menlo,monospace; font-size:11px; font-weight:700; color:{t.text_secondary}; border:none; background:transparent;"
            )

        for row in self._step_rows.values():
            row.apply_theme(t)
