#!/usr/bin/env python3
"""
PMSM Workbench — 实时监控页子面板组件 (Tab 1 子模块)
====================================================
将原 main_window.py 中耦合的三大子面板独立模块化，职责单一、零跨层泄漏：
  - QuickControlRail       : 右侧快捷控制栏（启停 / 模式 / 停机策略 / 同步核 / 速度给定 / 可折叠矢量给定）
  - DebugLogPanel          : 底栏只读 Debug UART 日志面板（deque 有界队列 + 50 ms 批量合批刷屏）
  - DisconnectedWelcomeCard: 通道未连接或面板全收起时的居中引导卡
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import deque
from datetime import datetime
from pathlib import Path
import sys
from typing import Any, Callable

from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QColor, QTextCharFormat, QTextCursor
from PySide6.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import (  # noqa: E402
    DeviceBoundCombo,
    DeviceBoundSlider,
    DeviceBoundSpinBox,
    set_style_cached,
)


class QuickControlRail(QWidget):
    """右侧窄栏：高频快捷动作（所有设备绑定控件严格执行 Request → Ack → Commit）。"""

    sig_vec_fold_changed = Signal(bool)

    def __init__(
        self,
        *,
        write_reg_fn: Callable[[int, int, str], bool],
        write_vectors_fn: Callable[[float, float, float, float], None],
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._write_reg = write_reg_fn
        self._write_vectors = write_vectors_fn
        self._sync_mode_addr: int | None = None
        self._fault_active: bool = False
        self._show_open_step: bool = True
        self._foc_freq_hz: int = 20000
        self._pole_pairs: int = 0
        self._last_open_step_raw: int = 0
        self._blocked_modes: frozenset[int] = frozenset()
        self._blocked_mode_reason: str = ""
        self._cmd_connected: bool = False

        self.setMinimumWidth(235)
        self.setMaximumWidth(320)
        self._build_ui()

    @property
    def sync_mode_addr(self) -> int | None:
        return self._sync_mode_addr

    @staticmethod
    def _q16_spin(lo: float, hi: float, val: float) -> QDoubleSpinBox:
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setDecimals(4)
        sp.setSingleStep(0.01)
        sp.setValue(val)
        return sp

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(4, 0, 2, 0)
        lay.setSpacing(6)

        # 启停与模式（所有部件受 CMD 通道门控，先发令、凭固件 ACK 更新显示）
        run_box = QGroupBox("运行控制")
        rg = QGridLayout(run_box)
        rg.setContentsMargins(6, 6, 6, 6)
        rg.setSpacing(5)

        self.btn_en = QPushButton("▶ 使能")
        self.btn_en.clicked.connect(lambda: self._write_reg(mt.REG_RUN_CMD, 1, "使能 (RUN_CMD=1)"))
        self.btn_dis = QPushButton("■ 停机")
        self.btn_dis.clicked.connect(lambda: self._write_reg(mt.REG_RUN_CMD, 0, "停机 (RUN_CMD=0)"))
        self.btn_clr = QPushButton("清故障")
        self.btn_clr.clicked.connect(lambda: self._write_reg(mt.REG_FAULT_CLR, 1, "清故障 (FAULT_CLR=1)"))
        rg.addWidget(self.btn_en, 0, 0)
        rg.addWidget(self.btn_dis, 0, 1)
        rg.addWidget(self.btn_clr, 0, 2)

        self._lbl_ctrl_mode = QLabel("模式:")
        rg.addWidget(self._lbl_ctrl_mode, 1, 0)
        self.cb_ctrl_mode = DeviceBoundCombo()
        for k, v in mt.CTRL_MODE_NAMES.items():
            self.cb_ctrl_mode.addItem(f"{k}:{v}", k)
        self.cb_ctrl_mode.sync_confirmed(mt.CTRL_MODE_VELOCITY, force=True)
        self.cb_ctrl_mode.setToolTip("选中经 CMD 下发控制模式；仅固件回复 ACK 后更新（运行态切模式会被固件拒绝）")
        self.cb_ctrl_mode.set_commit_handler(self._commit_ctrl_mode)
        rg.addWidget(self.cb_ctrl_mode, 1, 1, 1, 2)

        self._lbl_stop_mode = QLabel("停机:")
        rg.addWidget(self._lbl_stop_mode, 2, 0)
        self.cb_stop_mode = DeviceBoundCombo()
        self.cb_stop_mode.addItem("0:FREE (自由滑行)", 0)
        self.cb_stop_mode.addItem("1:BRAKE (电子刹车)", 1)
        self.cb_stop_mode.sync_confirmed(0, force=True)
        self.cb_stop_mode.setToolTip("选中经 CMD 下发停机策略，收到固件 ACK 后更新")
        self.cb_stop_mode.set_commit_handler(
            lambda val, txt: self._write_reg(mt.REG_STOP_MODE, int(val), f"停机策略 ({txt})")
        )
        rg.addWidget(self.cb_stop_mode, 2, 1, 1, 2)

        self._lbl_sync_mode = QLabel("同步核:")
        rg.addWidget(self._lbl_sync_mode, 3, 0)
        self.cb_sync_mode = DeviceBoundCombo()
        for k, v in mt.SPD_SYNC_MODE_NAMES.items():
            self.cb_sync_mode.addItem(f"{k}:{v}", k)
        self.cb_sync_mode.sync_confirmed(2, force=True)
        self.cb_sync_mode.setToolTip("选中经 CMD 下发观测输入同步核，仅非运行态允许切换")
        self.cb_sync_mode.set_commit_handler(self._commit_sync_mode)
        rg.addWidget(self.cb_sync_mode, 3, 1, 1, 2)
        lay.addWidget(run_box)

        # 速度给定（未编辑时实时镜像板卡 SPD_TARGET；回车/松手先发令、凭 ACK 生效）
        self._spd_box = QGroupBox("速度给定")
        self._spd_box.setToolTip("空闲时实时同步板卡 SPD_TARGET；输入框按 Enter 或滑条松手下发并凭固件 ACK 生效")
        sl = QVBoxLayout(self._spd_box)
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
        lay.addWidget(self._spd_box)

        # 可折叠矢量与开环给定区（仅展开时参与按页回读）
        self.btn_vec_fold = QPushButton("▸ 矢量与开环给定 (Idq / Udq / 电频)")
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

        # OPEN_STEP (0x0118) 开环旋转虚拟电频控制（OPEN_VOLT / OPEN_CURR I/F 共用）
        self._open_step_box = QWidget()
        osl = QVBoxLayout(self._open_step_box)
        osl.setContentsMargins(0, 4, 0, 0)
        osl.setSpacing(3)
        os_row = QHBoxLayout()
        os_row.setContentsMargins(0, 0, 0, 0)
        os_row.setSpacing(4)
        os_row.addWidget(QLabel("开环电频:"))
        self.sp_open_hz = DeviceBoundSpinBox()
        self.sp_open_hz.setRange(-250.0, 250.0)
        self.sp_open_hz.setDecimals(2)
        self.sp_open_hz.setSingleStep(1.0)
        self.sp_open_hz.sync_confirmed(0.0, force=True)
        self.sp_open_hz.setToolTip(
            "OPEN_STEP (0x0118)：设置 OPEN_VOLT / OPEN_CURR (I/F) 虚拟电角度旋转电频 (Hz)，\n"
            "固件自动按 OpenAcc_pu (0x0214) 平滑斜坡追频；输入后按 Enter 下发"
        )
        self.sp_open_hz.set_commit_handler(self._commit_open_hz)
        os_row.addWidget(self.sp_open_hz, 1)
        self._lbl_open_hz_unit = QLabel("Hz ↵")
        os_row.addWidget(self._lbl_open_hz_unit)
        osl.addLayout(os_row)

        self.lbl_open_step_info = QLabel("≈ 0.0 rpm | 0.00 ticks/拍")
        osl.addWidget(self.lbl_open_step_info)

        os_qrow = QHBoxLayout()
        os_qrow.setContentsMargins(0, 0, 0, 0)
        os_qrow.setSpacing(3)
        for hz_preset in (-10.0, -5.0, 0.0, 5.0, 10.0, 20.0):
            lbl_p = f"{hz_preset:+.0f}" if hz_preset != 0 else "0"
            bp = QPushButton(lbl_p)
            bp.setStyleSheet("QPushButton { padding: 2px 2px; font-size:10.5px; }")
            bp.setToolTip(f"下发开环电频 {hz_preset:+.1f} Hz (OPEN_STEP 0x0118)")
            bp.clicked.connect(lambda _c=False, v=hz_preset: self._quick_open_hz(v))
            os_qrow.addWidget(bp)
        osl.addLayout(os_qrow)
        vg.addWidget(self._open_step_box, 3, 0, 1, 4)

        self.vec_box.setVisible(False)
        self.btn_vec_fold.toggled.connect(self._on_toggle_vec_fold)
        lay.addWidget(self.vec_box)

        lay.addStretch(1)

    def apply_theme(self, t: ThemeTokens) -> None:
        self.btn_en.setStyleSheet(
            f"QPushButton {{ background-color:{t.btn_enable_bg}; color:#FFFFFF; font-weight:700; border:1px solid {t.btn_enable_bg}; }}"
            f"QPushButton:hover {{ background-color:{t.btn_enable_hover}; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self._lbl_spd_unit.setStyleSheet(f"color:{t.text_muted}; font-family:Menlo,monospace; font-size:11px;")
        self._lbl_open_hz_unit.setStyleSheet(f"color:{t.text_muted}; font-family:Menlo,monospace; font-size:11px;")
        self.lbl_open_step_info.setStyleSheet(f"color:{t.text_muted}; font-family:Menlo,monospace; font-size:10.5px;")
        self.btn_vec_fold.setStyleSheet(
            f"QPushButton {{ text-align:left; padding:4px 8px; color:{t.text_accent}; }}"
            f"QPushButton:disabled {{ color:{t.disabled_fg}; }}"
        )
        self._refresh_fault_btn_style(t)

    def _refresh_fault_btn_style(self, t: ThemeTokens | None = None) -> None:
        th = current_theme() if t is None else t
        if self._fault_active:
            set_style_cached(
                self.btn_clr,
                (th.mode, "fault_active"),
                f"QPushButton {{ background-color:{th.pill_state_fault_bg}; color:{th.pill_state_fault_fg}; "
                f"font-weight:700; border:1px solid {th.err_border}; }}"
                f"QPushButton:disabled {{ background-color:{th.disabled_bg}; color:{th.disabled_fg}; border-color:{th.disabled_border}; }}",
            )
        else:
            set_style_cached(self.btn_clr, (th.mode, "normal"), "")

    def set_fault_active(self, active: bool) -> None:
        """存在锁存故障时高亮提示「清故障」按钮（不隐藏启停键，保证安全常驻）。"""
        flag = bool(active)
        if flag != self._fault_active:
            self._fault_active = flag
            self._refresh_fault_btn_style()

    def _refresh_enable_policy(self) -> None:
        cur_m = self.cb_ctrl_mode.confirmed_data()
        if cur_m is None:
            cur_m = self.cb_ctrl_mode.currentData()
        cur_m_i = int(cur_m) if cur_m is not None else -1
        if self._cmd_connected and cur_m_i in self._blocked_modes:
            self.btn_en.setEnabled(False)
            mname = mt.CTRL_MODE_NAMES.get(cur_m_i, str(cur_m_i))
            self.btn_en.setToolTip(
                f"当前处于 0U 未标定态，禁止在 {mname} 下使能；\n"
                "请先切至 LOCK_AXIS / OPEN_VOLT / OPEN_CURR，或在「标定与验收向导」完成标定并重烧 1U。"
            )
        else:
            self.btn_en.setEnabled(self._cmd_connected)
            self.btn_en.setToolTip("下发使能指令 (RUN_CMD=1)" if self._cmd_connected else "需先连接 CMD (Modbus) 串口")

    def apply_capabilities(self, caps: Any) -> int | None:
        """按统一五源策略快照投影快捷控制栏：能力裁剪、0U 闭环硬锁、OD 指纹保护与通道使能。"""
        ui = caps.ui
        eng = caps.engine
        self._cmd_connected = bool(caps.links.cmd_connected)
        self.setEnabled(self._cmd_connected)
        self.setToolTip("" if self._cmd_connected else "需先连接 CMD (Modbus) 串口")

        self._blocked_modes = frozenset(getattr(eng, "blocked_ctrl_modes", ()))
        self._blocked_mode_reason = str(getattr(eng, "blocked_ctrl_mode_reason", ""))

        modes_policy = getattr(caps, "modes", ())
        policy_items: list[tuple[str, Any, bool, str]] = []
        if modes_policy:
            for ma in modes_policy:
                if not ma.supported:
                    continue
                lbl = f"{ma.mode_id}:{ma.name}" if ma.allowed else f"{ma.mode_id}:{ma.name} [🔒0U]"
                policy_items.append((lbl, ma.mode_id, ma.allowed, ma.reason))
        if not policy_items:
            for k in ui.supported_ctrl_modes:
                if k in mt.CTRL_MODE_NAMES:
                    policy_items.append((f"{k}:{mt.CTRL_MODE_NAMES[k]}", k, True, ""))
        if not policy_items:
            policy_items = [(f"{k}:{v}", k, True, "") for k, v in mt.CTRL_MODE_NAMES.items()]

        allowed_modes = [d for _l, d, en, _t in policy_items if en]
        fallback_mode = allowed_modes[0] if allowed_modes else policy_items[0][1]
        if mt.CTRL_MODE_VELOCITY in allowed_modes:
            fallback_mode = mt.CTRL_MODE_VELOCITY
        elif mt.CTRL_MODE_OPEN_CURR in allowed_modes:
            fallback_mode = mt.CTRL_MODE_OPEN_CURR
        self.cb_ctrl_mode.set_items_with_policy(policy_items, fallback_data=fallback_mode)
        self._lbl_ctrl_mode.setVisible(ui.show_ctrl_mode_row)
        self.cb_ctrl_mode.setVisible(ui.show_ctrl_mode_row)

        all_stop_modes = [("0:FREE (自由滑行)", 0), ("1:BRAKE (电子刹车)", 1)]
        self.cb_stop_mode.set_items(all_stop_modes if ui.show_stop_mode_row else [all_stop_modes[0]], fallback_data=0)
        self._lbl_stop_mode.setVisible(ui.show_stop_mode_row)
        self.cb_stop_mode.setVisible(ui.show_stop_mode_row)

        self._sync_mode_addr = ui.sync_mode_addr
        self._lbl_sync_mode.setVisible(ui.show_sync_mode_row)
        self.cb_sync_mode.setVisible(ui.show_sync_mode_row)
        od_ro = bool(getattr(eng, "od_hash_mismatch", False))
        self.cb_sync_mode.setEnabled(ui.show_sync_mode_row and (not od_ro))
        if ui.show_sync_mode_row and self._sync_mode_addr is not None:
            if od_ro:
                self.cb_sync_mode.setToolTip("OD 契约指纹不匹配，已启用只读保护，禁止写入业务参数区")
            else:
                self.cb_sync_mode.setToolTip(
                    f"选中经 CMD 下发观测输入同步核 (0x{self._sync_mode_addr:04X})，仅非运行态允许切换"
                )

        vel_allowed = mt.CTRL_MODE_VELOCITY not in self._blocked_modes
        self._spd_box.setVisible(ui.show_speed_box)
        self._spd_box.setEnabled(self._cmd_connected and vel_allowed)
        if not vel_allowed:
            self._spd_box.setToolTip(self._blocked_mode_reason)
        else:
            self._spd_box.setToolTip("空闲时实时同步板卡 SPD_TARGET；输入框按 Enter 或滑条松手下发并凭固件 ACK 生效")

        self._show_open_step = bool(getattr(ui, "show_open_step", False))
        self._foc_freq_hz = int(getattr(ui, "foc_freq_hz", 20000) or 20000)
        self._pole_pairs = int(getattr(ui, "pole_pairs", 0) or 0)
        self._open_step_box.setVisible(self._show_open_step)
        self._refresh_open_step_readout(self._last_open_step_raw)

        self.btn_vec_fold.setVisible(ui.show_vector_fold)
        fold_title = "矢量与开环给定 (Idq / Udq / 电频)" if self._show_open_step else "矢量给定 (Idq / Udq)"
        if not ui.show_vector_fold:
            self.btn_vec_fold.blockSignals(True)
            self.btn_vec_fold.setChecked(False)
            self.btn_vec_fold.setText("▸ " + fold_title)
            self.btn_vec_fold.blockSignals(False)
            self.vec_box.setVisible(False)
        else:
            self.btn_vec_fold.setText(("▾ " if self.btn_vec_fold.isChecked() else "▸ ") + fold_title)
        self._refresh_enable_policy()
        return self._sync_mode_addr

    def sync_mirror(self, cfg: dict[str, Any]) -> None:
        """将板卡真实命令态静默镜像到快捷控制栏各控件（编辑/展开/拖动期间防抢焦）。"""
        if "ctrl_mode" in cfg:
            self.cb_ctrl_mode.sync_confirmed(int(cfg["ctrl_mode"]))
            self._refresh_enable_policy()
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
        if "open_step" in cfg:
            self._sync_open_step_raw(int(cfg["open_step"]), force=False)
        if "vectors" in cfg:
            id_v, iq_v, ud_v, uq_v = cfg["vectors"]
            for sp, val in ((self.sp_id, id_v), (self.sp_iq, iq_v), (self.sp_ud, ud_v), (self.sp_uq, uq_v)):
                if not sp.hasFocus():
                    sp.blockSignals(True)
                    sp.setValue(max(sp.minimum(), min(sp.maximum(), float(val))))
                    sp.blockSignals(False)

    def sync_written_reg(self, addr: int, u32: int) -> None:
        if addr == mt.REG_CTRL_MODE:
            self.cb_ctrl_mode.sync_confirmed(u32, force=True)
            self._refresh_enable_policy()
        elif addr == mt.REG_STOP_MODE:
            self.cb_stop_mode.sync_confirmed(u32, force=True)
        elif self._sync_mode_addr is not None and addr == self._sync_mode_addr:
            self.cb_sync_mode.sync_confirmed(u32, force=True)
        elif addr == mt.REG_SPD_TARGET:
            spd_pu = max(-1.0, min(1.0, mt.u32_to_s32(u32) / 65536.0))
            self.sp_spd_target.sync_confirmed(spd_pu, force=True)
            self.sl_spd.sync_confirmed(int(round(spd_pu * 100)), force=True)
        elif addr == mt.REG_OPEN_STEP:
            self._sync_open_step_raw(u32, force=True)

    def sync_estop_zero(self) -> None:
        self.sp_spd_target.sync_confirmed(0.0, force=True)
        self.sl_spd.sync_confirmed(0, force=True)

    def _on_toggle_vec_fold(self, checked: bool) -> None:
        self.vec_box.setVisible(checked)
        fold_title = "矢量与开环给定 (Idq / Udq / 电频)" if self._show_open_step else "矢量给定 (Idq / Udq)"
        self.btn_vec_fold.setText(("▾ " if checked else "▸ ") + fold_title)
        self.sig_vec_fold_changed.emit(checked)

    def _commit_ctrl_mode(self, val: Any, txt: str) -> bool:
        mode_i = int(val)
        ok = self._write_reg(mt.REG_CTRL_MODE, mode_i, f"控制模式 ({txt})")
        if ok and mode_i in (mt.CTRL_MODE_OPEN_VOLT, mt.CTRL_MODE_OPEN_CURR, mt.CTRL_MODE_LOCK_AXIS):
            if self.btn_vec_fold.isVisible() and not self.btn_vec_fold.isChecked():
                self.btn_vec_fold.setChecked(True)
        if ok:
            self._refresh_enable_policy()
        return ok

    def _open_step_q16_from_hz(self, hz: float) -> int:
        foc = max(1000.0, float(self._foc_freq_hz))
        ticks_per_step = float(hz) * 65536.0 / foc
        raw_s32 = int(round(ticks_per_step * 65536.0))
        limit = 8192 * 65536
        raw_s32 = max(-limit, min(limit, raw_s32))
        return raw_s32 & 0xFFFFFFFF

    def _refresh_open_step_readout(self, raw_u32: int) -> None:
        s32 = mt.u32_to_s32(int(raw_u32))
        ticks_per_step = s32 / 65536.0
        foc = max(1000.0, float(self._foc_freq_hz))
        hz = ticks_per_step * foc / 65536.0
        if self._pole_pairs > 0:
            rpm = hz * 60.0 / float(self._pole_pairs)
            self.lbl_open_step_info.setText(f"≈ {rpm:+.1f} rpm | {ticks_per_step:+.2f} ticks/拍")
        else:
            self.lbl_open_step_info.setText(f"{ticks_per_step:+.2f} ticks/拍 (f_FOC={int(foc)} Hz)")

    def _sync_open_step_raw(self, raw_u32: int, *, force: bool = False) -> None:
        self._last_open_step_raw = int(raw_u32) & 0xFFFFFFFF
        s32 = mt.u32_to_s32(self._last_open_step_raw)
        foc = max(1000.0, float(self._foc_freq_hz))
        hz = (s32 / 65536.0) * foc / 65536.0
        hz_clamped = max(self.sp_open_hz.minimum(), min(self.sp_open_hz.maximum(), hz))
        self.sp_open_hz.sync_confirmed(hz_clamped, force=force)
        self._refresh_open_step_readout(self._last_open_step_raw)

    def _commit_open_hz(self, hz_val: float) -> bool:
        raw_u32 = self._open_step_q16_from_hz(hz_val)
        ok = self._write_reg(mt.REG_OPEN_STEP, raw_u32, f"开环电频 {hz_val:+.2f} Hz (OPEN_STEP)")
        if ok:
            self._last_open_step_raw = raw_u32
            self._refresh_open_step_readout(raw_u32)
        return ok

    def _quick_open_hz(self, hz_val: float) -> None:
        if self._commit_open_hz(hz_val):
            self.sp_open_hz.sync_confirmed(hz_val, force=True)

    def _commit_sync_mode(self, val: Any, txt: str) -> bool:
        if self._sync_mode_addr is None:
            return False
        return self._write_reg(self._sync_mode_addr, int(val), f"观测同步核 ({txt})")

    def _commit_spd_target(self, val_pu: float) -> bool:
        ok = self._write_reg(mt.REG_SPD_TARGET, mt.float_to_q16(val_pu), f"速度目标 {val_pu:+.3f} PU")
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
        ok = self._write_reg(mt.REG_SPD_TARGET, mt.float_to_q16(val_pu), f"速度目标 {val_pu:+.2f} PU")
        if ok:
            self.sp_spd_target.sync_confirmed(val_pu, force=True)
        return ok

    def _quick_spd(self, val: float) -> None:
        if self._commit_spd_target(val):
            self.sp_spd_target.sync_confirmed(val, force=True)

    def _on_send_vectors(self) -> None:
        self._write_vectors(
            float(self.sp_id.value()),
            float(self.sp_iq.value()),
            float(self.sp_ud.value()),
            float(self.sp_uq.value()),
        )


class DebugLogPanel(QWidget):
    """底栏右侧：纯只读 Debug UART 日志流（deque 有界缓冲 + 50 ms 批量合批刷屏，零主线程抖动）。"""

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._buf = bytearray()
        self._all_lines: deque[tuple[str, str]] = deque(maxlen=4000)
        self._pending: list[tuple[str, str]] = []

        self._flush_timer = QTimer(self)
        self._flush_timer.setSingleShot(True)
        self._flush_timer.setInterval(50)
        self._flush_timer.timeout.connect(self._flush_pending)

        self._build_ui()

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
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
        self.ed_dbg_filter.textChanged.connect(self.refilter)
        bar.addWidget(self.ed_dbg_filter, 1)

        btn_clr = QPushButton("清空")
        btn_clr.setMaximumHeight(22)
        btn_clr.setStyleSheet("QPushButton { padding:1px 7px; font-size:11px; }")
        btn_clr.clicked.connect(self.clear)
        btn_save = QPushButton("保存")
        btn_save.setMaximumHeight(22)
        btn_save.setStyleSheet("QPushButton { padding:1px 7px; font-size:11px; }")
        btn_save.clicked.connect(self.save_log)
        bar.addWidget(btn_clr)
        bar.addWidget(btn_save)
        lay.addLayout(bar)

        self.txt_dbg = QPlainTextEdit()
        self.txt_dbg.setReadOnly(True)
        self.txt_dbg.setMaximumBlockCount(4000)
        self.txt_dbg.setPlaceholderText("只读日志通道（可选连接顶部 LOG 串口查看启动/FSM/NVM/故障打印）...")
        lay.addWidget(self.txt_dbg, 1)

    def apply_theme(self, t: ThemeTokens) -> None:
        self._lbl_dbg_title.setStyleSheet(f"color:{t.accent_green}; font-weight:600;")
        self.refilter()

    def stop_timers(self) -> None:
        self._flush_timer.stop()

    def feed_rx_bytes(self, data: bytes) -> None:
        ts_prefix = f"[{datetime.now().strftime('%H:%M:%S.%f')[:-3]}] " if self.chk_dbg_ts.isChecked() else ""
        self._buf.extend(data)
        added = False
        while True:
            nl = self._buf.find(b"\n")
            if nl < 0:
                if len(self._buf) > 4096:
                    self._buf.clear()
                break
            raw_line = bytes(self._buf[:nl]).rstrip(b"\r")
            del self._buf[: nl + 1]
            txt = raw_line.decode("utf-8", errors="replace")
            if not txt:
                continue
            lvl = "E" if "[E]" in txt else ("W" if "[W]" in txt else ("I" if "[I]" in txt else "RAW"))
            full_line = ts_prefix + txt
            self._all_lines.append((lvl, full_line))
            self._pending.append((lvl, full_line))
            added = True
        if added and not self._flush_timer.isActive():
            self._flush_timer.start()

    def append_error(self, err: str) -> None:
        item = ("E", f"[LOG SERIAL ERR] {err}")
        self._all_lines.append(item)
        self._pending.append(item)
        if not self._flush_timer.isActive():
            self._flush_timer.start()

    def _flush_pending(self) -> None:
        if not self._pending:
            return
        batch = self._pending
        self._pending = []
        flt = self.ed_dbg_filter.text().strip().lower()
        t = current_theme()
        colors = {"E": t.log_e, "W": t.log_w, "I": t.log_i, "RAW": t.log_raw}
        cur = self.txt_dbg.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.beginEditBlock()
        wrote = False
        try:
            for lvl, text in batch:
                if flt and flt not in text.lower():
                    continue
                fmt = QTextCharFormat()
                fmt.setForeground(QColor(colors.get(lvl, t.log_raw)))
                cur.insertText(text + "\n", fmt)
                wrote = True
        finally:
            cur.endEditBlock()
        if wrote and self.chk_dbg_scroll.isChecked():
            self.txt_dbg.setTextCursor(cur)
            self.txt_dbg.ensureCursorVisible()

    def refilter(self) -> None:
        self._flush_timer.stop()
        self._pending.clear()
        self.txt_dbg.clear()
        flt = self.ed_dbg_filter.text().strip().lower()
        t = current_theme()
        colors = {"E": t.log_e, "W": t.log_w, "I": t.log_i, "RAW": t.log_raw}
        cur = self.txt_dbg.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.beginEditBlock()
        try:
            for lvl, line in list(self._all_lines)[-1500:]:
                if flt and flt not in line.lower():
                    continue
                fmt = QTextCharFormat()
                fmt.setForeground(QColor(colors.get(lvl, t.log_raw)))
                cur.insertText(line + "\n", fmt)
        finally:
            cur.endEditBlock()
        if self.chk_dbg_scroll.isChecked():
            self.txt_dbg.setTextCursor(cur)
            self.txt_dbg.ensureCursorVisible()

    def clear(self) -> None:
        self._flush_timer.stop()
        self._pending.clear()
        self._all_lines.clear()
        self._buf.clear()
        self.txt_dbg.clear()

    def save_log(self) -> None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fn, _ = QFileDialog.getSaveFileName(self, "保存只读 Debug 日志", f"pmsm_log_{stamp}.log", "Log Files (*.log *.txt)")
        if fn:
            Path(fn).write_text("\n".join(line for _, line in self._all_lines) + "\n", encoding="utf-8")


class DisconnectedWelcomeCard(QWidget):
    """未连接任何通道或手动收起全部面板时的居中空态引导卡。"""

    sig_auto_discover = Signal()
    sig_pick_npz = Signal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._build_ui()

    def _build_ui(self) -> None:
        el = QVBoxLayout(self)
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
        self._btn_empty_auto.clicked.connect(self.sig_auto_discover.emit)
        btn_row.addWidget(self._btn_empty_auto)

        self._btn_empty_npz = QPushButton("载入 .npz 复盘")
        self._btn_empty_npz.setMinimumHeight(32)
        self._btn_empty_npz.clicked.connect(self.sig_pick_npz.emit)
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

    def apply_theme(self, t: ThemeTokens) -> None:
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

    def set_discover_busy(self, busy: bool) -> None:
        self._btn_empty_auto.setEnabled(not busy)
        self._btn_empty_auto.setText("探测中..." if busy else "自动连接")

    def set_collapsed_mode(self, any_avail: bool) -> None:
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
