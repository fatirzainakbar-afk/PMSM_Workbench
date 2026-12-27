#!/usr/bin/env python3
"""
PMSM Workbench — 独立对象字典实时调参台 (Tab 2)
================================================
面向日常控制环路整定与系统固化能力查询：
  - 顶部紧凑「系统固化档案与调参门禁卡」（初始化冻结身份 + 影响写参权限的准静态门禁）
  - 每次切入本页自动刷新系统档案与全部域 2 / 域 3 参数
  - 每行第 5 列采用常驻轻量 QLineEdit：双击全选直接输入不被打断、按 Enter 立即经 CMD 下发并回读核验、
    按 Esc 或失焦自动恢复板卡确认值
  - 写参被固件拒绝时界面无条件保持板卡真实值并弹窗说明中文原因
  - JSON 参数快照导出与载入对比
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import sys
import threading
from typing import Any, Callable

from PySide6.QtCore import QEvent, QTimer, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFocusEvent, QKeyEvent
from PySide6.QtWidgets import (
    QComboBox,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPushButton,
    QSizePolicy,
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
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import LINK_CMD, decode_caps_summary, diagnose_write_rejection, set_style_cached  # noqa: E402

_COL_ADDR = 0
_COL_ZONE = 1
_COL_NAME = 2
_COL_TYPE = 3
_COL_PERM = 4
_COL_VAL = 5
_COL_STAT = 6
_COL_DESC = 7

# 与固件 MotorCore::MTR_Impl_IsParamEditableState(state) 严格一致的可写主状态集合
_PARAM_EDITABLE_STATES: frozenset[int] = frozenset((0, 3, 4, 7))  # INIT / IDLE / READY / FAULT


def _edit_style(kind: str, t: ThemeTokens | None = None) -> str:
    th = current_theme() if t is None else t
    if kind == "clean":
        return (
            f"QLineEdit {{ background:{th.od_clean_bg}; color:{th.od_clean_fg}; border:1px solid {th.od_clean_border}; "
            "border-radius:3px; padding:1px 5px; font-family:Menlo,monospace; font-size:11.5px; }"
            f"QLineEdit:focus {{ border:1px solid {th.od_focus_border}; background:{th.od_focus_bg}; }}"
        )
    if kind == "dirty":
        return (
            f"QLineEdit {{ background:{th.od_dirty_bg}; color:{th.od_dirty_fg}; border:1px solid {th.od_dirty_border}; "
            "border-radius:3px; padding:1px 5px; font-family:Menlo,monospace; font-size:11.5px; }"
        )
    if kind == "ok":
        return (
            f"QLineEdit {{ background:{th.od_ok_bg}; color:{th.od_ok_fg}; border:1px solid {th.od_ok_border}; "
            "border-radius:3px; padding:1px 5px; font-family:Menlo,monospace; font-size:11.5px; }"
            f"QLineEdit:focus {{ border:1px solid {th.od_focus_border}; }}"
        )
    if kind == "err":
        return (
            f"QLineEdit {{ background:{th.od_err_bg}; color:{th.od_err_fg}; border:1px solid {th.od_err_border}; "
            "border-radius:3px; padding:1px 5px; font-family:Menlo,monospace; font-size:11.5px; }"
        )
    if kind == "locked":
        return (
            f"QLineEdit {{ background:{th.od_locked_bg}; color:{th.od_locked_fg}; border:1px solid {th.od_locked_border}; "
            "border-radius:3px; padding:1px 5px; font-family:Menlo,monospace; font-size:11.5px; }"
        )
    return (
        f"QLineEdit {{ background:{th.od_ro_bg}; color:{th.od_ro_fg}; border:1px solid transparent; "
        "border-radius:3px; padding:1px 5px; font-family:Menlo,monospace; font-size:11.5px; }"
    )


class _ParamLineEdit(QLineEdit):
    """常驻单元格输入框：按 Enter 立即经 CMD 下发，按 Esc 或未提交失焦恢复板卡确认值。"""

    def __init__(
        self,
        row: int,
        on_focus: Callable[[int], None],
        on_commit: Callable[[int], None],
        on_cancel: Callable[[int], None],
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._row = row
        self._on_focus = on_focus
        self._on_commit = on_commit
        self._on_cancel = on_cancel

    def event(self, ev: QEvent) -> bool:
        if ev.type() == QEvent.Type.ShortcutOverride and isinstance(ev, QKeyEvent) and ev.key() == Qt.Key.Key_Escape:
            ev.accept()
            return True
        return super().event(ev)

    def focusInEvent(self, event: QFocusEvent) -> None:
        self._on_focus(self._row)
        super().focusInEvent(event)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        key = event.key()
        if key in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            event.accept()
            if not self.isReadOnly():
                self._on_commit(self._row)
            return
        if key == Qt.Key.Key_Escape:
            event.accept()
            self._on_cancel(self._row)
            self.clearFocus()
            return
        super().keyPressEvent(event)

    def focusOutEvent(self, event: QFocusEvent) -> None:
        super().focusOutEvent(event)
        self._on_cancel(self._row)


class OdParamsWidget(QWidget):
    """独立对象字典实时调参台组件。"""

    sig_status = Signal(str)
    sig_param_written = Signal(int, object)  # reg_addr, u32_val (object 避免 Bit31=1 触发 PySide6 int32 溢出闪退)
    sig_sys_action = Signal(str, bool, str)  # cmd_name, ok, detail
    sig_profile_changed = Signal(object)  # op.OdProfile | None
    _sig_refresh_done = Signal(int, bool, bool, object, bool, object, object, str)
    _sig_nvm_done = Signal(bool, object, str)

    def __init__(self, modbus: ModbusService, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._profile: op.OdProfile | None = None
        self._evaluated: list[op.EvaluatedOdObject] = []
        self._entries: dict[int, op.EvaluatedOdObject] = {}
        self._param_metas: list[mt.RegMeta] = []
        self._profile_status_kind: str = "none"
        self._profile_status_msg: str = "未加载业务描述文件 — 连接板卡后自动匹配，或点击「载入描述文件」手动选择"
        self._hash_mismatch: bool = False
        self._addr_to_row: dict[int, int] = {}
        self._edits: list[_ParamLineEdit] = []
        self._orig_texts: dict[int, str] = {}
        self._dirty_rows: set[int] = set()
        self._inactive_rows: set[int] = set()
        self._populating = False
        self._pending_commit_row: int | None = None
        self._committing = False
        self._cmd_connected = False
        self._spd_algo = "unknown"  # "lsef" | "pi" | "unknown"
        self._sensor_type: int | None = None
        self._reg_types_raw: int | None = None
        self._last_state: int | None = None
        self._last_quiescent: int | None = None
        self._last_fault: int | None = None
        self._last_epoch: int | None = None
        self._last_nvm_word: int | None = None
        self._identity: bc.SysIdentity | None = None
        self._refresh_req_id = 0
        self._refreshing = False
        self._nvm_saving = False
        self._cap_has_nvm: bool | None = None
        self._cap_has_reset: bool | None = None
        self._sig_refresh_done.connect(self._on_refresh_done)
        self._sig_nvm_done.connect(self._on_nvm_done)
        self._build_ui()

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)

        # --- 顶部紧凑 2 行：设备信息与状态门禁 ---
        info_box = QGroupBox("设备信息与状态门禁")
        info_box.setToolTip("初始化冻结身份信息 + 影响写参权限的实时运行门禁")
        info_box.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Minimum)
        ig = QGridLayout(info_box)
        ig.setContentsMargins(10, 12, 10, 10)
        ig.setHorizontalSpacing(12)
        ig.setVerticalSpacing(7)

        self.lbl_sensor = self._kv("生效传感器: —")
        self.lbl_sensor_mask = self._kv("系统铭牌 (0xFE00): —")
        self.lbl_sensor_mask.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        self.lbl_spd_algo = self._kv("速度环架构: —")
        self.lbl_caps = self._kv("固件能力 (0xFE0C): —")
        self.lbl_caps.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)

        self.lbl_state = self._kv("主状态: —")
        self.lbl_quiesc = self._kv("写参门禁: —")
        self.lbl_fault = self._kv("故障锁存: —")
        self.lbl_run_cfg = self._kv("配置 / NVM: —")
        self.lbl_run_cfg.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)

        self.btn_sync = QPushButton("↻ 刷新全部")
        self.btn_sync.clicked.connect(lambda: self.refresh_all_params(silent=False))
        self.btn_nvm_save = QPushButton("存盘 NVM")
        self.btn_nvm_save.setToolTip("经 Modbus SYS_CMD (0x011E) 将当前参数异步持久化至片上 Flash")
        self.btn_nvm_save.clicked.connect(self._on_nvm_save_clicked)
        self.btn_soft_reset = QPushButton("软复位")
        self.btn_soft_reset.setToolTip("经 Modbus SYS_CMD (0x011E) 安全重启 MCU（仅停机/故障态允许）")
        self.btn_soft_reset.clicked.connect(self._on_soft_reset_clicked)

        ig.addWidget(self.lbl_sensor, 0, 0)
        ig.addWidget(self.lbl_spd_algo, 0, 1)
        ig.addWidget(self.lbl_sensor_mask, 0, 2, 1, 4)

        ig.addWidget(self.lbl_state, 1, 0)
        ig.addWidget(self.lbl_quiesc, 1, 1)
        ig.addWidget(self.lbl_fault, 1, 2)
        ig.addWidget(self.lbl_run_cfg, 1, 3)
        ig.addWidget(self.btn_nvm_save, 1, 4)
        ig.addWidget(self.btn_soft_reset, 1, 5)
        ig.addWidget(self.btn_sync, 0, 6, 3, 1)

        ig.addWidget(self.lbl_caps, 2, 0, 1, 6)
        ig.setColumnStretch(3, 1)
        lay.addWidget(info_box)

        # --- 主体：外部业务对象字典描述文件 + 参数字典 ---
        self._p_box = QGroupBox("参数字典")
        self._p_box.setToolTip("由外部描述文件 od_profile.json 描述，并经 0xFE22 契约指纹校验")
        p_lay = QVBoxLayout(self._p_box)
        p_lay.setContentsMargins(6, 10, 6, 6)
        p_lay.setSpacing(6)

        prof_bar = QHBoxLayout()
        prof_bar.setSpacing(6)
        self.btn_load_profile = QPushButton("载入描述文件")
        self.btn_load_profile.setToolTip(
            "从本地选择目标工程的 Config/od_profile.json（自动校对固定核心区越界、偶数对齐、板型与 0xFE22 指纹）"
        )
        self.btn_load_profile.clicked.connect(self._on_load_profile_clicked)
        prof_bar.addWidget(self.btn_load_profile)

        self.btn_unload_profile = QPushButton("卸载")
        self.btn_unload_profile.setToolTip("清空当前已载入的外部业务描述文件")
        self.btn_unload_profile.setEnabled(False)
        self.btn_unload_profile.clicked.connect(self._on_unload_profile_clicked)
        prof_bar.addWidget(self.btn_unload_profile)

        self.lbl_profile_status = QLabel(self._profile_status_msg)
        self.lbl_profile_status.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        prof_bar.addWidget(self.lbl_profile_status, 1)
        p_lay.addLayout(prof_bar)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        bar.addWidget(QLabel("域筛选:"))
        self.cb_zone = QComboBox()
        self.cb_zone.currentIndexChanged.connect(self._apply_filter)
        bar.addWidget(self.cb_zone)

        self.ed_filter = QLineEdit()
        self.ed_filter.setPlaceholderText("搜索地址/名称/说明...")
        self.ed_filter.textChanged.connect(self._apply_filter)
        bar.addWidget(self.ed_filter, 1)

        btn_exp = QPushButton("导出快照")
        btn_exp.setToolTip("导出当前参数数值快照 JSON")
        btn_exp.clicked.connect(self.export_snapshot)
        btn_imp = QPushButton("对比快照")
        btn_imp.setToolTip("载入历史参数快照 JSON 对比差异")
        btn_imp.clicked.connect(self.load_snapshot_diff)
        bar.addWidget(btn_exp)
        bar.addWidget(btn_imp)
        p_lay.addLayout(bar)

        self.tbl_params = QTableWidget(0, 8)
        self.tbl_params.setHorizontalHeaderLabels(["地址", "域", "名称", "类型", "当前权限", "当前值 (Enter 下发)", "状态", "说明"])
        self.tbl_params.setAlternatingRowColors(True)
        self.tbl_params.verticalHeader().setDefaultSectionSize(28)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_ADDR, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_ZONE, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_NAME, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_TYPE, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_PERM, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_VAL, QHeaderView.ResizeMode.Interactive)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_STAT, QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_params.horizontalHeader().setSectionResizeMode(_COL_DESC, QHeaderView.ResizeMode.Stretch)
        self.tbl_params.setColumnWidth(_COL_VAL, 165)

        self._rebuild_table_rows()

        p_lay.addWidget(self.tbl_params, 1)
        lay.addWidget(self._p_box, 1)
        self.apply_theme(current_theme())

    def _refresh_profile_banner(self, t: ThemeTokens | None = None) -> None:
        th = current_theme() if t is None else t
        kind = self._profile_status_kind
        if kind == "ok":
            col = th.ok_fg
        elif kind == "ok_unhashed":
            col = th.text_accent
        elif kind == "hash_mismatch":
            col = th.warn_fg
        elif kind == "offline":
            col = th.text_accent
        else:
            col = th.text_muted
        self.lbl_profile_status.setText(self._profile_status_msg)
        self.lbl_profile_status.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{col}; font-weight:600;")
        if self._profile is not None:
            src = str(self._profile.source_path) if self._profile.source_path else "(内存)"
            tip = (
                f"文件: {src}\n"
                f"板型: {self._profile.board_tag} ({self._profile.board_name}) · 声明版本 {self._profile.fw_ver}\n"
                f"JSON 契约指纹: 0x{self._profile.schema_hash:08X} | 业务对象: {len(self._profile.objects)} 项"
            )
            if self._identity is not None:
                tip += f"\n在线板卡 0xFE22: {self._identity.od_schema_hash_hex}"
            self.lbl_profile_status.setToolTip(tip)
        else:
            self.lbl_profile_status.setToolTip(self._profile_status_msg)

    def _rebuild_zone_combo(self) -> None:
        prev = self.cb_zone.currentData() if self.cb_zone.count() > 0 else -1
        self.cb_zone.blockSignals(True)
        self.cb_zone.clear()
        self.cb_zone.addItem(f"全部 ({len(self._param_metas)} 项)", -1)
        if self._profile is not None:
            for z in self._profile.zones:
                cnt = sum(1 for m in self._param_metas if m.zone == z.zone_id)
                self.cb_zone.addItem(f"{z.name} ({cnt})", z.zone_id)
        else:
            for z in sorted({m.zone for m in self._param_metas}):
                self.cb_zone.addItem(f"域 {z}", z)
        idx = self.cb_zone.findData(prev)
        self.cb_zone.setCurrentIndex(idx if idx >= 0 else 0)
        self.cb_zone.blockSignals(False)

    def _rebuild_table_rows(self) -> None:
        self._addr_to_row = {m.addr: i for i, m in enumerate(self._param_metas)}
        self._orig_texts.clear()
        self._dirty_rows.clear()
        self._inactive_rows.clear()
        self._rebuild_zone_combo()

        self._populating = True
        try:
            self.tbl_params.clearContents()
            self.tbl_params.setRowCount(len(self._param_metas))
            self._edits.clear()
            t = current_theme()
            for row_i, meta in enumerate(self._param_metas):
                entry = self._entries.get(meta.addr)
                if entry is not None and not entry.active:
                    self._inactive_rows.add(row_i)
                vals = (f"0x{meta.addr:04X}", f"域{meta.zone}", meta.name, meta.dtype, "离线", "", "未读", meta.desc)
                enum_hint = ""
                if entry is not None and entry.enum_map:
                    enum_hint = "枚举可选值: " + ", ".join(f"{k}={v}" for k, v in sorted(entry.enum_map.items()))
                for col_i, txt in enumerate(vals):
                    item = QTableWidgetItem(txt)
                    item.setFlags(item.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    if col_i == _COL_PERM:
                        item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    elif col_i == _COL_ZONE and entry is not None:
                        item.setToolTip(entry.zone_name)
                    elif col_i == _COL_DESC and enum_hint:
                        item.setToolTip(f"{meta.desc}\n{enum_hint}" if meta.desc else enum_hint)
                    self.tbl_params.setItem(row_i, col_i, item)

                ed = _ParamLineEdit(
                    row_i,
                    self._on_edit_focused,
                    self._on_edit_commit,
                    self._on_edit_cancel,
                    self.tbl_params,
                )
                ed.setText("N/A" if row_i in self._inactive_rows else "—")
                ed.setReadOnly(True)
                ed.setStyleSheet(_edit_style("ro", t))
                tip = "输入数值后按 Enter 下发至板卡；按 Esc 或点击他处取消改动"
                if enum_hint:
                    tip = f"{enum_hint}\n{tip}"
                ed.setToolTip(tip)
                ed.textChanged.connect(lambda txt, r=row_i: self._on_edit_text_changed(r, txt))
                self.tbl_params.setCellWidget(row_i, _COL_VAL, ed)
                self._edits.append(ed)
        finally:
            self._populating = False
        self._apply_filter()

    def current_profile(self) -> op.OdProfile | None:
        return self._profile

    def current_evaluated_entries(self) -> list[op.EvaluatedOdObject]:
        return list(self._evaluated)

    def apply_profile(
        self,
        profile: op.OdProfile | None,
        *,
        status_kind: str = "none",
        status_msg: str = "",
    ) -> list[op.EvaluatedOdObject]:
        """应用外部业务描述文件 (od_profile.json)，按当前 0xFE00 身份动态求值并重构调参表。"""
        self._refresh_req_id += 1
        self._refreshing = False
        self._profile = profile
        self._profile_status_kind = status_kind if profile is not None else "none"
        self._hash_mismatch = (profile is not None and status_kind == "hash_mismatch")

        evaluated: list[op.EvaluatedOdObject] = []
        if profile is not None:
            ident = self._identity
            evaluated = profile.evaluate(
                sensor_type=ident.sensor_type if ident is not None else None,
                spd_reg_type=ident.spd_reg_type if ident is not None else None,
                pos_reg_type=ident.pos_reg_type if ident is not None else None,
            )
            self._evaluated = evaluated
            self._entries = {e.addr: e for e in evaluated}
            self._param_metas = [
                mt.RegMeta(
                    addr=e.addr,
                    name=e.name,
                    zone=e.zone,
                    access=e.access,
                    dtype=e.dtype,
                    desc=e.desc,
                )
                for e in evaluated
            ]
            fname = profile.source_path.name if profile.source_path else "od_profile.json"
            self._p_box.setTitle(
                f"参数字典  ·  {profile.board_tag} ({profile.board_name} · {fname} · {len(evaluated)} 项)"
            )
            self._profile_status_msg = status_msg or (
                f"已载入 {profile.board_tag} ({fname}, {len(evaluated)} 项, Hash=0x{profile.schema_hash:08X})"
            )
            self.btn_unload_profile.setEnabled(True)
        else:
            self._evaluated = []
            self._entries.clear()
            self._param_metas = []
            self._p_box.setTitle("参数字典")
            self._profile_status_msg = status_msg or "未加载业务描述文件 — 连接板卡后自动匹配，或点击「载入描述文件」手动选择"
            self.btn_unload_profile.setEnabled(False)

        self._refresh_profile_banner()
        self._rebuild_table_rows()
        self._update_row_permissions()
        return evaluated

    def _on_load_profile_clicked(self) -> None:
        if self._profile is not None and self._profile.source_path is not None:
            start_dir = str(self._profile.source_path.parent)
        else:
            start_dir = str(ap.default_profile_browse_dir())
        fn, _ = QFileDialog.getOpenFileName(
            self,
            "选择目标工程的外部对象字典描述文件 (od_profile.json)",
            start_dir,
            "PMSM OD Profile (*.json)",
        )
        if not fn:
            return
        try:
            prof = op.load_od_profile(fn)
        except op.OdProfileError as exc:
            QMessageBox.warning(
                self,
                "描述文件校验未通过",
                f"所选文件 {Path(fn).name} 存在底层契约错误，已拒绝加载：\n\n{exc}",
            )
            return

        if self._identity is not None:
            allow, kind, msg = op.verify_profile_against_board(
                prof,
                board_tag_str=self._identity.board_tag_str,
                fw_schema_hash=self._identity.od_schema_hash,
            )
            if not allow:
                QMessageBox.warning(self, "板型不匹配 — 已拒绝载入", msg)
                return
            if kind == "hash_mismatch":
                QMessageBox.warning(self, "字典指纹不匹配 — 只读保护模式", msg)
            else:
                op.remember_profile_path(prof.board_tag, fn)
        else:
            op.remember_profile_path(prof.board_tag, fn)
            kind = "offline"
            msg = f"离线载入 {prof.board_tag} ({prof.board_name}, {len(prof.objects)} 项, Hash=0x{prof.schema_hash:08X})"

        self.apply_profile(prof, status_kind=kind, status_msg=msg)
        self.sig_profile_changed.emit(prof)
        self.sig_status.emit(msg)
        if self._modbus.is_connected():
            self.refresh_all_params(silent=True)

    def _on_unload_profile_clicked(self) -> None:
        self.apply_profile(
            None,
            status_kind="none",
            status_msg="已卸载业务描述文件 — 点击「载入描述文件」重新选择",
        )
        self.sig_profile_changed.emit(None)
        self.sig_status.emit("已卸载外部业务对象字典描述文件")

    def apply_theme(self, t: ThemeTokens) -> None:
        """实时跟随深浅主题刷新顶部档案卡、权限着色列与所有行输入框。"""
        base_kv = f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_primary};"
        for lbl in (self.lbl_sensor_mask, self.lbl_caps, self.lbl_run_cfg):
            lbl.setStyleSheet(base_kv)
        if self._sensor_type is not None:
            self.lbl_sensor.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_accent}; font-weight:600;")
        else:
            self.lbl_sensor.setStyleSheet(base_kv)
        if self._spd_algo != "unknown":
            self.lbl_spd_algo.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.accent_purple}; font-weight:600;")
        else:
            self.lbl_spd_algo.setStyleSheet(base_kv)
        self.btn_sync.setStyleSheet(
            f"QPushButton {{ background-color:{t.btn_primary_bg}; color:{t.btn_primary_fg}; font-weight:600; padding:4px 10px; }}"
            f"QPushButton:hover {{ background-color:{t.btn_primary_hover}; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self._refresh_profile_banner(t)
        if self._last_state is not None:
            self.update_live_gate(
                state=self._last_state,
                quiescent=self._last_quiescent,
                fault=self._last_fault or 0,
                sensor_type=self._sensor_type,
            )
        else:
            muted_kv = f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_muted};"
            set_style_cached(self.lbl_state, (t.mode, "muted"), muted_kv)
            set_style_cached(self.lbl_quiesc, (t.mode, "muted"), muted_kv)
            set_style_cached(self.lbl_fault, (t.mode, "muted"), muted_kv)
        self._update_row_permissions()
        for row_i in range(len(self._param_metas)):
            st_item = self.tbl_params.item(row_i, _COL_STAT)
            st_txt = st_item.text()
            if st_txt in ("已同步", "✓ 已写入"):
                st_item.setForeground(QBrush(QColor(t.ok_fg)))
            elif st_txt == "按 Enter 下发":
                st_item.setForeground(QBrush(QColor(t.warn_fg)))
            elif st_txt == "被拒绝":
                st_item.setForeground(QBrush(QColor(t.err_fg)))
            else:
                st_item.setForeground(QBrush(QColor(t.text_muted)))

    @staticmethod
    def _kv(text: str) -> QLabel:
        lbl = QLabel(text)
        lbl.setMinimumHeight(20)
        lbl.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{current_theme().text_primary};")
        return lbl

    def _on_edit_focused(self, row: int) -> None:
        self.tbl_params.setCurrentCell(row, _COL_VAL)

    def _on_edit_commit(self, row: int) -> None:
        if self._committing or self._pending_commit_row == row:
            return
        self._pending_commit_row = row
        # 延迟到下一事件循环拍执行，确保 keyPressEvent 先安全返回给 macOS Cocoa/IME，避免同步 I/O 或弹窗引发重入崩溃
        QTimer.singleShot(0, lambda r=row: self._run_scheduled_commit(r))

    def _run_scheduled_commit(self, row: int) -> None:
        if self._pending_commit_row == row:
            self._pending_commit_row = None
        if self._committing or row < 0 or row >= len(self._param_metas):
            return
        self._committing = True
        try:
            if not self._modbus.is_connected():
                self._on_edit_cancel(row)
                QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口。")
                return
            ok, msg = self._write_row(row)
            if ok:
                self.sig_status.emit(msg)
            else:
                QMessageBox.warning(self, "参数写入未生效", msg)
        except Exception as exc:
            self._on_edit_cancel(row)
            QMessageBox.warning(self, "参数写入异常", f"执行参数下发时发生未预期异常：\n{exc}")
        finally:
            self._committing = False

    def _on_edit_cancel(self, row: int) -> None:
        if self._pending_commit_row == row or self._committing:
            return
        if row not in self._dirty_rows:
            return
        self._dirty_rows.discard(row)
        orig = self._orig_texts.get(row, "—")
        ed = self._edits[row]
        self._populating = True
        try:
            ed.setText(orig)
        finally:
            self._populating = False
        if not ed.isReadOnly():
            t = current_theme()
            self._set_row_visual(
                row,
                "已同步" if orig != "—" else "未读",
                t.ok_fg if orig != "—" else t.text_muted,
                _edit_style("clean", t),
            )

    def _set_row_visual(self, row: int, status_text: str, status_fg: str, edit_style: str) -> None:
        st_item = self.tbl_params.item(row, _COL_STAT)
        st_item.setText(status_text)
        st_item.setForeground(QBrush(QColor(status_fg)))
        self._edits[row].setStyleSheet(edit_style)

    def _set_perm_cell(self, row: int, text: str, fg: str, bg: str | None = None) -> None:
        item = self.tbl_params.item(row, _COL_PERM)
        item.setText(text)
        item.setForeground(QBrush(QColor(fg)))
        if bg is not None:
            item.setBackground(QBrush(QColor(bg)))
        else:
            item.setData(Qt.ItemDataRole.BackgroundRole, None)

    def _is_state_editable(self) -> bool:
        return self._last_state is None or self._last_state in _PARAM_EDITABLE_STATES

    def _has_nvm_cap(self) -> bool:
        if self._cap_has_nvm is not None:
            return self._cap_has_nvm
        if self._identity is not None and self._identity.chan_caps != 0:
            return self._identity.has_sys_nvm
        return True

    def _has_reset_cap(self) -> bool:
        if self._cap_has_reset is not None:
            return self._cap_has_reset
        if self._identity is not None and self._identity.chan_caps != 0:
            return self._identity.has_sys_reset
        return True

    def apply_capabilities(self, caps: Any) -> None:
        """按统一 SessionCapabilities 投影参数配置页按钮显隐与纯 RAM / NVM 展示模式。"""
        ui = caps.ui
        self._cap_has_nvm = bool(ui.show_nvm_save_btn)
        self._cap_has_reset = bool(ui.show_soft_reset_btn)
        self._update_row_permissions()
        if self._cmd_connected:
            self._refresh_nvm_badge(od_epoch=self._last_epoch, nvm_state=self._last_nvm_word)

    def _update_row_permissions(self) -> None:
        """按 CMD 建链态、能力掩码、外部描述文件属性、0xFE22 契约指纹与实时主状态刷新整表权限与按钮显隐。"""
        t = current_theme()
        state_editable = self._is_state_editable()
        has_nvm_cap = self._has_nvm_cap()
        has_rst_cap = self._has_reset_cap()

        self.btn_sync.setEnabled(self._cmd_connected and not self._refreshing)
        self.btn_sync.setText("刷新中..." if self._refreshing else "↻ 刷新全部")
        self.btn_sync.setToolTip("读取系统固化档案与当前已载入的业务对象字典参数" if self._cmd_connected else "需先连接 CMD (Modbus) 串口")

        # 能力缺失时直接隐出按钮；具备能力但在运行态时保留按钮并做安全门控置灰
        self.btn_nvm_save.setVisible(has_nvm_cap)
        self.btn_nvm_save.setEnabled(self._cmd_connected and state_editable and has_nvm_cap and not self._nvm_saving)
        self.btn_nvm_save.setToolTip(
            "经 Modbus SYS_CMD (0x011E) 将当前参数持久化至片上 Flash NVM"
            if (self._cmd_connected and state_editable)
            else ("需先连接 CMD (Modbus) 串口" if not self._cmd_connected else "运行态禁止 Flash 擦写，请先停机")
        )
        self.btn_soft_reset.setVisible(has_rst_cap)
        self.btn_soft_reset.setEnabled(self._cmd_connected and state_editable and has_rst_cap and not self._nvm_saving)
        self.btn_soft_reset.setToolTip(
            "经 Modbus SYS_CMD (0x011E) 安全软复位 MCU"
            if (self._cmd_connected and state_editable)
            else ("需先连接 CMD (Modbus) 串口" if not self._cmd_connected else "运行态禁止软复位，请先停机")
        )

        self._populating = True
        try:
            for row_i, meta in enumerate(self._param_metas):
                ed = self._edits[row_i]
                entry = self._entries.get(meta.addr)
                if not self._cmd_connected:
                    self._set_perm_cell(row_i, "离线", t.text_muted)
                    if row_i in self._dirty_rows and row_i in self._orig_texts:
                        ed.setText(self._orig_texts[row_i])
                        self._dirty_rows.discard(row_i)
                    ed.setReadOnly(True)
                    ed.setStyleSheet(_edit_style("ro", t))
                elif row_i in self._inactive_rows or (entry is not None and not entry.active):
                    self._set_perm_cell(row_i, "未激活 (N/A)", t.text_muted)
                    self._dirty_rows.discard(row_i)
                    ed.setReadOnly(True)
                    ed.setStyleSheet(_edit_style("ro", t))
                elif entry is not None and not entry.writable:
                    self._set_perm_cell(row_i, "只读 (RO)", t.text_muted)
                    if row_i in self._dirty_rows and row_i in self._orig_texts:
                        ed.setText(self._orig_texts[row_i])
                        self._dirty_rows.discard(row_i)
                    ed.setReadOnly(True)
                    ed.setStyleSheet(_edit_style("ro", t))
                elif self._hash_mismatch:
                    self._set_perm_cell(row_i, "仅读 (指纹不匹配)", t.warn_fg, t.warn_bg)
                    if row_i in self._dirty_rows and row_i in self._orig_texts:
                        ed.setText(self._orig_texts[row_i])
                        self._dirty_rows.discard(row_i)
                    ed.setReadOnly(True)
                    ed.setStyleSheet(_edit_style("locked", t))
                elif (entry is None or entry.stop_only) and not state_editable:
                    self._set_perm_cell(row_i, "仅读 (运行锁定)", t.warn_fg, t.warn_bg)
                    if row_i in self._dirty_rows and row_i in self._orig_texts:
                        ed.setText(self._orig_texts[row_i])
                        self._dirty_rows.discard(row_i)
                        self._set_row_visual(row_i, "已同步", t.ok_fg, _edit_style("locked", t))
                    ed.setReadOnly(True)
                    ed.setStyleSheet(_edit_style("locked", t))
                else:
                    if entry is not None:
                        rw_lbl = "可读写 (RW·NVM)" if (entry.nvm and has_nvm_cap) else "可读写 (RW·RAM)"
                    else:
                        rw_lbl = "可读写 (RW)"
                    self._set_perm_cell(row_i, rw_lbl, t.ok_fg, t.ok_bg)
                    ed.setReadOnly(False)
                    ed.setStyleSheet(_edit_style("dirty" if row_i in self._dirty_rows else "clean", t))
        finally:
            self._populating = False

    def set_link_state(self, link_mask: int) -> None:
        """由全局 LinkGate 驱动：CMD 断开时锁定全表并清空动态门禁显示。"""
        connected = bool(link_mask & LINK_CMD)
        self._cmd_connected = connected
        if not connected:
            self._refresh_req_id += 1
            self._refreshing = False
            self._nvm_saving = False
            self._cap_has_nvm = None
            self._cap_has_reset = None
            t = current_theme()
            self._last_state = None
            self._last_quiescent = None
            self._last_fault = None
            self._last_epoch = None
            self._last_nvm_word = None
            self._identity = None
            self._sensor_type = None
            self._reg_types_raw = None
            muted_kv = f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_muted};"
            self.lbl_state.setText("主状态: —")
            set_style_cached(self.lbl_state, (t.mode, "muted"), muted_kv)
            self.lbl_quiesc.setText("写参门禁: —")
            set_style_cached(self.lbl_quiesc, (t.mode, "muted"), muted_kv)
            self.lbl_fault.setText("故障锁存: —")
            set_style_cached(self.lbl_fault, (t.mode, "muted"), muted_kv)
            self.lbl_run_cfg.setText("配置 / NVM: —")
        self._update_row_permissions()

    def _on_edit_text_changed(self, row: int, text: str) -> None:
        if self._populating:
            return
        ed = self._edits[row]
        if ed.isReadOnly():
            return
        t = current_theme()
        new_txt = text.strip()
        orig = self._orig_texts.get(row, "")
        if new_txt != orig and new_txt not in ("", "—") and not new_txt.startswith("N/A"):
            self._dirty_rows.add(row)
            self._set_row_visual(row, "按 Enter 下发", t.warn_fg, _edit_style("dirty", t))
        else:
            self._dirty_rows.discard(row)
            self._set_row_visual(row, "已同步" if orig else "未读", t.ok_fg if orig else t.text_muted, _edit_style("clean", t))

    def get_row_text(self, row: int) -> str:
        return self._edits[row].text().strip()

    def set_row_text(self, row: int, text: str) -> None:
        self._edits[row].setText(text)

    def re_evaluate_profile_for_identity(self) -> list[op.EvaluatedOdObject]:
        """当 0xFE1C 调节器架构或传感器类型在线切换时，原地重算外部字典 when/writable/nvm 激活态。"""
        if self._profile is None:
            return []
        ident = self._identity
        evaluated = self._profile.evaluate(
            sensor_type=ident.sensor_type if ident is not None else None,
            spd_reg_type=ident.spd_reg_type if ident is not None else None,
            pos_reg_type=ident.pos_reg_type if ident is not None else None,
        )
        self._evaluated = evaluated
        self._entries = {e.addr: e for e in evaluated}
        t = current_theme()
        self._populating = True
        try:
            for row_i, meta in enumerate(self._param_metas):
                entry = self._entries.get(meta.addr)
                ed = self._edits[row_i]
                if entry is not None and not entry.active:
                    self._inactive_rows.add(row_i)
                    self._dirty_rows.discard(row_i)
                    self._orig_texts[row_i] = "N/A (未激活)"
                    ed.setText("N/A (未激活)")
                    self._set_row_visual(row_i, "未激活", t.text_muted, _edit_style("ro", t))
                elif row_i in self._inactive_rows:
                    self._inactive_rows.discard(row_i)
                    self._dirty_rows.discard(row_i)
                    self._orig_texts[row_i] = ""
                    ed.setText("—")
                    self._set_row_visual(row_i, "待同步", t.text_muted, _edit_style("clean", t))
        finally:
            self._populating = False
        self._update_row_permissions()
        return list(self._evaluated)

    def apply_identity(self, ident: bc.Zone4Identity) -> None:
        """应用建链或运行期同步的系统身份铭牌（支持 0xFE1C 调节器在线切换并原地重求值）。"""
        arch_changed = (
            self._sensor_type != ident.sensor_type
            or self._reg_types_raw != ident.reg_types_raw
        )
        self._identity = ident
        self._sensor_type = ident.sensor_type
        self._reg_types_raw = ident.reg_types_raw
        self._spd_algo = ident.spd_algo_key
        t = current_theme()
        self.lbl_sensor.setText(f"传感器: {mt.SENSOR_TYPE_NAMES.get(ident.sensor_type, str(ident.sensor_type))} ({ident.sensor_type})")
        self.lbl_sensor.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.text_accent}; font-weight:600;")
        self.lbl_sensor_mask.setText(
            f"铭牌: {ident.board_tag_str} · App {ident.fw_ver_str} · Core {ident.core_ver_str} · Proto {ident.proto_ver_str} · "
            f"{ident.foc_freq_hz // 1000}kHz · {ident.pole_pairs}pp · {ident.spd_base_rpm}rpm"
        )
        self.lbl_sensor_mask.setToolTip(
            f"SDK 系统自描述块 (0xFE00..0xFE24)\n"
            f"应用固件 (0xFE06): {ident.fw_ver_str} | 电机内核 (0xFE24): {ident.core_ver_str} | 通信协议 (0xFE02): {ident.proto_ver_str}\n"
            f"UID32: {ident.uid32_hex} | 转速窗: [{ident.spd_min_pu:.2f}, {ident.spd_max_pu:.2f}] PU\n"
            f"通道能力: {mt.format_chan_caps(ident.chan_caps)}\n"
            f"传感支持掩码: {mt.format_sensor_cap_mask(ident.sensor_mask)}\n"
            f"四环调节器: {mt.format_reg_types(ident.reg_types_raw)}\n"
            f"业务字典指纹 (0xFE22): {ident.od_schema_hash_hex}"
        )
        spd_name = mt.REG_TYPE_NAMES.get(ident.spd_reg_type, str(ident.spd_reg_type))
        algo_s = "LSEF (ADRC)" if ident.spd_reg_type == 4 else spd_name
        self.lbl_spd_algo.setText(f"速度环: {algo_s}")
        self.lbl_spd_algo.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.accent_purple}; font-weight:600;")
        self.lbl_caps.setText(f"能力: {decode_caps_summary(ident.caps)}")
        self.lbl_caps.setToolTip(f"0xFE0C MOTOR_CAPS = 0x{ident.caps:08X}")
        self._refresh_profile_banner(t)
        if arch_changed and self._profile is not None:
            self.re_evaluate_profile_for_identity()
        else:
            self._update_row_permissions()

    def update_live_gate(
        self,
        *,
        state: int,
        quiescent: int | None,
        fault: int,
        sensor_type: int | None = None,
        od_epoch: int | None = None,
        nvm_state: int | None = None,
    ) -> None:
        """接收主窗口周期轮询状态，实时刷新调参门禁指示、NVM 脏标与逐行读写权限（不额外占用总线）。"""
        prev_state = self._last_state
        prev_sensor = self._sensor_type
        self._last_state = state
        if quiescent is not None:
            self._last_quiescent = quiescent
        self._last_fault = fault
        if sensor_type is not None:
            self._sensor_type = sensor_type
        if nvm_state is not None:
            self._last_nvm_word = nvm_state

        t = current_theme()
        st_name = tp.MAIN_STATE_NAMES.get(state, str(state))
        st_col = t.ok_fg if state in (3, 4) else (t.err_fg if state == 7 else t.warn_fg)
        self.lbl_state.setText(f"主状态: {st_name}")
        set_style_cached(
            self.lbl_state,
            (t.mode, st_col),
            f"font-family:Menlo,monospace; font-size:11.5px; font-weight:600; color:{st_col};",
        )

        editable = state in _PARAM_EDITABLE_STATES
        if quiescent is not None:
            q_ok = (quiescent == 1 and editable)
            q_col = t.ok_fg if q_ok else t.warn_fg
            q_txt = "1 (允许写停机参数)" if q_ok else "0 (运行中，停机参数锁定)"
            self.lbl_quiesc.setText(f"写参门禁: {q_txt}")
            set_style_cached(
                self.lbl_quiesc,
                (t.mode, q_col),
                f"font-family:Menlo,monospace; font-size:11.5px; color:{q_col};",
            )

        f_col = t.err_fg if fault != 0 else t.text_muted
        self.lbl_fault.setText(f"故障锁存: {'无 (0x0)' if fault == 0 else f'0x{fault:X}'}")
        set_style_cached(
            self.lbl_fault,
            (t.mode, f_col),
            f"font-family:Menlo,monospace; font-size:11.5px; color:{f_col};",
        )

        if nvm_state is not None or od_epoch is not None:
            self._refresh_nvm_badge(od_epoch=od_epoch, nvm_state=nvm_state)

        if prev_state != self._last_state or prev_sensor != self._sensor_type:
            self._update_row_permissions()

    def _refresh_nvm_badge(self, *, od_epoch: int | None = None, nvm_state: int | None = None) -> None:
        t = current_theme()
        ep_s = f"Ep:{od_epoch}" if od_epoch else ""
        if not self._has_nvm_cap():
            self.lbl_run_cfg.setText(" · ".join(x for x in (ep_s, "纯RAM") if x) or "纯RAM")
            self.lbl_run_cfg.setToolTip(
                "当前固件为纯 RAM 调参模式（未启用片上 Flash NVM，掉电恢复默认；可使用「导出快照 / 对比快照」在本地保存与一键恢复参数）"
            )
            return
        self.lbl_run_cfg.setToolTip("当前对象字典修订纪元 (OD_EPOCH) 与片上 Flash NVM 持久化状态")
        if nvm_state is not None:
            st, dirty, res = mt.decode_nvm_state(nvm_state)
            if not self._nvm_saving:
                if dirty:
                    self.btn_nvm_save.setText("存盘 NVM ●")
                    set_style_cached(
                        self.btn_nvm_save,
                        (t.mode, "dirty"),
                        f"QPushButton {{ color:{t.warn_fg}; font-weight:700; padding:4px 8px; }}",
                    )
                else:
                    self.btn_nvm_save.setText("存盘 NVM")
                    set_style_cached(self.btn_nvm_save, (t.mode, "clean"), "")
            st_s = mt.NVM_STATE_NAMES.get(st, str(st))
            nvm_s = f"NVM:{st_s}{'(未落盘)' if dirty else ''}"
            if res != 0:
                nvm_s += f" err={res}"
            self.lbl_run_cfg.setText(" · ".join(x for x in (ep_s, nvm_s) if x))

    def _on_nvm_save_clicked(self) -> None:
        if not self._modbus.is_connected():
            QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口。")
            return
        if self._nvm_saving:
            return
        self._nvm_saving = True
        self.btn_nvm_save.setText("存盘中...")
        self._update_row_permissions()
        self.sig_status.emit("⏳ 正在执行片上 Flash NVM 持久化存盘...")

        def _worker() -> None:
            try:
                ok, exc, msg = self._modbus.nvm_save(timeout_s=2.5)
            except Exception as err:
                ok, exc, msg = False, None, str(err)
            try:
                self._sig_nvm_done.emit(ok, exc, msg)
            except RuntimeError:
                pass

        threading.Thread(target=_worker, name="wb-od-nvm", daemon=True).start()

    def _on_nvm_done(self, ok: bool, exc: Any, msg: str) -> None:
        self._nvm_saving = False
        if self._last_nvm_word is not None:
            self._refresh_nvm_badge(od_epoch=self._last_epoch, nvm_state=self._last_nvm_word)
        else:
            self.btn_nvm_save.setText("存盘 NVM")
            set_style_cached(self.btn_nvm_save, (current_theme().mode, "clean"), "")
        self._update_row_permissions()
        self.sig_sys_action.emit("save", ok, msg)
        if ok:
            self.sig_status.emit(f"✓ {msg}")
            QMessageBox.information(self, "NVM 存盘成功", "参数已通过 Modbus SYS_CMD 安全写入片上 Flash NVM。")
        else:
            diag = diagnose_write_rejection(
                mt.REG_SYS_CMD,
                exc,
                msg,
                state=self._last_state,
                quiescent=self._last_quiescent,
                fault=self._last_fault,
                profile=self._profile,
            )
            QMessageBox.warning(self, "NVM 存盘未完成", diag)

    def _on_soft_reset_clicked(self) -> None:
        if not self._modbus.is_connected():
            QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口。")
            return
        ans = QMessageBox.question(
            self,
            "确认软复位 MCU",
            "将向板卡发送 Modbus SYS_CMD 软复位指令 (0xA55A0002)。\n未存盘的 RAM 参数修改将被清除，是否继续？",
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Cancel,
        )
        if ans != QMessageBox.StandardButton.Yes:
            return
        ok, exc, msg = self._modbus.soft_reset()
        if ok:
            self.prepare_for_reboot()
            self.sig_status.emit("✓ 已下发 MCU 软复位指令，正在等待板卡重启并重新同步参数...")
        self.sig_sys_action.emit("reset", ok, msg or "SYS_CMD=0xA55A0002")
        if not ok:
            diag = diagnose_write_rejection(
                mt.REG_SYS_CMD,
                exc,
                msg,
                state=self._last_state,
                quiescent=self._last_quiescent,
                fault=self._last_fault,
                profile=self._profile,
            )
            QMessageBox.warning(self, "软复位被拒绝", diag)

    def prepare_for_reboot(self) -> None:
        """板卡软复位前清空未落盘草稿、释放输入框焦点并失效本地 OD_EPOCH 缓存。"""
        self._dirty_rows.clear()
        self._last_epoch = None
        for ed in self._edits:
            if ed.hasFocus():
                ed.clearFocus()

    @property
    def last_synced_epoch(self) -> int | None:
        return self._last_epoch

    def mark_synced_epoch(self, epoch: int | None) -> None:
        if epoch is not None and epoch > 0:
            self._last_epoch = epoch

    def refresh_system_profile(self, *, silent: bool = False) -> bool:
        """读取固件域 4 静态铭牌与域 0 状态刷新顶部档案卡。"""
        if not self._modbus.is_connected():
            if not silent:
                QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口。")
            return False

        ok_z4, ident, msg_z4 = self._modbus.read_zone4()
        ok_z0, sample, msg_z0 = self._modbus.read_zone0()
        if not ok_z0 or sample is None:
            if not silent:
                QMessageBox.warning(self, "读取系统档案失败", msg_z0 or msg_z4)
            return False

        self._cmd_connected = True
        if ok_z4 and ident is not None:
            self.apply_identity(ident)
        self.update_live_gate(
            state=sample.state,
            quiescent=sample.quiescent,
            fault=sample.fault,
            sensor_type=ident.sensor_type if (ok_z4 and ident is not None) else self._sensor_type,
            od_epoch=sample.od_epoch,
            nvm_state=sample.nvm_state,
        )
        if sample.od_epoch > 0:
            self._last_epoch = sample.od_epoch
        return True

    def _set_run_cfg_label(
        self,
        *,
        ctrl_mode: int | None = None,
        stop_mode: int | None = None,
        telem_group: int | None = None,
        telem_div: int | None = None,
    ) -> None:
        cm_s = mt.CTRL_MODE_NAMES.get(ctrl_mode, str(ctrl_mode)) if ctrl_mode is not None else "?"
        sm_s = mt.STOP_MODE_NAMES.get(stop_mode, str(stop_mode)) if stop_mode is not None else "?"
        tg_s = f"{telem_group}:{mt.TELEM_GROUP_NAMES.get(telem_group, '?')}" if telem_group is not None else "?"
        td_s = f"/{telem_div}" if telem_div is not None else ""
        self.lbl_run_cfg.setText(f"配置: {cm_s} · {sm_s} · 遥测 {tg_s}{td_s}")

    def _apply_filter(self) -> None:
        z_sel = int(self.cb_zone.currentData()) if self.cb_zone.count() > 0 else -1
        kw = self.ed_filter.text().strip().lower()
        for row_i, meta in enumerate(self._param_metas):
            zone_ok = (z_sel < 0) or (meta.zone == z_sel)
            kw_ok = (not kw) or (kw in f"0x{meta.addr:04x} {meta.name.lower()} {meta.desc.lower()}")
            self.tbl_params.setRowHidden(row_i, not (zone_ok and kw_ok))

    def _format_edit_val(self, meta: mt.RegMeta, u32: int) -> str:
        entry = self._entries.get(meta.addr)
        if meta.dtype == "Q16":
            return f"{mt.u32_to_s32(u32) / 65536.0:.5f}"
        if meta.dtype == "S32":
            return str(mt.u32_to_s32(u32))
        if meta.dtype == "TEMP_DC":
            return f"{mt.u32_to_s32(u32) / 10.0:.1f}"
        if meta.dtype in ("HALLSEQ", "HEX32"):
            return f"0x{u32 & 0xFFFFFFFF:08X}"
        if meta.dtype == "ENUM" and entry is not None and entry.enum_map:
            lbl = entry.enum_map.get(u32)
            return f"{u32} ({lbl})" if lbl is not None else str(u32)
        return str(u32)

    def _parse_edit_val(self, meta: mt.RegMeta, raw_txt: str) -> int:
        if meta.dtype == "Q16":
            fval = float(raw_txt)
            if not (-32768.0 <= fval < 32768.0):
                raise ValueError("Q16 数值超出 [-32768, 32768) 范围")
            return mt.float_to_q16(fval)
        if meta.dtype == "TEMP_DC":
            return int(round(float(raw_txt) * 10.0))
        if meta.dtype == "ENUM":
            entry = self._entries.get(meta.addr)
            tok = raw_txt.strip()
            if entry is not None and entry.enum_map:
                upper = tok.upper()
                for k, lbl in entry.enum_map.items():
                    if lbl.upper() == upper or lbl.split()[0].upper() == upper:
                        return int(k)
            return int(tok.split()[0], 0)
        val = int(raw_txt, 0)
        if meta.dtype == "S32":
            if not (-0x80000000 <= val <= 0x7FFFFFFF):
                raise ValueError("S32 数值超出 32 位有符号整数范围")
        elif not (0 <= val <= 0xFFFFFFFF):
            raise ValueError("数值超出 32 位无符号整数范围 (0x00000000..0xFFFFFFFF)")
        return val

    def refresh_all_params(self, *, silent: bool = False) -> None:
        """异步批量读取系统档案与当前已载入的全部业务对象字典参数（绝不阻塞主线程）。"""
        if not self._modbus.is_connected():
            if not silent:
                QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口。")
            return

        self._refresh_req_id += 1
        req_id = self._refresh_req_id
        self._refreshing = True
        self._update_row_permissions()

        prof_snap = self._profile
        fallback_addrs: list[int] = []
        for meta in self._param_metas:
            entry = self._entries.get(meta.addr)
            if entry is not None and (not entry.active or not entry.readable):
                continue
            fallback_addrs.append(meta.addr)

        def _worker() -> None:
            try:
                ok_z4, ident, msg_z4 = self._modbus.read_zone4()
                ok_z0, sample, msg_z0 = self._modbus.read_zone0()
                if not ok_z0 or sample is None:
                    batch_res: dict[int, tuple[bool, int | None, int | None, str]] = {}
                    err_msg = msg_z0 or msg_z4 or "读取系统档案失败"
                else:
                    if prof_snap is not None and ok_z4 and ident is not None:
                        ev_fresh = prof_snap.evaluate(
                            sensor_type=ident.sensor_type,
                            spd_reg_type=ident.spd_reg_type,
                            pos_reg_type=ident.pos_reg_type,
                        )
                        addrs_to_read = [e.addr for e in ev_fresh if e.active and e.readable]
                    else:
                        addrs_to_read = fallback_addrs
                    batch_res = self._modbus.read_u32_batch(addrs_to_read) if addrs_to_read else {}
                    err_msg = ""
            except Exception as err:
                ok_z4, ident, ok_z0, sample, batch_res, err_msg = False, None, False, None, {}, str(err)
            try:
                self._sig_refresh_done.emit(req_id, silent, ok_z4, ident, ok_z0, sample, batch_res, err_msg)
            except RuntimeError:
                pass

        threading.Thread(target=_worker, name="wb-od-refresh", daemon=True).start()

    def _on_refresh_done(
        self,
        req_id: int,
        silent: bool,
        ok_z4: bool,
        ident: Any,
        ok_z0: bool,
        sample: Any,
        batch_res: dict[int, tuple[bool, int | None, int | None, str]],
        err_msg: str,
    ) -> None:
        if req_id != self._refresh_req_id:
            return
        self._refreshing = False

        if not ok_z0 or sample is None:
            self._update_row_permissions()
            if not silent:
                QMessageBox.warning(self, "读取系统档案失败", err_msg)
            return

        self._cmd_connected = True
        if ok_z4 and ident is not None:
            self.apply_identity(ident)
        self.update_live_gate(
            state=sample.state,
            quiescent=sample.quiescent,
            fault=sample.fault,
            sensor_type=ident.sensor_type if (ok_z4 and ident is not None) else self._sensor_type,
            od_epoch=sample.od_epoch,
            nvm_state=sample.nvm_state,
        )
        if sample.od_epoch > 0:
            self._last_epoch = sample.od_epoch

        t = current_theme()
        if not self._param_metas:
            self._update_row_permissions()
            self.sig_status.emit("✓ 已刷新系统固化档案（当前尚未载入外部业务描述文件 od_profile.json）")
            return

        self._dirty_rows.clear()
        self._inactive_rows.clear()
        self._populating = True
        try:
            for row_i, meta in enumerate(self._param_metas):
                entry = self._entries.get(meta.addr)
                ed = self._edits[row_i]
                if entry is not None and not entry.active:
                    self._inactive_rows.add(row_i)
                    self._orig_texts[row_i] = "N/A (未激活)"
                    ed.setText("N/A (未激活)")
                    self._set_row_visual(row_i, "未激活", t.text_muted, _edit_style("ro", t))
                    continue
                if entry is not None and not entry.readable:
                    self._orig_texts[row_i] = "(WO)"
                    ed.setText("(WO)")
                    self._set_row_visual(row_i, "只写", t.text_muted, _edit_style("clean", t))
                    continue
                ok, u32, exc, _ = batch_res.get(meta.addr, (False, None, None, "未读取"))
                if ok and u32 is not None:
                    txt = self._format_edit_val(meta, u32)
                    self._orig_texts[row_i] = txt
                    ed.setText(txt)
                    self._set_row_visual(row_i, "已同步", t.ok_fg, _edit_style("clean", t))
                else:
                    self._inactive_rows.add(row_i)
                    txt = f"N/A (0x{exc:02X})" if exc is not None else "ERR"
                    self._orig_texts[row_i] = txt
                    ed.setText(txt)
                    self._set_row_visual(row_i, "未激活" if exc == 0x02 else "失败", t.text_muted, _edit_style("ro", t))
        finally:
            self._populating = False

        if self._identity is not None and self._identity.spd_algo_key != "unknown":
            self._spd_algo = self._identity.spd_algo_key
        algo_s = "LSEF (ADRC)" if self._spd_algo == "lsef" else ("PI" if self._spd_algo == "pi" else "未知")
        self.lbl_spd_algo.setText(f"速度环: {algo_s}")
        self.lbl_spd_algo.setStyleSheet(f"font-family:Menlo,monospace; font-size:11.5px; color:{t.accent_purple}; font-weight:600;")
        self._update_row_permissions()
        self.sig_status.emit(f"✓ 已刷新系统固化档案与 {len(self._param_metas)} 项业务对象字典参数 (速度环={algo_s})")

    def build_live_read_plan(self) -> dict[str, Any]:
        """返回供主窗体按页调度器使用的紧凑动态地址读取列表（按外部 od_profile.json 动态构造）。"""
        addrs: list[int] = []
        for row_i, meta in enumerate(self._param_metas):
            if row_i in self._inactive_rows:
                continue
            entry = self._entries.get(meta.addr)
            if entry is not None and (not entry.active or not entry.readable):
                continue
            addrs.append(meta.addr)
        return {
            "addrs": sorted(addrs),
            "sensor_type": self._sensor_type,
            "spd_algo": self._spd_algo,
        }

    def apply_live_values(
        self,
        values: dict[int, int],
        *,
        ctrl_mode: int | None = None,
        stop_mode: int | None = None,
        telem_group: int | None = None,
        telem_div: int | None = None,
    ) -> bool:
        """按页轮询回填：只更新未聚焦且无待写草稿的行，返回是否全部行均已应用（若跳过任一行则不推进 OD_EPOCH）。"""
        if any(v is not None for v in (ctrl_mode, stop_mode, telem_group, telem_div)):
            self._set_run_cfg_label(
                ctrl_mode=ctrl_mode,
                stop_mode=stop_mode,
                telem_group=telem_group,
                telem_div=telem_div,
            )
        state_editable = self._is_state_editable()
        all_applied = True
        self._populating = True
        try:
            for addr, u32 in values.items():
                row_i = self._addr_to_row.get(addr)
                if row_i is None or row_i in self._inactive_rows:
                    continue
                ed = self._edits[row_i]
                if ed.hasFocus() or row_i in self._dirty_rows:
                    all_applied = False
                    continue
                meta = self._param_metas[row_i]
                txt = self._format_edit_val(meta, u32)
                if txt != self._orig_texts.get(row_i):
                    self._orig_texts[row_i] = txt
                    ed.setText(txt)
                    entry = self._entries.get(meta.addr)
                    is_ro = (entry is not None and not entry.writable)
                    is_locked = self._hash_mismatch or ((entry is None or entry.stop_only) and not state_editable)
                    t = current_theme()
                    style = _edit_style("ro" if is_ro else ("locked" if is_locked else "clean"), t)
                    self._set_row_visual(row_i, "已同步", t.ok_fg, style)
        finally:
            self._populating = False
        return all_applied

    def _write_row(self, row: int) -> tuple[bool, str]:
        meta = self._param_metas[row]
        ed = self._edits[row]
        if ed.isReadOnly():
            return False, f"{meta.name} 当前为只读/锁定状态，不可写入。"
        raw_txt = ed.text().strip()
        try:
            val32 = self._parse_edit_val(meta, raw_txt)
        except (ValueError, OverflowError) as exc:
            self._on_edit_cancel(row)
            return False, f"{meta.name} 输入格式非法: {raw_txt} ({exc})"

        ok, exc, msg = self._modbus.write_u32(meta.addr, val32)
        if not ok:
            # 写入被拒：界面无条件保持板卡确认值，不残留失败值
            ok_rb, u32_rb, _, _ = self._modbus.read_u32(meta.addr)
            real_txt = self._format_edit_val(meta, u32_rb) if (ok_rb and u32_rb is not None) else self._orig_texts.get(row, "—")
            self._populating = True
            try:
                ed.setText(real_txt)
                self._orig_texts[row] = real_txt
            finally:
                self._populating = False
            self._dirty_rows.discard(row)
            t = current_theme()
            self._set_row_visual(row, "被拒绝", t.err_fg, _edit_style("err", t))
            ed.clearFocus()
            diag = diagnose_write_rejection(
                meta.addr,
                exc,
                msg,
                state=self._last_state,
                quiescent=self._last_quiescent,
                fault=self._last_fault,
                reg_name=meta.name,
                profile=self._profile,
            )
            return False, diag

        entry = self._entries.get(meta.addr)
        if entry is not None and not entry.readable:
            final_u32 = val32 & 0xFFFFFFFF
            final_txt = "(WO)"
        else:
            ok_rb, u32_rb, _, _ = self._modbus.read_u32(meta.addr)
            final_u32 = u32_rb if (ok_rb and u32_rb is not None) else (val32 & 0xFFFFFFFF)
            final_txt = self._format_edit_val(meta, final_u32)
        self._populating = True
        try:
            ed.setText(final_txt)
            self._orig_texts[row] = final_txt
        finally:
            self._populating = False
        self._dirty_rows.discard(row)
        t = current_theme()
        self._set_row_visual(row, "✓ 已写入", t.ok_fg, _edit_style("ok", t))
        ed.clearFocus()
        self.sig_param_written.emit(meta.addr, final_u32)
        return True, f"✓ {meta.name} = {final_txt}"

    def export_snapshot(self) -> None:
        snap: dict[str, Any] = {
            "exported_at": datetime.now().isoformat(timespec="seconds"),
            "params": {},
        }
        for row_i, meta in enumerate(self._param_metas):
            txt = self._edits[row_i].text().strip()
            if txt and txt != "—" and not txt.startswith("N/A") and txt != "ERR":
                snap["params"][meta.name] = {"addr": f"0x{meta.addr:04X}", "dtype": meta.dtype, "value": txt}
        if not snap["params"]:
            QMessageBox.information(self, "无数据", "请先读取参数后再导出快照。")
            return
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        fn, _ = QFileDialog.getSaveFileName(self, "导出对象字典参数快照", f"od_params_{stamp}.json", "JSON (*.json)")
        if fn:
            Path(fn).write_text(json.dumps(snap, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            self.sig_status.emit(f"✓ 已导出 {len(snap['params'])} 项参数快照: {Path(fn).name}")

    def load_snapshot_diff(self) -> None:
        fn, _ = QFileDialog.getOpenFileName(self, "载入对象字典参数快照对比", "", "JSON (*.json)")
        if not fn:
            return
        try:
            data = json.loads(Path(fn).read_text(encoding="utf-8"))
            params = data.get("params", {})
        except Exception as exc:
            QMessageBox.warning(self, "快照解析失败", str(exc))
            return

        diffs: list[tuple[int, str, str, str]] = []
        for row_i, meta in enumerate(self._param_metas):
            if meta.name in params:
                target_val = str(params[meta.name].get("value", "")).strip()
                cur_val = self._orig_texts.get(row_i, self._edits[row_i].text().strip())
                if target_val and target_val != cur_val and not cur_val.startswith("N/A"):
                    diffs.append((row_i, meta.name, cur_val, target_val))

        if not diffs:
            QMessageBox.information(self, "快照对比结果", "当前参数与所选快照完全一致，无差异项。")
            return

        lines = [f"• {name}: 当前 {cur} → 快照 {tgt}" for _, name, cur, tgt in diffs[:20]]
        if len(diffs) > 20:
            lines.append(f"... 共 {len(diffs)} 项差异")
        summary = "\n".join(lines)

        writable_diffs = [(r, tgt) for r, _, _, tgt in diffs if not self._edits[r].isReadOnly()]
        if self._cmd_connected and writable_diffs:
            reply = QMessageBox.question(
                self,
                f"快照对比发现 {len(diffs)} 项差异",
                summary + f"\n\n是否逐项将这 {len(writable_diffs)} 项可写差异写入当前板卡？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
            if reply == QMessageBox.StandardButton.Yes:
                ok_cnt = 0
                errs: list[str] = []
                for r, tgt in writable_diffs:
                    self._populating = True
                    self._edits[r].setText(tgt)
                    self._populating = False
                    ok, msg = self._write_row(r)
                    if ok:
                        ok_cnt += 1
                    else:
                        errs.append(msg)
                if errs:
                    QMessageBox.warning(self, f"快照应用部分未生效 ({ok_cnt} 成功, {len(errs)} 被拒)", "\n\n---\n\n".join(errs))
                else:
                    self.sig_status.emit(f"✓ 已按快照写入并核验 {ok_cnt} 项参数")
        else:
            QMessageBox.information(self, f"快照对比发现 {len(diffs)} 项差异（当前只读/离线）", summary)
