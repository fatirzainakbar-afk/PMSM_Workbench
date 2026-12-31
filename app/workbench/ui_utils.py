#!/usr/bin/env python3
"""
PMSM Workbench — 公共 UI 安全、通道门控与权威确认控件
====================================================
  - LINK_NONE / LINK_CMD / LINK_DATA / LINK_LOG + LinkGateManager
      : 按通信通道位掩码统一声明式门控任意部件，未建链或热拔出瞬间自动置灰锁死
  - NoWheelFilter        : 全局屏蔽 QComboBox / QAbstractSpinBox / QSlider 滚轮误改值
                           （示波器横纵轴缩放与滚动条完全不受影响）
  - EnterCommitSpinBox   : 仅按 Enter 回车触发提交的浮点输入框（失焦绝不误发命令）
  - DeviceBoundCombo / DeviceBoundSpinBox / DeviceBoundSlider
      : 通用「先请求、看回执、再更新 (Request → Ack → Commit)」设备绑定控件，
        内部维护板卡权威确认值 `_confirmed_val`，拒绝/断线天然保持原值，且在编辑/展开/拖动期间免疫后台轮询抢焦
  - diagnose_write_rejection : 结合 Modbus 异常码、目标寄存器与当前电机态生成精准中文拒写原因
  - decode_caps_summary  : 将 0x0012 CAPS 能力掩码整理为紧凑可读硬件/模式/保护摘要
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable, Iterator, Sequence

from PySide6.QtCore import QEvent, QLocale, QObject, QPoint, QRect, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QFocusEvent, QFontMetrics, QInputMethodEvent, QKeyEvent, QResizeEvent
from PySide6.QtWidgets import (
    QAbstractItemView,
    QAbstractSpinBox,
    QApplication,
    QComboBox,
    QDoubleSpinBox,
    QGridLayout,
    QHeaderView,
    QLayout,
    QLayoutItem,
    QLineEdit,
    QSizePolicy,
    QSlider,
    QStyle,
    QTableWidget,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.theme import current_theme  # noqa: E402

# -----------------------------------------------------------------------------
# 通信通道位掩码与统一声明式门控 (LinkGate)
# -----------------------------------------------------------------------------
LINK_NONE: int = 0
LINK_CMD: int = 1 << 0   # Modbus RTU 主控命令通道 (唯一写板卡通道)
LINK_DATA: int = 1 << 1  # USB-CDC 高频遥测数据通道 (单向接收)
LINK_LOG: int = 1 << 2   # Debug UART 只读日志通道 (单向接收)

_LINK_NAMES: tuple[tuple[int, str], ...] = (
    (LINK_CMD, "CMD (Modbus)"),
    (LINK_DATA, "DATA (USB遥测)"),
    (LINK_LOG, "LOG (只读日志)"),
)


def format_missing_links(active_mask: int, required_mask: int) -> str:
    """将缺失的通信通道位掩码格式化为清晰中文提示。"""
    missing = required_mask & ~active_mask
    if missing == 0:
        return ""
    names = [label for bit, label in _LINK_NAMES if missing & bit]
    return "需先连接 " + " 与 ".join(names) + " 串口"


@dataclass
class _LinkBinding:
    widget: QWidget
    required: int
    active_tooltip: str


class LinkGateManager:
    """按通信通道位掩码统一门控全软件设备相关控件与子面板。"""

    def __init__(self) -> None:
        self._bindings: list[_LinkBinding] = []
        self._callbacks: list[Callable[[int], None]] = []
        self._active_mask: int = LINK_NONE

    @property
    def active_mask(self) -> int:
        return self._active_mask

    def bind(self, widget: QWidget, required: int, *, active_tooltip: str | None = None) -> None:
        tip = widget.toolTip() if active_tooltip is None else active_tooltip
        self._bindings.append(_LinkBinding(widget=widget, required=required, active_tooltip=tip))
        self._apply_one(self._bindings[-1], self._active_mask)

    def bind_callback(self, callback: Callable[[int], None]) -> None:
        self._callbacks.append(callback)
        callback(self._active_mask)

    def update(self, active_mask: int) -> None:
        self._active_mask = int(active_mask)
        for b in self._bindings:
            self._apply_one(b, self._active_mask)
        for cb in self._callbacks:
            cb(self._active_mask)

    @staticmethod
    def _apply_one(b: _LinkBinding, active_mask: int) -> None:
        ready = (active_mask & b.required) == b.required
        b.widget.setEnabled(ready)
        if ready:
            b.widget.setToolTip(b.active_tooltip)
        else:
            b.widget.setToolTip(format_missing_links(active_mask, b.required))


# -----------------------------------------------------------------------------
# 全局滚轮保护与通用权威确认控件 (Request -> Ack -> Commit)
# -----------------------------------------------------------------------------
def fit_combo_popup_width(combo: QComboBox) -> None:
    """按当前全部条目与平台弹出菜单实际字体宽度自适应 QComboBox 下拉弹窗宽度。

    解决 macOS Qt 6 原生弹出菜单左侧勾选槽 (✓) 与自定义 QSS 窄框导致的选项右端截断问题，
    同时兼容 Windows / Linux 高分屏缩放与动态刷新的串口/遥测下拉列表。
    """
    view = combo.view()
    if view is None or combo.count() <= 0:
        return
    fms: list[QFontMetrics] = [combo.fontMetrics(), view.fontMetrics()]
    app_inst = QApplication.instance()
    if isinstance(app_inst, QApplication):
        fms.append(QFontMetrics(app_inst.font("QMenu")))
    max_text_w = 0
    for i in range(combo.count()):
        txt = combo.itemText(i)
        if not txt:
            continue
        w_item = max(fm.horizontalAdvance(txt) for fm in fms)
        if w_item > max_text_w:
            max_text_w = w_item
    if max_text_w <= 0:
        return
    # macOS 弹出菜单左侧自带 ~30 px 勾选槽 (✓) 与右侧留白；Windows/Linux 需左右内边距
    extra = 68 if sys.platform == "darwin" else 40
    if combo.count() > combo.maxVisibleItems():
        sb = view.verticalScrollBar()
        extra += sb.sizeHint().width() if sb is not None else 18
    needed = min(600, max(combo.width(), max_text_w + extra))
    if view.minimumWidth() != needed:
        view.setMinimumWidth(needed)


_SPIN_IME_CHAR_MAP = str.maketrans(
    {
        "。": ".",
        "．": ".",
        "、": ".",
        "，": ".",
        "－": "-",
        "—": "-",
        "＋": "+",
        "０": "0",
        "１": "1",
        "２": "2",
        "３": "3",
        "４": "4",
        "５": "5",
        "６": "6",
        "７": "7",
        "８": "8",
        "９": "9",
    }
)


def _apply_spinbox_decimal_key(le: QLineEdit, sp: QDoubleSpinBox) -> bool:
    """在 QDoubleSpinBox 内统一处理小数点输入（兼容中文输入法句号、小键盘小数点与已有 .0 覆盖）。"""
    if le.isReadOnly() or (not sp.isEnabled()) or sp.decimals() <= 0:
        return False
    dec_ch = sp.locale().decimalPoint() or "."
    txt = le.text()
    sel_start = le.selectionStart()
    sel_len = len(le.selectedText()) if sel_start >= 0 else 0
    rem = (txt[:sel_start] + txt[sel_start + sel_len :]) if sel_len > 0 else txt
    if (dec_ch in rem or "." in rem) and sel_len == 0:
        dot_idx = txt.find(dec_ch)
        if dot_idx < 0:
            dot_idx = txt.find(".")
        if dot_idx >= 0:
            end_num = max(dot_idx + 1, len(txt) - len(sp.suffix()))
            le.setSelection(dot_idx + 1, max(0, end_num - (dot_idx + 1)))
            return True

    kp = QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Period, Qt.KeyboardModifier.NoModifier, dec_ch)
    kr = QKeyEvent(QEvent.Type.KeyRelease, Qt.Key.Key_Period, Qt.KeyboardModifier.NoModifier, dec_ch)
    QApplication.sendEvent(le, kp)
    QApplication.sendEvent(le, kr)
    return True


class NoWheelFilter(QObject):
    """全局事件过滤器：
    1. 拦截所有下拉框、数值框与滑块的滚轮事件，防止 macOS 触控板误触改参/发令；
    2. 在任意 QComboBox 展开下拉弹窗前自动按内容测算弹窗最小宽度，架构级杜绝文字截断；
    3. 统一归一化所有 QDoubleSpinBox 在中文输入法下的全角句号/数字 (`。`/`．`/`０-９`) 与小数位覆盖体验。
    """

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._synth_active = False

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        if self._synth_active:
            return False
        etype = event.type()
        if etype == QEvent.Type.Wheel and isinstance(watched, (QComboBox, QAbstractSpinBox, QSlider)):
            event.ignore()
            return True

        if isinstance(watched, QLineEdit):
            parent_sp = watched.parent()
            if isinstance(parent_sp, QDoubleSpinBox):
                if etype == QEvent.Type.FocusIn:
                    if parent_sp.locale().decimalPoint() != ".":
                        parent_sp.setLocale(QLocale.c())
                    hints = watched.inputMethodHints()
                    want_hints = hints | Qt.InputMethodHint.ImhFormattedNumbersOnly | Qt.InputMethodHint.ImhPreferLatin
                    if hints != want_hints:
                        watched.setInputMethodHints(want_hints)
                        im = QApplication.inputMethod()
                        if im is not None:
                            im.update(Qt.InputMethodQuery.ImQueryAll)
                elif etype == QEvent.Type.InputMethod and isinstance(event, QInputMethodEvent):
                    commit = event.commitString()
                    if commit:
                        norm = commit.translate(_SPIN_IME_CHAR_MAP)
                        if norm != commit:
                            self._synth_active = True
                            try:
                                QApplication.sendEvent(watched, QInputMethodEvent())
                                for ch in norm:
                                    if ch == ".":
                                        _apply_spinbox_decimal_key(watched, parent_sp)
                                    else:
                                        kp = QKeyEvent(QEvent.Type.KeyPress, 0, Qt.KeyboardModifier.NoModifier, ch)
                                        kr = QKeyEvent(QEvent.Type.KeyRelease, 0, Qt.KeyboardModifier.NoModifier, ch)
                                        QApplication.sendEvent(watched, kp)
                                        QApplication.sendEvent(watched, kr)
                            finally:
                                self._synth_active = False
                            event.accept()
                            return True
                elif etype == QEvent.Type.KeyPress and isinstance(event, QKeyEvent):
                    t_ch = event.text()
                    is_keypad_dec = bool(event.modifiers() & Qt.KeyboardModifier.KeypadModifier) and event.key() in (
                        Qt.Key.Key_Period,
                        Qt.Key.Key_Comma,
                    )
                    if t_ch in ("。", "．", "、", "，") or is_keypad_dec:
                        self._synth_active = True
                        try:
                            _apply_spinbox_decimal_key(watched, parent_sp)
                        finally:
                            self._synth_active = False
                        event.accept()
                        return True
                    if t_ch == "." or event.key() == Qt.Key.Key_Period:
                        txt = watched.text()
                        sel_start = watched.selectionStart()
                        sel_len = len(watched.selectedText()) if sel_start >= 0 else 0
                        rem = (txt[:sel_start] + txt[sel_start + sel_len :]) if sel_len > 0 else txt
                        if "." in rem and sel_len == 0:
                            self._synth_active = True
                            try:
                                _apply_spinbox_decimal_key(watched, parent_sp)
                            finally:
                                self._synth_active = False
                            event.accept()
                            return True
                    if t_ch and t_ch.translate(_SPIN_IME_CHAR_MAP) != t_ch:
                        norm_k = t_ch.translate(_SPIN_IME_CHAR_MAP)
                        self._synth_active = True
                        try:
                            for ch in norm_k:
                                kp = QKeyEvent(QEvent.Type.KeyPress, 0, Qt.KeyboardModifier.NoModifier, ch)
                                kr = QKeyEvent(QEvent.Type.KeyRelease, 0, Qt.KeyboardModifier.NoModifier, ch)
                                QApplication.sendEvent(watched, kp)
                                QApplication.sendEvent(watched, kr)
                        finally:
                            self._synth_active = False
                        event.accept()
                        return True

        if isinstance(watched, QComboBox) and etype in (
            QEvent.Type.MouseButtonPress,
            QEvent.Type.KeyPress,
        ):
            fit_combo_popup_width(watched)
        elif etype == QEvent.Type.Show and isinstance(watched, QWidget):
            parent = watched.parent()
            if isinstance(parent, QComboBox) and watched is not parent:
                fit_combo_popup_width(parent)
                view = parent.view()
                if view is not None and watched.minimumWidth() < view.minimumWidth():
                    watched.setMinimumWidth(view.minimumWidth())
        return super().eventFilter(watched, event)


class _DisabledPopupItemGuard(QObject):
    """拦截 QComboBox 下拉列表对禁用项的鼠标点击，防止 Windows Qt 6 弹窗误发射 activated(0)。"""

    def __init__(self, combo: QComboBox) -> None:
        super().__init__(combo)
        self._combo = combo

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        etype = event.type()
        if etype in (QEvent.Type.MouseButtonPress, QEvent.Type.MouseButtonRelease, QEvent.Type.MouseButtonDblClick):
            view = self._combo.view()
            pos_fn = getattr(event, "position", None)
            pt = pos_fn().toPoint() if callable(pos_fn) else getattr(event, "pos", lambda: None)()
            if view is not None and pt is not None:
                idx = view.indexAt(pt)
                if idx.isValid() and not bool(idx.flags() & Qt.ItemFlag.ItemIsEnabled):
                    return True
        return super().eventFilter(watched, event)


class DeviceBoundCombo(QComboBox):
    """
    权威确认型下拉框 (Request -> Ack -> Commit)：
      - 内部只保存经板卡同步或写回执确认的 `_confirmed_data`；
      - 用户选中某项后先保持原确认显示，发令等待固件 ACK，仅 ACK 成功才真正切换显示；
      - 自动过滤禁用项误触、与已确认值相同的重复发令，以及刚提交后的短暂旧轮询回弹；
      - 下拉菜单展开期间自动免疫后台轮询刷新。
    """

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._confirmed_data: Any = None
        self._has_confirmed: bool = False
        self._commit_fn: Callable[[Any, str], bool] | None = None
        self._commit_hold_until: float = 0.0
        self._popup_guard = _DisabledPopupItemGuard(self)
        vp = self.view().viewport() if self.view() is not None else None
        if vp is not None:
            vp.installEventFilter(self._popup_guard)
        self.activated.connect(self._on_user_activated)

    def set_commit_handler(self, fn: Callable[[Any, str], bool]) -> None:
        self._commit_fn = fn

    def confirmed_data(self) -> Any:
        return self._confirmed_data

    def find_data_index(self, data: Any) -> int:
        """按 Python 值相等 (`==`) 查找条目索引（避免 PySide6 QVariant 对 tuple 等复合对象退化为指针比较）。"""
        for i in range(self.count()):
            if self.itemData(i) == data:
                return i
        return -1

    def _select_data_silently(self, data: Any) -> bool:
        idx = self.find_data_index(data)
        if idx < 0:
            return False
        self.blockSignals(True)
        self.setCurrentIndex(idx)
        self.blockSignals(False)
        return True

    def set_items(self, items: list[tuple[str, Any]], *, fallback_data: Any = None) -> None:
        """按能力集合原子重建可选条目（仅展示当前固件支持的项；条目未变时零刷新以防打断交互）。"""
        cur = [(self.itemText(i), self.itemData(i)) for i in range(self.count())]
        if cur == items:
            return
        self.blockSignals(True)
        self.clear()
        for label, data in items:
            self.addItem(label, data)
        fb_idx = self.find_data_index(fallback_data) if fallback_data is not None else -1
        if self._has_confirmed:
            idx = self.find_data_index(self._confirmed_data)
            if idx >= 0:
                self.setCurrentIndex(idx)
            elif fb_idx >= 0:
                self.setCurrentIndex(fb_idx)
                self._confirmed_data = fallback_data
            elif self.count() > 0:
                self.setCurrentIndex(0)
        elif fb_idx >= 0:
            self.setCurrentIndex(fb_idx)
        self.blockSignals(False)

    def set_items_with_policy(
        self,
        items: list[tuple[str, Any, bool, str]],
        *,
        fallback_data: Any = None,
    ) -> None:
        """按能力与门禁策略原子重建条目：每项为 (label, data, enabled, tooltip)，支持单项置灰锁定。"""
        base_items = [(lbl, data) for lbl, data, _en, _tip in items]
        self.set_items(base_items, fallback_data=fallback_data)
        model = self.model()
        for i, (_lbl, _data, enabled, tip) in enumerate(items):
            if i >= self.count():
                break
            self.setItemData(i, tip, Qt.ItemDataRole.ToolTipRole)
            if model is not None and hasattr(model, "item"):
                it = model.item(i)
                if it is not None:
                    it.setEnabled(bool(enabled))

    def sync_confirmed(self, data: Any, *, force: bool = False) -> bool:
        """同步板卡权威确认值到界面（下拉菜单正展开或刚完成本地提交时跳过防抢焦/回弹）。"""
        if not force:
            if self.view() is not None and self.view().isVisible():
                return False
            if self._has_confirmed and time.monotonic() < self._commit_hold_until:
                if data == self._confirmed_data:
                    self._commit_hold_until = 0.0
                else:
                    return False
        if self._select_data_silently(data):
            self._confirmed_data = data
            self._has_confirmed = True
            return True
        return False

    def _is_row_enabled(self, idx: int) -> bool:
        model = self.model()
        if model is None:
            return True
        mi = model.index(idx, 0)
        if not mi.isValid():
            return False
        return bool(mi.flags() & Qt.ItemFlag.ItemIsEnabled)

    def _on_user_activated(self, idx: int) -> None:
        if idx < 0 or not self._is_row_enabled(idx):
            if self._has_confirmed:
                self._select_data_silently(self._confirmed_data)
            return
        proposed_data = self.itemData(idx)
        proposed_text = self.itemText(idx)
        if self._commit_fn is None:
            self._confirmed_data = proposed_data
            self._has_confirmed = True
            return

        # 若目标值与板卡已确认值完全一致，直接跳过重复发令（显式重发请使用专用 ↻ 按钮）
        if self._has_confirmed and proposed_data == self._confirmed_data:
            self._select_data_silently(self._confirmed_data)
            return

        # 先守住原确认显示，绝不在固件 ACK 前抢跑变脸
        if self._has_confirmed:
            self._select_data_silently(self._confirmed_data)

        ok = bool(self._commit_fn(proposed_data, proposed_text))
        if ok:
            self._confirmed_data = proposed_data
            self._has_confirmed = True
            self._commit_hold_until = time.monotonic() + 0.45
            self._select_data_silently(proposed_data)
        elif self._has_confirmed:
            self._select_data_silently(self._confirmed_data)


class EnterCommitSpinBox(QDoubleSpinBox):
    """仅在用户明确按 Enter/Return 时发射提交信号的浮点输入框（编辑中途与失焦绝不自动发波）。"""

    sig_commit = Signal(float)

    def event(self, ev: QEvent) -> bool:
        if ev.type() == QEvent.Type.ShortcutOverride and isinstance(ev, QKeyEvent) and ev.key() == Qt.Key.Key_Escape:
            ev.accept()
            return True
        return super().event(ev)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            self.interpretText()
            self.sig_commit.emit(float(self.value()))
            event.accept()
            return
        super().keyPressEvent(event)


class ManualNumberEdit(QLineEdit):
    """用于固件缺失物理基准时的手动必填数值框（空态不预填假默认值，未填时标红警示，兼容中文输入法句号）。"""

    valueChanged = Signal(float)

    def __init__(
        self,
        *,
        min_val: float,
        max_val: float,
        placeholder: str = "待填入",
        is_int: bool = False,
        width: int = 80,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._min_val = float(min_val)
        self._max_val = float(max_val)
        self._is_int = bool(is_int)
        self._normalizing = False
        self.setPlaceholderText(placeholder)
        self.setMaximumWidth(width)
        self.setInputMethodHints(
            Qt.InputMethodHint.ImhFormattedNumbersOnly | Qt.InputMethodHint.ImhPreferLatin
        )
        self.textChanged.connect(self._on_raw_text_changed)

    def _on_raw_text_changed(self, txt: str) -> None:
        if self._normalizing:
            return
        norm = txt.translate(_SPIN_IME_CHAR_MAP)
        if norm != txt:
            pos = self.cursorPosition()
            self._normalizing = True
            self.setText(norm)
            self.setCursorPosition(min(pos, len(norm)))
            self._normalizing = False
        self.valueChanged.emit(self.value())

    def _try_parse(self) -> float | None:
        raw = self.text().strip().translate(_SPIN_IME_CHAR_MAP)
        if not raw:
            return None
        try:
            v = float(int(raw)) if self._is_int else float(raw)
        except ValueError:
            return None
        if (not (self._min_val <= v <= self._max_val)) or (v != v):
            return None
        return v

    def has_valid_value(self) -> bool:
        return self._try_parse() is not None

    def value(self) -> float:
        v = self._try_parse()
        return float(v) if v is not None else 0.0

    def int_value(self) -> int:
        v = self._try_parse()
        return int(round(v)) if v is not None else 0

    def setValue(self, val: float | int) -> None:
        fv = float(val)
        if fv < self._min_val or fv > self._max_val:
            self.setText("")
            return
        self.setText(str(int(round(fv))) if self._is_int else f"{fv:g}")

    def clear_value(self) -> None:
        self.setText("")

    def apply_alert_style(self, t: Any, *, missing: bool) -> None:
        if missing:
            self.setStyleSheet(
                f"QLineEdit {{ border: 2px solid {t.err_border}; background-color: {t.err_bg}; "
                f"color: {t.text_primary}; font-weight: 700; border-radius: 4px; padding: 2px 6px; }}"
            )
        else:
            self.setStyleSheet(
                f"QLineEdit {{ border: 1px solid {t.ok_border}; background-color: {t.bg_input}; "
                f"color: {t.text_primary}; font-weight: 600; border-radius: 4px; padding: 2px 6px; }}"
            )


class DeviceBoundSpinBox(EnterCommitSpinBox):
    """
    权威确认型浮点输入框 (Request -> Ack -> Commit + 编辑防抢焦)：
      - 键入草稿时边框高亮琥珀色，后台轮询绝不覆盖；
      - 按 Enter 发令，仅固件 ACK 才更新 `_confirmed_val` 并转回常态；
      - 被拒、按 Esc 或未按 Enter 失焦时自动恢复 `_confirmed_val`，绝不残留假值。
    """

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._confirmed_val: float | None = None
        self._dirty: bool = False
        self._syncing: bool = False
        self._commit_fn: Callable[[float], bool] | None = None
        self.lineEdit().textEdited.connect(self._on_text_edited)

    def set_commit_handler(self, fn: Callable[[float], bool]) -> None:
        self._commit_fn = fn

    def confirmed_value(self) -> float | None:
        return self._confirmed_val

    def is_editing(self) -> bool:
        return self.hasFocus() or self._dirty

    def _set_draft_visual(self, dirty: bool) -> None:
        self._dirty = dirty
        if dirty:
            t = current_theme()
            self.setStyleSheet(
                f"QDoubleSpinBox {{ border: 1px solid {t.od_dirty_border}; background-color: {t.od_dirty_bg}; color: {t.od_dirty_fg}; }}"
            )
        else:
            self.setStyleSheet("")

    def _on_text_edited(self, _txt: str) -> None:
        if not self._syncing:
            self._set_draft_visual(True)

    def stepBy(self, steps: int) -> None:
        super().stepBy(steps)
        if not self._syncing:
            self._set_draft_visual(True)

    def _restore_confirmed_display(self) -> None:
        if self._confirmed_val is not None:
            self._syncing = True
            self.blockSignals(True)
            self.setValue(max(self.minimum(), min(self.maximum(), self._confirmed_val)))
            self.blockSignals(False)
            self._syncing = False
        self._set_draft_visual(False)

    def sync_confirmed(self, val: float, *, force: bool = False) -> bool:
        """同步板卡权威确认值（聚焦编辑或存在未提交草稿时自动让步）。"""
        if not force and (self.hasFocus() or self._dirty):
            return False
        clamped = max(self.minimum(), min(self.maximum(), float(val)))
        self._confirmed_val = clamped
        self._syncing = True
        self.blockSignals(True)
        self.setValue(clamped)
        self.blockSignals(False)
        self._syncing = False
        self._set_draft_visual(False)
        return True

    def event(self, ev: QEvent) -> bool:
        if ev.type() == QEvent.Type.ShortcutOverride and isinstance(ev, QKeyEvent) and ev.key() == Qt.Key.Key_Escape:
            ev.accept()
            return True
        return super().event(ev)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.key() == Qt.Key.Key_Escape:
            self._restore_confirmed_display()
            self.clearFocus()
            event.accept()
            return
        if event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            self.interpretText()
            proposed = float(self.value())
            if self._commit_fn is None:
                self._confirmed_val = proposed
                self._set_draft_visual(False)
                self.sig_commit.emit(proposed)
                event.accept()
                return
            self._restore_confirmed_display()
            ok = bool(self._commit_fn(proposed))
            if ok:
                self.sync_confirmed(proposed, force=True)
            else:
                self._restore_confirmed_display()
            event.accept()
            return
        super().keyPressEvent(event)

    def focusOutEvent(self, event: QFocusEvent) -> None:
        super().focusOutEvent(event)
        if self._dirty:
            self._restore_confirmed_display()


class DeviceBoundSlider(QSlider):
    """
    权威确认型滑块 (拖动预览 -> 松手 Request -> Ack -> Commit)：
      - 拖动中通过 `preview_fn` 预览数值，绝不发令且免疫后台轮询；
      - 松手发令，仅固件 ACK 才固定在新位置，否则立即弹回 `_confirmed_val`。
    """

    def __init__(self, orientation: Qt.Orientation = Qt.Orientation.Horizontal, parent: QWidget | None = None) -> None:
        super().__init__(orientation, parent)
        self._confirmed_val: int | None = None
        self._commit_fn: Callable[[int], bool] | None = None
        self._preview_fn: Callable[[int], None] | None = None
        self._revert_fn: Callable[[int], None] | None = None
        self.valueChanged.connect(self._on_value_changed)
        self.sliderReleased.connect(self._on_slider_released)

    def set_handlers(
        self,
        *,
        commit: Callable[[int], bool],
        preview: Callable[[int], None] | None = None,
        revert: Callable[[int], None] | None = None,
    ) -> None:
        self._commit_fn = commit
        self._preview_fn = preview
        self._revert_fn = revert

    def sync_confirmed(self, val: int, *, force: bool = False) -> bool:
        if not force and self.isSliderDown():
            return False
        clamped = max(self.minimum(), min(self.maximum(), int(val)))
        self._confirmed_val = clamped
        self.blockSignals(True)
        self.setValue(clamped)
        self.blockSignals(False)
        return True

    def _on_value_changed(self, val: int) -> None:
        if self.isSliderDown() and self._preview_fn is not None:
            self._preview_fn(val)

    def _on_slider_released(self) -> None:
        proposed = int(self.value())
        if self._commit_fn is None:
            self._confirmed_val = proposed
            return
        if self._confirmed_val is not None:
            self.blockSignals(True)
            self.setValue(self._confirmed_val)
            self.blockSignals(False)
        ok = bool(self._commit_fn(proposed))
        if ok:
            self.sync_confirmed(proposed, force=True)
        elif self._confirmed_val is not None:
            self.sync_confirmed(self._confirmed_val, force=True)
            if self._revert_fn is not None:
                self._revert_fn(self._confirmed_val)


def is_fixed_core_addr(addr: int) -> bool:
    """判断地址是否落入 SDK 固定核心保留区间 (0x0000..0x0018 / 0x0100..0x011E / 0xFE00..0xFFFF)。"""
    return any(lo <= addr <= hi for lo, hi, _ in op.FIXED_RESERVED_RANGES)


def diagnose_write_rejection(
    addr: int,
    exc_code: int | None,
    raw_msg: str,
    *,
    state: int | None = None,
    quiescent: int | None = None,
    fault: int | None = None,
    reg_name: str | None = None,
    profile: Any = None,
) -> str:
    """将 Modbus 写失败原因翻译为清晰可执行的中文诊断说明（优先按当前板卡外部描述文件解析业务寄存器）。"""
    in_core = is_fixed_core_addr(addr)
    prof_obj = profile.find_by_addr(addr) if (profile is not None and hasattr(profile, "find_by_addr")) else None
    core_meta = mt.REG_BY_ADDR.get(addr) if in_core else None
    fallback_meta = mt.REG_BY_ADDR.get(addr) if (profile is None and core_meta is None) else None

    eff_name = (
        reg_name
        or (prof_obj.name if prof_obj is not None else None)
        or (core_meta.name if core_meta is not None else None)
        or (fallback_meta.name if fallback_meta is not None else None)
    )
    reg_label = f"{eff_name} (0x{addr:04X})" if eff_name else f"0x{addr:04X}"
    eff_zone = (
        prof_obj.zone
        if prof_obj is not None
        else (core_meta.zone if core_meta is not None else (fallback_meta.zone if fallback_meta is not None else None))
    )
    eff_zone_label = (
        profile.zone_name(eff_zone)
        if (profile is not None and eff_zone is not None and hasattr(profile, "zone_name"))
        else (f"域 {eff_zone}" if eff_zone is not None else None)
    )
    eff_role = prof_obj.role if prof_obj is not None else None
    eff_dtype = prof_obj.dtype if prof_obj is not None else (fallback_meta.dtype if fallback_meta is not None else None)
    eff_when = prof_obj.when if prof_obj is not None else None
    eff_stop_only = (
        bool(prof_obj.stop_only)
        if prof_obj is not None
        else (eff_zone in (2, 3) if eff_zone is not None else False)
    )
    eff_has_step = (
        (prof_obj.max_step is not None)
        if prof_obj is not None
        else (eff_zone == 3 and addr != mt.REG_SPD_SYNC_MODE)
    )
    st_name = tp.MAIN_STATE_NAMES.get(state, str(state)) if state is not None else "未知"

    if exc_code == 0x04:
        return (
            f"写入 {reg_label} 被固件拒绝 (异常 0x04 从机故障/锁定)。\n\n"
            f"可能原因：① 协议安全锁处于 LOCKED / FROZEN 状态；② 底层外设或句柄未就绪。\n"
            f"处理：若已加锁，请在下方 Modbus CLI 输入 unlock 解锁后再试。"
        )

    if exc_code == 0x03:
        if addr == mt.REG_SPD_TARGET:
            return (
                f"设置速度目标 ({reg_label}) 被固件拒绝 (异常 0x03 非法数据值)。\n\n"
                f"原因：目标转速幅值超出固件 [SpdMin_pu, SpdMax_pu] 合法区间"
                f"（当 SpdMin_pu > 0 时，写 0 与低于下限的低速给定均被拒绝）。\n"
                f"处理：请输入绝对值不小于最低转速下限的目标值；若需停机请点击「■ 停机」。"
            )
        if eff_role == "hall_cw_seq" or eff_dtype == "HALLSEQ" or (profile is None and addr == mt.REG_HALL_CW_SEQ):
            return (
                f"写入霍尔相序 ({reg_label}) 被固件拒绝 (异常 0x03 非法数据值)。\n\n"
                f"原因：相序编码格式非法（须为 6 个互异且位于 1..6 的有效扇区码）。"
            )
        if addr == mt.REG_SYS_CMD:
            return (
                f"执行系统命令 ({reg_label}) 被固件拒绝 (异常 0x03 非法魔数)。\n\n"
                f"原因：命令魔数不匹配（仅受理 NVM 存盘 0xA55A0001 / 软复位 0xA55A0002 / ABS 置零 0xA55Bxxxx）。"
            )
        if eff_has_step or (eff_zone == 3 and eff_role != "spd_sync_mode" and eff_dtype != "ENUM"):
            hints: list[str] = []
            if prof_obj is not None and prof_obj.val_range is not None:
                lo, hi = prof_obj.val_range
                hints.append(f"合法范围 [{lo:g}, {hi:g}]")
            if prof_obj is not None and prof_obj.max_step is not None:
                hints.append(f"单次最大变化步长 {prof_obj.max_step:g}")
            extra = f"（{'，'.join(hints)}）" if hints else ""
            return (
                f"写入环路增益 ({reg_label}) 被固件拒绝 (异常 0x03 非法数据值)。\n\n"
                f"原因：写入数值超出该增益合法上下限，或单次变化幅度超过安全步长上限 (MaxStep){extra}。"
            )
        range_hint = ""
        if prof_obj is not None and prof_obj.val_range is not None:
            lo, hi = prof_obj.val_range
            range_hint = f"（声明合法范围 [{lo:g}, {hi:g}]）"
        return (
            f"写入 {reg_label} 被固件拒绝 (异常 0x03 非法数据值)。\n\n"
            f"原因：写入数值超出该寄存器合法范围、枚举无效或单次变化步长超限{range_hint}。"
        )

    if exc_code == 0x06:
        if addr == mt.REG_RUN_CMD:
            if state == 7 or (fault is not None and fault != 0):
                return (
                    f"使能电机 ({reg_label}) 被固件拒绝 (异常 0x06 当前状态拒绝)。\n\n"
                    f"原因：系统处于故障态 ({st_name}, FAULT=0x{fault or 0:X})，禁止启动。\n"
                    f"处理：排除故障原因并待冷却完成后点击「清故障」。"
                )
            return (
                f"使能电机 ({reg_label}) 被固件拒绝 (异常 0x06 当前状态拒绝)。\n\n"
                f"原因：速度模式下当前目标转速未满足固件最低转速下限（如上电或故障复位后 SPD_TARGET 仍为 0）。\n"
                f"处理：请先下发一个有效的目标转速（如 +0.30 PU），再点击「▶ 使能」。"
            )
        if addr == mt.REG_FAULT_CLR:
            if fault == 0 and state != 7:
                return (
                    f"清故障 ({reg_label}) 未执行 (异常 0x06 当前状态拒绝)。\n\n"
                    f"原因：当前无故障锁存（状态={st_name}，FAULT=0x0），固件仅在可复位 FAULT 态受理清故障。"
                )
            return (
                f"清故障 ({reg_label}) 被固件拒绝 (异常 0x06 当前状态拒绝)。\n\n"
                f"原因：故障冷却锁定期尚未结束，或母线/硬件故障条件仍未解除。"
            )
        if addr == mt.REG_CTRL_MODE:
            return (
                f"切换控制模式 ({reg_label}) 未生效 (异常 0x06 当前状态拒绝)。\n\n"
                f"原因：电机当前处于 {st_name} 运行/过渡态，固件禁止在线切换控制模式"
                "（位置闭环热切速度闭环时需先下发满足下限的非零目标转速）。\n"
                f"处理：请先点击「■ 停机」待进入 READY 态后再切换，或先下发有效非零转速目标。"
            )
        if addr == mt.REG_SYS_CMD:
            return (
                f"执行系统命令 ({reg_label}) 被固件拒绝 (异常 0x06 当前状态拒绝)。\n\n"
                f"原因：电机当前处于 {st_name} 非静止/运行态（QUIESCENT={quiescent}）或 NVM 写盘正忙。\n"
                f"处理：请先点击「■ 停机」待进入 READY 且 QUIESCENT=1 后再试。"
            )
        if not in_core and (eff_stop_only or (eff_zone is not None and eff_zone >= 2)):
            zone_desc = eff_zone_label or "业务配置域"
            return (
                f"写入参数 {reg_label} 被固件拒绝 (异常 0x06 当前状态拒绝)。\n\n"
                f"原因：电机当前处于 {st_name} 非可编辑态（QUIESCENT={quiescent}），"
                f"固件禁止运行中修改 {zone_desc} 停机受限参数。\n"
                f"处理：请先点击「■ 停机」待进入 READY 态后再写入。"
            )
        return (
            f"写入 {reg_label} 被固件拒绝 (异常 0x06 设备忙/状态拦截)。\n\n"
            f"原因：当前电机状态 ({st_name}) 或后台任务忙，暂不允许执行该操作。"
        )

    if exc_code == 0x02:
        if addr == mt.REG_CTRL_MODE:
            return (
                f"切换控制模式 ({reg_label}) 被固件拒绝 (异常 0x02 不支持/无权限)。\n\n"
                f"原因：目标控制模式不在当前固件冻结能力掩码支持范围内。"
            )
        if prof_obj is not None and not prof_obj.writable:
            return (
                f"写入 {reg_label} 被固件拒绝 (异常 0x02 只读寄存器)。\n\n"
                f"原因：该寄存器为只读 (RO) 项，不允许外部写入。"
            )
        is_sensor_gated = (
            (eff_when is not None and "sensor" in eff_when)
            or (eff_role in ("sensor_offset", "sensor_invert", "hall_cw_seq", "spd_sync_mode"))
            or (profile is None and addr in (mt.REG_SENSOR_OFFSET, mt.REG_SENSOR_INVERT, mt.REG_HALL_CW_SEQ, mt.REG_SPD_SYNC_MODE))
        )
        if is_sensor_gated:
            return (
                f"访问 {reg_label} 被固件拒绝 (异常 0x02 分支未激活/只读)。\n\n"
                f"原因：当前固件编译冻结的传感器类型不支持修改该寄存器。"
            )
        is_reg_branch_gated = (
            (eff_when is not None and ("spd_reg" in eff_when or "pos_reg" in eff_when))
            or (profile is None and eff_zone == 3)
        )
        if is_reg_branch_gated:
            return (
                f"写入环路增益 {reg_label} 被固件拒绝 (异常 0x02 分支未激活)。\n\n"
                f"原因：该调节器算法分支未激活（例如速度环为 LSEF 时禁止访问 PI 增益，为 PI 时禁止访问 LSEF 增益）。"
            )
        if addr in (mt.REG_TELEM_GROUP, mt.REG_TELEM_DIV):
            return (
                f"设置遥测配置 {reg_label} 被固件拒绝 (异常 0x02 未启用)。\n\n"
                f"原因：当前固件未开启高速遥测旁路 (`0xFE0A` 未声明 DATA_TELEM 能力)。"
            )
        if addr == mt.REG_SYS_CMD:
            return (
                f"执行系统维护命令 ({reg_label}) 被拒绝 (异常 0x02 未启用)。\n\n"
                f"原因：当前固件未启用片上 NVM 存盘或软件复位服务 (`0xFE0A SYS_CHAN_CAPS` 未声明或 `0x011E` 未映射)。\n"
                f"提示：若固件为纯 RAM 调参模式，可使用「导出快照 / 对比快照」在本地保存与一键恢复参数。"
            )
        return f"写入 {reg_label} 被固件拒绝 (异常 0x02 非法地址/只读/未激活)：寄存器未映射、只读或当前分支未激活。"

    return f"写入 {reg_label} 通信失败：{raw_msg or '超时或串口断开'}。\n\n请检查 CMD 串口连接与板卡供电。"


def decode_caps_summary(caps: int) -> str:
    """将 0x0012 CAPS 掩码归纳为适合 1 行展示的紧凑硬件/模式/保护摘要。"""
    hw: list[str] = []
    if caps & (1 << 0):
        hw.append("相电流")
    if caps & (1 << 2):
        hw.append("温度")
    if caps & (1 << 5):
        hw.append("电子刹车")
    if caps & (1 << 3):
        hw.append("硬件故障输入")

    modes = [name for bit, name in ((17, "OPEN"), (18, "LOCK"), (19, "VOLT"), (20, "TRQ"), (21, "VEL"), (22, "POS")) if caps & (1 << bit)]
    prot = [name for bit, name in ((25, "OC"), (26, "STALL"), (27, "OT")) if caps & (1 << bit)]

    parts: list[str] = []
    if hw:
        parts.append("硬件:" + "/".join(hw))
    if modes:
        parts.append("模式:" + ("全模式" if len(modes) == 6 else "/".join(modes)))
    if prot:
        parts.append("保护:" + "/".join(prot))
    return "  ·  ".join(parts) if parts else f"0x{caps:08X}"


# -----------------------------------------------------------------------------
# QSS 状态键缓存辅助 (避免高频轮询重复触发 Qt 样式表重解析)
# -----------------------------------------------------------------------------
def set_style_cached(widget: QWidget, cache_key: Any, qss: str) -> bool:
    """仅当样式状态键发生变化时才调用 widget.setStyleSheet(qss)，显著降低周期轮询 CPU 开销。"""
    if getattr(widget, "_wb_qss_cache_key", None) == cache_key:
        return False
    setattr(widget, "_wb_qss_cache_key", cache_key)
    widget.setStyleSheet(qss)
    return True


# -----------------------------------------------------------------------------
# 进程内唯一线程隔离 stdout 路由 (仅捕获登记工作线程 print，零干扰其他线程)
# -----------------------------------------------------------------------------
class ThreadStdoutRouter:
    """线程局部 stdout 分流器：单次安装到 sys.stdout，按线程独立捕获 print 输出。"""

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

    @property
    def encoding(self) -> str:
        return str(getattr(self._orig_stdout, "encoding", "utf-8") or "utf-8")

    @property
    def errors(self) -> str:
        return str(getattr(self._orig_stdout, "errors", "replace") or "replace")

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


# -----------------------------------------------------------------------------
# 响应式自适应布局基元（13 寸窄屏零横向滚动，大屏自动扩展列数）
# -----------------------------------------------------------------------------
class FlowLayout(QLayout):
    """自适应流式折行布局：按容器实时宽度自动换排按钮/复选框/芯片，彻底消除横向溢出。"""

    def __init__(
        self,
        parent: QWidget | None = None,
        *,
        margin: int = 0,
        h_spacing: int = 6,
        v_spacing: int = 5,
    ) -> None:
        super().__init__(parent)
        self._items: list[QLayoutItem] = []
        self._h_space = int(h_spacing)
        self._v_space = int(v_spacing)
        self.setContentsMargins(margin, margin, margin, margin)

    def addItem(self, item: QLayoutItem) -> None:
        self._items.append(item)

    def horizontalSpacing(self) -> int:
        return self._h_space

    def verticalSpacing(self) -> int:
        return self._v_space

    def count(self) -> int:
        return len(self._items)

    def itemAt(self, index: int) -> QLayoutItem | None:
        if 0 <= index < len(self._items):
            return self._items[index]
        return None

    def takeAt(self, index: int) -> QLayoutItem | None:
        if 0 <= index < len(self._items):
            return self._items.pop(index)
        return None

    def expandingDirections(self) -> Qt.Orientation:
        return Qt.Orientation(0)

    def hasHeightForWidth(self) -> bool:
        return True

    def heightForWidth(self, width: int) -> int:
        return self._do_layout(QRect(0, 0, max(1, width), 0), test_only=True)

    def setGeometry(self, rect: QRect) -> None:
        super().setGeometry(rect)
        self._do_layout(rect, test_only=False)

    def sizeHint(self) -> QSize:
        return self.minimumSize()

    def minimumSize(self) -> QSize:
        size = QSize(0, 0)
        for item in self._items:
            wid = item.widget()
            if wid is not None and wid.isHidden():
                continue
            size = size.expandedTo(item.minimumSize())
        m = self.contentsMargins()
        size += QSize(m.left() + m.right(), m.top() + m.bottom())
        return size

    def _do_layout(self, rect: QRect, *, test_only: bool) -> int:
        m = self.contentsMargins()
        eff = rect.adjusted(m.left(), m.top(), -m.right(), -m.bottom())
        x = eff.x()
        y = eff.y()
        line_h = 0
        row_entries: list[tuple[QLayoutItem, int, QSize]] = []

        def _flush_row(row_y: int, r_h: int) -> None:
            if test_only or not row_entries:
                return
            for it_r, ix, sz in row_entries:
                iy = row_y + max(0, (r_h - sz.height()) // 2)
                it_r.setGeometry(QRect(QPoint(ix, iy), sz))

        for item in self._items:
            wid = item.widget()
            if wid is not None and wid.isHidden():
                continue
            hint = item.sizeHint()
            if eff.width() > 0 and hint.width() > eff.width():
                w_clamped = eff.width()
                h_clamped = item.heightForWidth(w_clamped) if item.hasHeightForWidth() else hint.height()
                hint = QSize(w_clamped, max(hint.height(), h_clamped))
            elif item.hasHeightForWidth() and eff.width() > 0:
                avail_w = eff.right() - x + 1
                if 0 < avail_w < hint.width() and line_h == 0:
                    hint = QSize(avail_w, max(hint.height(), item.heightForWidth(avail_w)))
            next_x = x + hint.width() + self._h_space
            if (next_x - self._h_space) > eff.right() + 1 and line_h > 0:
                _flush_row(y, line_h)
                row_entries.clear()
                x = eff.x()
                y = y + line_h + self._v_space
                next_x = x + hint.width() + self._h_space
                line_h = 0
            row_entries.append((item, x, hint))
            x = next_x
            line_h = max(line_h, hint.height())

        _flush_row(y, line_h)
        return (y + line_h - rect.y()) + m.bottom()


class FlowContainer(QWidget):
    """封装 FlowLayout 的标准 height-for-width 容器，确保在 QScrollArea/QGridLayout 中随宽变化即时更新高度。"""

    def __init__(
        self,
        parent: QWidget | None = None,
        *,
        margin: int = 0,
        h_spacing: int = 8,
        v_spacing: int = 4,
    ) -> None:
        super().__init__(parent)
        self.flow = FlowLayout(self, margin=margin, h_spacing=h_spacing, v_spacing=v_spacing)
        pol = QSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Preferred)
        pol.setHeightForWidth(True)
        self.setSizePolicy(pol)

    def hasHeightForWidth(self) -> bool:
        return True

    def heightForWidth(self, width: int) -> int:
        return self.flow.heightForWidth(width)

    def resizeEvent(self, event: QResizeEvent) -> None:
        super().resizeEvent(event)
        self.updateGeometry()


def apply_compact_combobox(
    combo: QComboBox,
    *,
    min_chars: int = 10,
    min_width: int = 0,
    expanding: bool = True,
) -> None:
    """防止 QComboBox 被长下拉选项撑爆水平宽度（展开时仍由 NoWheelFilter 自动全宽显示）。"""
    combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
    combo.setMinimumContentsLength(max(4, int(min_chars)))
    if min_width > 0:
        combo.setMinimumWidth(int(min_width))
    if expanding:
        combo.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)


class ResponsiveFormGrid(QWidget):
    """按可用宽度动态重排列数的表单网格（窄屏 1 列 → 13 寸屏 2 列 → 大屏 3 列），零横向溢出。"""

    def __init__(
        self,
        parent: QWidget | None = None,
        *,
        col_breakpoints: tuple[int, int] = (640, 1180),
        h_spacing: int = 10,
        v_spacing: int = 6,
    ) -> None:
        super().__init__(parent)
        self._bp_2, self._bp_3 = int(col_breakpoints[0]), int(col_breakpoints[1])
        self._grid = QGridLayout(self)
        self._grid.setContentsMargins(0, 0, 0, 0)
        self._grid.setHorizontalSpacing(h_spacing)
        self._grid.setVerticalSpacing(v_spacing)
        self._entries: list[tuple[str, QWidget | None, QWidget]] = []
        self._current_cols: int = 0

    def add_field(self, label: QWidget, widget: QWidget, *, full_row: bool = False) -> None:
        self._entries.append(("full_field" if full_row else "field", label, widget))

    def add_bool(self, checkbox: QWidget) -> None:
        self._entries.append(("bool", None, checkbox))

    def add_full_block(self, label: QWidget | None, widget: QWidget) -> None:
        self._entries.append(("block", label, widget))

    def finalize(self) -> None:
        w = self.width() if self.width() > 50 else 860
        self._rebuild(self._calc_cols(w))

    def _calc_cols(self, width: int) -> int:
        if width >= self._bp_3:
            return 3
        if width >= self._bp_2:
            return 2
        return 1

    def resizeEvent(self, event: QResizeEvent) -> None:
        super().resizeEvent(event)
        target_cols = self._calc_cols(event.size().width())
        if target_cols != self._current_cols and self._entries:
            self._rebuild(target_cols)

    def _rebuild(self, cols: int) -> None:
        self._current_cols = cols
        while self._grid.count() > 0:
            self._grid.takeAt(0)
        for ci in range(6):
            self._grid.setColumnStretch(ci, 0)
        for ci in range(cols):
            self._grid.setColumnStretch(ci * 2, 0)
            self._grid.setColumnStretch(ci * 2 + 1, 1)

        total_span = cols * 2
        r = 0
        c = 0
        for kind, lbl, wid in self._entries:
            if kind == "block":
                if c != 0:
                    r += 1
                    c = 0
                if lbl is not None:
                    self._grid.addWidget(lbl, r, 0, 1, total_span)
                    r += 1
                self._grid.addWidget(wid, r, 0, 1, total_span)
                r += 1
                continue
            if kind == "full_field":
                if c != 0:
                    r += 1
                    c = 0
                assert lbl is not None
                self._grid.addWidget(lbl, r, 0, 1, 1)
                self._grid.addWidget(wid, r, 1, 1, max(1, total_span - 1))
                r += 1
                continue
            if kind == "bool":
                self._grid.addWidget(wid, r, c * 2, 1, 2)
            else:
                assert lbl is not None
                self._grid.addWidget(lbl, r, c * 2, 1, 1)
                self._grid.addWidget(wid, r, c * 2 + 1, 1, 1)
            c += 1
            if c >= cols:
                c = 0
                r += 1
        self._grid.activate()
        self.updateGeometry()


class ResponsiveTableAdapter(QObject):
    """为 QTableWidget 强制禁用横向滚动条，并按视口实时宽度按比例分配列宽 + 自动多行撑高行高。"""

    def __init__(
        self,
        table: QTableWidget,
        col_specs: Sequence[tuple[int, int]],
        *,
        min_row_h: int = 26,
    ) -> None:
        super().__init__(table)
        self._table = table
        self._specs = [(max(20, int(mn)), max(1, int(wt))) for mn, wt in col_specs]
        self._min_row_h = max(18, int(min_row_h))
        self._in_reflow = False
        self._pending = False

        table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        table.setVerticalScrollMode(QAbstractItemView.ScrollMode.ScrollPerPixel)
        vsb = table.verticalScrollBar()
        if vsb is not None:
            vsb.setSingleStep(18)
        table.setWordWrap(True)
        table.setTextElideMode(Qt.TextElideMode.ElideNone)
        hdr = table.horizontalHeader()
        hdr.setStretchLastSection(False)
        for ci in range(min(table.columnCount(), len(self._specs))):
            hdr.setSectionResizeMode(ci, QHeaderView.ResizeMode.Interactive)
        table.viewport().installEventFilter(self)
        self.schedule_reflow()

    def set_specs(self, col_specs: Sequence[tuple[int, int]]) -> None:
        self._specs = [(max(20, int(mn)), max(1, int(wt))) for mn, wt in col_specs]
        hdr = self._table.horizontalHeader()
        for ci in range(min(self._table.columnCount(), len(self._specs))):
            hdr.setSectionResizeMode(ci, QHeaderView.ResizeMode.Interactive)
        self.schedule_reflow()

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        try:
            if watched is self._table.viewport() and event.type() in (QEvent.Type.Resize, QEvent.Type.Show):
                self.schedule_reflow()
        except RuntimeError:
            return False
        return super().eventFilter(watched, event)

    def schedule_reflow(self) -> None:
        if self._pending:
            return
        self._pending = True
        QTimer.singleShot(0, self.reflow)

    def reflow(self) -> None:
        self._pending = False
        if self._in_reflow or not self._specs:
            return
        try:
            vp = self._table.viewport()
            if vp is None:
                return
            vp_w = vp.width()
            n = min(self._table.columnCount(), len(self._specs))
        except RuntimeError:
            return
        if vp_w <= 20 or n <= 0:
            return
        self._in_reflow = True
        try:
            specs = self._specs[:n]
            total_min = sum(mn for mn, _ in specs)
            total_wt = sum(wt for _, wt in specs)
            if total_min >= vp_w:
                widths = [max(16, int(vp_w * mn / max(1, total_min))) for mn, _ in specs]
            else:
                extra = vp_w - total_min
                widths = [mn + int(extra * wt / max(1, total_wt)) for mn, wt in specs]
            rem = vp_w - sum(widths)
            if rem != 0:
                max_idx = max(range(n), key=lambda i: specs[i][1])
                widths[max_idx] = max(16, widths[max_idx] + rem)
            for ci, w in enumerate(widths):
                if self._table.columnWidth(ci) != w:
                    self._table.setColumnWidth(ci, w)
            self.reflow_rows_only()
        finally:
            self._in_reflow = False

    def reflow_rows_only(self) -> None:
        if self._table.rowCount() <= 0:
            return
        self._table.resizeRowsToContents()
        for r in range(self._table.rowCount()):
            if self._table.rowHeight(r) < self._min_row_h:
                self._table.setRowHeight(r, self._min_row_h)


def configure_wrap_table(
    table: QTableWidget,
    col_specs: Sequence[tuple[int, int]],
    *,
    min_row_h: int = 26,
) -> ResponsiveTableAdapter:
    """将 QTableWidget 配置为零横滚、比例自适应列宽、单元格自动多行换行的响应式表格。"""
    return ResponsiveTableAdapter(table, col_specs, min_row_h=min_row_h)
