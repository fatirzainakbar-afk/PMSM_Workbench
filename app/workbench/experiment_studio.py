#!/usr/bin/env python3
"""
PMSM Workbench — 可插拔科研实验台 (Tab 3: Experiment Studio)
=============================================================
左侧选择任意工况插件（自动发现 `workbench/experiments/exp_*.py`），
右侧动态切换为该工况专属的参数调试台与指标结果表，底层共用无损采数、软护栏、归档与复盘底座。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import OrderedDict
from datetime import datetime
import json
from pathlib import Path
import re
import subprocess
import sys
import threading
from typing import Any

from PySide6.QtCore import QEvent, QModelIndex, QObject, QRect, QSize, Qt, QThread, Signal
from PySide6.QtGui import QColor, QFont, QFontMetrics, QPainter
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListView,
    QListWidget,
    QListWidgetItem,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QStyleOptionViewItem,
    QStyledItemDelegate,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

_TOOLS_DIR = str(Path(__file__).resolve().parent.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import _app_paths as ap  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _telem_capture as tc  # noqa: E402
from workbench.comm_hub import FailureRecoveryReport, ModbusService  # noqa: E402
from workbench.experiments import (  # noqa: E402
    BaseExperiment,
    ExperimentContext,
    MetricColumn,
    ParamSpec,
    discover_experiments,
    last_discovery_warnings,
)
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import (  # noqa: E402
    LINK_CMD,
    LINK_DATA,
    LINK_NONE,
    FlowContainer,
    ResponsiveFormGrid,
    apply_compact_combobox,
    configure_wrap_table,
    format_missing_links,
)

_METRIC_PAIRS_ROLE = int(Qt.ItemDataRole.UserRole) + 17


class _MetricGridDelegate(QStyledItemDelegate):
    """像素级等宽多行指标绘制代理：在任意中英文/希腊符号混排下保证上下行同名指标严格垂直对齐。"""

    def __init__(self, table: QTableWidget) -> None:
        super().__init__(table)
        self._table = table
        self._slot_min_px = 152
        self._pad_x = 8
        self._pad_y = 6
        self._line_gap = 3

    def _effective_col_width(self, col: int) -> int:
        cw = self._table.columnWidth(col)
        if cw <= 60:
            cw = max(360, int(self._table.viewport().width() * 0.72))
        return cw

    def _calc_cols(self, col_width: int, count: int) -> int:
        if count <= 0:
            return 1
        avail = max(120, col_width - 2 * self._pad_x - 2)
        return max(2, min(6, count, avail // self._slot_min_px))

    def _fonts(self) -> tuple[QFont, QFont]:
        f_lbl = QFont(self._table.font())
        f_lbl.setPixelSize(11)
        f_val = QFont("Menlo" if sys.platform == "darwin" else "Consolas")
        f_val.setPixelSize(11)
        f_val.setBold(True)
        return f_lbl, f_val

    def sizeHint(self, option: QStyleOptionViewItem, index: QModelIndex) -> QSize:
        pairs = index.data(_METRIC_PAIRS_ROLE)
        if not isinstance(pairs, list) or not pairs:
            return super().sizeHint(option, index)
        col_w = self._effective_col_width(index.column())
        n_cols = self._calc_cols(col_w, len(pairs))
        n_rows = (len(pairs) + n_cols - 1) // n_cols
        f_lbl, f_val = self._fonts()
        line_h = max(QFontMetrics(f_lbl).height(), QFontMetrics(f_val).height()) + self._line_gap
        return QSize(col_w, 2 * self._pad_y + n_rows * line_h + 2)

    def paint(self, painter: QPainter, option: QStyleOptionViewItem, index: QModelIndex) -> None:
        pairs = index.data(_METRIC_PAIRS_ROLE)
        if not isinstance(pairs, list) or not pairs:
            super().paint(painter, option, index)
            return

        self.initStyleOption(option, index)
        style = option.widget.style() if option.widget is not None else None
        opt_bg = QStyleOptionViewItem(option)
        opt_bg.text = ""
        if style is not None:
            style.drawControl(style.ControlElement.CE_ItemViewItem, opt_bg, painter, option.widget)

        t = current_theme()
        selected = bool(option.state & style.StateFlag.State_Selected) if style is not None else False
        lbl_col = QColor(t.btn_checked_fg if selected else t.text_muted)
        val_col = QColor(t.btn_checked_fg if selected else t.text_primary)
        dash_col = QColor(t.btn_checked_fg if selected else t.text_muted)

        f_lbl, f_val = self._fonts()
        fm_lbl = QFontMetrics(f_lbl)
        fm_val = QFontMetrics(f_val)
        line_h = max(fm_lbl.height(), fm_val.height()) + self._line_gap

        rect = option.rect.adjusted(self._pad_x, self._pad_y, -self._pad_x, -self._pad_y)
        col_w = self._effective_col_width(index.column())
        n_cols = self._calc_cols(col_w, len(pairs))
        cell_w = max(80, rect.width() // n_cols)

        painter.save()
        for i, (title, val) in enumerate(pairs):
            r_i = i // n_cols
            c_i = i % n_cols
            x0 = rect.left() + c_i * cell_w
            y0 = rect.top() + r_i * line_h
            slot_w = (rect.right() - x0 + 1) if (c_i + 1 == n_cols) else (cell_w - 8)

            lbl_txt = f"{title}: "
            val_txt = str(val)
            raw_lbl_w = fm_lbl.horizontalAdvance(lbl_txt) + 4
            raw_val_w = fm_val.horizontalAdvance(val_txt) + 4
            if raw_lbl_w + raw_val_w <= slot_w:
                lbl_w = raw_lbl_w
            else:
                val_reserve = min(raw_val_w, max(44, int(slot_w * 0.45)))
                lbl_w = max(28, slot_w - val_reserve)

            painter.setFont(f_lbl)
            painter.setPen(lbl_col)
            lbl_rect = QRect(x0, y0, lbl_w, line_h)
            elided_lbl = lbl_txt if raw_lbl_w <= lbl_w else fm_lbl.elidedText(lbl_txt, Qt.TextElideMode.ElideRight, lbl_w)
            painter.drawText(lbl_rect, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, elided_lbl)

            painter.setFont(f_val)
            painter.setPen(dash_col if val_txt == "—" else val_col)
            val_x = x0 + lbl_w
            val_w = max(24, slot_w - lbl_w)
            val_rect = QRect(val_x, y0, val_w, line_h)
            elided_val = val_txt if raw_val_w <= val_w else fm_val.elidedText(val_txt, Qt.TextElideMode.ElideRight, val_w)
            painter.drawText(val_rect, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter, elided_val)
        painter.restore()


class _PluginRunWorker(QThread):
    """通用插件执行后台线程：向任意 BaseExperiment 注入统一的 ExperimentContext。"""

    sig_log = Signal(str)
    sig_progress = Signal(int, int, str)
    sig_run_done = Signal(object)
    sig_finished = Signal(str, object, str, object)  # out_dir, runs, fatal_error, recovery_report

    def __init__(
        self,
        exp: BaseExperiment,
        params: dict[str, Any],
        modbus: ModbusService,
        telem: LiveTelemetryEngine,
        board_meta: dict[str, Any] | None = None,
    ) -> None:
        super().__init__()
        self._exp = exp
        self._params = params
        self._modbus = modbus
        self._telem = telem
        self._board_meta = dict(board_meta or {})
        self._abort_evt = threading.Event()

    def request_abort(self) -> None:
        self._abort_evt.set()

    def run(self) -> None:
        tag_raw = str(self._params.get("tag", self._exp.default_tag) or self._exp.default_tag)
        exp_code = self._exp.canonical_exp_code()
        board_tag = str(self._board_meta.get("board_tag") or "").strip() or "GENERIC"
        exp_dir, out_dir, created_exp = ap.resolve_experiment_archive_dir(
            board_tag=board_tag,
            exp_code=exp_code,
            exp_id=self._exp.exp_id,
            batch_tag=tag_raw,
            create=True,
        )
        mode_note = "新建工况目录" if created_exp else "复用已有工况目录"
        self.sig_log.emit(
            f"📁 归档目录 [{board_tag} / {exp_code}]: {out_dir.relative_to(ap.measurements_dir())} ({mode_note})"
        )

        foc_hz = float(getattr(self._telem, "fs_foc_hz", 0.0) or 0.0)
        if foc_hz <= 0.0:
            foc_hz = tc._read_default_foc_freq_hz()
        ctx = ExperimentContext(
            modbus=self._modbus,
            telem=self._telem,
            out_dir=out_dir,
            fs_foc_hz=foc_hz,
            abort_evt=self._abort_evt,
            on_log=lambda m: self.sig_log.emit(m),
            on_progress=lambda c, t, s: self.sig_progress.emit(c, t, s),
            on_run_done=lambda r: self.sig_run_done.emit(r),
        )

        fatal_err = ""
        abort_exc: tc.AbortRunError | None = None
        user_clicked_stop = False
        recovery: FailureRecoveryReport | None = None
        self._modbus.experiment_active = True
        try:
            self._exp.run(ctx, self._params)
            if ctx.last_abort_error is not None and not fatal_err:
                abort_exc = ctx.last_abort_error
                fatal_err = str(abort_exc)
                user_clicked_stop = self._abort_evt.is_set()
                self.sig_log.emit(f"⏹ 实验中止: {fatal_err}")
        except tc.AbortRunError as exc:
            abort_exc = exc
            fatal_err = str(exc)
            user_clicked_stop = self._abort_evt.is_set()
            self.sig_log.emit(f"⏹ 实验中止: {fatal_err}")
        except Exception as exc:
            fatal_err = f"{type(exc).__name__}: {exc}"
            self.sig_log.emit(f"✖ 实验执行异常: {fatal_err}")
        finally:
            if fatal_err and (not user_clicked_stop):
                recovery = self._modbus.recover_after_failure(
                    fatal_err,
                    exc_code=(abort_exc.exc_code if abort_exc is not None else None),
                    err_kind=(abort_exc.err_kind if abort_exc is not None else ""),
                    telem=self._telem,
                    requires_motion=self._exp.requires_motion,
                    restore_entry=ctx.entry_restore_map or None,
                )
                self.sig_log.emit(f"🛡 善后收口 [{recovery.failure_kind}]: {recovery.user_title}")
            else:
                try:
                    if self._exp.requires_motion:
                        self._modbus.emergency_stop()
                    caps = self._modbus.capabilities()
                    allow_telem = True if caps is None else bool(caps.engine.fw_has_data_telem)
                    if self._modbus.is_connected() and allow_telem:
                        restore_map = ctx.entry_restore_map or {}
                        tg_raw = restore_map.get("telem_group", 0)
                        tg = 0 if tg_raw is None else int(tg_raw)
                        td_raw = restore_map.get("telem_div")
                        td = int(td_raw) if (td_raw is not None and int(td_raw) >= 1) else None
                        self._telem.begin_reconfig()
                        if td is not None:
                            self._modbus.write_u32(mt.REG_TELEM_DIV, td)
                        ok_g, _, _ = self._modbus.write_u32(mt.REG_TELEM_GROUP, tg)
                        if ok_g:
                            self._telem.flush_rx()
                            if tg > 0:
                                self._telem.configure_stream(
                                    schema_id=tg,
                                    div=td,
                                    clear_ring=False,
                                )
                            else:
                                self._telem.configure_stream(
                                    protocol="off",
                                    schema_id=0,
                                    div=td,
                                    clear_ring=False,
                                )
                                if getattr(self._telem, "_reconfig_active", False):
                                    self._telem.cancel_reconfig()
                        else:
                            self._telem.cancel_reconfig()
                except Exception:
                    try:
                        if getattr(self._telem, "_reconfig_active", False):
                            self._telem.cancel_reconfig()
                    except Exception:
                        pass
                finally:
                    self._modbus.experiment_active = False

        meta = {
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "source": "pmsm_workbench_studio",
            "board_tag": board_tag,
            "board_name": str(self._board_meta.get("board_name") or ""),
            "board_uid32": str(self._board_meta.get("uid32") or ""),
            "board_fw_ver": str(self._board_meta.get("fw_ver") or ""),
            "sensor_type": self._board_meta.get("sensor_type"),
            "exp_code": exp_code,
            "experiment_id": self._exp.exp_id,
            "experiment_name": self._exp.name,
            "experiment_dir": exp_dir.name,
            "params": self._params,
            "modbus_port": self._modbus.device,
            "usb_port": self._telem.device,
            "firmware": tc._read_sdk_git_meta(),
            "fatal_error": fatal_err,
            "failure_kind": recovery.failure_kind if recovery is not None else "",
            "runs": ctx.runs,
        }
        (out_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        self.sig_log.emit(f"✓ 批次归档完成: {out_dir / 'meta.json'}")
        self.sig_progress.emit(len(ctx.runs), max(1, len(ctx.runs)), "中止" if fatal_err else "完成")
        self.sig_finished.emit(str(out_dir), ctx.runs, fatal_err, recovery)


class ExperimentStudioWidget(QWidget):
    """可插拔科研实验台：左侧选工况脚本，右侧动态生成专属调试台与结果表。"""

    sig_open_npz = Signal(str)
    sig_status = Signal(str)
    sig_queue_finished = Signal()
    sig_plugins_changed = Signal(int)
    sig_request_trust_hw = Signal()
    sig_jump_to_bench = Signal()
    _sig_probe_done = Signal(int, str, bool, object, object)     # req_id, exp_id, silent, cur_params, snap
    _sig_prestart_done = Signal(int, str, object, object)        # req_id, exp_id, params, snap

    _RES_COL_HEADERS: tuple[str, ...] = ("轮次", "运行标签与采数", "关键指标")
    _RES_COL_SPECS: tuple[tuple[int, int], ...] = ((64, 5), (195, 20), (420, 75))

    def __init__(self, modbus: ModbusService, telem: LiveTelemetryEngine, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._telem = telem
        self._experiments: list[BaseExperiment] = []
        self._current_exp: BaseExperiment | None = None
        self._param_getters: dict[str, Any] = {}
        self._param_setters: dict[str, Any] = {}
        self._active_metric_cols: list[MetricColumn] = []
        self._metric_slots_per_line: int = 4
        self._runs: list[dict[str, Any]] = []
        self._last_out_dir = ""
        self._worker: _PluginRunWorker | None = None
        self._running = False
        self._link_mask = LINK_NONE
        self._caps: Any = None
        self._profile: Any = None
        self._probe_req_id = 0
        self._prestart_pending = False

        self._sig_probe_done.connect(self._on_probe_done)
        self._sig_prestart_done.connect(self._on_prestart_done)
        self._build_ui()
        self.apply_theme(current_theme())
        self.reload_plugins(initial=True)
        self.set_link_state(LINK_NONE)

    def apply_theme(self, t: ThemeTokens) -> None:
        self._lbl_list_title.setStyleSheet(f"color:{t.text_accent}; font-weight:700;")
        self.list_exps.setStyleSheet(
            f"QListWidget {{ background:{t.bg_surface}; color:{t.text_primary}; border:1px solid {t.border}; border-radius:4px; }}"
            f"QListWidget::item {{ padding:8px 6px; border-bottom:1px solid {t.border}; }}"
            f"QListWidget::item:selected {{ background:{t.btn_checked_bg}; color:{t.btn_checked_fg}; font-weight:600; }}"
        )
        self._lbl_ext_hint.setStyleSheet(
            f"background:{t.bg_card}; border:1px solid {t.border}; border-radius:4px; padding:8px; color:{t.text_muted}; font-size:11px;"
        )
        self.lbl_custom_dir.setStyleSheet(f"color:{t.text_accent}; font-size:10.5px; padding:0 2px;")
        self._hdr_frame.setStyleSheet(
            f"QFrame {{ background:{t.bg_card}; border:1px solid {t.border}; border-radius:6px; }}"
        )
        self.lbl_exp_title.setStyleSheet(
            f"font-size:14px; font-weight:700; color:{t.text_title}; background:transparent; border:none;"
        )
        self.lbl_exp_summary.setStyleSheet(
            f"color:{t.text_muted}; font-size:11.5px; background:transparent; border:none;"
        )
        self.btn_start.setStyleSheet(
            f"QPushButton {{ background-color:{t.btn_primary_bg}; color:{t.btn_primary_fg}; font-weight:700; padding:5px 16px; border-radius:5px; }}"
            f"QPushButton:hover {{ background-color:{t.btn_primary_hover}; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; border-color:{t.disabled_border}; }}"
        )
        self.lbl_sys_hint.setStyleSheet(
            f"background:{t.info_bg}; border:1px solid {t.info_border}; border-radius:4px; padding:5px 8px; "
            f"color:{t.text_accent}; font-family:Menlo,monospace; font-size:11px;"
        )

    def _build_ui(self) -> None:
        root = QHBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        # --- 左侧：工况插件目录 ---
        left = QWidget()
        left.setMinimumWidth(205)
        left.setMaximumWidth(285)
        llay = QVBoxLayout(left)
        llay.setContentsMargins(0, 0, 4, 0)
        llay.setSpacing(6)

        lbar = QHBoxLayout()
        lbar.setSpacing(4)
        self._lbl_list_title = QLabel("工况脚本")
        lbar.addWidget(self._lbl_list_title)
        lbar.addStretch(1)
        self.btn_pick_dir = QPushButton("载入目录")
        self.btn_pick_dir.setToolTip("选择存放自定义 exp_*.py 工况脚本的任意本地文件夹（自动持久记忆）")
        self.btn_pick_dir.clicked.connect(self._on_pick_custom_dir)
        lbar.addWidget(self.btn_pick_dir)
        self.btn_clear_dir = QPushButton("×")
        self.btn_clear_dir.setMaximumWidth(24)
        self.btn_clear_dir.setToolTip("清除自定义脚本目录，恢复默认内置扫描路径")
        self.btn_clear_dir.clicked.connect(self._on_clear_custom_dir)
        lbar.addWidget(self.btn_clear_dir)
        self.btn_reload = QPushButton("↻")
        self.btn_reload.setMaximumWidth(28)
        self.btn_reload.setToolTip("热重载所有内置及自定义目录中的 exp_*.py 工况脚本")
        self.btn_reload.clicked.connect(lambda: self.reload_plugins(initial=False))
        lbar.addWidget(self.btn_reload)
        llay.addLayout(lbar)

        self.lbl_custom_dir = QLabel("")
        self.lbl_custom_dir.setWordWrap(True)
        llay.addWidget(self.lbl_custom_dir)

        self.list_exps = QListWidget()
        self.list_exps.setWordWrap(True)
        self.list_exps.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.list_exps.setTextElideMode(Qt.TextElideMode.ElideNone)
        self.list_exps.setResizeMode(QListView.ResizeMode.Adjust)
        self.list_exps.currentRowChanged.connect(self._on_select_experiment)
        llay.addWidget(self.list_exps, 1)

        self._lbl_ext_hint = QLabel(
            "扩展方式：点上方「载入目录」选中\n存放 exp_<名称>.py 的任意本地文件夹，\n修改脚本后点「↻」热重载即可生效。"
        )
        self._lbl_ext_hint.setWordWrap(True)
        llay.addWidget(self._lbl_ext_hint)
        splitter.addWidget(left)

        # --- 右侧：动态专属工况调试台 + 统一采集结果区 ---
        right = QWidget()
        rlay = QVBoxLayout(right)
        rlay.setContentsMargins(2, 0, 0, 0)
        rlay.setSpacing(6)

        # 工况标题与说明卡 + 启停控制
        self._hdr_frame = QFrame()
        hlay = QHBoxLayout(self._hdr_frame)
        hlay.setContentsMargins(10, 8, 10, 8)
        title_col = QVBoxLayout()
        title_col.setSpacing(2)
        self.lbl_exp_title = QLabel("请选择左侧工况")
        self.lbl_exp_title.setWordWrap(True)
        self.lbl_exp_summary = QLabel("")
        self.lbl_exp_summary.setWordWrap(True)
        title_col.addWidget(self.lbl_exp_title)
        title_col.addWidget(self.lbl_exp_summary)
        hlay.addLayout(title_col, 1)

        self.btn_recommend = QPushButton("同步推荐参数")
        self.btn_recommend.setMinimumHeight(32)
        self.btn_recommend.setToolTip("读取板卡当前加减速度/限幅等参数，按本工况物理公式自动回填推荐采样与阶段时长")
        self.btn_recommend.clicked.connect(lambda: self.probe_and_recommend(silent=False))
        self.btn_start = QPushButton("▶ 启动工况")
        self.btn_start.setMinimumHeight(32)
        self.btn_start.clicked.connect(self._on_start)
        self.btn_stop = QPushButton("⏹ 中止")
        self.btn_stop.setMinimumHeight(32)
        self.btn_stop.setEnabled(False)
        self.btn_stop.setVisible(False)
        self.btn_stop.clicked.connect(self.abort_running)
        hlay.addWidget(self.btn_recommend)
        hlay.addWidget(self.btn_start)
        hlay.addWidget(self.btn_stop)
        rlay.addWidget(self._hdr_frame)

        self.lbl_sys_hint = QLabel("连接 CMD (Modbus) 后可自动读取板卡加减速度与运行参数，并推算本工况推荐采数时长。")
        self.lbl_sys_hint.setWordWrap(True)
        rlay.addWidget(self.lbl_sys_hint)

        self._policy_act_row = QWidget()
        pal = QHBoxLayout(self._policy_act_row)
        pal.setContentsMargins(0, 0, 0, 0)
        pal.setSpacing(6)
        self.btn_policy_trust = QPushButton("✓ 信任已标定硬件（熟台架放行）")
        self.btn_policy_trust.clicked.connect(self.sig_request_trust_hw.emit)
        self.btn_policy_bench = QPushButton("前往「标定与验收向导」 ↗")
        self.btn_policy_bench.clicked.connect(self.sig_jump_to_bench.emit)
        pal.addWidget(self.btn_policy_trust)
        pal.addWidget(self.btn_policy_bench)
        pal.addStretch(1)
        self._policy_act_row.setVisible(False)
        rlay.addWidget(self._policy_act_row)

        # 主垂直分割：动态参数表单 / 统一指标表+日志
        vsplit = QSplitter(Qt.Orientation.Vertical)

        # 动态参数滚动容器（严格仅纵向滚动，自适应列数）
        self._form_scroll = QScrollArea()
        self._form_scroll.setWidgetResizable(True)
        self._form_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._form_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._form_host = QWidget()
        self._form_layout = QVBoxLayout(self._form_host)
        self._form_layout.setContentsMargins(2, 4, 4, 4)
        self._form_layout.setSpacing(8)
        self._form_scroll.setWidget(self._form_host)
        vsplit.addWidget(self._form_scroll)

        # 下半部：统一进度条 + 指标结果表 + 日志
        res_box = QWidget()
        res_lay = QVBoxLayout(res_box)
        res_lay.setContentsMargins(0, 2, 0, 0)
        res_lay.setSpacing(6)

        pbar = QHBoxLayout()
        self.pb_run = QProgressBar()
        self.pb_run.setValue(0)
        self.lbl_run_status = QLabel("待命")
        self.btn_inspect = QPushButton("波形复盘")
        self.btn_inspect.setToolTip("在实时监控示波器中复盘选中行的录波文件")
        self.btn_inspect.setEnabled(False)
        self.btn_inspect.setVisible(False)
        self.btn_inspect.clicked.connect(self._on_open_selected_npz)
        self.btn_open_dir = QPushButton("打开目录")
        self.btn_open_dir.setEnabled(False)
        self.btn_open_dir.setVisible(False)
        self.btn_open_dir.clicked.connect(self._on_open_out_dir)
        pbar.addWidget(self.pb_run, 1)
        pbar.addWidget(self.lbl_run_status)
        pbar.addWidget(self.btn_inspect)
        pbar.addWidget(self.btn_open_dir)
        res_lay.addLayout(pbar)

        rsplit = QSplitter(Qt.Orientation.Vertical)
        self.tbl_res = QTableWidget(0, len(self._RES_COL_HEADERS))
        self.tbl_res.setHorizontalHeaderLabels(list(self._RES_COL_HEADERS))
        self.tbl_res.setAlternatingRowColors(True)
        self.tbl_res.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_res.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_res.verticalHeader().setVisible(False)
        self.tbl_res.cellDoubleClicked.connect(lambda _r, _c: self._on_open_selected_npz())
        self._metric_delegate = _MetricGridDelegate(self.tbl_res)
        self.tbl_res.setItemDelegateForColumn(2, self._metric_delegate)
        self._res_tbl_adapter = configure_wrap_table(self.tbl_res, self._RES_COL_SPECS, min_row_h=44)
        self.tbl_res.viewport().installEventFilter(self)
        rsplit.addWidget(self.tbl_res)

        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(1500)
        rsplit.addWidget(self.txt_log)
        rsplit.setSizes([235, 115])
        res_lay.addWidget(rsplit, 1)

        vsplit.addWidget(res_box)
        vsplit.setSizes([290, 360])
        rlay.addWidget(vsplit, 1)

        splitter.addWidget(right)
        splitter.setSizes([225, 1045])
        root.addWidget(splitter, 1)

    def _refresh_custom_dir_badge(self) -> None:
        cdir = ap.load_custom_experiments_dir()
        if cdir is not None:
            self.lbl_custom_dir.setText(f"自定义目录: {cdir.name}")
            self.lbl_custom_dir.setToolTip(str(cdir))
            self.lbl_custom_dir.setVisible(True)
            self.btn_clear_dir.setVisible(True)
        else:
            self.lbl_custom_dir.setText("")
            self.lbl_custom_dir.setToolTip("")
            self.lbl_custom_dir.setVisible(False)
            self.btn_clear_dir.setVisible(False)

    def _on_pick_custom_dir(self) -> None:
        if self.is_running():
            QMessageBox.warning(self, "实验运行中", "请先等待或中止当前实验后再切换脚本目录。")
            return
        cur = ap.load_custom_experiments_dir()
        start_dir = str(cur) if cur is not None else str(Path.home())
        chosen = QFileDialog.getExistingDirectory(self, "选择自定义实验工况脚本目录 (包含 exp_*.py)", start_dir)
        if not chosen:
            return
        ap.save_custom_experiments_dir(chosen)
        self._refresh_custom_dir_badge()
        self.reload_plugins(initial=False)

    def _on_clear_custom_dir(self) -> None:
        if self.is_running():
            QMessageBox.warning(self, "实验运行中", "请先等待或中止当前实验后再清除脚本目录。")
            return
        ap.save_custom_experiments_dir(None)
        self._refresh_custom_dir_badge()
        self.reload_plugins(initial=False)

    def has_experiments(self) -> bool:
        """当前是否已发现至少 1 个内置或外部工况插件（无插件时主窗体自动隐藏本页）。"""
        return bool(self._experiments)

    def experiments(self) -> list[BaseExperiment]:
        """返回当前已发现的全部工况插件列表（供五源全局策略中枢统一裁决）。"""
        return list(self._experiments)

    def reload_plugins(self, initial: bool = False) -> None:
        if self.is_running():
            QMessageBox.warning(self, "实验运行中", "请先等待或中止当前实验后再重载工况插件。")
            return
        self._refresh_custom_dir_badge()
        prev_id = self._current_exp.exp_id if self._current_exp is not None else ""
        try:
            self._experiments = discover_experiments(reload_modules=not initial)
        except Exception as exc:
            QMessageBox.critical(self, "加载工况插件失败", str(exc))
            return

        self.list_exps.clear()
        self._current_exp = None
        sel_idx = 0
        for i, exp in enumerate(self._experiments):
            item = QListWidgetItem(f"[{exp.category} · {exp.canonical_exp_code()}]\n{exp.name}")
            item.setData(Qt.ItemDataRole.UserRole, exp.exp_id)
            self.list_exps.addItem(item)
            if exp.exp_id == prev_id:
                sel_idx = i

        if self._experiments:
            self.list_exps.setCurrentRow(sel_idx)
        self.sig_plugins_changed.emit(len(self._experiments))
        disc_warns = last_discovery_warnings()
        if disc_warns and not initial:
            QMessageBox.warning(self, "工况插件编号冲突/加载提示", "\n".join(disc_warns))
        if not initial:
            self.sig_status.emit(f"✓ 已重新扫描工况插件：发现 {len(self._experiments)} 个")

    def _on_select_experiment(self, row: int) -> None:
        if row < 0 or row >= len(self._experiments):
            return
        exp = self._experiments[row]
        self._current_exp = exp
        self.lbl_exp_title.setText(f"{exp.name}   [{exp.canonical_exp_code()} · {exp.exp_id}]")
        self.lbl_exp_summary.setText(exp.summary)
        self._rebuild_param_form(exp)
        self._rebuild_result_columns(exp)
        self._refresh_support_gate()
        sup_ok, _ = self._check_current_exp_support()
        if not sup_ok:
            return
        if self._modbus.is_connected() and not self.is_running():
            self.lbl_sys_hint.setText("已连接 CMD — 正在读取板卡参数...")
            self.probe_and_recommend(silent=True)
        elif not self._modbus.is_connected():
            self.lbl_sys_hint.setText("未连接 CMD (Modbus) 串口 — 连接后将自动读取板卡参数并给出推荐采样时长")

    def _rebuild_param_form(self, exp: BaseExperiment) -> None:
        self._param_getters.clear()
        self._param_setters.clear()
        while self._form_layout.count() > 0:
            item = self._form_layout.takeAt(0)
            w = item.widget()
            if w is not None:
                w.hide()
                w.setParent(None)
                w.deleteLater()

        groups: OrderedDict[str, list[ParamSpec]] = OrderedDict()
        for sp in exp.param_specs():
            groups.setdefault(sp.group, []).append(sp)

        for grp_name, specs in groups.items():
            box = QGroupBox(grp_name)
            box_lay = QVBoxLayout(box)
            box_lay.setContentsMargins(8, 10, 8, 8)
            box_lay.setSpacing(4)
            rgrid = ResponsiveFormGrid(col_breakpoints=(620, 1180), h_spacing=10, v_spacing=6)

            for sp in specs:
                if sp.kind == "multi_choice":
                    lbl = QLabel(sp.label + ":")
                    lbl.setWordWrap(True)
                    flow_host = FlowContainer(margin=0, h_spacing=12, v_spacing=4)
                    chks: list[tuple[Any, QCheckBox]] = []
                    defaults = set(sp.default) if isinstance(sp.default, (list, tuple, set)) else set()
                    for val, lbl_txt in sp.choices:
                        chk = QCheckBox(lbl_txt)
                        chk.setChecked(val in defaults)
                        if sp.tooltip:
                            chk.setToolTip(sp.tooltip)
                        chks.append((val, chk))
                        flow_host.flow.addWidget(chk)
                    rgrid.add_full_block(lbl, flow_host)
                    self._param_getters[sp.key] = lambda items=chks: [v for v, ck in items if ck.isChecked()]
                    self._param_setters[sp.key] = lambda vals, items=chks: [ck.setChecked(v in vals) for v, ck in items]
                    continue

                widget, getter, setter = self._create_param_widget(sp)
                if sp.tooltip:
                    widget.setToolTip(sp.tooltip)
                if sp.kind == "bool":
                    rgrid.add_bool(widget)
                else:
                    lbl = QLabel(sp.label + ":")
                    lbl.setWordWrap(True)
                    long_choice = sp.kind == "choice" and any(len(str(t_lbl)) >= 28 for _, t_lbl in sp.choices)
                    rgrid.add_field(lbl, widget, full_row=long_choice)
                self._param_getters[sp.key] = getter
                self._param_setters[sp.key] = setter

            rgrid.finalize()
            box_lay.addWidget(rgrid)
            self._form_layout.addWidget(box)

        self._form_layout.addStretch(1)

    @staticmethod
    def _create_param_widget(sp: ParamSpec) -> tuple[QWidget, Any, Any]:
        if sp.kind == "float":
            w = QDoubleSpinBox()
            w.setRange(sp.min_val, sp.max_val)
            w.setDecimals(sp.decimals)
            w.setSingleStep(sp.step)
            w.setValue(float(sp.default))
            return w, (lambda box=w: float(box.value())), (lambda v, box=w: box.setValue(float(v)))
        if sp.kind == "int":
            w = QSpinBox()
            w.setRange(int(sp.min_val), int(sp.max_val))
            w.setSingleStep(max(1, int(sp.step)))
            w.setValue(int(sp.default))
            return w, (lambda box=w: int(box.value())), (lambda v, box=w: box.setValue(int(v)))
        if sp.kind == "bool":
            w = QCheckBox(sp.label)
            w.setChecked(bool(sp.default))
            return w, (lambda box=w: bool(box.isChecked())), (lambda v, box=w: box.setChecked(bool(v)))
        if sp.kind == "choice":
            w = QComboBox()
            sel = 0
            for i, (val, lbl) in enumerate(sp.choices):
                w.addItem(lbl, val)
                if val == sp.default:
                    sel = i
            w.setCurrentIndex(sel)
            apply_compact_combobox(w, min_chars=12, expanding=True)

            def _set_choice(v: Any, box: QComboBox = w) -> None:
                idx = box.findData(v)
                if idx >= 0:
                    box.setCurrentIndex(idx)

            return w, (lambda box=w: box.currentData()), _set_choice
        if sp.kind == "float_list":
            init_txt = (
                ", ".join(f"{float(x):g}" for x in sp.default)
                if isinstance(sp.default, (list, tuple))
                else str(sp.default)
            )
            w = QLineEdit(init_txt)

            def _get_float_list(ed: QLineEdit = w) -> list[float]:
                raw = ed.text().strip().strip("[]()").replace("，", ",")
                return [float(x.strip()) for x in raw.split(",") if x.strip()]

            return (
                w,
                _get_float_list,
                (lambda v, ed=w: ed.setText(", ".join(f"{float(x):g}" for x in v) if isinstance(v, (list, tuple)) else str(v))),
            )
        w = QLineEdit(str(sp.default))
        return w, (lambda ed=w: ed.text().strip()), (lambda v, ed=w: ed.setText(str(v)))

    def _rebuild_result_columns(self, exp: BaseExperiment) -> None:
        self._active_metric_cols = list(exp.metric_columns())
        self.tbl_res.setColumnCount(len(self._RES_COL_HEADERS))
        self.tbl_res.setHorizontalHeaderLabels(list(self._RES_COL_HEADERS))
        self.tbl_res.setRowCount(0)
        self._runs.clear()
        self._res_tbl_adapter.set_specs(self._RES_COL_SPECS)

    def eventFilter(self, watched: QObject, event: QEvent) -> bool:
        try:
            if watched is self.tbl_res.viewport() and event.type() == QEvent.Type.Resize:
                new_slots = self._calc_metric_slots()
                if new_slots != self._metric_slots_per_line:
                    self._metric_slots_per_line = new_slots
                    if self._runs:
                        self._refresh_metric_cells()
        except RuntimeError:
            return False
        return super().eventFilter(watched, event)

    def _calc_metric_slots(self) -> int:
        vp_w = self.tbl_res.viewport().width()
        col2_w = self.tbl_res.columnWidth(2) if self.tbl_res.columnWidth(2) > 100 else int(vp_w * 0.72)
        return self._metric_delegate._calc_cols(col2_w, max(1, len(self._active_metric_cols)))

    def _build_metric_pairs(self, metrics: dict[str, Any]) -> list[tuple[str, str]]:
        return [(mc.title, str(metrics.get(mc.key, "—"))) for mc in self._active_metric_cols]

    def _refresh_metric_cells(self) -> None:
        self._res_tbl_adapter.schedule_reflow()
        self.tbl_res.viewport().update()

    def collect_params(self) -> tuple[bool, dict[str, Any], str]:
        out: dict[str, Any] = {}
        for key, fn in self._param_getters.items():
            try:
                out[key] = fn()
            except ValueError as exc:
                return False, {}, f"参数 {key} 格式非法: {exc}"
        return True, out, ""

    def apply_params(self, overrides: dict[str, Any]) -> None:
        for k, v in overrides.items():
            setter = self._param_setters.get(k)
            if setter is not None:
                setter(v)

    def _read_sys_snapshot(self, *, timing_only: bool = True) -> dict[str, Any]:
        drv = self._modbus.driver()
        if drv is None or not self._modbus.is_connected():
            return {}
        regs = tc.TIMING_PROBE_REGS if timing_only else tc.SNAPSHOT_REGS
        with self._modbus.lock():
            return tc._read_snapshot(drv, regs=regs)

    def probe_and_recommend(self, *, silent: bool = False) -> None:
        """后台异步读取板卡当前参数，调用当前工况插件 recommend_params() 自动推算并回填推荐值（零阻塞主线程）。"""
        exp = self._current_exp
        if exp is None:
            return
        if not self._modbus.is_connected():
            if not silent:
                QMessageBox.warning(self, "CMD (Modbus) 未连接", "请先连接顶部 CMD 串口后再读取系统参数。")
            return
        if self.is_running():
            return
        ok_p, cur_params, err_p = self.collect_params()
        if not ok_p:
            if not silent:
                QMessageBox.warning(self, "参数错误", err_p)
            return

        self._probe_req_id += 1
        req_id = self._probe_req_id
        exp_id = exp.exp_id
        self.lbl_sys_hint.setText("正在读取板卡参数并推算推荐值...")

        def _worker() -> None:
            try:
                snap = self._read_sys_snapshot()
            except Exception:
                snap = {}
            try:
                self._sig_probe_done.emit(req_id, exp_id, silent, cur_params, snap)
            except RuntimeError:
                pass

        threading.Thread(target=_worker, name="wb-studio-probe", daemon=True).start()

    def _on_probe_done(
        self,
        req_id: int,
        exp_id: str,
        _silent: bool,
        cur_params: dict[str, Any],
        snap: dict[str, Any],
    ) -> None:
        if req_id != self._probe_req_id or self.is_running():
            return
        exp = self._current_exp
        if exp is None or exp.exp_id != exp_id:
            return
        sup_ok, _ = self._check_current_exp_support()
        if not sup_ok:
            return
        rec, reason = exp.recommend_params(snap, cur_params)
        if rec:
            self.apply_params(rec)
        if reason:
            self.lbl_sys_hint.setText(f"参数推荐：{reason}")
            self.sig_status.emit(f"✓ 已按板卡当前参数更新推荐值: {rec}")
        else:
            self.lbl_sys_hint.setText("当前工况暂无需要自动推算的参数覆盖（可直接按表单启动）。")

    def apply_capabilities(self, caps: Any, profile: Any = None) -> None:
        """消费五源统一策略快照：同步连接态、按板卡推荐度重排工况并施加 0U / OD 只读 / 实证信任门控。"""
        self._caps = caps
        self._profile = profile
        self._link_mask = int(caps.links.link_mask)
        if not bool(caps.links.cmd_connected):
            self._probe_req_id += 1
        self._apply_ordered_experiments(getattr(caps, "ordered_exp_ids", ()))
        self._refresh_support_gate()

    def _apply_ordered_experiments(self, ordered_ids: tuple[str, ...]) -> None:
        if not ordered_ids or not self._experiments:
            return
        cur_order = tuple(e.exp_id for e in self._experiments)
        by_id = {e.exp_id: e for e in self._experiments}
        new_list = [by_id[eid] for eid in ordered_ids if eid in by_id]
        for e in self._experiments:
            if e.exp_id not in ordered_ids:
                new_list.append(e)
        if tuple(e.exp_id for e in new_list) == cur_order:
            return
        prev_id = self._current_exp.exp_id if self._current_exp is not None else ""
        self._experiments = new_list
        self.list_exps.blockSignals(True)
        self.list_exps.clear()
        sel_idx = 0
        for i, exp in enumerate(self._experiments):
            item = QListWidgetItem(f"[{exp.category} · {exp.canonical_exp_code()}]\n{exp.name}")
            item.setData(Qt.ItemDataRole.UserRole, exp.exp_id)
            self.list_exps.addItem(item)
            if exp.exp_id == prev_id:
                sel_idx = i
        if self._experiments:
            self.list_exps.setCurrentRow(sel_idx)
            self._current_exp = self._experiments[sel_idx]
        self.list_exps.blockSignals(False)

    def _current_exp_access(self) -> Any:
        exp = self._current_exp
        if exp is None or self._caps is None:
            return None
        exp_map = getattr(self._caps, "experiments", None)
        if isinstance(exp_map, dict):
            return exp_map.get(exp.exp_id)
        return None

    def _check_current_exp_support(self, params: dict[str, Any] | None = None) -> tuple[bool, str]:
        exp = self._current_exp
        if exp is None or self._caps is None or not bool(getattr(self._caps.links, "cmd_connected", False)):
            return True, ""
        acc = self._current_exp_access()
        if acc is not None and not acc.can_run:
            # 仅缺 DATA 时不算固件不支持，交给链路提示
            if acc.tier in ("unsupported", "blocked"):
                return False, acc.reason
        if params is not None:
            try:
                return exp.check_support(self._caps, self._profile, params)
            except Exception:
                return True, ""
        return True, ""

    def _refresh_support_gate(self) -> None:
        t = current_theme()
        exp_map = getattr(self._caps, "experiments", {}) if self._caps is not None else {}
        cmd_conn = bool(self._link_mask & LINK_CMD)

        for i in range(self.list_exps.count()):
            it = self.list_exps.item(i)
            if it is None or i >= len(self._experiments):
                continue
            exp_i = self._experiments[i]
            acc_i = exp_map.get(exp_i.exp_id) if isinstance(exp_map, dict) else None
            base_txt = f"[{exp_i.category} · {exp_i.canonical_exp_code()}]\n{exp_i.name}"
            if cmd_conn and acc_i is not None and acc_i.badge_text:
                it.setText(f"{base_txt}  [{acc_i.badge_text}]")
                it.setToolTip(acc_i.reason if acc_i.reason else f"{acc_i.badge_text}：{exp_i.name}")
            else:
                it.setText(base_txt)
                it.setToolTip("")

        running_active = self.is_running()
        running = running_active or self._prestart_pending
        has_cmd = cmd_conn
        has_both = (self._link_mask & (LINK_CMD | LINK_DATA)) == (LINK_CMD | LINK_DATA)
        acc = self._current_exp_access()

        self.btn_start.setVisible(not running_active)
        self.btn_stop.setVisible(running_active)
        self.btn_stop.setEnabled(running_active)
        self._sync_result_buttons()

        if has_cmd and acc is not None and acc.tier in ("unsupported", "blocked"):
            self.btn_recommend.setEnabled(acc.can_recommend and not running)
            self.btn_recommend.setToolTip(
                "读取板卡当前加减速度/限幅等参数，按本工况物理公式自动回填推荐采样与阶段时长"
                if acc.can_recommend
                else acc.reason
            )
            self.btn_start.setEnabled(False)
            self.btn_start.setToolTip(acc.reason)
            is_warn = acc.tier == "blocked"
            bg = t.warn_bg if is_warn else t.err_bg
            fg = t.warn_fg if is_warn else t.err_fg
            bdr = t.warn_border if is_warn else t.err_border
            self.lbl_sys_hint.setStyleSheet(
                f"background:{bg}; border:1px solid {bdr}; border-radius:4px; padding:5px 8px; "
                f"color:{fg}; font-weight:700; font-size:11.5px;"
            )
            prefix = f"{acc.badge_text} · " if acc.badge_text else "⚠ "
            self.lbl_sys_hint.setText(f"{prefix}{acc.reason}")
            show_actions = bool(acc.needs_hw_trust or acc.needs_reflash_1u)
            self._policy_act_row.setVisible(show_actions)
            self.btn_policy_trust.setVisible(bool(acc.needs_hw_trust))
            self.btn_policy_bench.setVisible(show_actions)
            return

        self._policy_act_row.setVisible(False)
        self.lbl_sys_hint.setStyleSheet(
            f"background:{t.info_bg}; border:1px solid {t.info_border}; border-radius:4px; padding:5px 8px; "
            f"color:{t.text_accent}; font-family:Menlo,monospace; font-size:11px;"
        )
        if not has_cmd:
            self.lbl_sys_hint.setText("未连接 CMD (Modbus) 串口 — 连接后将自动读取板卡参数并给出推荐采样时长")
        self.btn_recommend.setEnabled(has_cmd and not running)
        self.btn_recommend.setToolTip(
            "读取板卡当前加减速度/限幅等参数，按本工况物理公式自动回填推荐采样与阶段时长"
            if has_cmd
            else format_missing_links(self._link_mask, LINK_CMD)
        )
        can_start_policy = True if acc is None else bool(acc.can_run)
        self.btn_start.setEnabled(has_both and can_start_policy and not running)
        if not has_both:
            self.btn_start.setToolTip(format_missing_links(self._link_mask, LINK_CMD | LINK_DATA))
        elif acc is not None and not acc.can_run and acc.reason:
            self.btn_start.setToolTip(acc.reason)
        else:
            self.btn_start.setToolTip("按当前配置启动自动化科研工况采集")

    def _sync_result_buttons(self) -> None:
        """无录波产出/输出目录时自动隐藏复盘与打开目录按钮。"""
        has_npz = any(bool(r.get("npz_path")) for r in self._runs)
        has_dir = bool(self._last_out_dir)
        self.btn_inspect.setVisible(has_npz)
        self.btn_inspect.setEnabled(has_npz)
        self.btn_open_dir.setVisible(has_dir)
        self.btn_open_dir.setEnabled(has_dir)

    def set_link_state(self, link_mask: int) -> None:
        """由全局 LinkGate 驱动：按 CMD / DATA 建链状态与固件能力门控推荐与启动按钮。"""
        self._link_mask = int(link_mask)
        has_cmd = bool(link_mask & LINK_CMD)
        self._refresh_support_gate()
        if not has_cmd:
            self._probe_req_id += 1
            self.lbl_sys_hint.setText("未连接 CMD (Modbus) 串口 — 连接后将自动读取板卡参数并给出推荐采样时长")

    def apply_live_acc_dec(self, acc_pu: float, dec_pu: float) -> None:
        """Tab 3 驻留期按页低频回读 Acc/Dec，仅更新顶部推荐提示栏而不覆写用户正在编辑的表单。"""
        exp = self._current_exp
        if exp is None or self.is_running():
            return
        ok_p, cur_params, _ = self.collect_params()
        if not ok_p:
            return
        snap = {"spd_acc_max_pu": acc_pu, "spd_dec_max_pu": dec_pu}
        _rec, reason = exp.recommend_params(snap, cur_params)
        if reason:
            self.lbl_sys_hint.setText(f"实时板卡参数：{reason}")

    def is_running(self) -> bool:
        return self._running

    def abort_running(self) -> None:
        if self._worker is not None and self._worker.isRunning():
            self._worker.request_abort()

    def wait_stop(self, timeout_ms: int = 1500) -> None:
        if self._worker is not None and self._worker.isRunning():
            self._worker.request_abort()
            self._worker.wait(timeout_ms)

    def _on_start(self) -> None:
        exp = self._current_exp
        if exp is None or self._prestart_pending or self.is_running():
            return
        if not self._modbus.is_connected() or not self._telem.is_connected():
            QMessageBox.warning(self, "串口未就绪", "请先在顶部同时连接 CMD (Modbus) 与 DATA (USB遥测) 串口。")
            return
        ok_p, params, err_p = self.collect_params()
        if not ok_p:
            QMessageBox.warning(self, "参数错误", err_p)
            return
        ok_v, err_v = exp.validate_params(params)
        if not ok_v:
            QMessageBox.warning(self, "参数校验未通过", err_v)
            return
        sup_ok, sup_err = self._check_current_exp_support(params)
        if not sup_ok:
            QMessageBox.warning(self, "当前固件不支持所选工况", sup_err)
            return

        # 后台异步核查当前板卡加减速度/限幅与采数时长是否匹配，绝不卡死主线程
        self._probe_req_id += 1
        req_id = self._probe_req_id
        exp_id = exp.exp_id
        self._prestart_pending = True
        self.btn_start.setEnabled(False)
        self.btn_recommend.setEnabled(False)
        self.lbl_sys_hint.setText("正在读取板卡参数做发波前时序核查...")

        def _worker() -> None:
            try:
                snap = self._read_sys_snapshot()
            except Exception:
                snap = {}
            try:
                self._sig_prestart_done.emit(req_id, exp_id, params, snap)
            except RuntimeError:
                pass

        threading.Thread(target=_worker, name="wb-studio-prestart", daemon=True).start()

    def _on_prestart_done(self, req_id: int, exp_id: str, params: dict[str, Any], snap: dict[str, Any]) -> None:
        self._prestart_pending = False
        exp = self._current_exp
        if req_id != self._probe_req_id or exp is None or exp.exp_id != exp_id or self.is_running():
            self.set_link_state(self._link_mask)
            return
        if not self._modbus.is_connected() or not self._telem.is_connected():
            self.set_link_state(self._link_mask)
            QMessageBox.warning(self, "串口未就绪", "请先在顶部同时连接 CMD (Modbus) 与 DATA (USB遥测) 串口。")
            return

        warns = exp.check_timing_warnings(snap, params)
        rec_overrides, rec_reason = exp.recommend_params(snap, params)
        if rec_reason:
            self.lbl_sys_hint.setText(f"参数推荐：{rec_reason}")

        if exp.requires_motion:
            if warns and rec_overrides:
                box = QMessageBox(self)
                box.setIcon(QMessageBox.Icon.Warning)
                box.setWindowTitle("时序偏短预警 & 发波安全确认")
                box.setText(
                    "⚠ 检测到当前采数时长可能截断速度斜坡：\n"
                    + "\n".join(warns)
                    + f"\n\n推荐自动调整：{rec_overrides}\n\n"
                    + exp.format_confirm_text(params)
                )
                btn_apply = box.addButton("采用推荐时长并启动", QMessageBox.ButtonRole.AcceptRole)
                btn_keep = box.addButton("仍按原参数启动", QMessageBox.ButtonRole.ActionRole)
                btn_cancel = box.addButton("取消", QMessageBox.ButtonRole.RejectRole)
                box.setDefaultButton(btn_apply)
                box.exec()
                clicked = box.clickedButton()
                if clicked == btn_cancel:
                    self.set_link_state(self._link_mask)
                    return
                if clicked == btn_apply:
                    self.apply_params(rec_overrides)
                    params.update(rec_overrides)
            else:
                reply = QMessageBox.question(
                    self,
                    "发波安全确认",
                    exp.format_confirm_text(params),
                    QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
                )
                if reply != QMessageBox.StandardButton.Yes:
                    self.set_link_state(self._link_mask)
                    return

        self._runs.clear()
        self._last_out_dir = ""
        self.tbl_res.setRowCount(0)
        self.pb_run.setValue(0)
        self._running = True
        self.list_exps.setEnabled(False)
        self.btn_reload.setEnabled(False)
        self._refresh_support_gate()

        ident = getattr(self._caps, "identity", None) if self._caps is not None else None
        prof = self._profile
        board_tag = (
            (ident.board_tag_str if ident is not None and getattr(ident, "board_tag_str", "") else "")
            or (str(getattr(prof, "board_tag", "") or "").strip() if prof is not None else "")
            or "GENERIC"
        )
        board_meta = {
            "board_tag": board_tag,
            "board_name": str(getattr(prof, "board_name", "") or "") if prof is not None else "",
            "uid32": f"0x{int(ident.uid32) & 0xFFFFFFFF:08X}" if ident is not None else "",
            "fw_ver": str(getattr(ident, "fw_ver_str", "") or "") if ident is not None else "",
            "sensor_type": int(ident.sensor_type) if ident is not None else None,
        }
        self._worker = _PluginRunWorker(exp, params, self._modbus, self._telem, board_meta=board_meta)
        self._worker.sig_log.connect(self.txt_log.appendPlainText)
        self._worker.sig_progress.connect(self._on_progress)
        self._worker.sig_run_done.connect(self._on_run_done)
        self._worker.sig_finished.connect(self._on_finished)
        self._worker.start()

    def _on_progress(self, cur: int, total: int, text: str) -> None:
        self.pb_run.setMaximum(max(1, total))
        self.pb_run.setValue(cur)
        self.lbl_run_status.setText(text)

    def _on_run_done(self, row: dict[str, Any]) -> None:
        self._runs.append(row)
        r = self.tbl_res.rowCount()
        self.tbl_res.insertRow(r)
        self._metric_slots_per_line = self._calc_metric_slots()

        t = current_theme()
        status = str(row.get("status", ""))
        label = str(row.get("label", ""))
        frames = int(row.get("frames", 0) or 0)
        eff_hz = float(row.get("effective_hz", 0.0) or 0.0)
        drops = int(row.get("seq_drops", 0) or 0)
        bad_crc = int(row.get("bad_crc", 0) or 0)
        metrics = row.get("metrics", {}) or {}
        err_txt = str(row.get("error", "") or "")

        it_idx = QTableWidgetItem(f"#{r + 1}\n{status}")
        it_idx.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
        if status.upper() in ("OK", "PASS"):
            it_idx.setForeground(QColor(t.ok_fg))
        elif status.upper() in ("ABORT", "FAIL", "ERROR"):
            it_idx.setForeground(QColor(t.err_fg))
        else:
            it_idx.setForeground(QColor(t.warn_fg))

        meta_line = f"{frames:,} 帧 @ {eff_hz:.0f} Hz · 丢{drops} · CRC{bad_crc}"
        if err_txt:
            meta_line += f"\n⚠ {err_txt}"
        it_lbl = QTableWidgetItem(f"{label}\n{meta_line}")

        metric_pairs = self._build_metric_pairs(metrics)
        it_met = QTableWidgetItem("")
        it_met.setData(_METRIC_PAIRS_ROLE, metric_pairs)

        tip_lines = [f"#{r + 1} [{status}] {label}", meta_line]
        for mc in self._active_metric_cols:
            tip_lines.append(f"  {mc.title}: {metrics.get(mc.key, '—')}")
        tip = "\n".join(tip_lines)
        for col_i, item in enumerate((it_idx, it_lbl, it_met)):
            item.setToolTip(tip)
            self.tbl_res.setItem(r, col_i, item)

        self._res_tbl_adapter.schedule_reflow()
        self.tbl_res.scrollToBottom()
        self._sync_result_buttons()

    def _on_finished(self, out_dir: str, _runs: list[Any], fatal_err: str, recovery: Any = None) -> None:
        self._running = False
        self._last_out_dir = out_dir
        self.list_exps.setEnabled(True)
        self.btn_reload.setEnabled(True)
        self.set_link_state(self._link_mask)
        msg = f"⏹ 工况中止 ({fatal_err}) | 产物: {out_dir}" if fatal_err else f"✓ 工况执行完成: {out_dir}"
        self.sig_status.emit(msg)
        self.sig_queue_finished.emit()

        if isinstance(recovery, FailureRecoveryReport) and recovery.failure_kind in (
            "capability_unsupported",
            "state_rejected",
            "link_lost",
        ):
            t = current_theme()
            self.lbl_sys_hint.setStyleSheet(
                f"background:{t.err_bg}; border:1px solid {t.err_border}; border-radius:4px; padding:5px 8px; "
                f"color:{t.err_fg}; font-weight:700; font-size:11.5px;"
            )
            self.lbl_sys_hint.setText(f"⚠ {recovery.user_title}：{fatal_err}")
            if self.isVisible():
                if recovery.failure_kind == "link_lost" and (not recovery.stop_confirmed):
                    QMessageBox.critical(self, recovery.user_title, recovery.user_message)
                else:
                    QMessageBox.warning(self, recovery.user_title, recovery.user_message)

    def _on_open_selected_npz(self) -> None:
        row = self.tbl_res.currentRow()
        if row < 0 or row >= len(self._runs):
            return
        npz = self._runs[row].get("npz_path", "")
        if npz and Path(npz).is_file():
            self.sig_open_npz.emit(npz)

    def _on_open_out_dir(self) -> None:
        if self._last_out_dir and Path(self._last_out_dir).is_dir():
            ap.open_path_in_os(self._last_out_dir)
