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

from PySide6.QtCore import Qt, QThread, Signal
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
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

import _app_paths as ap  # noqa: E402
import _telem_capture as tc  # noqa: E402
from workbench.comm_hub import FailureRecoveryReport, ModbusService  # noqa: E402
from workbench.experiments import BaseExperiment, ExperimentContext, MetricColumn, ParamSpec, discover_experiments  # noqa: E402
from workbench.live_engine import LiveTelemetryEngine  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import LINK_CMD, LINK_DATA, LINK_NONE, format_missing_links  # noqa: E402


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
    ) -> None:
        super().__init__()
        self._exp = exp
        self._params = params
        self._modbus = modbus
        self._telem = telem
        self._abort_evt = threading.Event()

    def request_abort(self) -> None:
        self._abort_evt.set()

    def run(self) -> None:
        tag_raw = str(self._params.get("tag", self._exp.default_tag) or self._exp.default_tag)
        safe_tag = re.sub(r"[^0-9A-Za-z._-]+", "_", tag_raw.strip()) or self._exp.default_tag
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_dir = ap.measurements_dir() / f"{stamp}_wb_{safe_tag}"
        out_dir.mkdir(parents=True, exist_ok=True)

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
                if self._exp.requires_motion:
                    self._modbus.emergency_stop()
                self._modbus.experiment_active = False

        meta = {
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "source": "pmsm_workbench_studio",
            "experiment_id": self._exp.exp_id,
            "experiment_name": self._exp.name,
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
    _sig_probe_done = Signal(int, str, bool, object, object)     # req_id, exp_id, silent, cur_params, snap
    _sig_prestart_done = Signal(int, str, object, object)        # req_id, exp_id, params, snap

    _BASE_COLS: tuple[tuple[str, str], ...] = (
        ("label", "运行标签"),
        ("status", "状态"),
        ("frames", "帧数"),
        ("effective_hz", "实测 Hz"),
        ("seq_drops", "seq丢帧"),
        ("bad_crc", "CRC错"),
    )

    def __init__(self, modbus: ModbusService, telem: LiveTelemetryEngine, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._telem = telem
        self._experiments: list[BaseExperiment] = []
        self._current_exp: BaseExperiment | None = None
        self._param_getters: dict[str, Any] = {}
        self._param_setters: dict[str, Any] = {}
        self._active_metric_cols: list[MetricColumn] = []
        self._runs: list[dict[str, Any]] = []
        self._last_out_dir = ""
        self._worker: _PluginRunWorker | None = None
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
        left.setMinimumWidth(230)
        left.setMaximumWidth(290)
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
        self.btn_stop.clicked.connect(self.abort_running)
        hlay.addWidget(self.btn_recommend)
        hlay.addWidget(self.btn_start)
        hlay.addWidget(self.btn_stop)
        rlay.addWidget(self._hdr_frame)

        self.lbl_sys_hint = QLabel("连接 CMD (Modbus) 后可自动读取板卡加减速度与运行参数，并推算本工况推荐采数时长。")
        self.lbl_sys_hint.setWordWrap(True)
        rlay.addWidget(self.lbl_sys_hint)

        # 主垂直分割：动态参数表单 / 统一指标表+日志
        vsplit = QSplitter(Qt.Orientation.Vertical)

        # 动态参数滚动容器
        self._form_scroll = QScrollArea()
        self._form_scroll.setWidgetResizable(True)
        self._form_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self._form_host = QWidget()
        self._form_layout = QVBoxLayout(self._form_host)
        self._form_layout.setContentsMargins(0, 0, 0, 0)
        self._form_layout.setSpacing(6)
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
        self.btn_inspect.clicked.connect(self._on_open_selected_npz)
        self.btn_open_dir = QPushButton("打开目录")
        self.btn_open_dir.setEnabled(False)
        self.btn_open_dir.clicked.connect(self._on_open_out_dir)
        pbar.addWidget(self.pb_run, 1)
        pbar.addWidget(self.lbl_run_status)
        pbar.addWidget(self.btn_inspect)
        pbar.addWidget(self.btn_open_dir)
        res_lay.addLayout(pbar)

        rsplit = QSplitter(Qt.Orientation.Vertical)
        self.tbl_res = QTableWidget(0, len(self._BASE_COLS))
        self.tbl_res.setAlternatingRowColors(True)
        self.tbl_res.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_res.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_res.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.tbl_res.cellDoubleClicked.connect(lambda _r, _c: self._on_open_selected_npz())
        rsplit.addWidget(self.tbl_res)

        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(1500)
        rsplit.addWidget(self.txt_log)
        rsplit.setSizes([210, 120])
        res_lay.addWidget(rsplit, 1)

        vsplit.addWidget(res_box)
        vsplit.setSizes([300, 340])
        rlay.addWidget(vsplit, 1)

        splitter.addWidget(right)
        splitter.setSizes([250, 1020])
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
            item = QListWidgetItem(f"[{exp.category}]\n{exp.name}")
            item.setData(Qt.ItemDataRole.UserRole, exp.exp_id)
            self.list_exps.addItem(item)
            if exp.exp_id == prev_id:
                sel_idx = i

        if self._experiments:
            self.list_exps.setCurrentRow(sel_idx)
        self.sig_plugins_changed.emit(len(self._experiments))
        if not initial:
            self.sig_status.emit(f"✓ 已重新扫描工况插件：发现 {len(self._experiments)} 个")

    def _on_select_experiment(self, row: int) -> None:
        if row < 0 or row >= len(self._experiments):
            return
        exp = self._experiments[row]
        self._current_exp = exp
        self.lbl_exp_title.setText(f"{exp.name}   [{exp.exp_id}]")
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
                w.deleteLater()

        groups: OrderedDict[str, list[ParamSpec]] = OrderedDict()
        for sp in exp.param_specs():
            groups.setdefault(sp.group, []).append(sp)

        for grp_name, specs in groups.items():
            box = QGroupBox(grp_name)
            grid = QGridLayout(box)
            grid.setContentsMargins(8, 8, 8, 8)
            grid.setSpacing(6)

            r = 0
            c = 0
            for sp in specs:
                if sp.kind == "multi_choice":
                    if c != 0:
                        r += 1
                        c = 0
                    grid.addWidget(QLabel(sp.label + ":"), r, 0)
                    row_w = QWidget()
                    rl = QHBoxLayout(row_w)
                    rl.setContentsMargins(0, 0, 0, 0)
                    rl.setSpacing(10)
                    chks: list[tuple[Any, QCheckBox]] = []
                    defaults = set(sp.default) if isinstance(sp.default, (list, tuple, set)) else set()
                    for val, lbl in sp.choices:
                        chk = QCheckBox(lbl)
                        chk.setChecked(val in defaults)
                        if sp.tooltip:
                            chk.setToolTip(sp.tooltip)
                        chks.append((val, chk))
                        rl.addWidget(chk)
                    rl.addStretch(1)
                    grid.addWidget(row_w, r, 1, 1, 5)
                    self._param_getters[sp.key] = lambda items=chks: [v for v, ck in items if ck.isChecked()]
                    self._param_setters[sp.key] = lambda vals, items=chks: [ck.setChecked(v in vals) for v, ck in items]
                    r += 1
                    c = 0
                    continue

                widget, getter, setter = self._create_param_widget(sp)
                if sp.tooltip:
                    widget.setToolTip(sp.tooltip)
                if sp.kind == "bool":
                    grid.addWidget(widget, r, c * 2, 1, 2)
                else:
                    grid.addWidget(QLabel(sp.label + ":"), r, c * 2)
                    grid.addWidget(widget, r, c * 2 + 1)
                self._param_getters[sp.key] = getter
                self._param_setters[sp.key] = setter
                c += 1
                if c >= 3:
                    c = 0
                    r += 1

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
        headers = [title for _, title in self._BASE_COLS] + [mc.title for mc in self._active_metric_cols]
        self.tbl_res.setColumnCount(len(headers))
        self.tbl_res.setHorizontalHeaderLabels(headers)
        self.tbl_res.setRowCount(0)
        self._runs.clear()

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
        """同步当前已连接板卡的能力快照与对象字典，前置置灰当前固件不支持的实验插件。"""
        self._caps = caps
        self._profile = profile
        self._refresh_support_gate()

    def _check_current_exp_support(self, params: dict[str, Any] | None = None) -> tuple[bool, str]:
        exp = self._current_exp
        if exp is None or self._caps is None or not bool(getattr(self._caps.links, "cmd_connected", False)):
            return True, ""
        try:
            return exp.check_support(self._caps, self._profile, params)
        except Exception:
            return True, ""

    def _refresh_support_gate(self) -> None:
        t = current_theme()
        for i in range(self.list_exps.count()):
            it = self.list_exps.item(i)
            if it is None or i >= len(self._experiments):
                continue
            exp_i = self._experiments[i]
            ok_i, reason_i = (
                exp_i.check_support(self._caps, self._profile, None)
                if (self._caps is not None and bool(getattr(self._caps.links, "cmd_connected", False)))
                else (True, "")
            )
            base_txt = f"[{exp_i.category}]\n{exp_i.name}"
            it.setText(base_txt if ok_i else f"{base_txt}  [当前固件不支持]")
            it.setToolTip("" if ok_i else f"当前连接固件不支持：{reason_i}")

        running = self.is_running() or self._prestart_pending
        has_cmd = bool(self._link_mask & LINK_CMD)
        has_both = (self._link_mask & (LINK_CMD | LINK_DATA)) == (LINK_CMD | LINK_DATA)
        sup_ok, sup_reason = self._check_current_exp_support()

        if has_cmd and (not sup_ok):
            self.btn_recommend.setEnabled(False)
            self.btn_recommend.setToolTip(f"当前固件不支持本工况：{sup_reason}")
            self.btn_start.setEnabled(False)
            self.btn_start.setToolTip(f"当前固件不支持本工况：{sup_reason}")
            self.lbl_sys_hint.setStyleSheet(
                f"background:{t.err_bg}; border:1px solid {t.err_border}; border-radius:4px; padding:5px 8px; "
                f"color:{t.err_fg}; font-weight:700; font-size:11.5px;"
            )
            self.lbl_sys_hint.setText(f"⚠ 当前连接固件不支持本实验工况：{sup_reason}")
            return

        self.lbl_sys_hint.setStyleSheet(
            f"background:{t.info_bg}; border:1px solid {t.info_border}; border-radius:4px; padding:5px 8px; "
            f"color:{t.text_accent}; font-family:Menlo,monospace; font-size:11px;"
        )
        self.btn_recommend.setEnabled(has_cmd and not running)
        self.btn_recommend.setToolTip(
            "读取板卡当前加减速度/限幅等参数，按本工况物理公式自动回填推荐采样与阶段时长"
            if has_cmd
            else format_missing_links(self._link_mask, LINK_CMD)
        )
        self.btn_start.setEnabled(has_both and not running)
        self.btn_start.setToolTip(
            "按当前配置启动自动化科研工况采集" if has_both else format_missing_links(self._link_mask, LINK_CMD | LINK_DATA)
        )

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
        return self._worker is not None and self._worker.isRunning()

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
        self.tbl_res.setRowCount(0)
        self.pb_run.setValue(0)
        self.btn_recommend.setEnabled(False)
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)
        self.list_exps.setEnabled(False)
        self.btn_reload.setEnabled(False)

        self._worker = _PluginRunWorker(exp, params, self._modbus, self._telem)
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
        metrics = row.get("metrics", {}) or {}
        vals = [
            str(row.get("label", "")),
            str(row.get("status", "")),
            str(row.get("frames", 0)),
            f"{row.get('effective_hz', 0):.0f}",
            str(row.get("seq_drops", 0)),
            str(row.get("bad_crc", 0)),
        ]
        for mc in self._active_metric_cols:
            vals.append(str(metrics.get(mc.key, "—")))
        for c, txt in enumerate(vals):
            self.tbl_res.setItem(r, c, QTableWidgetItem(txt))

    def _on_finished(self, out_dir: str, _runs: list[Any], fatal_err: str, recovery: Any = None) -> None:
        self._last_out_dir = out_dir
        self.btn_open_dir.setEnabled(bool(out_dir))
        self.btn_stop.setEnabled(False)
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
