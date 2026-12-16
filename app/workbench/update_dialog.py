#!/usr/bin/env python3
"""
PMSM Workbench — 软件关于、GitHub 快捷入口与在线 OTA 自动更新对话框 (L3 视图)
================================================================================
特性：
  - 品牌头部卡片：绘制电机图标 + 版本胶囊 + 许可证声明 + GitHub / Releases / 接入协议 / 问题反馈一键跳转；
  - 启动自动检查与弹窗提示：每次启动后台静默检测新版本，发现新版自动弹出展示更新说明，点击「立即更新」即可一键开始下载、SHA256 校验并交由主窗体安全停机后升级；
  - 后台 QThread 检查与流式下载，绝不阻塞主线程或串口通信；
  - 支持跳过当前版本、稍后提醒，以及可选自定义更新源 / GitHub 镜像加速前缀。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from pathlib import Path
import threading
import time
from typing import Any
import webbrowser

from PySide6.QtCore import QCoreApplication, QObject, Qt, Signal
from PySide6.QtGui import QPainter, QPainterPath, QPixmap
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QDialog,
    QFormLayout,
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

import _app_paths as ap
import _ota_updater as ota
from workbench.theme import (
    ThemeTokens,
    build_app_stylesheet,
    current_theme,
    detect_system_theme,
    set_current_theme,
)


def _load_rounded_icon_pixmap(size_px: int = 64, radius_px: int = 14) -> QPixmap | None:
    """加载并按 2x Retina 分辨率圆角裁剪应用图标。"""
    p = ap.app_icon_path()
    if p is None or not p.is_file():
        return None
    src = QPixmap(str(p))
    if src.isNull():
        return None
    dpr = 2
    phys = size_px * dpr
    scaled = src.scaled(
        phys,
        phys,
        Qt.AspectRatioMode.KeepAspectRatioByExpanding,
        Qt.TransformationMode.SmoothTransformation,
    )
    out = QPixmap(phys, phys)
    out.fill(Qt.GlobalColor.transparent)
    painter = QPainter(out)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
    painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
    path = QPainterPath()
    path.addRoundedRect(
        0.0,
        0.0,
        float(phys),
        float(phys),
        float(radius_px * dpr),
        float(radius_px * dpr),
    )
    painter.setClipPath(path)
    painter.drawPixmap(0, 0, scaled)
    painter.end()
    out.setDevicePixelRatio(float(dpr))
    return out


_ACTIVE_OTA_LOCK = threading.Lock()
_ACTIVE_OTA_WORKERS: set[QObject] = set()


class OtaCheckWorker(QObject):
    """后台检查更新工作器（基于守护线程，与弹窗生命周期彻底解耦，关闭弹窗绝不触发 QThread 强杀崩溃）。"""

    sig_checked = Signal(object)  # ota.UpdateCheckResult

    def __init__(
        self,
        *,
        manifest_url: str = "",
        mirror_prefix: str = "",
        timeout_s: float = 8.0,
        parent: Any = None,
    ) -> None:
        # 故意不绑定 QObject 父子生命周期，避免窗口关闭时提前销毁正在执行阻塞 HTTP 的工作器
        del parent
        super().__init__(None)
        self._manifest_url = manifest_url
        self._mirror_prefix = mirror_prefix
        self._timeout_s = timeout_s
        self._detached = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self.isRunning():
            return
        with _ACTIVE_OTA_LOCK:
            _ACTIVE_OTA_WORKERS.add(self)
        self._thread = threading.Thread(target=self._run, name="wb-ota-check", daemon=True)
        self._thread.start()

    def isRunning(self) -> bool:
        th = self._thread
        return th is not None and th.is_alive()

    def wait(self, timeout_ms: int = 1000) -> bool:
        th = self._thread
        if th is None or not th.is_alive():
            return True
        th.join(timeout=max(0.0, timeout_ms / 1000.0))
        return not th.is_alive()

    def detach(self) -> None:
        """与前端视图解耦，后续网络返回结果静默丢弃。"""
        self._detached.set()
        try:
            self.sig_checked.disconnect()
        except Exception:
            pass

    def _run(self) -> None:
        try:
            res = ota.check_for_updates(
                current_version=ap.APP_VERSION,
                manifest_url=self._manifest_url,
                mirror_prefix=self._mirror_prefix,
                timeout_s=self._timeout_s,
            )
            if not self._detached.is_set() and QCoreApplication.instance() is not None:
                try:
                    self.sig_checked.emit(res)
                except RuntimeError:
                    pass
        finally:
            with _ACTIVE_OTA_LOCK:
                _ACTIVE_OTA_WORKERS.discard(self)
            if QCoreApplication.instance() is not None:
                try:
                    self.deleteLater()
                except RuntimeError:
                    pass


class _OtaDownloadWorker(QObject):
    """后台流式下载 + SHA256 校验工作器（守护线程解耦，关闭弹窗安全取消不崩溃）。"""

    sig_progress = Signal(object, object, float)  # downloaded_bytes, total_bytes, speed_bps
    sig_finished = Signal(bool, str, str)  # ok, local_path_or_empty, error_msg

    def __init__(self, info: ota.UpdateInfo, *, mirror_prefix: str = "", parent: Any = None) -> None:
        del parent
        super().__init__(None)
        self._info = info
        self._mirror_prefix = mirror_prefix
        self._cancel_evt = threading.Event()
        self._detached = threading.Event()
        self._thread: threading.Thread | None = None
        self._t0 = 0.0
        self._last_emit_t = 0.0

    def start(self) -> None:
        if self.isRunning():
            return
        with _ACTIVE_OTA_LOCK:
            _ACTIVE_OTA_WORKERS.add(self)
        self._thread = threading.Thread(target=self._run, name="wb-ota-download", daemon=True)
        self._thread.start()

    def isRunning(self) -> bool:
        th = self._thread
        return th is not None and th.is_alive()

    def wait(self, timeout_ms: int = 1000) -> bool:
        th = self._thread
        if th is None or not th.is_alive():
            return True
        th.join(timeout=max(0.0, timeout_ms / 1000.0))
        return not th.is_alive()

    def cancel(self) -> None:
        self._cancel_evt.set()

    def detach(self) -> None:
        self._detached.set()
        self._cancel_evt.set()
        for sig in (self.sig_progress, self.sig_finished):
            try:
                sig.disconnect()
            except Exception:
                pass

    def _run(self) -> None:
        self._t0 = time.monotonic()
        self._last_emit_t = 0.0

        def _on_prog(done: int, total: int) -> None:
            if self._detached.is_set():
                return
            now = time.monotonic()
            if done < total and (now - self._last_emit_t) < 0.08:
                return
            self._last_emit_t = now
            dt = max(1e-3, now - self._t0)
            if QCoreApplication.instance() is not None:
                try:
                    self.sig_progress.emit(done, total, done / dt)
                except RuntimeError:
                    pass

        try:
            path = ota.download_and_verify(
                self._info,
                mirror_prefix=self._mirror_prefix,
                on_progress=_on_prog,
                cancel_evt=self._cancel_evt,
            )
            if not self._detached.is_set() and QCoreApplication.instance() is not None:
                try:
                    self.sig_finished.emit(True, str(path), "")
                except RuntimeError:
                    pass
        except Exception as exc:
            if not self._detached.is_set() and QCoreApplication.instance() is not None:
                try:
                    self.sig_finished.emit(False, "", str(exc))
                except RuntimeError:
                    pass
        finally:
            with _ACTIVE_OTA_LOCK:
                _ACTIVE_OTA_WORKERS.discard(self)
            if QCoreApplication.instance() is not None:
                try:
                    self.deleteLater()
                except RuntimeError:
                    pass


class UpdateDialog(QDialog):
    """关于与在线更新对话框（支持启动发现新版本自动弹窗 + 一键下载升级）。"""

    sig_install_requested = Signal(str, str)  # installer_path, kind
    sig_check_completed = Signal(object)      # ota.UpdateCheckResult

    def __init__(
        self,
        parent: Any = None,
        *,
        initial_result: ota.UpdateCheckResult | None = None,
        auto_prompt: bool = False,
    ) -> None:
        super().__init__(parent)
        self._auto_prompt = bool(auto_prompt)
        self.setWindowTitle(f"关于与更新 — {ap.APP_NAME}")
        self.setMinimumWidth(560)
        self._result: ota.UpdateCheckResult | None = initial_result
        self._downloaded_path: Path | None = None
        self._check_worker: OtaCheckWorker | None = None
        self._dl_worker: _OtaDownloadWorker | None = None
        self._cfg_expanded = not self._auto_prompt
        self._status_tone: str = "accent"

        # 独立预览/无父窗体场景下自动同步当前操作系统浅色/深色主题
        app_inst = QApplication.instance()
        if parent is None and isinstance(app_inst, QApplication):
            t = set_current_theme(detect_system_theme(app_inst))
            if not app_inst.styleSheet():
                app_inst.setStyleSheet(build_app_stylesheet(t))

        self._build_ui()
        self.apply_theme(current_theme())
        self._load_prefs_to_ui()
        self._set_cfg_expanded(self._cfg_expanded)

        if initial_result is not None:
            self._apply_check_result(initial_result)
        else:
            self.start_check()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(10)

        # --- 1. 顶部品牌与快捷入口卡片 (借鉴 Status Trio 卡片式关于布局) ---
        self._brand_card = QFrame()
        b_outer = QVBoxLayout(self._brand_card)
        b_outer.setContentsMargins(16, 14, 16, 12)
        b_outer.setSpacing(10)

        top_row = QHBoxLayout()
        top_row.setSpacing(14)

        self._lbl_icon = QLabel()
        self._lbl_icon.setFixedSize(64, 64)
        self._lbl_icon.setAlignment(Qt.AlignmentFlag.AlignCenter)
        pm = _load_rounded_icon_pixmap(64, 14)
        if pm is not None:
            self._lbl_icon.setPixmap(pm)
        else:
            self._lbl_icon.setText("PMSM")
        top_row.addWidget(self._lbl_icon, 0, Qt.AlignmentFlag.AlignTop)

        info_col = QVBoxLayout()
        info_col.setSpacing(4)

        title_row = QHBoxLayout()
        title_row.setSpacing(8)
        self._lbl_app_name = QLabel(ap.APP_NAME)
        self._lbl_ver_pill = QLabel(f"v{ap.APP_VERSION}")
        self._lbl_ver_pill.setAlignment(Qt.AlignmentFlag.AlignCenter)
        title_row.addWidget(self._lbl_app_name)
        title_row.addWidget(self._lbl_ver_pill)
        title_row.addStretch(1)
        info_col.addLayout(title_row)

        self._lbl_tagline = QLabel(
            "跨平台永磁同步电机实时示波、动态对象字典配置、台架标定与自动化实验桌面软件。"
        )
        self._lbl_tagline.setWordWrap(True)
        info_col.addWidget(self._lbl_tagline)

        self._lbl_copyright = QLabel(f"© 2026 {ap.APP_AUTHOR}  ·  {ap.APP_LICENSE} License")
        info_col.addWidget(self._lbl_copyright)

        top_row.addLayout(info_col, 1)
        b_outer.addLayout(top_row)

        self._brand_sep = QFrame()
        self._brand_sep.setFixedHeight(1)
        b_outer.addWidget(self._brand_sep)

        links_row = QHBoxLayout()
        links_row.setSpacing(8)
        self._link_buttons: list[QPushButton] = []
        for text, url, tip in (
            ("★ 在 GitHub 上标星", ap.GITHUB_REPO_URL, f"打开仓库主页 ({ap.GITHUB_REPO_URL})"),
            ("Releases", ap.RELEASES_PAGE_URL, "打开 GitHub Releases 下载与历史版本页"),
            ("固件接入协议", ap.PROTOCOL_DOC_URL, "查看开放协议规范与第三方 MCU 接入文档"),
            ("问题反馈", ap.ISSUES_PAGE_URL, "提交 Bug 报告或功能建议 (GitHub Issues)"),
        ):
            btn = QPushButton(text)
            btn.setCursor(Qt.CursorShape.PointingHandCursor)
            btn.setToolTip(tip)
            btn.clicked.connect(lambda _checked=False, u=url: webbrowser.open(u))
            self._link_buttons.append(btn)
            links_row.addWidget(btn)
        links_row.addStretch(1)
        b_outer.addLayout(links_row)

        root.addWidget(self._brand_card)

        # --- 2. 更新状态卡片 ---
        self._status_card = QFrame()
        slay = QVBoxLayout(self._status_card)
        slay.setContentsMargins(12, 10, 12, 10)
        slay.setSpacing(4)

        self.lbl_status = QLabel("正在连接更新源检查新版本...")
        self.lbl_status.setWordWrap(True)
        self.lbl_meta = QLabel("")
        self.lbl_meta.setWordWrap(True)
        slay.addWidget(self.lbl_status)
        slay.addWidget(self.lbl_meta)
        root.addWidget(self._status_card)

        if not ap.is_frozen():
            self._lbl_dev_note = QLabel(
                "源码开发态提示：更新后可直接 git pull 同步源码；此处仍支持完整测试新版检查、下载与 SHA256 校验。"
            )
            self._lbl_dev_note.setWordWrap(True)
            root.addWidget(self._lbl_dev_note)
        else:
            self._lbl_dev_note = None

        # --- 3. 新版本更新日志（发现新版时展开展示） ---
        self.lbl_notes_hdr = QLabel("新版本更新内容:")
        self.lbl_notes_hdr.setVisible(False)
        root.addWidget(self.lbl_notes_hdr)

        self.txt_notes = QPlainTextEdit()
        self.txt_notes.setReadOnly(True)
        self.txt_notes.setMinimumHeight(110)
        self.txt_notes.setMaximumHeight(190)
        self.txt_notes.setVisible(False)
        root.addWidget(self.txt_notes)

        # --- 4. 下载进度与校验状态 ---
        self.pb_dl = QProgressBar()
        self.pb_dl.setRange(0, 100)
        self.pb_dl.setValue(0)
        self.pb_dl.setVisible(False)
        root.addWidget(self.pb_dl)

        self.lbl_dl_info = QLabel("")
        self.lbl_dl_info.setWordWrap(True)
        self.lbl_dl_info.setVisible(False)
        root.addWidget(self.lbl_dl_info)

        # --- 5. 可折叠更新源与自动检查偏好设置 ---
        self.btn_toggle_cfg = QPushButton("▾ 更新源与自动检查设置")
        self.btn_toggle_cfg.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_toggle_cfg.clicked.connect(lambda: self._set_cfg_expanded(not self._cfg_expanded))
        cfg_hdr = QHBoxLayout()
        cfg_hdr.setContentsMargins(0, 2, 0, 0)
        cfg_hdr.addWidget(self.btn_toggle_cfg)
        cfg_hdr.addStretch(1)
        root.addLayout(cfg_hdr)

        self._cfg_box = QWidget()
        flay = QFormLayout(self._cfg_box)
        flay.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.ExpandingFieldsGrow)
        flay.setLabelAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        flay.setContentsMargins(10, 6, 10, 6)
        flay.setSpacing(6)

        self.chk_auto = QCheckBox("每次打开软件时自动检查更新并弹出新版提示")
        self.chk_auto.toggled.connect(self._save_prefs_from_ui)
        flay.addRow("", self.chk_auto)

        self.ed_mirror = QLineEdit()
        self.ed_mirror.setPlaceholderText("可选：GitHub 镜像加速前缀（留空直连 GitHub，如 https://gh-proxy.com/）")
        self.ed_mirror.editingFinished.connect(self._save_prefs_from_ui)
        flay.addRow("镜像前缀:", self.ed_mirror)

        self.ed_manifest = QLineEdit()
        self.ed_manifest.setPlaceholderText(f"默认：{ap.DEFAULT_OTA_MANIFEST_URL}")
        self.ed_manifest.editingFinished.connect(self._save_prefs_from_ui)
        flay.addRow("自定义清单:", self.ed_manifest)
        root.addWidget(self._cfg_box)

        # --- 6. 底部操作按钮行 ---
        brow = QHBoxLayout()
        brow.setSpacing(8)
        self.btn_check = QPushButton("检查更新")
        self.btn_check.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_check.clicked.connect(self.start_check)

        self.btn_skip = QPushButton("跳过此版本")
        self.btn_skip.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_skip.setVisible(False)
        self.btn_skip.clicked.connect(self._on_skip_version)

        self.btn_cancel_dl = QPushButton("取消下载")
        self.btn_cancel_dl.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_cancel_dl.setVisible(False)
        self.btn_cancel_dl.clicked.connect(self._on_cancel_download)

        self.btn_action = QPushButton("立即更新")
        self.btn_action.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_action.setVisible(False)
        self.btn_action.clicked.connect(self._on_primary_action)

        self.btn_close = QPushButton("稍后提醒" if self._auto_prompt else "关闭")
        self.btn_close.setCursor(Qt.CursorShape.PointingHandCursor)
        self.btn_close.clicked.connect(self.reject)

        brow.addWidget(self.btn_check)
        brow.addWidget(self.btn_skip)
        brow.addStretch(1)
        brow.addWidget(self.btn_cancel_dl)
        brow.addWidget(self.btn_action)
        brow.addWidget(self.btn_close)
        root.addLayout(brow)

    def _set_cfg_expanded(self, expanded: bool) -> None:
        self._cfg_expanded = bool(expanded)
        self._cfg_box.setVisible(self._cfg_expanded)
        arrow = "▾" if self._cfg_expanded else "▸"
        self.btn_toggle_cfg.setText(f"{arrow} 更新源与自动检查设置")
        self.adjustSize()

    def _apply_status_tone_style(self, t: ThemeTokens) -> None:
        color_map = {
            "ok": t.ok_fg,
            "warn": t.warn_fg,
            "err": t.err_fg,
            "accent": t.text_accent,
        }
        fg = color_map.get(self._status_tone, t.text_accent)
        wt = "700" if self._status_tone == "ok" else "600"
        sz = "13px" if self._status_tone == "ok" else "12.5px"
        self.lbl_status.setStyleSheet(
            f"font-size:{sz}; font-weight:{wt}; color:{fg}; border:none; background:transparent;"
        )

    def apply_theme(self, t: ThemeTokens) -> None:
        self._brand_card.setStyleSheet(
            f"QFrame {{ background:{t.bg_surface}; border:1px solid {t.border}; border-radius:10px; }}"
        )
        self._lbl_icon.setStyleSheet("border:none; background:transparent;")
        self._lbl_app_name.setStyleSheet(
            f"font-size:18px; font-weight:700; color:{t.text_title}; border:none; background:transparent;"
        )
        self._lbl_ver_pill.setStyleSheet(
            f"background:{t.pill_neutral_bg}; color:{t.pill_neutral_fg}; "
            f"border:1px solid {t.pill_neutral_border}; border-radius:9px; "
            f"padding:2px 9px; font-size:11px; font-weight:600; font-family:Menlo,Consolas,monospace;"
        )
        self._lbl_tagline.setStyleSheet(
            f"font-size:12px; color:{t.text_secondary}; border:none; background:transparent;"
        )
        self._lbl_copyright.setStyleSheet(
            f"font-size:11px; color:{t.text_muted}; border:none; background:transparent;"
        )
        self._brand_sep.setStyleSheet(f"background:{t.border}; border:none;")

        pill_qss = (
            f"QPushButton {{ background:{t.bg_elevated}; color:{t.text_primary}; "
            f"border:1px solid {t.border}; border-radius:6px; padding:4px 10px; font-size:11.5px; }}"
            f"QPushButton:hover {{ background:{t.bg_hover}; border-color:{t.border_strong}; }}"
            f"QPushButton:pressed {{ background:{t.bg_pressed}; }}"
        )
        for btn in self._link_buttons:
            btn.setStyleSheet(pill_qss)

        self._status_card.setStyleSheet(
            f"QFrame {{ background:{t.bg_card}; border:1px solid {t.border}; border-radius:8px; }}"
        )
        self._apply_status_tone_style(t)
        self.lbl_meta.setStyleSheet(
            f"font-size:11px; color:{t.text_muted}; font-family:Menlo,Consolas,monospace; "
            f"border:none; background:transparent;"
        )
        if self._lbl_dev_note is not None:
            self._lbl_dev_note.setStyleSheet(
                f"background:{t.info_bg}; border:1px solid {t.info_border}; border-radius:6px; "
                f"padding:6px 10px; color:{t.text_accent}; font-size:11px;"
            )
        self.lbl_notes_hdr.setStyleSheet(f"font-size:12px; font-weight:600; color:{t.text_primary};")
        self.lbl_dl_info.setStyleSheet(
            f"font-size:11px; color:{t.text_muted}; font-family:Menlo,Consolas,monospace;"
        )
        self.btn_toggle_cfg.setStyleSheet(
            f"QPushButton {{ background:transparent; border:none; color:{t.text_muted}; "
            f"font-size:11.5px; font-weight:600; padding:2px 0; text-align:left; }}"
            f"QPushButton:hover {{ color:{t.text_primary}; }}"
        )
        self.btn_action.setStyleSheet(
            f"QPushButton {{ background-color:{t.btn_primary_bg}; color:{t.btn_primary_fg}; "
            f"font-weight:700; padding:6px 16px; border-radius:6px; border:none; }}"
            f"QPushButton:hover {{ background-color:{t.btn_primary_hover}; }}"
            f"QPushButton:disabled {{ background-color:{t.disabled_bg}; color:{t.disabled_fg}; }}"
        )

    def _load_prefs_to_ui(self) -> None:
        prefs = ap.load_ota_prefs()
        self.chk_auto.blockSignals(True)
        self.chk_auto.setChecked(bool(prefs["auto_check"]))
        self.chk_auto.blockSignals(False)
        self.ed_mirror.setText(str(prefs["mirror_prefix"]))
        self.ed_manifest.setText(str(prefs["manifest_url"]))

    def _save_prefs_from_ui(self) -> None:
        ap.save_ota_prefs(
            auto_check=self.chk_auto.isChecked(),
            manifest_url=self.ed_manifest.text().strip(),
            mirror_prefix=self.ed_mirror.text().strip(),
        )

    def start_check(self) -> None:
        if self._check_worker is not None and self._check_worker.isRunning():
            return
        if self._dl_worker is not None and self._dl_worker.isRunning():
            return
        self._save_prefs_from_ui()
        self._downloaded_path = None
        self.btn_check.setEnabled(False)
        self.btn_action.setVisible(False)
        self.btn_skip.setVisible(False)
        self.pb_dl.setVisible(False)
        self.lbl_dl_info.setVisible(False)
        self.lbl_notes_hdr.setVisible(False)
        self.txt_notes.setVisible(False)
        self._status_tone = "accent"
        self._apply_status_tone_style(current_theme())
        self.lbl_status.setText("正在连接更新源检查新版本...")
        self.lbl_meta.setText("")

        w = OtaCheckWorker(
            manifest_url=self.ed_manifest.text().strip(),
            mirror_prefix=self.ed_mirror.text().strip(),
            timeout_s=10.0,
            parent=self,
        )
        w.sig_checked.connect(self._on_check_done)
        self._check_worker = w
        w.start()

    def _on_check_done(self, res: ota.UpdateCheckResult) -> None:
        self.btn_check.setEnabled(True)
        self._apply_check_result(res)
        self.sig_check_completed.emit(res)

    def _apply_check_result(self, res: ota.UpdateCheckResult) -> None:
        self._result = res
        self._downloaded_path = None
        t = current_theme()

        if res.status == "update_available" and res.info is not None:
            info = res.info
            sz_mb = info.artifact.size_bytes / (1024 * 1024) if info.artifact.size_bytes > 0 else 0.0
            self.setWindowTitle(f"发现新版本 v{info.latest_version} — {ap.APP_NAME}")
            self._status_tone = "ok"
            self._apply_status_tone_style(t)
            self.lbl_status.setText(f"发现新版本 v{info.latest_version}（当前 v{info.current_version}）")
            self.lbl_meta.setText(
                f"安装包: {info.artifact.artifact} ({sz_mb:.1f} MB)  |  平台: {info.platform_key}\n"
                f"SHA256: {info.artifact.sha256[:16]}...{info.artifact.sha256[-8:]}"
                + (f"  |  发布于: {info.published_at}" if info.published_at else "")
            )
            self.txt_notes.setPlainText(
                info.notes or f"PMSM Workbench v{info.latest_version} 已发布，详见 GitHub Releases 页面。"
            )
            self.lbl_notes_hdr.setVisible(True)
            self.txt_notes.setVisible(True)
            self.btn_action.setText("立即更新")
            self.btn_action.setEnabled(True)
            self.btn_action.setVisible(True)
            self.btn_action.setDefault(True)
            self.btn_skip.setVisible(True)
            self.btn_close.setText("稍后提醒")
        elif res.status == "up_to_date":
            self.setWindowTitle(f"关于与更新 — {ap.APP_NAME}")
            self._status_tone = "ok"
            self._apply_status_tone_style(t)
            self.lbl_status.setText("当前已是最新版本")
            self.lbl_meta.setText(f"平台标识: {ota.current_platform_key()}")
            self.lbl_notes_hdr.setVisible(False)
            self.txt_notes.setVisible(False)
            self.btn_action.setVisible(False)
            self.btn_skip.setVisible(False)
            self.btn_close.setText("关闭")
        elif res.status == "no_platform_artifact":
            self.setWindowTitle(f"关于与更新 — {ap.APP_NAME}")
            self._status_tone = "warn"
            self._apply_status_tone_style(t)
            self.lbl_status.setText(f"发现新版本 v{res.latest_version}，但未匹配到本机平台安装包。")
            self.lbl_meta.setText(res.error)
            self.lbl_notes_hdr.setVisible(False)
            self.txt_notes.setVisible(False)
            self.btn_action.setVisible(False)
            self.btn_skip.setVisible(False)
            self.btn_close.setText("关闭")
        else:
            self.setWindowTitle(f"关于与更新 — {ap.APP_NAME}")
            self._status_tone = "err"
            self._apply_status_tone_style(t)
            self.lbl_status.setText(f"检查更新失败：{res.error}")
            self.lbl_meta.setText(
                "若因 GitHub 访问受限，可在下方填写镜像加速前缀，或点击上方「Releases」按钮手动下载。"
            )
            self.lbl_notes_hdr.setVisible(False)
            self.txt_notes.setVisible(False)
            self.btn_action.setVisible(False)
            self.btn_skip.setVisible(False)
            self.btn_close.setText("关闭")
            self._set_cfg_expanded(True)

        self.adjustSize()

    def _trigger_install_handoff(self) -> None:
        if self._result is None or self._result.info is None:
            return
        if self._downloaded_path is None or not self._downloaded_path.is_file():
            return
        info = self._result.info
        if not ap.is_frozen():
            ans = QMessageBox.question(
                self,
                "源码开发态提示",
                f"安装包已下载并通过 SHA256 校验：\n{self._downloaded_path}\n\n"
                "当前进程运行在源码开发态，仍要打开该安装包吗？",
                QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            )
            if ans != QMessageBox.StandardButton.Yes:
                return
        self.sig_install_requested.emit(str(self._downloaded_path), info.artifact.kind)
        self.accept()

    def _on_primary_action(self) -> None:
        if self._result is None or self._result.info is None:
            return
        info = self._result.info

        # 若已下载校验完成（如源码开发态二次点击），直接执行安装交接
        if self._downloaded_path is not None and self._downloaded_path.is_file():
            self._trigger_install_handoff()
            return

        # 启动后台流式下载 + 强制 SHA256 完整性校验
        self._save_prefs_from_ui()
        self.btn_action.setEnabled(False)
        self.btn_action.setText("正在下载...")
        self.btn_check.setEnabled(False)
        self.btn_skip.setEnabled(False)
        self.btn_cancel_dl.setVisible(True)
        self.pb_dl.setVisible(True)
        self.pb_dl.setRange(0, 100)
        self.pb_dl.setValue(0)
        self.lbl_dl_info.setVisible(True)
        self.lbl_dl_info.setText("正在连接下载服务器...")
        self.adjustSize()

        dl = _OtaDownloadWorker(info, mirror_prefix=self.ed_mirror.text().strip(), parent=self)
        dl.sig_progress.connect(self._on_download_progress)
        dl.sig_finished.connect(self._on_download_finished)
        self._dl_worker = dl
        dl.start()

    def _on_download_progress(self, done: int, total: int, speed_bps: float) -> None:
        done_mb = done / (1024 * 1024)
        spd_mb = speed_bps / (1024 * 1024)
        if total > 0:
            pct = int(min(100, round(done * 100.0 / total)))
            self.pb_dl.setRange(0, 100)
            self.pb_dl.setValue(pct)
            tot_mb = total / (1024 * 1024)
            self.lbl_dl_info.setText(f"已下载 {done_mb:.1f} / {tot_mb:.1f} MB ({pct}%) · {spd_mb:.2f} MB/s")
        else:
            self.pb_dl.setRange(0, 0)
            self.lbl_dl_info.setText(f"已下载 {done_mb:.1f} MB · {spd_mb:.2f} MB/s")

    def _on_cancel_download(self) -> None:
        if self._dl_worker is not None and self._dl_worker.isRunning():
            self._dl_worker.cancel()
            self.lbl_dl_info.setText("正在取消下载...")

    def _on_download_finished(self, ok: bool, local_path: str, error_msg: str) -> None:
        self.btn_check.setEnabled(True)
        self.btn_skip.setEnabled(True)
        self.btn_cancel_dl.setVisible(False)
        if ok and local_path:
            self._downloaded_path = Path(local_path)
            self.pb_dl.setRange(0, 100)
            self.pb_dl.setValue(100)
            self.lbl_dl_info.setText(f"✓ 下载完成并通过 SHA256 完整性校验：{self._downloaded_path.name}")
            # 正式安装版：点击「立即更新」后下载校验通过即一键自动衔接安全停机、静默替换并重启新版
            if ap.is_frozen():
                self.lbl_dl_info.setText("✓ 校验通过，正在静默替换并自动重启至新版本...")
                self._trigger_install_handoff()
                return
            # 源码开发态：停留在确认按钮，防止开发测试时误关进程
            self.btn_action.setText("打开安装包")
            self.btn_action.setEnabled(True)
        else:
            self._downloaded_path = None
            self.pb_dl.setVisible(False)
            self.lbl_dl_info.setText(f"✖ {error_msg}")
            self.btn_action.setText("重试更新")
            self.btn_action.setEnabled(True)

    def _on_skip_version(self) -> None:
        if self._result and self._result.info:
            ap.save_ota_prefs(skipped_version=self._result.info.latest_version)
            self.reject()

    def _detach_workers(self) -> None:
        if self._check_worker is not None:
            self._check_worker.detach()
            self._check_worker = None
        if self._dl_worker is not None:
            self._dl_worker.detach()
            self._dl_worker = None

    def accept(self) -> None:
        self._detach_workers()
        super().accept()

    def reject(self) -> None:
        self._detach_workers()
        super().reject()

    def closeEvent(self, event: Any) -> None:
        self._detach_workers()
        super().closeEvent(event)
