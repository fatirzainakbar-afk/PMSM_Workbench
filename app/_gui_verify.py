#!/usr/bin/env python3
"""
PMSM Workbench — 无头桌面 UI 功能地图实证验收套件 (L3, QT_QPA_PLATFORM=offscreen)
================================================================================
在不依赖任何物理电机板卡、不弹出系统桌面窗口、且物理隔离本机真实 USB/SWD 端口的前提下，
直接实例化真实 `MainWindow` 与 POSIX PTY `VirtualPMSMBoard`（minimal / release / full），
按用户功能地图自动点击按钮、切换页签、校验 `SessionCapabilities` 显隐投影、
高速 32 B 遥测收帧与页外休眠唤醒、`DeviceBound*` 拒写回滚及带电旋转 5 步安全关窗护栏。

用法:
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py gui-verify
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py gui-verify --screenshot-dir /tmp/wb_verify
"""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import os
from pathlib import Path
import sys
import tempfile
import time
from typing import Any, Callable, Iterator

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

_APP_DIR = str(Path(__file__).resolve().parent)
if _APP_DIR not in sys.path:
    sys.path.insert(0, _APP_DIR)

import numpy as np  # noqa: E402
from PySide6.QtWidgets import QApplication, QMessageBox, QWidget  # noqa: E402
import serial.tools.list_ports  # noqa: E402

import _app_paths as ap  # noqa: E402
import _bench_comm as bc  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _sim_board as sb  # noqa: E402
import _transport as tr  # noqa: E402
from workbench.main_window import MainWindow  # noqa: E402
from workbench.theme import build_app_stylesheet, detect_system_theme, set_current_theme  # noqa: E402
from workbench.ui_utils import DeviceBoundCombo  # noqa: E402


@dataclass
class GuiStepResult:
    step_id: str
    title: str
    ok: bool
    detail: str
    elapsed_s: float


def _pump_until(
    app: QApplication,
    predicate: Callable[[], bool],
    *,
    timeout_s: float = 5.0,
    step_s: float = 0.02,
) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        app.processEvents()
        if predicate():
            app.processEvents()
            return True
        time.sleep(step_s)
    app.processEvents()
    return bool(predicate())


def _pump_for(app: QApplication, duration_s: float, *, step_s: float = 0.02) -> None:
    deadline = time.monotonic() + max(0.0, duration_s)
    while time.monotonic() < deadline:
        app.processEvents()
        time.sleep(step_s)
    app.processEvents()


def _eff_visible(root: QWidget, target: QWidget) -> bool:
    """在无头 offscreen 顶层窗体下等效判断子部件相对主窗体的可见态。"""
    return bool(target.isVisibleTo(root))


def _activate_combo_data(combo: DeviceBoundCombo, target_data: Any) -> int:
    idx = combo.find_data_index(target_data)
    if idx < 0:
        avail = [combo.itemData(i) for i in range(combo.count())]
        raise AssertionError(f"Combo `{combo.objectName() or combo}` 未找到目标数据项: {target_data!r} (可选: {avail!r})")
    combo.setCurrentIndex(idx)
    combo.activated.emit(idx)
    return idx


@contextmanager
def _isolated_virtual_hardware(captured_dialogs: list[tuple[str, str, str]]) -> Iterator[None]:
    """屏蔽本机真实物理串口、SWD RTT 探针与阻塞式模态 QMessageBox，确保 100% 纯虚拟安全验收。"""
    orig_comports = serial.tools.list_ports.comports
    rtt_mgr = tr.get_rtt_manager()
    orig_rtt_discover = rtt_mgr.ensure_discover_endpoints
    orig_virt_env = os.environ.get("PMSM_VIRTUAL_PORTS")

    orig_warn = QMessageBox.warning
    orig_crit = QMessageBox.critical
    orig_info = QMessageBox.information

    def _mk_box_recorder(kind: str) -> Callable[..., QMessageBox.StandardButton]:
        def _record(_parent: Any, title: str, text: str, *_rest: Any) -> QMessageBox.StandardButton:
            captured_dialogs.append((kind, str(title), str(text)))
            return QMessageBox.StandardButton.Ok

        return _record

    serial.tools.list_ports.comports = lambda *a, **k: []  # type: ignore[assignment]
    rtt_mgr.ensure_discover_endpoints = lambda *a, **k: ([], "")  # type: ignore[method-assign]
    QMessageBox.warning = _mk_box_recorder("warning")  # type: ignore[assignment]
    QMessageBox.critical = _mk_box_recorder("critical")  # type: ignore[assignment]
    QMessageBox.information = _mk_box_recorder("info")  # type: ignore[assignment]
    try:
        yield
    finally:
        serial.tools.list_ports.comports = orig_comports  # type: ignore[assignment]
        rtt_mgr.ensure_discover_endpoints = orig_rtt_discover  # type: ignore[method-assign]
        QMessageBox.warning = orig_warn  # type: ignore[assignment]
        QMessageBox.critical = orig_crit  # type: ignore[assignment]
        QMessageBox.information = orig_info  # type: ignore[assignment]
        if orig_virt_env is None:
            os.environ.pop("PMSM_VIRTUAL_PORTS", None)
        else:
            os.environ["PMSM_VIRTUAL_PORTS"] = orig_virt_env


def _save_shot(win: MainWindow, shot_dir: Path | None, name: str) -> None:
    if shot_dir is None:
        return
    shot_dir.mkdir(parents=True, exist_ok=True)
    pix = win.grab()
    pix.save(str(shot_dir / name), "PNG")


def run_gui_verification(*, screenshot_dir: str | Path | None = None) -> tuple[bool, list[GuiStepResult]]:
    if os.name == "nt":
        return False, [
            GuiStepResult(
                "SKIP_WIN32",
                "POSIX PTY 虚拟板卡检查",
                False,
                "VirtualPMSMBoard 依赖 POSIX pty.openpty()，仅支持 macOS / Linux。",
                0.0,
            )
        ]

    shot_dir = Path(screenshot_dir).resolve() if screenshot_dir else None
    app_inst = QApplication.instance()
    app = app_inst if isinstance(app_inst, QApplication) else QApplication(["pmsm_workbench_verify"])
    app.setApplicationName(ap.APP_NAME)
    app.setApplicationVersion(ap.APP_VERSION)
    t = set_current_theme(detect_system_theme(app))
    app.setStyleSheet(build_app_stylesheet(t))

    captured_dialogs: list[tuple[str, str, str]] = []
    results: list[GuiStepResult] = []

    with _isolated_virtual_hardware(captured_dialogs), tempfile.TemporaryDirectory(prefix="pmsm_gui_verify_") as tmp:
        os.environ.pop("PMSM_VIRTUAL_PORTS", None)
        tmp_path = Path(tmp)
        win = MainWindow()
        win.show()
        _pump_for(app, 0.08)

        idx_mon = win.tabs.indexOf(win.monitor_tab)
        idx_od = win.tabs.indexOf(win.od_tab)
        idx_stu = win.tabs.indexOf(win.studio_tab)
        idx_ben = win.tabs.indexOf(win.bench_tab)
        idx_gen = win.tabs.indexOf(win.generic_tab)

        def _run_step(step_id: str, title: str, fn: Callable[[], str]) -> bool:
            t0 = time.monotonic()
            try:
                detail = fn()
                results.append(GuiStepResult(step_id, title, True, detail, time.monotonic() - t0))
                return True
            except Exception as exc:
                results.append(
                    GuiStepResult(step_id, title, False, f"{type(exc).__name__}: {exc}", time.monotonic() - t0)
                )
                return False

        try:
            # -----------------------------------------------------------------
            # F1. 离线冷启动与门控显隐基线
            # -----------------------------------------------------------------
            def _step_f1() -> str:
                assert win.tabs.isTabVisible(idx_mon) is True, "离线态「实时监控」页应可见"
                assert win.tabs.isTabVisible(idx_gen) is True, "离线态「串口终端」页应常驻可见"
                assert win.tabs.isTabVisible(idx_od) is False, "离线态「参数配置」页应隐藏"
                assert win.tabs.isTabVisible(idx_stu) is False, "离线态「自动化实验」页应隐藏"
                assert win.tabs.isTabVisible(idx_ben) is False, "离线态「标定与验收」页应隐藏"
                assert _eff_visible(win, win._welcome_card) is True, "离线态应展示居中欢迎引导卡"
                assert _eff_visible(win, win.monitor_hsplit) is False, "离线态主监控分栏应隐藏"
                assert _eff_visible(win, win.btn_conn_all) is True, "未连态应显示「自动连接」按钮"
                assert _eff_visible(win, win.btn_disc_all) is False, "未连态应隐藏「全部断开」按钮"
                _save_shot(win, shot_dir, "01_offline_welcome.png")
                return "仅常驻「实时监控/串口终端」双页，欢迎引导卡与「自动连接」显隐正确"

            if not _run_step("F1_OFFLINE_BOOT", "离线冷启动页签与引导卡门控", _step_f1):
                return False, results

            # -----------------------------------------------------------------
            # F2. 免硬件 .npz 离线波形复盘、双光标/FFT 与返回实时隐回
            # -----------------------------------------------------------------
            def _step_f2() -> str:
                npz_file = tmp_path / "verify_step.npz"
                t_arr = np.linspace(0.0, 0.5, 1024, dtype=np.float64)
                spd_ref = np.where(t_arr >= 0.05, 0.4, 0.0)
                spd_obs = 0.4 * (1.0 - np.exp(-np.maximum(0.0, t_arr - 0.05) / 0.04)) + 0.015 * np.sin(
                    2.0 * np.pi * 50.0 * t_arr
                )
                iq_fbk = 0.2 * np.exp(-np.maximum(0.0, t_arr - 0.05) / 0.05)
                np.savez_compressed(
                    npz_file,
                    t_foc_s=t_arr,
                    spd_ref_PU=spd_ref,
                    spd_obs_PU=spd_obs,
                    iq_fbk_PU=iq_fbk,
                )

                win._on_open_npz_in_cockpit(str(npz_file))
                _pump_for(app, 0.06)
                assert win.scope_tab.is_offline_mode() is True, "载入 .npz 后应进入离线复盘态"
                assert _eff_visible(win, win.scope_tab) is True, "离线复盘态示波器面板应展开"
                assert win.btn_tog_scope.text() == "波形复盘", f"切换按钮文案异常: {win.btn_tog_scope.text()}"
                assert _eff_visible(win, win.scope_tab.btn_return_live) is True, "应显示「返回实时」按钮"
                assert win.scope_tab.chk_cursors.isEnabled() is True, "离线复盘态双光标应解锁可用"

                win.scope_tab.chk_cursors.click()
                win.scope_tab.chk_fft.click()
                _pump_for(app, 0.10)
                assert _eff_visible(win, win.scope_tab.fft_panel) is True, "勾选 FFT 后频谱副图应展开"
                peak_txt = win.scope_tab.lbl_fft_peak.text()
                assert "主峰:" in peak_txt, f"FFT 未计算出有效主峰: {peak_txt}"
                _save_shot(win, shot_dir, "02_offline_npz_replay_fft.png")

                win.scope_tab.btn_return_live.click()
                _pump_for(app, 0.06)
                assert win.scope_tab.is_offline_mode() is False, "点击「返回实时」后应退出复盘态"
                assert _eff_visible(win, win.scope_tab) is False, "无 DATA 连接退出复盘后示波器应自动隐回"
                assert _eff_visible(win, win._welcome_card) is True, "退出复盘无连接时应恢复欢迎引导卡"
                return f"1024 点 .npz 复盘、双光标与 FFT ({peak_txt}) 正常，退出后自动隐回"

            if not _run_step("F2_OFFLINE_NPZ_REPLAY", "免硬件 .npz 波形复盘、FFT 与退出隐回", _step_f2):
                return False, results

            # -----------------------------------------------------------------
            # F3. minimal 极简纯 RAM 固件画像能力裁剪投影
            # -----------------------------------------------------------------
            def _step_f3() -> str:
                board = sb.VirtualPMSMBoard(sb.build_profile_spec("minimal"))
                board.start()
                try:
                    os.environ["PMSM_VIRTUAL_PORTS"] = board.virtual_ports_env_value()
                    win.channel_bar.invalidate_port_cache(rescan=True, probe_busy=False)
                    _pump_for(app, 0.05)
                    win.btn_conn_all.click()
                    ok_conn = _pump_until(
                        app,
                        lambda: win.modbus.is_connected()
                        and not win.channel_bar._discover_busy
                        and win._board_identity is not None,
                        timeout_s=5.0,
                    )
                    assert ok_conn, "minimal 画像自动连接超时"
                    _pump_for(app, 0.25)

                    assert _eff_visible(win, win.channel_bar._chan_data_box) is False, "minimal 画像应隐出 DATA 通道栏"
                    assert _eff_visible(win, win.channel_bar._chan_log_box) is False, "minimal 画像应隐出 LOG 通道栏"
                    assert _eff_visible(win, win.lbl_st_iq) is False, "minimal 画像无相电流能力应隐出 Iq 胶囊"
                    assert _eff_visible(win, win.lbl_st_temp) is False, "minimal 画像无温度能力应隐出 Temp 胶囊"
                    assert _eff_visible(win, win.lbl_st_telem) is False, "minimal 画像无遥测能力应隐出 Telem 胶囊"
                    assert _eff_visible(win, win.quick_rail.cb_stop_mode) is False, "minimal 画像应隐出电子刹车下拉框"
                    assert _eff_visible(win, win.quick_rail.btn_vec_fold) is False, "minimal 画像应隐出 Idq/Udq 矢量折叠区"
                    assert win.tabs.isTabVisible(idx_od) is True, "minimal 画像「参数配置」页应可见"
                    assert win.tabs.isTabVisible(idx_ben) is True, "minimal 画像「标定与验收」页应可见"
                    assert win.tabs.isTabVisible(idx_stu) is False, "minimal 画像无 DATA 应隐出「自动化实验」页"

                    win.tabs.setCurrentWidget(win.od_tab)
                    _pump_for(app, 0.15)
                    assert _eff_visible(win, win.od_tab.btn_nvm_save) is False, "minimal 纯 RAM 画像应隐出「存盘 NVM」"
                    assert _eff_visible(win, win.od_tab.btn_soft_reset) is False, "minimal 无复位画像应隐出「软复位」"
                    _save_shot(win, shot_dir, "03_minimal_capability_projection.png")

                    win.tabs.setCurrentWidget(win.monitor_tab)
                    win.btn_disc_all.click()
                    ok_disc = _pump_until(app, lambda: not win.modbus.is_connected(), timeout_s=3.0)
                    assert ok_disc, "minimal 画像全部断开失败"
                    return "DATA/LOG/Temp/Iq/NVM/软复位/刹车/矢量/实验页全部按 0xFE0A/0xFE0C 精准隐出"
                finally:
                    os.environ.pop("PMSM_VIRTUAL_PORTS", None)
                    board.stop()

            if not _run_step("F3_MINIMAL_PROJECTION", "minimal 极简固件能力裁剪与一键断链", _step_f3):
                return False, results

            # -----------------------------------------------------------------
            # F4. release 裁剪产品板画像 (仅 CMD + NVM + 软复位) 与异步 NVM 存盘
            # -----------------------------------------------------------------
            def _step_f4() -> str:
                board = sb.VirtualPMSMBoard(sb.build_profile_spec("release"))
                board.start()
                try:
                    os.environ["PMSM_VIRTUAL_PORTS"] = board.virtual_ports_env_value()
                    win.channel_bar.invalidate_port_cache(rescan=True, probe_busy=False)
                    _pump_for(app, 0.05)
                    win.btn_conn_all.click()
                    ok_conn = _pump_until(
                        app,
                        lambda: win.modbus.is_connected()
                        and not win.channel_bar._discover_busy
                        and win._board_identity is not None,
                        timeout_s=5.0,
                    )
                    assert ok_conn, "release 画像自动连接超时"
                    _pump_for(app, 0.25)

                    assert _eff_visible(win, win.channel_bar._chan_data_box) is False, "release 画像应隐出 DATA 通道栏"
                    assert _eff_visible(win, win.channel_bar._chan_log_box) is False, "release 画像应隐出 LOG 通道栏"
                    assert win.tabs.isTabVisible(idx_stu) is False, "release 画像无 DATA 应隐出「自动化实验」页"

                    win.tabs.setCurrentWidget(win.od_tab)
                    _pump_until(app, lambda: not win.od_tab._refreshing, timeout_s=3.0)
                    assert _eff_visible(win, win.od_tab.btn_nvm_save) is True, "release 画像应保留「存盘 NVM」"
                    assert _eff_visible(win, win.od_tab.btn_soft_reset) is True, "release 画像应保留「软复位」"

                    win.od_tab.btn_nvm_save.click()
                    _pump_for(app, 0.05)
                    ok_nvm = _pump_until(app, lambda: not win.od_tab._nvm_saving, timeout_s=3.0)
                    assert ok_nvm, "异步 NVM 存盘超时"

                    win.tabs.setCurrentWidget(win.monitor_tab)
                    win.btn_disc_all.click()
                    assert _pump_until(app, lambda: not win.modbus.is_connected(), timeout_s=3.0)
                    return f"TAG={board.spec.board_tag} 单口 CMD 建链、NVM/软复位显隐与异步存盘验证通过"
                finally:
                    os.environ.pop("PMSM_VIRTUAL_PORTS", None)
                    board.stop()

            if not _run_step("F4_RELEASE_NVM_SAVE", "release 产品板单口握手与异步 NVM 存盘", _step_f4):
                return False, results

            # -----------------------------------------------------------------
            # F5 & F6. full 全功能三通道配对、32B 实时流、页外休眠、拒写回滚与带电安全关窗
            # -----------------------------------------------------------------
            full_board = sb.VirtualPMSMBoard(sb.build_profile_spec("full"))
            full_board.start()
            try:
                os.environ["PMSM_VIRTUAL_PORTS"] = full_board.virtual_ports_env_value()
                win.channel_bar.invalidate_port_cache(rescan=True, probe_busy=False)
                _pump_for(app, 0.05)

                def _step_f5() -> str:
                    win.btn_conn_all.click()
                    ok_3ch = _pump_until(
                        app,
                        lambda: win.modbus.is_connected()
                        and win.telem.is_connected()
                        and win.log_ser.is_connected()
                        and not win.channel_bar._discover_busy,
                        timeout_s=6.0,
                    )
                    assert ok_3ch, (
                        f"full 三通道自动配对未全部建链: CMD={win.modbus.is_connected()}, "
                        f"DATA={win.telem.is_connected()}, LOG={win.log_ser.is_connected()}"
                    )
                    _pump_for(app, 0.30)

                    for idx_t, name_t in (
                        (idx_mon, "实时监控"),
                        (idx_od, "参数配置"),
                        (idx_stu, "自动化实验"),
                        (idx_ben, "标定与验收"),
                        (idx_gen, "串口终端"),
                    ):
                        assert win.tabs.isTabVisible(idx_t) is True, f"full 三通道下「{name_t}」页应可见"
                    for panel, pname in (
                        (win.scope_tab, "实时波形"),
                        (win.quick_rail, "快捷控制"),
                        (win.cli_widget, "命令终端"),
                        (win.log_panel, "调试日志"),
                    ):
                        assert _eff_visible(win, panel) is True, f"full 三通道下「{pname}」子面板应可见"

                    # 开启 32 B 二进制科研帧组 16 并实测 PTY 收帧与 0 CRC 错帧
                    _activate_combo_data(win.scope_tab.cb_group, ("bin32", 16))
                    ok_frames = _pump_until(
                        app,
                        lambda: full_board.telem_group == 16 and win.telem.get_stats().total_frames >= 40,
                        timeout_s=3.5,
                    )
                    st_telem = win.telem.get_stats()
                    assert ok_frames, f"32 B 遥测收帧不足: board_gid={full_board.telem_group}, stats={st_telem}"
                    assert st_telem.bad_crc == 0, f"32 B 遥测出现 CRC 错帧: {st_telem.bad_crc}"
                    _save_shot(win, shot_dir, "04_full_3ch_live_scope.png")

                    # 切至「参数配置」页：验证页外自动源头关波休眠 (0x0106=0) 与字典加载
                    win.tabs.setCurrentWidget(win.od_tab)
                    ok_sleep = _pump_until(
                        app,
                        lambda: full_board.telem_group == 0
                        and win._telem_dormant_group == 16
                        and not win.od_tab._refreshing
                        and win.od_tab.tbl_params.rowCount() > 0,
                        timeout_s=3.5,
                    )
                    assert ok_sleep, (
                        f"切离监控页未进入遥测休眠或字典为空: gid={full_board.telem_group}, "
                        f"dormant={win._telem_dormant_group}, rows={win.od_tab.tbl_params.rowCount()}"
                    )
                    _save_shot(win, shot_dir, "05_full_od_params_dormant_telem.png")

                    # 切回「实时监控」页：验证遥测自动无感唤醒恢复组 16
                    win.tabs.setCurrentWidget(win.monitor_tab)
                    ok_wake = _pump_until(
                        app,
                        lambda: full_board.telem_group == 16 and win._telem_dormant_group is None,
                        timeout_s=3.0,
                    )
                    assert ok_wake, f"切回监控页未恢复遥测组 16: gid={full_board.telem_group}"

                    # 设定 +0.30 PU 目标转速并点击「▶ 使能」进入闭环运行态 (STATE_RUN=5, QUIESCENT=0)
                    win.quick_rail._quick_spd(0.3)
                    win.btn_en.click()
                    ok_run = _pump_until(
                        app,
                        lambda: full_board.state == bc.STATE_RUN
                        and full_board.quiescent == 0
                        and win._last_state == bc.STATE_RUN
                        and win._last_quiescent == 0,
                        timeout_s=3.5,
                    )
                    assert ok_run, f"点击使能后未同步进入 RUN 态: board={full_board.state}, ui={win._last_state}"

                    # 在运行态尝试非法切模式 (VELOCITY -> TORQUE)：验证固件 0x06 拒写诊断与 DeviceBoundCombo 权威回滚
                    captured_dialogs.clear()
                    assert win.cb_ctrl_mode.confirmed_data() == mt.CTRL_MODE_VELOCITY
                    _activate_combo_data(win.cb_ctrl_mode, mt.CTRL_MODE_TORQUE)
                    _pump_for(app, 0.08)
                    assert full_board.ctrl_mode == mt.CTRL_MODE_VELOCITY, "运行态切模式不应被固件接受"
                    assert win.cb_ctrl_mode.confirmed_data() == mt.CTRL_MODE_VELOCITY, "拒写后 confirmed_data 应保持 VELOCITY"
                    assert win.cb_ctrl_mode.currentData() == mt.CTRL_MODE_VELOCITY, "拒写后下拉框显示值未回滚至板卡确认值 VELOCITY"
                    assert len(captured_dialogs) >= 1, "拒写后未触发中文拒写原因弹窗"
                    _kind, dlg_title, dlg_body = captured_dialogs[-1]
                    return (
                        f"三通道 UID=0x{full_board.spec.uid32:08X} 配对、组 16 收帧 ({st_telem.total_frames} 帧/0 CRC)、"
                        f"切页休眠唤醒、使能闭环及运行态拒写回滚 ({dlg_title}: {dlg_body.splitlines()[0]}) 全部通过"
                    )

                if not _run_step("F5_FULL_3CH_LIVE_AND_ROLLBACK", "full 三通道遥测、切页休眠与拒写权威回滚", _step_f5):
                    return False, results

                def _step_f6() -> str:
                    assert full_board.state == bc.STATE_RUN and full_board.quiescent == 0, "前置条件需处于带电旋转态"
                    win.close()
                    # 非停机态 closeEvent 应拦截直接退出，拉起 _SafeExitWorker 执行停机 -> 等停稳 -> 关遥测 -> 软复位 -> 关窗
                    ok_safe = _pump_until(
                        app,
                        lambda: win._safe_exit_done is True and not win.isVisible(),
                        timeout_s=8.0,
                    )
                    assert ok_safe, (
                        f"带电关窗 5 步安全护栏未在时限内完成: safe_done={win._safe_exit_done}, "
                        f"board_state={full_board.state}, quiescent={full_board.quiescent}"
                    )
                    assert full_board.run_cmd == 0, "安全退出后板卡 RUN_CMD 应归 0"
                    assert full_board.state == bc.STATE_READY and full_board.quiescent == 1, (
                        f"安全退出后板卡未回到 READY+QUIESCENT: state={full_board.state}, q={full_board.quiescent}"
                    )
                    assert full_board.telem_group == 0, f"安全退出后板卡遥测应关闭: gid={full_board.telem_group}"
                    assert not win.modbus.is_connected() and not win.telem.is_connected() and not win.log_ser.is_connected()
                    return "旋转态关窗自动拦截 → 停机停稳 (QUIESCENT=1) → 关遥测 (0x0106=0) → 软复位 READY → 全通道释放"

                if not _run_step("F6_SAFE_RUNNING_EXIT", "带电旋转态关窗 5 步安全停机护栏", _step_f6):
                    return False, results
            finally:
                os.environ.pop("PMSM_VIRTUAL_PORTS", None)
                full_board.stop()
        finally:
            if not win._safe_exit_done:
                win._safe_exit_done = True
            if win.isVisible():
                win.close()
                _pump_for(app, 0.05)
            tr.stop_all_rtt_bridges()

    return all(r.ok for r in results), results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py gui-verify",
        description="PMSM Workbench 无头 PySide6 桌面功能地图自动实证验收（免硬件连接 VirtualPMSMBoard）",
    )
    parser.add_argument(
        "--screenshot-dir",
        type=str,
        default=None,
        help="可选：将关键 UI 状态离屏渲染截图 (.png) 输出至指定目录留证",
    )
    args = parser.parse_args(argv)

    print("==================================================================")
    print("  PMSM Workbench — 无头桌面 UI 功能地图实证验收 (offscreen + PTY)")
    print("==================================================================")
    t0 = time.monotonic()
    all_ok, steps = run_gui_verification(screenshot_dir=args.screenshot_dir)
    for st in steps:
        mark = "PASS" if st.ok else "FAIL"
        print(f"  [{mark}] {st.step_id:<30s} ({st.elapsed_s:4.2f}s) {st.title}")
        print(f"         └─ {st.detail}")
    total_s = time.monotonic() - t0
    if args.screenshot_dir and all_ok:
        print(f"  [SHOT] 离屏实证截图已输出至: {Path(args.screenshot_dir).resolve()}")
    if all_ok:
        print(f"\nALL_WORKBENCH_GUI_VERIFY_PASS ({len(steps)}/{len(steps)} steps in {total_s:.2f}s)")
        return 0
    print(f"\nWORKBENCH_GUI_VERIFY_FAILED ({sum(1 for s in steps if s.ok)}/{len(steps)} passed)")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
