#!/usr/bin/env python3
"""
PMSM Workbench — 内嵌式完备 Modbus RTU CLI 控制台组件
=======================================================
直接内嵌在「调试驾驶舱」示波器下方，与快捷按钮、后台状态轮询共享线程安全的 ModbusService：
  - 完整复刻 _modbus_core.py 全部交互命令：
      stat / en / dis / clr / mode / stopmode / sync / spd / vbus / telem / div
      udq / idq / pos / openstep / r / w / w32 / wq / params / gains / regs
      lock / unlock / freeze / raw / cls / help
  - 支持 ↑/↓ 命令历史、Tab 命令与寄存器名自动补全、后台线程执行（绝不阻塞 60 FPS 示波器）
  - CLI 切换 telem / div 时自动发射信号同步示波器与解码引擎
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

from collections import deque
from pathlib import Path
import queue
import sys
import threading
from typing import Any

from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QColor, QKeyEvent, QTextCharFormat, QTextCursor
from PySide6.QtWidgets import (
    QCheckBox,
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

import _modbus_cli as mcli  # noqa: E402
import _modbus_core as mt  # noqa: E402
import _od_profile as op  # noqa: E402
import _telem_proto as tp  # noqa: E402
from workbench.comm_hub import ModbusService  # noqa: E402
from workbench.theme import ThemeTokens, current_theme  # noqa: E402
from workbench.ui_utils import LINK_CMD, is_fixed_core_addr  # noqa: E402

_CLI_COMMANDS: tuple[str, ...] = (
    "stat",
    "en",
    "dis",
    "clr",
    "mode",
    "stopmode",
    "sync",
    "spd",
    "vbus",
    "telem",
    "div",
    "udq",
    "idq",
    "pos",
    "openstep",
    "r",
    "w",
    "w32",
    "wq",
    "params",
    "gains",
    "regs",
    "id",
    "info",
    "save",
    "nvm",
    "reset",
    "reboot",
    "lock",
    "unlock",
    "freeze",
    "raw",
    "cls",
    "help",
)

_HELP_TEXT = """常用快捷命令 (与 pmsm_cli console 同源，回车立即执行并实时在示波器观察):
  状态观测 : stat | id | spd [pu] | vbus | params | gains | regs [0|1|2|3|0xFE]
  启停控制 : en | dis | clr | mode [0..6|idle|trq|vel|pos|volt|open|lock]
             stopmode [0|1|free|brake] | sync [0..3]
  遥测控制 : telem [0|1..5|8..15|16..17|32..63] | div [1..20]   (自动同步上方示波器解码!)
  矢量/位置: udq <ud> <uq> | idq <id> <iq> | openstep <step_pu> | pos <ticks>
  系统维护 : save (NVM存盘并核验) | reset (延迟安全软复位)
  底层读写 : r <addr|name> [cnt=2] | w <addr|name> <u16> | w32 <addr|name> <s32> | wq <addr|name> <pu>
  安全与杂项: lock | unlock | freeze | raw [on|off] | cls | help   (支持 ↑↓ 历史与 Tab 动态补全)"""


class _CliLineEdit(QLineEdit):
    """支持 ↑/↓ 命令历史与 Tab 自动补全的命令行输入框。"""

    sig_submit = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._history: list[str] = []
        self._hist_idx = 0
        self._draft = ""
        self._reg_names = sorted({r.name for r in mt.OD_REGS})

    def set_reg_names(self, names: list[str]) -> None:
        self._reg_names = sorted(set(names))

    def push_history(self, line: str) -> None:
        if not line:
            return
        if not self._history or self._history[-1] != line:
            self._history.append(line)
            if len(self._history) > 300:
                self._history = self._history[-250:]
        self._hist_idx = len(self._history)
        self._draft = ""

    def keyPressEvent(self, event: QKeyEvent) -> None:
        key = event.key()
        if key in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            txt = self.text().strip()
            if txt:
                self.push_history(txt)
                self.clear()
                self.sig_submit.emit(txt)
            return
        if key == Qt.Key.Key_Up:
            if not self._history:
                return
            if self._hist_idx == len(self._history):
                self._draft = self.text()
            if self._hist_idx > 0:
                self._hist_idx -= 1
                self.setText(self._history[self._hist_idx])
            return
        if key == Qt.Key.Key_Down:
            if not self._history:
                return
            if self._hist_idx < len(self._history) - 1:
                self._hist_idx += 1
                self.setText(self._history[self._hist_idx])
            else:
                self._hist_idx = len(self._history)
                self.setText(self._draft)
            return
        if key == Qt.Key.Key_Tab:
            self._complete_token()
            return
        super().keyPressEvent(event)

    def _complete_token(self) -> None:
        txt = self.text()
        if not txt.strip():
            return
        parts = txt.split()
        trailing_space = txt.endswith(" ")
        if len(parts) == 1 and not trailing_space:
            prefix = parts[0].lower()
            matches = [c for c in _CLI_COMMANDS if c.startswith(prefix)]
            if len(matches) == 1:
                self.setText(matches[0] + " ")
            elif len(matches) > 1:
                common = self._common_prefix(matches)
                if len(common) > len(prefix):
                    self.setText(common)
        elif len(parts) == 2 and not trailing_space and parts[0].lower() in ("r", "read", "w", "write", "w32", "wq"):
            prefix = parts[1].upper()
            matches = [n for n in self._reg_names if n.startswith(prefix)]
            if len(matches) == 1:
                self.setText(f"{parts[0]} {matches[0]} ")
            elif len(matches) > 1:
                common = self._common_prefix(matches)
                if len(common) > len(prefix):
                    self.setText(f"{parts[0]} {common}")

    @staticmethod
    def _common_prefix(items: list[str]) -> str:
        if not items:
            return ""
        s1, s2 = min(items), max(items)
        for i, ch in enumerate(s1):
            if i >= len(s2) or s2[i] != ch:
                return s1[:i]
        return s1


class ModbusCliWidget(QWidget):
    """内嵌于驾驶舱底栏的完备 Modbus RTU 交互 CLI 面板。"""

    sig_output = Signal(str, str)          # (kind: cmd|ok|err|warn|info|raw, text)
    sig_telem_changed = Signal(int, int)   # (group_id or -1, div or -1)
    sig_board_cmd_written = Signal(int, object)  # (reg_addr, u32_val)
    sig_raw_toggled = Signal(bool)         # 工作线程安全同步 HEX 帧复选框

    def __init__(self, modbus: ModbusService, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._modbus = modbus
        self._show_raw = False
        self._cmd_buttons: list[QPushButton] = []
        self._profile: op.OdProfile | None = None
        self._dyn_entries: list[op.EvaluatedOdObject] = []
        self._dyn_by_name: dict[str, op.EvaluatedOdObject] = {}
        self._dyn_by_addr: dict[int, op.EvaluatedOdObject] = {}
        self._lines_buf: deque[tuple[str, str]] = deque(maxlen=1500)
        self._queue: queue.Queue[str | None] = queue.Queue()
        self._stop_evt = threading.Event()
        self._worker = threading.Thread(target=self._worker_loop, name="wb-cli-exec", daemon=True)

        self.sig_output.connect(self._append_line)
        self.sig_raw_toggled.connect(self._on_sync_raw_checkbox)
        self._build_ui()
        self._worker.start()

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(4)

        bar = QHBoxLayout()
        bar.setSpacing(4)
        self._lbl_title = QLabel("命令终端")
        bar.addWidget(self._lbl_title)

        for text, cmd, need_cmd in (
            ("stat", "stat", True),
            ("params", "params", True),
            ("gains", "gains", True),
            ("regs", "regs", False),
            ("help", "help", False),
        ):
            b = QPushButton(text)
            b.setMaximumHeight(22)
            b.setStyleSheet("QPushButton { padding: 1px 7px; font-family:Menlo,monospace; font-size:11px; }")
            b.clicked.connect(lambda _c=False, c=cmd: self.execute_command(c))
            if need_cmd:
                self._cmd_buttons.append(b)
            bar.addWidget(b)

        self.chk_raw = QCheckBox("HEX帧")
        self.chk_raw.toggled.connect(self._on_raw_toggled)
        bar.addWidget(self.chk_raw)

        btn_cls = QPushButton("清屏")
        btn_cls.setMaximumHeight(22)
        btn_cls.setStyleSheet("QPushButton { padding: 1px 7px; font-size:11px; }")
        btn_cls.clicked.connect(self._clear_output)
        bar.addWidget(btn_cls)
        bar.addStretch(1)
        lay.addLayout(bar)

        self.txt_out = QPlainTextEdit()
        self.txt_out.setReadOnly(True)
        self.txt_out.setMaximumBlockCount(4000)
        lay.addWidget(self.txt_out, 1)

        inp_row = QHBoxLayout()
        inp_row.setSpacing(4)
        self._lbl_prompt = QLabel("modbus>")
        inp_row.addWidget(self._lbl_prompt)

        self.ed_cmd = _CliLineEdit()
        self.ed_cmd.setPlaceholderText("输入命令 (如 stat / en / spd 0.3 / telem 16 / wq SPD_LSEF_KP 1.2 / help) — ↑↓历史, Tab补全")
        self.ed_cmd.setStyleSheet("font-family:Menlo,Monaco,'SF Mono',monospace;")
        self.ed_cmd.sig_submit.connect(self.execute_command)
        inp_row.addWidget(self.ed_cmd, 1)

        btn_run = QPushButton("执行")
        btn_run.clicked.connect(self._on_click_run)
        inp_row.addWidget(btn_run)
        lay.addLayout(inp_row)

        self._append_line("info", "Modbus CLI 就绪 — 输入 help 查看全部命令；上方示波器与本 CLI 实时联动。")
        self.apply_theme(current_theme())
        self.set_link_state(0)

    def apply_theme(self, t: ThemeTokens) -> None:
        self._lbl_title.setStyleSheet(f"color:{t.text_accent}; font-weight:600;")
        self._lbl_prompt.setStyleSheet(f"color:{t.cli_cmd}; font-family:Menlo,monospace; font-weight:700;")
        self.txt_out.clear()
        for kind, text in list(self._lines_buf)[-800:]:
            self._render_line(kind, text, t)

    def apply_profile(
        self,
        profile: op.OdProfile | None,
        evaluated: list[op.EvaluatedOdObject] | None = None,
    ) -> None:
        """同步外部业务对象字典描述文件 (od_profile.json) 至 CLI Tab 补全与寄存器名解析字典。"""
        self._profile = profile
        if profile is None:
            self._dyn_entries = []
            self._dyn_by_name = {}
            self._dyn_by_addr = {}
            names = [r.name for r in mt.OD_REGS if r.zone in (0, 1, 0xFE)]
        else:
            entries = list(evaluated) if evaluated is not None else profile.evaluate()
            self._dyn_entries = entries
            self._dyn_by_name = {e.name.lower(): e for e in entries}
            self._dyn_by_addr = {e.addr: e for e in entries}
            names = [r.name for r in mt.OD_REGS if r.zone in (0, 1, 0xFE)] + [e.name for e in entries]
        self.ed_cmd.set_reg_names(names)

    @staticmethod
    def _format_entry_val(entry: op.EvaluatedOdObject, u32: int) -> str:
        if entry.dtype == "Q16":
            v = mt.u32_to_s32(u32) / 65536.0
            unit = f" {entry.obj.unit}" if entry.obj.unit else ""
            return f"{v:+.5f}{unit} (raw={mt.u32_to_s32(u32)})"
        if entry.dtype == "S32":
            return f"{mt.u32_to_s32(u32)} (0x{u32 & 0xFFFFFFFF:08X})"
        if entry.dtype == "TEMP_DC":
            return f"{mt.u32_to_s32(u32) / 10.0:+.1f} °C"
        if entry.dtype in ("HALLSEQ", "HEX32"):
            return f"0x{u32 & 0xFFFFFFFF:08X}"
        if entry.dtype == "ANGLE":
            return f"{u32} Ticks ({(u32 & 0xFFFF) * 360.0 / 65536.0:.2f}°)"
        if entry.dtype == "BOOL":
            return f"{u32} ({'ON' if u32 else 'OFF'})"
        if entry.dtype == "ENUM":
            lbl = entry.enum_map.get(u32, "UNKNOWN")
            return f"{u32} ({lbl})"
        return f"{u32} (0x{u32 & 0xFFFFFFFF:08X})"

    def _resolve_reg_ref(self, token: str) -> int:
        key = token.strip().lower()
        dyn = self._dyn_by_name.get(key)
        if dyn is not None:
            return dyn.addr
        if self._profile is not None:
            core_reg = mt.REG_BY_NAME.get(key)
            if core_reg is not None and is_fixed_core_addr(core_reg.addr):
                return core_reg.addr
            if key in ("lock", "lock_ctrl"):
                return mt.REG_LOCK_CTRL
            try:
                val = int(key, 0)
            except ValueError as exc:
                raise ValueError(
                    f"当前板卡描述文件 ({self._profile.board_tag}) 与 SDK 固定核心区均未定义寄存器: {token}"
                ) from exc
            if not (0 <= val <= 0xFFFF):
                raise ValueError(f"寄存器地址越界: {token}")
            return val
        return mt.parse_reg_ref(token)

    def apply_capabilities(self, caps: Any) -> None:
        """按统一五源策略快照同步 CLI 快捷按钮通道使能态。"""
        self.set_link_state(int(caps.links.link_mask))

    def set_link_state(self, link_mask: int) -> None:
        """按 CMD 建链态门控板卡查询快捷按钮（本地 help/regs/cls 始终可用）。"""
        has_cmd = bool(link_mask & LINK_CMD)
        for b in self._cmd_buttons:
            b.setEnabled(has_cmd)
            b.setToolTip(f"执行 {b.text()}" if has_cmd else "需先连接 CMD (Modbus) 串口")

    def shutdown(self) -> None:
        self._stop_evt.set()
        self._queue.put(None)
        if self._worker.is_alive():
            self._worker.join(timeout=0.5)

    def _on_raw_toggled(self, checked: bool) -> None:
        self._show_raw = checked

    def _on_sync_raw_checkbox(self, checked: bool) -> None:
        self.chk_raw.blockSignals(True)
        self.chk_raw.setChecked(checked)
        self.chk_raw.blockSignals(False)

    def _clear_output(self) -> None:
        self._lines_buf.clear()
        self.txt_out.clear()

    def _on_click_run(self) -> None:
        txt = self.ed_cmd.text().strip()
        if txt:
            self.ed_cmd.push_history(txt)
            self.ed_cmd.clear()
            self.execute_command(txt)

    def execute_command(self, line: str) -> None:
        cmd_s = line.strip()
        if not cmd_s:
            return
        low = cmd_s.lower()
        if low in ("cls", "clear"):
            self._clear_output()
            return
        self._append_line("cmd", f"modbus> {cmd_s}")
        self._queue.put(cmd_s)

    def log_ui_action(self, cmd_equiv: str, ok: bool, detail: str = "") -> None:
        """将右侧快捷控台或示波器触发的 Modbus 指令回显到 CLI 流水线（线程安全，可从任意工作线程调用）。"""
        self.sig_output.emit("cmd", f"[UI] modbus> {cmd_equiv}")
        if ok:
            self.sig_output.emit("ok", f"  ✓ {detail}" if detail else "  ✓ OK")
        else:
            self.sig_output.emit("err", f"  ✖ {detail}" if detail else "  ✖ 失败")

    def _render_line(self, kind: str, text: str, t: ThemeTokens) -> None:
        fmt = QTextCharFormat()
        colors = {
            "cmd": t.cli_cmd,
            "ok": t.cli_ok,
            "err": t.cli_err,
            "warn": t.cli_warn,
            "raw": t.cli_raw,
            "info": t.cli_info,
        }
        fmt.setForeground(QColor(colors.get(kind, t.cli_info)))
        cur = self.txt_out.textCursor()
        cur.movePosition(QTextCursor.MoveOperation.End)
        cur.insertText(text.rstrip("\n") + "\n", fmt)
        self.txt_out.setTextCursor(cur)
        self.txt_out.ensureCursorVisible()

    def _append_line(self, kind: str, text: str) -> None:
        self._lines_buf.append((kind, text))
        self._render_line(kind, text, current_theme())

    def _worker_loop(self) -> None:
        while not self._stop_evt.is_set():
            try:
                line = self._queue.get(timeout=0.2)
            except queue.Empty:
                continue
            if line is None:
                break
            try:
                self._exec_one(line)
            except Exception as exc:
                self.sig_output.emit("err", f"✖ 命令执行异常: {exc}")

    def _call_mcli(self, fn: Any, *args: Any, slave_id: int, **kwargs: Any) -> Any:
        """通过显式 emit 回调与显式 slave_id 调用 _modbus_cli（零触碰全局 sys.stdout 与 mt.SLAVE_ID）。"""
        lines: list[str] = []
        ret = fn(*args, slave_id=slave_id, emit=lines.append, **kwargs)
        if lines:
            text = "\n".join(str(x) for x in lines).strip("\n")
            if text:
                self.sig_output.emit("raw" if self._show_raw else "info", text)
        return ret

    def _exec_one(self, line: str) -> None:
        parts = line.split()
        if not parts:
            return
        cmd = parts[0].lower()

        if cmd in ("h", "help", "?"):
            self.sig_output.emit("info", _HELP_TEXT)
            return
        if cmd == "raw":
            if len(parts) >= 2:
                self._show_raw = parts[1].lower() in ("1", "on", "true", "yes")
            else:
                self._show_raw = not self._show_raw
            self.sig_raw_toggled.emit(self._show_raw)
            self.sig_output.emit("info", f"HEX 帧明细显示: {'ON' if self._show_raw else 'OFF'}")
            return
        if cmd == "regs":
            zf = int(parts[1], 0) if len(parts) >= 2 else None
            seen_addrs: set[int] = set()
            if self._profile is not None and self._dyn_entries:
                fname = self._profile.source_path.name if self._profile.source_path else "od_profile.json"
                lines = [
                    f"── SDK 固定核心区 (0x0000 / 0x0100 / 0xFE00) + 外部描述文件 {self._profile.board_tag} ({fname}, Hash=0x{self._profile.schema_hash:08X}) ──"
                ]

                def _flag_txt(e: op.EvaluatedOdObject) -> str:
                    fl = []
                    if e.active:
                        fl.append("ACT")
                    if e.writable:
                        fl.append("WR")
                    if e.nvm:
                        fl.append("NVM")
                    return ",".join(fl) or "INACT"

                for r in mt.OD_REGS:
                    if r.zone in (0, 1, 0xFE) and (zf is None or r.zone == zf):
                        seen_addrs.add(r.addr)
                        lines.append(f"  0x{r.addr:04X}  {r.name:<18s} [{r.access:<2s}][{r.dtype:<8s}]  {r.desc}")
                for e in self._dyn_entries:
                    if e.addr in seen_addrs or (zf is not None and e.zone != zf):
                        continue
                    lines.append(
                        f"  0x{e.addr:04X}  {e.name:<18s} [{e.access:<2s}][{e.dtype:<8s}] ({_flag_txt(e)})  {e.desc}"
                    )
                self.sig_output.emit("info", "\n".join(lines))
            else:
                lines = ["── SDK 固定核心区 (0x0000 / 0x0100 / 0xFE00) ──"]
                for r in mt.OD_REGS:
                    if r.zone in (0, 1, 0xFE) and (zf is None or r.zone == zf):
                        lines.append(f"  0x{r.addr:04X}  {r.name:<18s} [{r.access:<2s}][{r.dtype:<8s}]  {r.desc}")
                lines.append("  (提示: 尚未载入业务描述文件 od_profile.json，可在「参数配置」页载入，或直接使用十六进制地址 r/w32/wq 0xXXXX)")
                self.sig_output.emit("info", "\n".join(lines))
            return

        if not self._modbus.is_connected():
            self.sig_output.emit("err", "✖ Modbus CMD 串口未连接，请先在顶部连接 CMD 端口。")
            return
        if self._modbus.experiment_active and cmd not in ("dis", "disable", "stop", "stat"):
            self.sig_output.emit("warn", "⚠ 科研实验队列运行中，仅允许停机或查询（按 Space 可立即急停）。")
            return

        drv = self._modbus.driver()
        if drv is None or drv.client is None:
            self.sig_output.emit("err", "✖ Modbus 客户端未初始化。")
            return

        show_raw = self._show_raw
        with self._modbus.lock():
            client = drv.client
            sid = int(drv.slave_id)

            if cmd == "stat":
                self._call_mcli(mcli._cmd_stat, client, show_raw, slave_id=sid)
                return
            if cmd in ("params", "gains"):
                target_z = 2 if cmd == "params" else 3
                if self._dyn_entries:
                    z_entries = [e for e in self._dyn_entries if e.zone == target_z and e.active and e.readable]
                    z_title = self._profile.zone_name(target_z) if self._profile is not None else f"域 {target_z}"
                    if not z_entries:
                        self.sig_output.emit("info", f"当前描述文件的 {z_title} 无可读激活项。")
                        return
                    out_lines = [f"── {z_title} ({len(z_entries)} 项) ──"]
                    for e in z_entries:
                        ok_r, regs_r, resp_r = self._call_mcli(
                            mcli.tx_read_regs, client, e.addr, 2, show_raw=show_raw, slave_id=sid
                        )
                        if ok_r and regs_r is not None:
                            v32 = mt.regs_to_u32(regs_r[0], regs_r[1])
                            out_lines.append(f"  0x{e.addr:04X}  {e.name:<18s} = {self._format_entry_val(e, v32)}")
                        else:
                            out_lines.append(f"  0x{e.addr:04X}  {e.name:<18s} = <ERR: {resp_r}>")
                    self.sig_output.emit("ok", "\n".join(out_lines))
                else:
                    title = "域 2：电机物理与限幅配置" if target_z == 2 else "域 3：控制环路增益与同步核"
                    self._call_mcli(mcli._cmd_dump_zone, client, target_z, title, show_raw, slave_id=sid)
                return

            if cmd in ("r", "read"):
                if len(parts) < 2:
                    self.sig_output.emit("err", "✖ 用法: r <addr|name> [count=2]")
                    return
                addr = self._resolve_reg_ref(parts[1])
                count = mt.parse_uint(parts[2]) if len(parts) >= 3 else 2
                ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, addr, count, show_raw=show_raw, slave_id=sid)
                if ok and regs is not None:
                    if count == 2 and (addr & 1) == 0:
                        v32 = mt.regs_to_u32(regs[0], regs[1])
                        dyn = self._dyn_by_addr.get(addr)
                        if dyn is not None:
                            self.sig_output.emit("ok", f"{dyn.name} (0x{addr:04X}) = {self._format_entry_val(dyn, v32)}")
                        elif self._profile is None or is_fixed_core_addr(addr):
                            meta = mt.REG_BY_ADDR.get(addr)
                            nm = meta.name if meta else f"0x{addr:04X}"
                            self.sig_output.emit("ok", f"{nm} (0x{addr:04X}) = {mt.format_od_value(addr, v32)}")
                        else:
                            self.sig_output.emit("ok", f"0x{addr:04X} = {v32} (0x{v32 & 0xFFFFFFFF:08X})")
                    else:
                        self.sig_output.emit("ok", f"regs[0x{addr:04X}..+{count}] = {[f'0x{x:04X}' for x in regs]}")
                else:
                    self.sig_output.emit("err", f"✖ 读失败: {resp}")
                return

            if cmd in ("w", "write"):
                if len(parts) < 3:
                    self.sig_output.emit("err", "✖ 用法: w <addr|name> <val16>")
                    return
                addr = self._resolve_reg_ref(parts[1])
                val16 = mt.parse_uint(parts[2])
                if not (0 <= val16 <= 0xFFFF):
                    self.sig_output.emit("err", "✖ FC=0x06 仅支持 0..65535，写 32-bit 请用 w32 或 wq")
                    return
                ok, resp = self._call_mcli(mcli.tx_write_u16, client, addr, val16, show_raw=show_raw, slave_id=sid)
                if ok:
                    self.sig_output.emit("ok", f"✓ 写入 0x{addr:04X} = {val16} (0x{val16:04X})")
                    self.sig_board_cmd_written.emit(addr, val16)
                    if addr == mt.REG_TELEM_GROUP:
                        self.sig_telem_changed.emit(val16, -1)
                    elif addr == mt.REG_TELEM_DIV:
                        self.sig_telem_changed.emit(-1, val16)
                else:
                    self.sig_output.emit("err", f"✖ 写入失败: {resp}")
                return

            if cmd == "w32":
                if len(parts) < 3:
                    self.sig_output.emit("err", "✖ 用法: w32 <addr|name> <val32>")
                    return
                addr = self._resolve_reg_ref(parts[1])
                val32 = int(parts[2], 0)
                ok, resp = self._call_mcli(mcli.tx_write_u32, client, addr, val32, show_raw=show_raw, slave_id=sid)
                if ok:
                    self.sig_output.emit("ok", f"✓ 写入 0x{addr:04X} = {val32} (0x{val32 & 0xFFFFFFFF:08X})")
                    self.sig_board_cmd_written.emit(addr, val32 & 0xFFFFFFFF)
                    if addr == mt.REG_TELEM_GROUP:
                        self.sig_telem_changed.emit(val32, -1)
                    elif addr == mt.REG_TELEM_DIV:
                        self.sig_telem_changed.emit(-1, val32)
                else:
                    self.sig_output.emit("err", f"✖ 写入失败: {resp}")
                return

            if cmd == "wq":
                if len(parts) < 3:
                    self.sig_output.emit("err", "✖ 用法: wq <addr|name> <float_pu>")
                    return
                addr = self._resolve_reg_ref(parts[1])
                val_pu = float(parts[2])
                q16 = mt.float_to_q16(val_pu)
                ok, resp = self._call_mcli(mcli.tx_write_u32, client, addr, q16, show_raw=show_raw, slave_id=sid)
                if ok:
                    self.sig_output.emit("ok", f"✓ 0x{addr:04X} ← {val_pu:+.6f} PU (Q16={q16})")
                    self.sig_board_cmd_written.emit(addr, q16 & 0xFFFFFFFF)
                else:
                    self.sig_output.emit("err", f"✖ 写入失败: {resp}")
                return

            if cmd in ("en", "enable", "start"):
                ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_RUN_CMD, 1, show_raw=show_raw, slave_id=sid)
                self.sig_output.emit("ok" if ok else "err", "✓ 电机使能 (RUN_CMD=1)" if ok else f"✖ 使能失败: {resp}")
                return

            if cmd in ("dis", "disable", "stop"):
                ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_RUN_CMD, 0, show_raw=show_raw, slave_id=sid)
                self.sig_output.emit("ok" if ok else "err", "✓ 电机停机 (RUN_CMD=0)" if ok else f"✖ 停机失败: {resp}")
                return

            if cmd in ("clr", "faultclr"):
                ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_FAULT_CLR, 1, show_raw=show_raw, slave_id=sid)
                self.sig_output.emit("ok" if ok else "err", "✓ 已触发故障复位" if ok else f"✖ 故障复位被拒绝(仅 FAULT 态可写): {resp}")
                return

            if cmd == "mode":
                if len(parts) == 1:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_CTRL_MODE, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        m = mt.regs_to_u32(regs[0], regs[1])
                        self.sig_output.emit("ok", f"CTRL_MODE = {m} ({mt.CTRL_MODE_NAMES.get(m, 'UNKNOWN')})")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    tok = parts[1].lower()
                    m = mt.CTRL_MODE_ALIASES[tok] if tok in mt.CTRL_MODE_ALIASES else mt.parse_uint(tok)
                    ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_CTRL_MODE, m, show_raw=show_raw, slave_id=sid)
                    if ok:
                        self.sig_board_cmd_written.emit(mt.REG_CTRL_MODE, m)
                    self.sig_output.emit(
                        "ok" if ok else "err",
                        f"✓ 控制模式 → {m} ({mt.CTRL_MODE_NAMES.get(m, 'UNKNOWN')})" if ok else f"✖ 模式切换失败: {resp}",
                    )
                return

            if cmd in ("stopmode", "stop_mode"):
                if len(parts) == 1:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_STOP_MODE, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        v = mt.regs_to_u32(regs[0], regs[1])
                        self.sig_output.emit("ok", f"STOP_MODE = {v} ({mt.STOP_MODE_NAMES.get(v, 'UNKNOWN')})")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    tok = parts[1].lower()
                    v = 0 if tok == "free" else (1 if tok == "brake" else mt.parse_uint(tok))
                    ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_STOP_MODE, v, show_raw=show_raw, slave_id=sid)
                    if ok:
                        self.sig_board_cmd_written.emit(mt.REG_STOP_MODE, v)
                    self.sig_output.emit(
                        "ok" if ok else "err",
                        f"✓ 停机策略 → {v} ({mt.STOP_MODE_NAMES.get(v, 'UNKNOWN')})" if ok else f"✖ 写入失败: {resp}",
                    )
                return

            if cmd == "sync":
                sync_obj = self._profile.find_by_role("spd_sync_mode") if self._profile is not None else None
                if self._profile is not None and sync_obj is None:
                    self.sig_output.emit(
                        "err",
                        f"✖ 当前板卡描述文件 ({self._profile.board_tag}) 未定义观测同步核 (spd_sync_mode)，禁止操作",
                    )
                    return
                sync_addr = sync_obj.addr if sync_obj is not None else mt.REG_SPD_SYNC_MODE
                if len(parts) == 1:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, sync_addr, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        v = mt.regs_to_u32(regs[0], regs[1])
                        self.sig_output.emit("ok", f"SPD_SYNC_MODE (0x{sync_addr:04X}) = {v} ({mt.SPD_SYNC_MODE_NAMES.get(v, 'UNKNOWN')})")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    v = mt.parse_uint(parts[1])
                    ok, resp = self._call_mcli(mcli.tx_write_u16, client, sync_addr, v, show_raw=show_raw, slave_id=sid)
                    if ok:
                        self.sig_board_cmd_written.emit(sync_addr, v)
                    self.sig_output.emit(
                        "ok" if ok else "err",
                        f"✓ 观测同步核 → {v} ({mt.SPD_SYNC_MODE_NAMES.get(v, 'UNKNOWN')})" if ok else f"✖ 写入失败: {resp}",
                    )
                return

            if cmd == "telem":
                if len(parts) == 1:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_TELEM_GROUP, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        g = mt.regs_to_u32(regs[0], regs[1])
                        self.sig_output.emit("ok", f"TELEM_GROUP = {g} ({tp.describe_telem_group(g, profile=self._profile)})")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    g = mt.parse_uint(parts[1])
                    ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_TELEM_GROUP, g, show_raw=show_raw, slave_id=sid)
                    if ok:
                        self.sig_output.emit("ok", f"✓ 遥测组 → {g} ({tp.describe_telem_group(g, profile=self._profile)})")
                        self.sig_telem_changed.emit(g, -1)
                    else:
                        self.sig_output.emit("err", f"✖ 切换失败: {resp}")
                return

            if cmd == "div":
                if len(parts) == 1:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_TELEM_DIV, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        d = mt.regs_to_u32(regs[0], regs[1])
                        self.sig_output.emit("ok", f"TELEM_DIV = {d}")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    d = mt.parse_uint(parts[1])
                    ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_TELEM_DIV, d, show_raw=show_raw, slave_id=sid)
                    if ok:
                        self.sig_output.emit("ok", f"✓ 遥测分频 → {d}")
                        self.sig_telem_changed.emit(-1, d)
                    else:
                        self.sig_output.emit("err", f"✖ 切换失败: {resp}")
                return

            if cmd in ("spd", "speed"):
                if len(parts) == 1:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_SPD_OBS, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        v32 = mt.regs_to_u32(regs[0], regs[1])
                        self.sig_output.emit("ok", f"SPD_FBK = {mt.format_od_value(mt.REG_SPD_OBS, v32)}")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    val_pu = float(parts[1])
                    q16 = mt.float_to_q16(val_pu)
                    ok, resp = self._call_mcli(mcli.tx_write_u32, client, mt.REG_SPD_TARGET, q16, show_raw=show_raw, slave_id=sid)
                    if ok:
                        self.sig_board_cmd_written.emit(mt.REG_SPD_TARGET, q16 & 0xFFFFFFFF)
                    self.sig_output.emit(
                        "ok" if ok else "err",
                        f"✓ SPD_TARGET ← {val_pu:+.4f} PU (Q16={q16})" if ok else f"✖ 写转速失败: {resp}",
                    )
                return

            if cmd == "vbus":
                ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_VBUS_FBK, 2, show_raw=show_raw, slave_id=sid)
                if ok and regs is not None:
                    v32 = mt.regs_to_u32(regs[0], regs[1])
                    self.sig_output.emit("ok", f"VBUS_FBK = {mt.format_od_value(mt.REG_VBUS_FBK, v32)}")
                else:
                    self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                return

            if cmd == "udq":
                if len(parts) < 3:
                    self.sig_output.emit("err", "✖ 用法: udq <ud_pu> <uq_pu>")
                    return
                ud_pu, uq_pu = float(parts[1]), float(parts[2])
                ud_lo, ud_hi = mt.s32_to_regs(mt.float_to_q16(ud_pu))
                uq_lo, uq_hi = mt.s32_to_regs(mt.float_to_q16(uq_pu))
                ok, resp = self._call_mcli(
                    mcli.tx_write_multi, client, mt.REG_UD_SHADOW, [ud_lo, ud_hi, uq_lo, uq_hi, 1, 0], show_raw=show_raw, slave_id=sid
                )
                self.sig_output.emit("ok" if ok else "err", f"✓ 原子同步 Ud={ud_pu:+.4f}, Uq={uq_pu:+.4f} PU" if ok else f"✖ 下发失败: {resp}")
                return

            if cmd == "idq":
                if len(parts) < 3:
                    self.sig_output.emit("err", "✖ 用法: idq <id_pu> <iq_pu>")
                    return
                id_pu, iq_pu = float(parts[1]), float(parts[2])
                id_lo, id_hi = mt.s32_to_regs(mt.float_to_q16(id_pu))
                iq_lo, iq_hi = mt.s32_to_regs(mt.float_to_q16(iq_pu))
                ok1, resp1 = self._call_mcli(
                    mcli.tx_write_multi, client, mt.REG_ID_SHADOW, [id_lo, id_hi, iq_lo, iq_hi], show_raw=show_raw, slave_id=sid
                )
                if not ok1:
                    self.sig_output.emit("err", f"✖ 写 Id/Iq 影子失败: {resp1}")
                    return
                ok2, resp2 = self._call_mcli(mcli.tx_write_u16, client, mt.REG_SYNC_TOKEN, 1, show_raw=show_raw, slave_id=sid)
                self.sig_output.emit("ok" if ok2 else "err", f"✓ 同步生效 Id={id_pu:+.4f}, Iq={iq_pu:+.4f} PU" if ok2 else f"✖ SyncToken 失败: {resp2}")
                return

            if cmd == "openstep":
                if len(parts) < 2:
                    ok, regs, resp = self._call_mcli(mcli.tx_read_regs, client, mt.REG_OPEN_STEP, 2, show_raw=show_raw, slave_id=sid)
                    if ok and regs is not None:
                        self.sig_output.emit("ok", f"OPEN_STEP = {mt.format_od_value(mt.REG_OPEN_STEP, mt.regs_to_u32(regs[0], regs[1]))}")
                    else:
                        self.sig_output.emit("err", f"✖ 读取失败: {resp}")
                else:
                    val_pu = float(parts[1])
                    ok, resp = self._call_mcli(mcli.tx_write_u32, client, mt.REG_OPEN_STEP, mt.float_to_q16(val_pu), show_raw=show_raw, slave_id=sid)
                    self.sig_output.emit("ok" if ok else "err", f"✓ OPEN_STEP ← {val_pu:+.5f}" if ok else f"✖ 写入失败: {resp}")
                return

            if cmd == "pos":
                if len(parts) < 2:
                    self.sig_output.emit("err", "✖ 用法: pos <ticks>")
                    return
                ticks = int(parts[1], 0)
                ok, resp = self._call_mcli(mcli.tx_write_u32, client, mt.REG_POS_TARGET, ticks, show_raw=show_raw, slave_id=sid)
                self.sig_output.emit("ok" if ok else "err", f"✓ POS_TARGET ← {ticks} ticks" if ok else f"✖ 写入失败: {resp}")
                return

            if cmd in ("lock", "unlock", "freeze"):
                lv = {"unlock": 0, "lock": 1, "freeze": 2}[cmd]
                ok, resp = self._call_mcli(mcli.tx_write_u16, client, mt.REG_LOCK_CTRL, lv, show_raw=show_raw, slave_id=sid)
                self.sig_output.emit("ok" if ok else "err", f"✓ 协议安全锁 → {cmd.upper()} ({lv})" if ok else f"✖ 锁控失败: {resp}")
                return

            if cmd in ("id", "info"):
                ok, ident, msg = self._modbus.read_sys_identity()
                if ok and ident is not None:
                    prof_s = (
                        f"{self._profile.source_path.name if self._profile.source_path else '内存'} ({len(self._profile.objects)} 项)"
                        if self._profile is not None
                        else "未载入"
                    )
                    lines = [
                        f"板卡铭牌   : {ident.board_tag_str} | App {ident.fw_ver_str} | Core {ident.core_ver_str} | Proto {ident.proto_ver_str} | UID={ident.uid32_hex}",
                        f"FOC / 外环 : {ident.foc_freq_hz} / {ident.outer_freq_hz} Hz | 极对数={ident.pole_pairs} | 转速基准={ident.spd_base_rpm} rpm",
                        f"转速窗     : [{ident.spd_min_pu:.3f}, {ident.spd_max_pu:.3f}] PU",
                        f"传感器     : {mt.SENSOR_TYPE_NAMES.get(ident.sensor_type, str(ident.sensor_type))} | 掩码 {mt.format_sensor_cap_mask(ident.sensor_mask)}",
                        f"调节器架构 : {mt.format_reg_types(ident.reg_types_raw)}",
                        f"物理通道   : {mt.format_chan_caps(ident.chan_caps)}",
                        f"内核能力   : 0x{ident.caps:08X} | 0xFE22 Hash={ident.od_schema_hash_hex} ({prof_s}) | Epoch={ident.od_epoch}",
                    ]
                    self.sig_output.emit("ok", "\n".join(lines))
                else:
                    self.sig_output.emit("err", f"✖ 读取 0xFE00 系统自描述失败: {msg}")
                return

            if cmd in ("save", "nvm"):
                ok, exc, msg = self._modbus.nvm_save(timeout_s=2.5)
                self.sig_output.emit("ok" if ok else "err", f"✓ {msg}" if ok else f"✖ NVM 存盘失败 (exc={exc}): {msg}")
                return

            if cmd in ("reset", "reboot"):
                ok, exc, msg = self._modbus.soft_reset()
                if ok:
                    self.sig_board_cmd_written.emit(mt.REG_SYS_CMD, mt.SYSCMD_SOFT_RESET)
                self.sig_output.emit(
                    "ok" if ok else "err",
                    "✓ 已下发软复位指令 (SYS_CMD=0xA55A0002)，MCU 将在应答排空后重启" if ok else f"✖ 软复位被拒 (exc={exc}): {msg}",
                )
                return

            self.sig_output.emit("warn", f"⚠ 未知命令 '{cmd}'，输入 help 查看支持列表。")
