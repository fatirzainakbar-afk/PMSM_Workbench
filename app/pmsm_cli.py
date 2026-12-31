#!/usr/bin/env python3
"""
PMSM SDK — 统一上位机工具箱入口（分级菜单 + CLI 子命令直达）
===================================================================
单一入口整合全部台架与调试工具，底层按职责保持独立模块：
  - console   单口 Modbus RTU 交互控制台（不占 VOFA+/Debug 口）
  - diag      单口 Modbus RTU 逐帧协议自检与链路压测（含 stress 别名）
  - bench     默认单口台架标定与 L0~L5 分级功能验收（仅需 Modbus，可选 --debug-port）
  - telem     双口 20 kHz 自动化波形采集（Modbus + USB-CDC，32 B/12ch 或 VOFA+）
  - gui       macOS/跨平台桌面上位机 Workbench（三口并发：实时示波/实验台/控制台/串口终端）
  - probe     三通道只读身份探测与 UID32 自动配对诊断（CMD 0xFE00 / DATA 0xFE / LOG ASCII）
  - sim       离线虚拟三通道固件仿真器（POSIX PTY，免硬件验收 full/release/minimal/legacy 画像）
  - self-test 零串口纯 Python 电流极性与霍尔代数、遥测协议离线自检
  - gui-verify 无头 PySide6 桌面 UI 功能地图自动实证验收（offscreen + VirtualPMSMBoard）

交互分级菜单:
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py

子命令直达:
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py console
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py diag --detail
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py stress --rw
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py bench -g full
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py telem --tag baseline
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py gui
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py probe --dump-od
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py od-check <od_profile.json> [--header <app_dict.h>] [--emit-schema <app_od_schema.h>]
  .venv/bin/python PMSM_Workbench/app/pmsm_cli.py self-test
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

_USAGE = """用法:
  pmsm_cli.py                       启动交互式分级主菜单
  pmsm_cli.py console [args...]     单口 Modbus RTU 交互控制台 (别名: c)
  pmsm_cli.py diag [args...]        单口 Modbus RTU 逐帧协议自检与链路压测 (别名: d)
  pmsm_cli.py stress [args...]      单口 Modbus RTU 高频压测快捷入口 (别名: s)
  pmsm_cli.py bench [args...]       默认单口台架标定与 L0~L5 分级功能验收 (仅需 Modbus, 别名: b)
  pmsm_cli.py telem [args...]       双口 20 kHz 波形自动化采集 (32B/12ch 或 VOFA+, 别名: t)
  pmsm_cli.py gui                   启动桌面上位机 PMSM Workbench (别名: workbench, wb, g)
  pmsm_cli.py probe [--dump-od]     扫描空闲串口并执行三通道只读握手与 UID32 配对 (别名: p)
  pmsm_cli.py sim [args...]         启动离线虚拟三通道固件仿真器 (支持 --profile full|release|minimal|legacy --gui)
  pmsm_cli.py od-check <json>       校验外部 od_profile.json，可选核对 app_dict.h 并生成 app_od_schema.h (别名: od)
  pmsm_cli.py self-test             零串口离线算法、遥测二进制协议与外部 OD 校验自检
  pmsm_cli.py gui-verify [args...]  无头桌面 UI 功能地图自动实证验收 (offscreen + 虚拟板卡, 别名: verify-ui)

查看各子命令完整参数:
  pmsm_cli.py <console|diag|bench|telem|probe|od-check> --help"""


def _run_workbench(rest: list[str]) -> int:
    import pmsm_workbench as pw  # noqa: E402

    return pw.main(rest)


def _run_probe(rest: list[str]) -> int:
    import _bench_comm as bc
    import _modbus_core as mc
    import _od_profile as op

    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py probe",
        description="PMSM SDK — 三通道只读身份握手探测 (CMD 0xFE00 / DATA 0xFE / LOG ASCII)",
    )
    parser.add_argument("-b", "--baud", type=int, default=mc.DEFAULT_BAUDRATE, help="CMD 与 LOG 探测波特率 (默认 115200)")
    parser.add_argument("--id", type=int, default=mc.DEFAULT_SLAVE_ID, help="CMD Modbus 从机号 (默认 1)")
    parser.add_argument("--all", action="store_true", help="包含非 USB 系统串口")
    parser.add_argument("--profile", type=str, default=None, help="指定外部 od_profile.json 路径（省略时按 BOARD_TAG 自动匹配）")
    parser.add_argument("--dump-od", action="store_true", help="打印所匹配外部 od_profile.json 经 0xFE00 身份求值后的业务对象表")
    args = parser.parse_args(rest)

    print(f"\n正在并发探测空闲串口与 SWD RTT 通道 (Baud={args.baud}, SlaveID={args.id})...")
    results, busy_ports = bc.discover_sdk_ports(
        cmd_baudrates=(args.baud,),
        log_baudrate=args.baud,
        slave_id=args.id,
        include_non_usb=args.all,
        include_rtt=True,
        keep_rtt_bridge=False,
    )

    if not results and not busy_ports:
        print("  未发现任何串口设备。")
        return 1

    print("\n  ── 串口只读身份探测结果 ──")
    for r in results:
        tag = f"[{r.role:<7s}]"
        uid_s = r.uid32_hex if r.uid32 else "-"
        print(f"    {tag} {r.device:<32s}  {r.board_tag or '-':<4s}  {r.fw_ver_str or '-':<7s}  UID={uid_s:<10s}  {r.detail}")
    if busy_ports:
        print("\n  ── 已占用串口（未触碰） ──")
        for bp in busy_ports:
            print(f"    [BUSY   ] {bp.device:<32s}  {bp.label_detail()}  ← {bp.busy_by}")

    # 按 UID32 聚合展示同一块板卡的三通道配对结果
    by_uid: dict[int, list[bc.PortProbeResult]] = {}
    for r in results:
        if r.role in ("CMD", "DATA", "LOG") and r.uid32 != 0:
            by_uid.setdefault(r.uid32, []).append(r)

    if by_uid:
        print("\n  ── UID32 自动配对视图 ──")
        for uid, items in by_uid.items():
            cmd_r = next((x for x in items if x.role == "CMD"), None)
            data_r = next((x for x in items if x.role == "DATA"), None)
            log_r = next((x for x in items if x.role == "LOG"), None)
            head = cmd_r or items[0]
            print(f"    板卡 {head.board_tag} {head.fw_ver_str} (UID=0x{uid:08X}):")
            print(f"      CMD  : {cmd_r.device if cmd_r else '(未接/未响应)'}")
            print(f"      DATA : {data_r.device if data_r else '(未接/无物理口)'}")
            print(f"      LOG  : {log_r.device if log_r else '(未接/无物理口)'}")
            if cmd_r is not None and cmd_r.sys_ident is not None:
                ident = cmd_r.sys_ident
                print(
                    f"      版本 : App={ident.fw_ver_str}, Core={ident.core_ver_str}, Proto={ident.proto_ver_str}"
                )
                print(
                    f"      规格 : FOC={ident.foc_freq_hz}Hz (Outer={ident.outer_freq_hz}Hz), pp={ident.pole_pairs}, "
                    f"SpdBase={ident.spd_base_rpm}rpm, Window=[{ident.spd_min_pu:.2f},{ident.spd_max_pu:.2f}]PU"
                )
                print(f"      通道 : {mc.format_chan_caps(ident.chan_caps)}")
                print(
                    f"      OD契约: 0xFE22 Hash={ident.od_schema_hash_hex} "
                    f"(Epoch={ident.od_epoch}, NVM={mc.format_nvm_state(ident.nvm_state)})"
                )
                if ident.has_ext_manifest:
                    print(
                        f"      扩展包: EXT_ID={ident.effective_ext_id} "
                        f"(EXT_CAPS={mc.format_ext_caps(ident.ext_cap_mask)})"
                    )
                prof: op.OdProfile | None = None
                try:
                    if args.profile:
                        prof = op.load_od_profile(args.profile)
                    else:
                        prof = op.auto_discover_profile(
                            ident.board_tag_str,
                            ident.od_schema_hash,
                            ext_profile_id=ident.ext_profile_id_str,
                        )
                except op.OdProfileError as e:
                    print(f"      ✖ 描述文件校验失败: {e}")
                if prof is not None:
                    ok_v, kind_v, msg_v = op.verify_profile_against_board(
                        prof, board_tag_str=ident.board_tag_str, fw_schema_hash=ident.od_schema_hash
                    )
                    print(f"      描述 : {msg_v}")
                    if prof.source_path:
                        print(f"      路径 : {prof.source_path}")
                    if args.dump_od and ok_v:
                        ev_list = prof.evaluate(
                            sensor_type=ident.sensor_type,
                            spd_reg_type=ident.spd_reg_type,
                            pos_reg_type=ident.pos_reg_type,
                        )
                        print(f"      ── 外部业务对象字典 ({len(ev_list)} 项, 状态={kind_v}) ──")
                        for idx, ev in enumerate(ev_list):
                            fl = []
                            if ev.active:
                                fl.append("ACT")
                            if ev.writable:
                                fl.append("WR")
                            if ev.stop_only:
                                fl.append("STOP")
                            if ev.nvm:
                                fl.append("NVM")
                            print(
                                f"        [{idx:02d}] 0x{ev.addr:04X} Z{ev.zone} {ev.name:<18s} "
                                f"{ev.dtype:<7s} [{','.join(fl) or 'RO':<16s}]  {ev.desc}"
                            )
                elif args.dump_od:
                    print(f"      ⚠ 未找到匹配板型 {ident.board_tag_str} 的外部 od_profile.json，可通过 --profile 指定。")
    else:
        print("\n  未检测到 PMSM SDK 自描述设备。")
        return 1
    return 0


def _run_od_check(rest: list[str]) -> int:
    import _od_profile as op

    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py od-check",
        description="校验声明式扩展包 (manifest.json + od_profile.json + telem_groups.json)，核对 app_dict.h 并生成 app_od_schema.h",
    )
    parser.add_argument("json_path", help="扩展包目录、manifest.json 或 od_profile.json 路径")
    parser.add_argument("--header", type=str, default=None, help="可选：核对固件 App/app_dict.h 中的 APP_DICT_REG_* 地址定义")
    parser.add_argument("--emit-schema", type=str, default=None, help="可选：自动生成 Config/app_od_schema.h (导出 APP_OD_SCHEMA_HASH)")
    args = parser.parse_args(rest)

    try:
        prof, manifest = op.load_extension_pack(args.json_path)
    except op.OdProfileError as e:
        print(f"✖ 校验失败: {e}")
        return 2

    ext_note = ""
    if manifest is not None:
        ext_note += f" | ExtID={manifest.ext_profile_id}"
    if prof.telem_groups_path is not None:
        ext_note += f" | TelemCustom={len(prof.telem_custom_defs)}"

    print(
        f"✓ 校验通过: {prof.board_tag} ({prof.board_name}) | fw={prof.fw_ver} | "
        f"域={len(prof.zones)} | 对象={len(prof.objects)} | Hash=0x{prof.schema_hash:08X}{ext_note}"
    )
    if args.header:
        issues = op.check_profile_against_dict_h(prof, args.header)
        if issues:
            print("✖ 与 C 头文件地址核对发现不一致:")
            for it in issues:
                print(f"  - {it}")
            return 3
        print(f"✓ 地址核对通过: 全部 {len(prof.objects)} 项均在 {args.header} 中定义")
    if args.emit_schema:
        out_p = op.emit_schema_header(prof, args.emit_schema)
        print(f"✓ 已生成契约指纹头文件: {out_p} (APP_OD_SCHEMA_HASH=0x{prof.schema_hash:08X}UL)")
    return 0


def _run_all_self_tests() -> int:
    import _bench_diag as bd
    import _od_profile as op
    import _ota_updater as ota
    import _param_ident as pi
    import _telem_proto as tp
    import _transport as tr
    from workbench import capabilities, trust_cache

    rc = bd.run_offline_self_test()
    if rc != 0:
        return rc
    print(tp.self_test())
    op.run_self_test()
    ota.run_self_test()
    print(tr.run_self_test())
    ok_pi, msg_pi = pi.run_offline_self_test()
    if not ok_pi:
        print(f"[FAIL] 参数辨识引擎离线自检失败: {msg_pi}")
        return 1
    print(f"[PASS] 参数辨识引擎离线自检通过 ({msg_pi})")
    print(trust_cache.run_self_test())
    print(capabilities.run_self_test())
    return 0


def _run_interactive_hub() -> int:
    import _bench_comm as bc

    while True:
        print(
            """
==================================================================
  PMSM SDK — 上位机工具箱 (TTL / RS-485 / USB-CDC)
==================================================================
  [1] Modbus RTU 交互控制台          (单口，不占 VOFA+/Debug 口)
  [2] Modbus RTU 帧诊断与链路压测    (单口，逐帧协议自检 / 压测)
  [3] 台架标定与分级功能验收         (默认单口：仅 Modbus，L0~L5)
  [4] 高频波形自动化采集             (双口：Modbus + USB-CDC, 32B/12ch)
  [5] 离线算法与协议自检             (零串口，极性/霍尔代数/32B二进制帧)
  [6] 桌面上位机 Workbench           (驾驶舱示波+CLI+只读日志 / 调参台 / 插件实验台)
  [q] 退出"""
        )
        try:
            raw = input("  请选择功能 [1~6 | q=退出]: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0

        if raw in ("q", "quit", "exit"):
            return 0
        if raw not in ("1", "2", "3", "4", "5", "6"):
            print("  无效输入，请输入 1~6 或 q 退出。")
            continue

        try:
            if raw == "1":
                import _modbus_cli as mcli

                mcli.run_console([], propagate_cancel=True)
            elif raw == "2":
                import _modbus_cli as mcli

                mcli.run_diag([], propagate_cancel=True)
            elif raw == "3":
                import _bench_suite as bs

                bs.main([], propagate_cancel=True)
            elif raw == "4":
                import _telem_capture as tc

                tc.main([], propagate_cancel=True)
            elif raw == "5":
                _run_all_self_tests()
            elif raw == "6":
                _run_workbench([])
        except bc.UserQuitError:
            continue
        except KeyboardInterrupt:
            print("\n  已中止当前子功能，返回主菜单。")
            continue

        try:
            cont = input("\n  按 Enter 返回主菜单 [q=退出]: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return 0
        if cont in ("q", "quit", "exit"):
            return 0


def main(argv: list[str] | None = None) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if not args:
        return _run_interactive_hub()

    cmd = args[0].lower()
    rest = args[1:]

    if cmd in ("-h", "--help", "help"):
        print(_USAGE)
        return 0
    if cmd in ("console", "c"):
        import _modbus_cli as mcli

        return mcli.run_console(rest)
    if cmd in ("diag", "d"):
        import _modbus_cli as mcli

        return mcli.run_diag(rest)
    if cmd in ("stress", "s"):
        import _modbus_cli as mcli

        if any(tok in ("-h", "--help") for tok in rest):
            return mcli.run_diag(rest)
        return mcli.run_diag(["--stress", *rest])
    if cmd in ("bench", "b"):
        import _bench_suite as bs

        return bs.main(rest)
    if cmd in ("telem", "t"):
        import _telem_capture as tc

        return tc.main(rest)
    if cmd in ("gui", "workbench", "wb", "g"):
        return _run_workbench(rest)
    if cmd in ("probe", "p"):
        return _run_probe(rest)
    if cmd in ("sim", "simulate"):
        import _sim_board as sb

        return sb.main(rest)
    if cmd in ("od-check", "od"):
        return _run_od_check(rest)
    if cmd in ("self-test", "selftest"):
        return _run_all_self_tests()
    if cmd in ("gui-verify", "verify-ui", "ui-test"):
        import _gui_verify as gv

        return gv.main(rest)

    print(f"未知子命令: '{args[0]}'\n")
    print(_USAGE)
    return 2


if __name__ == "__main__":
    sys.exit(main())
