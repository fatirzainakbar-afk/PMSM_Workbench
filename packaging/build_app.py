#!/usr/bin/env python3
"""
PMSM Workbench — 跨平台独立桌面软件一键打包脚本 (macOS .app/.dmg & Windows Setup.exe/.zip)
============================================================================================
特点：
  1. 中间产物与成品默认输出至系统临时目录 `/tmp/pmsm_build/workbench_dist`（或 `--out-dir`），绝不污染 Git 仓库；
  2. 默认收集本仓库 `profiles/*.json`（公开示例字典）内置进软件只读资源；
     自有私有板卡字典可通过 `--profile <path>` 按需注入内部定制包，绝不硬耦合进公开仓库；
  3. macOS 产出 `PMSM Workbench.app` 与 `.dmg`；
     Windows 产出免安装便携 `.zip`，若检测到 Inno Setup (`iscc`) 则自动额外产出标准 `Setup.exe` 安装包；
  4. 输出带 SHA256 的 `manifest-<platform>-<arch>.json` 与 `release_manifest.json`（供 CI 合并与后续 OTA 使用）。

前置条件（建议使用独立打包虚拟环境，推荐 Python 3.12）：
  pip install -r packaging/requirements.txt pyinstaller

用法：
  python packaging/build_app.py
  python packaging/build_app.py --out-dir ~/Desktop/PMSM_Release
  python packaging/build_app.py --profile /path/to/my_board_od_profile.json
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile

if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

PKG_DIR = Path(__file__).resolve().parent
REPO_ROOT = PKG_DIR.parent
APP_DIR = REPO_ROOT / "app"

sys.path.insert(0, str(APP_DIR))
import _app_paths as ap  # noqa: E402
import _od_profile as op  # noqa: E402


def _default_out_dir() -> Path:
    return Path(tempfile.gettempdir()) / "pmsm_build" / "workbench_dist"


def _norm_arch() -> str:
    arch = platform.machine().lower()
    if arch in ("amd64", "x86_64"):
        return "x64"
    return arch


def _find_iscc() -> str | None:
    found = shutil.which("iscc") or shutil.which("ISCC")
    if found:
        return found
    if sys.platform == "win32":
        for env_key in ("ProgramFiles(x86)", "ProgramFiles", "LOCALAPPDATA"):
            base = os.environ.get(env_key)
            if not base:
                continue
            cand = Path(base) / "Inno Setup 6" / "ISCC.exe"
            if cand.is_file():
                return str(cand)
    return None


def _ensure_rtt_bridge_binary(*, skip_build: bool = False) -> Path | None:
    """定位或自动编译内置高速 Rust SWD RTT 桥接二进制 (`pmsm-rtt-bridge[.exe]`)。"""
    exe_name = "pmsm-rtt-bridge.exe" if sys.platform == "win32" else "pmsm-rtt-bridge"
    manifest = REPO_ROOT / "rtt_bridge" / "Cargo.toml"
    release_bin = REPO_ROOT / "rtt_bridge" / "target" / "release" / exe_name
    if not manifest.is_file():
        return release_bin if release_bin.is_file() else None
    if skip_build:
        return release_bin if release_bin.is_file() else None

    cargo = shutil.which("cargo")
    if not cargo:
        cand = Path.home() / ".cargo" / "bin" / ("cargo.exe" if sys.platform == "win32" else "cargo")
        if cand.is_file():
            cargo = str(cand)
    if cargo:
        print("  + 编译内置高速 Rust SWD RTT 桥接器 (pmsm-rtt-bridge)...")
        subprocess.run(
            [cargo, "build", "--release", "--manifest-path", str(manifest)],
            check=True,
        )
    elif release_bin.is_file():
        print(f"  + 复用已有 RTT 桥接二进制: {release_bin}")
    else:
        print("[WARN] 未检测到 cargo 且无预编译 pmsm-rtt-bridge，打包产物将不包含内置 SWD RTT 桥。")
    return release_bin if release_bin.is_file() else None


def _collect_profiles(stage_dir: Path, extra_profiles: list[Path], *, no_default_profiles: bool) -> list[Path]:
    """收集仓库 `profiles/*.json` 与用户通过 `--profile` 显式传入的字典并做严格校验。"""
    stage_dir.mkdir(parents=True, exist_ok=True)
    candidates: list[Path] = []
    # 用户显式传入的 --profile 优先级高于默认 profiles/，允许按需覆盖
    candidates.extend(extra_profiles)
    if not no_default_profiles:
        repo_profiles = REPO_ROOT / "profiles"
        if repo_profiles.is_dir():
            candidates.extend(sorted(repo_profiles.glob("*.json")))

    copied: list[Path] = []
    seen_tags: set[str] = set()
    for src in candidates:
        if not src.is_file():
            print(f"[WARN] 跳过不存在的字典文件: {src}")
            continue
        try:
            prof = op.load_od_profile(src)
        except op.OdProfileError as exc:
            print(f"[WARN] 跳过非法 od_profile.json ({src}): {exc}")
            continue
        tag = prof.board_tag
        if tag in seen_tags:
            continue
        seen_tags.add(tag)
        dst = stage_dir / f"{tag}_od_profile.json"
        shutil.copy2(src, dst)
        copied.append(dst)
        print(f"  + 内置字典: {dst.name}  ({prof.board_name}, fw={prof.fw_ver}, Hash=0x{prof.schema_hash:08X})")
    return copied


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fp:
        for chunk in iter(lambda: fp.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def _artifact_entry(path: Path, kind: str) -> dict[str, object]:
    return {
        "kind": kind,
        "artifact": path.name,
        "size_bytes": path.stat().st_size,
        "sha256": _sha256_file(path),
    }


def _package_artifacts(
    dist_dir: Path,
    out_dir: Path,
    *,
    make_dmg: bool,
    make_installer: bool,
) -> list[dict[str, object]]:
    arch = _norm_arch()
    ver = ap.APP_VERSION
    artifacts: list[dict[str, object]] = []

    if sys.platform == "darwin":
        app_bundle = dist_dir / "PMSM Workbench.app"
        if not app_bundle.is_dir():
            raise FileNotFoundError(f"未找到 macOS 应用包: {app_bundle}")
        if make_dmg and shutil.which("hdiutil"):
            dmg_path = out_dir / f"PMSM_Workbench-v{ver}-macOS-{arch}.dmg"
            if dmg_path.exists():
                dmg_path.unlink()
            dmg_stage = out_dir / "_dmg_stage"
            if dmg_stage.exists():
                shutil.rmtree(dmg_stage)
            dmg_stage.mkdir(parents=True)
            shutil.copytree(app_bundle, dmg_stage / app_bundle.name, symlinks=True)
            os.symlink("/Applications", dmg_stage / "Applications")
            subprocess.run(
                [
                    "hdiutil",
                    "create",
                    "-volname",
                    f"PMSM Workbench v{ver}",
                    "-srcfolder",
                    str(dmg_stage),
                    "-ov",
                    "-format",
                    "UDZO",
                    str(dmg_path),
                ],
                check=True,
            )
            shutil.rmtree(dmg_stage, ignore_errors=True)
            artifacts.append(_artifact_entry(dmg_path, "dmg"))
            return artifacts

        zip_base = out_dir / f"PMSM_Workbench-v{ver}-macOS-{arch}"
        archive = Path(shutil.make_archive(str(zip_base), "zip", root_dir=dist_dir, base_dir=app_bundle.name))
        artifacts.append(_artifact_entry(archive, "portable"))
        return artifacts

    if sys.platform == "win32":
        win_dir = dist_dir / "PMSM_Workbench"
        if not win_dir.is_dir():
            raise FileNotFoundError(f"未找到 Windows 成品目录: {win_dir}")
        zip_base = out_dir / f"PMSM_Workbench-v{ver}-Windows-{arch}-Portable"
        zip_path = Path(shutil.make_archive(str(zip_base), "zip", root_dir=dist_dir, base_dir=win_dir.name))
        artifacts.append(_artifact_entry(zip_path, "portable"))

        iss_script = PKG_DIR / "pmsm_workbench.iss"
        iscc = _find_iscc() if make_installer else None
        if iscc and iss_script.is_file():
            setup_base = f"PMSM_Workbench-v{ver}-Windows-{arch}-Setup"
            ico_path = APP_DIR / "workbench" / "assets" / "app_icon.ico"
            cmd = [
                iscc,
                f"/DAppVersion={ver}",
                f"/DSourceDir={win_dir}",
                f"/DOutputDir={out_dir}",
                f"/DOutputBaseFilename={setup_base}",
            ]
            if ico_path.is_file():
                cmd.append(f"/DIconFile={ico_path}")
            cmd.append(str(iss_script))
            print("  + 调用 Inno Setup 生成 Windows 标准安装程序...")
            subprocess.run(cmd, check=True)
            setup_exe = out_dir / f"{setup_base}.exe"
            if setup_exe.is_file():
                artifacts.insert(0, _artifact_entry(setup_exe, "installer"))
        elif make_installer:
            print("[INFO] 未检测到 Inno Setup (iscc)，已仅输出绿色免安装 Portable.zip。")
        return artifacts

    linux_dir = dist_dir / "PMSM_Workbench"
    tar_base = out_dir / f"PMSM_Workbench-v{ver}-Linux-{arch}"
    tar_path = Path(shutil.make_archive(str(tar_base), "gztar", root_dir=dist_dir, base_dir=linux_dir.name))
    artifacts.append(_artifact_entry(tar_path, "portable"))
    return artifacts


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="构建 PMSM Workbench 独立桌面软件包 (macOS / Windows)")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=_default_out_dir(),
        help="构建与成品输出目录（默认系统临时目录 /tmp/pmsm_build/workbench_dist）",
    )
    parser.add_argument(
        "--profile",
        type=Path,
        action="append",
        default=[],
        help="额外内置的 od_profile.json 路径（可多次传入，优先级高于仓库默认 profiles/）",
    )
    parser.add_argument(
        "--no-default-profiles",
        action="store_true",
        help="不自动打包仓库 profiles/ 下的默认字典（仅打包 --profile 传入项）",
    )
    parser.add_argument("--no-dmg", action="store_true", help="macOS 下仅输出 .zip 而不生成 .dmg")
    parser.add_argument("--no-installer", action="store_true", help="Windows 下跳过 Inno Setup 仅输出便携 .zip")
    parser.add_argument("--skip-archive", action="store_true", help="仅生成解包目录/.app，不压缩分发包")
    parser.add_argument("--skip-rtt-build", action="store_true", help="跳过重新编译 rtt_bridge（若已有 release 产物仍自动打入）")
    args = parser.parse_args(argv)

    if importlib.util.find_spec("PyInstaller") is None:
        print("错误: 当前 Python 环境未安装 PyInstaller。")
        print("建议新建独立打包环境（推荐 Python 3.12）后执行：")
        print(f"  pip install -r {PKG_DIR / 'requirements.txt'} pyinstaller")
        return 2

    out_dir = args.out_dir.expanduser().resolve()
    work_dir = out_dir / "build"
    dist_dir = out_dir / "dist"
    stage_profiles = out_dir / "_staged_profiles"

    for d in (work_dir, dist_dir, stage_profiles):
        if d.exists():
            shutil.rmtree(d)
    out_dir.mkdir(parents=True, exist_ok=True)

    arch = _norm_arch()
    print(f"=== 构建 {ap.APP_NAME} v{ap.APP_VERSION} ({sys.platform} / {arch}) ===")
    print("1/3 归集内置板卡 od_profile.json...")
    profiles = _collect_profiles(
        stage_profiles,
        list(args.profile),
        no_default_profiles=args.no_default_profiles,
    )
    if not profiles:
        print("[WARN] 未发现任何内置 od_profile.json（用户仍可在软件内手动载入）。")

    env = os.environ.copy()
    env["PMSM_BUNDLED_PROFILES_DIR"] = str(stage_profiles)
    rtt_bin = _ensure_rtt_bridge_binary(skip_build=args.skip_rtt_build)
    if rtt_bin is not None:
        env["PMSM_BUNDLED_RTT_BRIDGE"] = str(rtt_bin)
        print(f"  + 内置高速 RTT 桥接: {rtt_bin.name} ({rtt_bin.stat().st_size / (1024 * 1024):.1f} MB)")

    spec_file = PKG_DIR / "pmsm_workbench.spec"
    cmd = [
        sys.executable,
        "-m",
        "PyInstaller",
        "--noconfirm",
        "--clean",
        "--workpath",
        str(work_dir),
        "--distpath",
        str(dist_dir),
        str(spec_file),
    ]
    print("2/3 调用 PyInstaller 构建独立应用...")
    subprocess.run(cmd, check=True, env=env)

    if not args.skip_archive:
        print("3/3 封装分发安装包并计算 SHA256...")
        artifacts = _package_artifacts(
            dist_dir,
            out_dir,
            make_dmg=not args.no_dmg,
            make_installer=not args.no_installer,
        )
        plat_key = f"{sys.platform}-{arch}"
        plat_manifest = {
            "app_name": ap.APP_NAME,
            "version": ap.APP_VERSION,
            "platform": sys.platform,
            "arch": arch,
            "built_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "artifacts": artifacts,
        }
        (out_dir / f"manifest-{plat_key}.json").write_text(
            json.dumps(plat_manifest, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        primary = artifacts[0]
        compat_manifest = {
            "app_name": ap.APP_NAME,
            "version": ap.APP_VERSION,
            "platform": sys.platform,
            "arch": arch,
            "artifact": primary["artifact"],
            "size_bytes": primary["size_bytes"],
            "sha256": primary["sha256"],
            "artifacts": artifacts,
        }
        (out_dir / "release_manifest.json").write_text(
            json.dumps(compat_manifest, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        for item in artifacts:
            sz_mb = int(item["size_bytes"]) / (1024 * 1024)
            print(f"✓ 成品已生成: {out_dir / str(item['artifact'])} ({item['kind']}, {sz_mb:.1f} MB)")
            print(f"  SHA256    : {item['sha256']}")
    else:
        print(f"✓ 独立应用已生成于: {dist_dir}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
