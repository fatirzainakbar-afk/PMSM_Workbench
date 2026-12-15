#!/usr/bin/env python3
"""
PMSM Workbench — 跨平台软件 OTA 检查更新、下载校验与安装拉起引擎 (L0 零 Qt 依赖)
=================================================================================
设计职责：
  1. 拉取远端 `release_manifest.json`（默认指向 GitHub Releases latest，支持自定义 URL 或镜像前缀）；
  2. 严格 SemVer 版本比对，按当前操作系统与架构 (`darwin-arm64` / `win32-x64` 等) 匹配最优安装包；
  3. 流式分块下载至系统临时目录，支持中途取消、实时进度回调与强制 SHA256 完整性校验；
  4. 校验通过后按平台拉起更新：
     - Windows `installer` (`Setup.exe`): `/SILENT /CLOSEAPPLICATIONS /RESTARTAPPLICATIONS /NORESTART` 静默覆盖并自动重启；
     - Windows `portable` (`.zip`): 在资源管理器中定位选中压缩包；
     - macOS `dmg`: 冻结安装态自动拉起后台脱离脚本，以 `hdiutil -nobrowse` 静默挂载、`ditto` 原子替换 `.app`（含失败回滚）、自动卸载镜像并重启新版；只读卷/源码态优雅回退为 `open` 打开 `.dmg`。
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shlex
import ssl
import subprocess
import sys
import tempfile
import threading
from typing import Any, Callable
import urllib.error
import urllib.request

import _app_paths as ap

_SEMVER_RE = re.compile(r"^v?(\d+)\.(\d+)\.(\d+)(?:[-+].*)?$")
_SHA256_RE = re.compile(r"^[0-9a-fA-F]{64}$")


class OtaError(RuntimeError):
    """OTA 检查、下载或完整性校验失败异常。"""


@dataclass(frozen=True)
class OtaArtifact:
    kind: str           # "installer" | "dmg" | "portable"
    artifact: str       # filename
    size_bytes: int
    sha256: str
    download_url: str


@dataclass(frozen=True)
class UpdateInfo:
    app_name: str
    current_version: str
    latest_version: str
    tag: str
    published_at: str
    notes: str
    platform_key: str
    artifact: OtaArtifact
    release_page_url: str


@dataclass(frozen=True)
class UpdateCheckResult:
    status: str  # "update_available" | "up_to_date" | "no_platform_artifact" | "error"
    current_version: str
    latest_version: str = ""
    info: UpdateInfo | None = None
    error: str = ""


def parse_semver(ver: str) -> tuple[int, int, int] | None:
    m = _SEMVER_RE.match(str(ver or "").strip())
    if not m:
        return None
    return (int(m.group(1)), int(m.group(2)), int(m.group(3)))


def is_newer_version(remote_ver: str, local_ver: str) -> bool:
    rt = parse_semver(remote_ver)
    lt = parse_semver(local_ver)
    if rt is None or lt is None:
        return False
    return rt > lt


def norm_arch(machine: str | None = None) -> str:
    arch = (machine or platform.machine()).lower()
    if arch in ("amd64", "x86_64"):
        return "x64"
    if arch in ("aarch64", "arm64"):
        return "arm64"
    return arch


def current_platform_key(plat: str | None = None, machine: str | None = None) -> str:
    p = sys.platform if plat is None else plat
    return f"{p}-{norm_arch(machine)}"


def apply_mirror_url(url: str, mirror_prefix: str = "") -> str:
    """若配置了镜像加速前缀且目标为 github.com 链接，则拼接镜像前缀；其余 URL 原样返回。"""
    u = url.strip()
    mp = mirror_prefix.strip()
    if not mp or not u:
        return u
    if u.startswith(("https://github.com/", "http://github.com/")):
        if not mp.endswith("/"):
            mp += "/"
        return mp + u
    return u


def _build_ssl_context() -> ssl.SSLContext:
    try:
        import certifi  # type: ignore[import-not-found]

        return ssl.create_default_context(cafile=certifi.where())
    except Exception:
        pass
    ctx = ssl.create_default_context()
    # macOS 冻结应用可能继承构建机 Homebrew CA 路径，在无 Homebrew 的目标 Mac 上回退至系统 CA 证书束
    if sys.platform == "darwin":
        vp = ssl.get_default_verify_paths()
        if (not vp.cafile or not os.path.isfile(vp.cafile)) and os.path.isfile("/etc/ssl/cert.pem"):
            ctx.load_verify_locations(cafile="/etc/ssl/cert.pem")
    return ctx


def _urlopen(url: str, *, timeout_s: float) -> Any:
    req = urllib.request.Request(
        url,
        headers={"User-Agent": f"PMSM-Workbench/{ap.APP_VERSION}"},
    )
    if url.lower().startswith("https://"):
        return urllib.request.urlopen(req, timeout=timeout_s, context=_build_ssl_context())
    return urllib.request.urlopen(req, timeout=timeout_s)


def select_platform_artifact(
    manifest: dict[str, Any],
    *,
    plat: str | None = None,
    machine: str | None = None,
) -> tuple[str, OtaArtifact | None]:
    """从合并后的 release_manifest.json 中为当前操作系统/架构挑选最合适的安装包。"""
    p = sys.platform if plat is None else plat
    pkey = current_platform_key(p, machine)
    platforms = manifest.get("platforms")
    if not isinstance(platforms, dict):
        return pkey, None
    p_entry = platforms.get(pkey)
    if not isinstance(p_entry, dict):
        return pkey, None

    raw_items = p_entry.get("artifacts")
    if not isinstance(raw_items, list) or not raw_items:
        return pkey, None

    parsed: list[OtaArtifact] = []
    for item in raw_items:
        if not isinstance(item, dict):
            continue
        kind = str(item.get("kind", "")).strip().lower()
        name = str(item.get("artifact", "")).strip()
        sha = str(item.get("sha256", "")).strip().lower()
        url = str(item.get("download_url", "")).strip()
        size = int(item.get("size_bytes", 0) or 0)
        if not name or not url or not _SHA256_RE.match(sha):
            continue
        parsed.append(OtaArtifact(kind=kind, artifact=name, size_bytes=size, sha256=sha, download_url=url))

    if not parsed:
        return pkey, None

    prefer = ("installer", "portable") if p == "win32" else (("dmg", "portable") if p == "darwin" else ("portable",))
    for want in prefer:
        for art in parsed:
            if art.kind == want:
                return pkey, art
    return pkey, parsed[0]


def parse_manifest_dict(
    manifest: dict[str, Any],
    *,
    current_version: str = ap.APP_VERSION,
    plat: str | None = None,
    machine: str | None = None,
) -> UpdateCheckResult:
    if not isinstance(manifest, dict):
        return UpdateCheckResult("error", current_version, error="更新清单格式无效（根节点非 JSON 对象）")
    if int(manifest.get("schema_version", 0) or 0) != 1:
        return UpdateCheckResult("error", current_version, error=f"不支持的清单版本: {manifest.get('schema_version')!r}")

    latest_ver = str(manifest.get("version", "")).strip()
    if parse_semver(latest_ver) is None:
        return UpdateCheckResult("error", current_version, error=f"清单版本号非法: {latest_ver!r}")

    if not is_newer_version(latest_ver, current_version):
        return UpdateCheckResult("up_to_date", current_version, latest_version=latest_ver)

    pkey, art = select_platform_artifact(manifest, plat=plat, machine=machine)
    if art is None:
        return UpdateCheckResult(
            "no_platform_artifact",
            current_version,
            latest_version=latest_ver,
            error=f"远端 v{latest_ver} 未包含当前平台 ({pkey}) 的安装包。",
        )

    tag = str(manifest.get("tag", f"v{latest_ver}")).strip() or f"v{latest_ver}"
    rel_url = str(manifest.get("release_page_url", "")).strip() or f"{ap.RELEASES_PAGE_URL}/tag/{tag}"
    info = UpdateInfo(
        app_name=str(manifest.get("app_name", ap.APP_NAME)),
        current_version=current_version,
        latest_version=latest_ver,
        tag=tag,
        published_at=str(manifest.get("published_at", "")).strip(),
        notes=str(manifest.get("notes", "")).strip(),
        platform_key=pkey,
        artifact=art,
        release_page_url=rel_url,
    )
    return UpdateCheckResult("update_available", current_version, latest_version=latest_ver, info=info)


def check_for_updates(
    *,
    current_version: str = ap.APP_VERSION,
    manifest_url: str = "",
    mirror_prefix: str = "",
    timeout_s: float = 8.0,
) -> UpdateCheckResult:
    raw_url = manifest_url.strip() or ap.DEFAULT_OTA_MANIFEST_URL
    eff_url = apply_mirror_url(raw_url, mirror_prefix)
    try:
        with _urlopen(eff_url, timeout_s=timeout_s) as resp:
            payload = resp.read(512 * 1024)
        data = json.loads(payload.decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return UpdateCheckResult("error", current_version, error=f"HTTP {exc.code} 获取更新清单失败 ({eff_url})")
    except urllib.error.URLError as exc:
        return UpdateCheckResult("error", current_version, error=f"网络连接失败: {exc.reason}")
    except TimeoutError:
        return UpdateCheckResult("error", current_version, error="连接更新源超时，可检查网络或配置镜像加速前缀")
    except Exception as exc:
        return UpdateCheckResult("error", current_version, error=f"解析更新清单失败: {exc}")

    return parse_manifest_dict(data, current_version=current_version)


def ota_download_dir() -> Path:
    d = Path(tempfile.gettempdir()) / "pmsm_workbench_ota"
    d.mkdir(parents=True, exist_ok=True)
    return d


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fp:
        for chunk in iter(lambda: fp.read(65536), b""):
            h.update(chunk)
    return h.hexdigest().lower()


def download_and_verify(
    info: UpdateInfo,
    *,
    dest_dir: Path | None = None,
    mirror_prefix: str = "",
    timeout_s: float = 30.0,
    on_progress: Callable[[int, int], None] | None = None,
    cancel_evt: threading.Event | None = None,
) -> Path:
    """下载安装包并强制验证 SHA256（若本地已存在同版本且哈希一致的文件则直接复用）。"""
    out_dir = ota_download_dir() if dest_dir is None else Path(dest_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    final_path = out_dir / info.artifact.artifact
    part_path = out_dir / (info.artifact.artifact + ".part")
    expected_sha = info.artifact.sha256.lower()

    if final_path.is_file():
        if _sha256_file(final_path) == expected_sha:
            sz = final_path.stat().st_size
            if on_progress is not None:
                on_progress(sz, sz)
            return final_path
        final_path.unlink(missing_ok=True)

    eff_url = apply_mirror_url(info.artifact.download_url, mirror_prefix)
    hasher = hashlib.sha256()
    downloaded = 0
    total = info.artifact.size_bytes

    try:
        with _urlopen(eff_url, timeout_s=timeout_s) as resp:
            cl = resp.headers.get("Content-Length") if hasattr(resp, "headers") and resp.headers else None
            if cl and cl.isdigit():
                total = int(cl)
            with part_path.open("wb") as fp:
                while True:
                    if cancel_evt is not None and cancel_evt.is_set():
                        raise OtaError("用户已取消下载")
                    chunk = resp.read(65536)
                    if not chunk:
                        break
                    fp.write(chunk)
                    hasher.update(chunk)
                    downloaded += len(chunk)
                    if on_progress is not None:
                        on_progress(downloaded, total)
    except OtaError:
        part_path.unlink(missing_ok=True)
        raise
    except Exception as exc:
        part_path.unlink(missing_ok=True)
        raise OtaError(f"下载失败: {exc}") from exc

    actual_sha = hasher.hexdigest().lower()
    if actual_sha != expected_sha:
        part_path.unlink(missing_ok=True)
        raise OtaError(
            f"安装包 SHA256 校验失败，已删除损坏文件！\n期望: {expected_sha}\n实际: {actual_sha}"
        )

    part_path.replace(final_path)
    return final_path


def resolve_macos_app_bundle(executable: Path | None = None) -> Path | None:
    """从可执行文件路径解析所属 macOS `.app` 包根目录（非 `.app` 结构返回 `None`）。"""
    raw = Path(sys.executable if executable is None else executable)
    candidates = [raw]
    try:
        resolved = raw.resolve()
        if resolved != raw:
            candidates.append(resolved)
    except OSError:
        pass
    for exe in candidates:
        parts = exe.parents
        if len(parts) >= 3 and parts[0].name == "MacOS" and parts[1].name == "Contents" and parts[2].suffix == ".app":
            return parts[2]
    return None


def can_self_replace_macos_app(app_bundle: Path) -> bool:
    """判断 macOS `.app` 是否位于可安全原地静默替换的本地可写目录（排除只读挂载卷与 AppTranslocation）。"""
    if app_bundle.suffix != ".app" or not app_bundle.is_dir():
        return False
    try:
        resolved_str = str(app_bundle.resolve())
    except OSError:
        resolved_str = str(app_bundle)
    if resolved_str.startswith("/Volumes/") or "/AppTranslocation/" in resolved_str:
        return False
    parent = app_bundle.parent
    return os.access(parent, os.W_OK) and os.access(app_bundle, os.W_OK)


def build_macos_self_update_script(
    *,
    dmg_path: Path,
    target_app: Path,
    old_pid: int,
    app_bundle_name: str = "PMSM Workbench.app",
    relaunch: bool = True,
    cleanup_dmg: bool = True,
) -> str:
    """生成 macOS 无窗口静默挂载 DMG、ditto 原子替换 `.app`（含失败回滚）、自动卸载并重启新版的 POSIX 脚本。"""
    q_dmg = shlex.quote(str(dmg_path))
    q_target = shlex.quote(str(target_app))
    q_parent = shlex.quote(str(target_app.parent))
    q_app_name = shlex.quote(app_bundle_name)
    relaunch_flag = 1 if relaunch else 0
    cleanup_dmg_flag = 1 if cleanup_dmg else 0
    return f"""#!/bin/sh
set -u

OLD_PID={int(old_pid)}
DMG_PATH={q_dmg}
TARGET_APP={q_target}
PARENT_DIR={q_parent}
APP_NAME={q_app_name}
RELAUNCH={relaunch_flag}
CLEANUP_DMG={cleanup_dmg_flag}
STAGE_APP="$PARENT_DIR/.${{APP_NAME}}.ota_new.$$"
BAK_APP="$PARENT_DIR/.${{APP_NAME}}.ota_bak.$$"
MNT_DIR="$(mktemp -d /tmp/pmsm_ota_mnt.XXXXXX)"
SELF_SCRIPT="$0"
REPLACED=0
DETACHED=0

log() {{
    printf '[%s] %s\\n' "$(date '+%Y-%m-%d %H:%M:%S')" "$1"
}}

cleanup() {{
    if [ -n "${{MNT_DIR:-}}" ] && [ -d "$MNT_DIR" ]; then
        if [ "$DETACHED" -eq 0 ]; then
            hdiutil detach "$MNT_DIR" -force >/dev/null 2>&1 || true
        fi
        rmdir "$MNT_DIR" >/dev/null 2>&1 || true
    fi
    rm -rf "$STAGE_APP" >/dev/null 2>&1 || true
    if [ "$REPLACED" -eq 1 ]; then
        rm -rf "$BAK_APP" >/dev/null 2>&1 || true
        if [ "$CLEANUP_DMG" -eq 1 ]; then
            rm -f "$DMG_PATH" >/dev/null 2>&1 || true
        fi
    fi
    rm -f "$SELF_SCRIPT" >/dev/null 2>&1 || true
}}
trap cleanup EXIT

fail_fallback() {{
    log "ERROR: $1"
    if [ "$REPLACED" -eq 0 ] && [ -d "$BAK_APP" ] && [ ! -e "$TARGET_APP" ]; then
        log "Rolling back previous app bundle..."
        mv "$BAK_APP" "$TARGET_APP" >/dev/null 2>&1 || true
    fi
    if [ -n "${{MNT_DIR:-}}" ] && [ "$DETACHED" -eq 0 ]; then
        hdiutil detach "$MNT_DIR" -force >/dev/null 2>&1 || true
        DETACHED=1
    fi
    if [ "$RELAUNCH" -eq 1 ] && [ -f "$DMG_PATH" ]; then
        log "Falling back to manual DMG window: $DMG_PATH"
        open "$DMG_PATH" >/dev/null 2>&1 || true
    fi
    exit 1
}}

log "Starting PMSM Workbench macOS silent OTA replacement (old_pid=$OLD_PID)"

is_old_pid_alive() {{
    if ! kill -0 "$OLD_PID" 2>/dev/null; then
        return 1
    fi
    _st="$(ps -o state= -p "$OLD_PID" 2>/dev/null | tr -d '[:space:]')"
    case "$_st" in
        ""|Z*) return 1 ;;
        *) return 0 ;;
    esac
}}

# 1. Wait up to 15s for old process to exit cleanly
if [ "$OLD_PID" -gt 1 ]; then
    i=0
    while [ "$i" -lt 75 ]; do
        if ! is_old_pid_alive; then
            break
        fi
        sleep 0.2
        i=$((i + 1))
    done
    if is_old_pid_alive; then
        fail_fallback "Timed out waiting for old process $OLD_PID to exit"
    fi
fi

# 2. Headless mount DMG (-nobrowse avoids any Finder window or desktop disk icon)
log "Attaching DMG headlessly at $MNT_DIR"
if ! hdiutil attach -nobrowse -readonly -noverify -mountpoint "$MNT_DIR" "$DMG_PATH" </dev/null >/dev/null; then
    fail_fallback "hdiutil attach failed for $DMG_PATH"
fi

SRC_APP="$MNT_DIR/$APP_NAME"
if [ ! -d "$SRC_APP" ]; then
    SRC_APP=""
    for cand in "$MNT_DIR"/*.app; do
        if [ -d "$cand" ]; then
            SRC_APP="$cand"
            break
        fi
    done
fi
if [ -z "$SRC_APP" ] || [ ! -d "$SRC_APP" ]; then
    fail_fallback "No .app bundle found inside DMG"
fi

# 3. Copy new .app into sibling staging path on same filesystem via ditto
log "Staging new bundle via ditto: $SRC_APP -> $STAGE_APP"
rm -rf "$STAGE_APP"
if ! ditto "$SRC_APP" "$STAGE_APP"; then
    fail_fallback "ditto copy failed"
fi

# 4. Detach DMG right after ditto completes
log "Detaching DMG"
hdiutil detach "$MNT_DIR" -force >/dev/null 2>&1 || true
DETACHED=1

# 5. Atomic swap with automatic rollback protection
log "Swapping bundle atomically: $TARGET_APP"
rm -rf "$BAK_APP"
if ! mv "$TARGET_APP" "$BAK_APP"; then
    fail_fallback "Failed to move existing app to backup path"
fi
if ! mv "$STAGE_APP" "$TARGET_APP"; then
    mv "$BAK_APP" "$TARGET_APP" >/dev/null 2>&1 || true
    fail_fallback "Failed to move staged app into target path (rolled back)"
fi
REPLACED=1

# 6. Clear quarantine xattr and refresh bundle mtime for LaunchServices
xattr -dr com.apple.quarantine "$TARGET_APP" >/dev/null 2>&1 || true
touch "$TARGET_APP" >/dev/null 2>&1 || true

# 7. Clean up backup and consumed DMG
rm -rf "$BAK_APP" >/dev/null 2>&1 || true
if [ "$CLEANUP_DMG" -eq 1 ]; then
    rm -f "$DMG_PATH" >/dev/null 2>&1 || true
fi

# 8. Relaunch updated application cleanly
if [ "$RELAUNCH" -eq 1 ]; then
    log "Relaunching updated app: $TARGET_APP"
    open "$TARGET_APP" >/dev/null 2>&1 || true
fi
log "Silent OTA replacement completed successfully."
exit 0
"""


def _launch_macos_silent_dmg_updater(dmg_path: Path, target_app: Path) -> None:
    """将 macOS 静默替换脚本落盘并以脱离会话启动，过程日志写入用户配置目录。"""
    script_text = build_macos_self_update_script(
        dmg_path=dmg_path,
        target_app=target_app,
        old_pid=os.getpid(),
        app_bundle_name=target_app.name,
        relaunch=True,
        cleanup_dmg=True,
    )
    script_path = Path(tempfile.gettempdir()) / f"pmsm_ota_apply_{os.getpid()}.sh"
    script_path.write_text(script_text, encoding="utf-8")
    os.chmod(script_path, 0o700)

    log_dir = ap.user_config_dir()
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / "last_ota_update.log"
    with log_path.open("wb") as log_fp:
        subprocess.Popen(
            ["/bin/sh", str(script_path)],
            stdin=subprocess.DEVNULL,
            stdout=log_fp,
            stderr=log_fp,
            start_new_session=True,
            close_fds=True,
        )


def launch_installer(installer_path: Path, kind: str) -> None:
    """跨平台拉起已校验通过的安装包（调用前主窗体须已完成电机安全停机并释放串口）。"""
    p = Path(installer_path)
    if not p.is_file():
        raise OtaError(f"安装包文件不存在: {p}")

    if sys.platform == "win32":
        if kind == "installer":
            flags = getattr(subprocess, "DETACHED_PROCESS", 0) | getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
            subprocess.Popen(
                [
                    str(p),
                    "/SILENT",
                    "/CLOSEAPPLICATIONS",
                    "/RESTARTAPPLICATIONS",
                    "/NORESTART",
                ],
                creationflags=flags,
                close_fds=True,
            )
            return
        subprocess.Popen(["explorer", f"/select,{p}"])
        return

    if sys.platform == "darwin":
        if kind == "dmg" and ap.is_frozen():
            target_app = resolve_macos_app_bundle()
            if target_app is not None and can_self_replace_macos_app(target_app):
                _launch_macos_silent_dmg_updater(p, target_app)
                return
        subprocess.Popen(["open", str(p)])
        return

    subprocess.Popen(["xdg-open", str(p.parent)])


def run_self_test() -> None:
    """零联网离线自检：覆盖 SemVer 比对、双平台产物选择、镜像重写、SHA256 校验与篡改拦截。"""
    assert parse_semver("v1.2.3") == (1, 2, 3)
    assert is_newer_version("1.1.0", "1.0.0")
    assert is_newer_version("2.0.0", "1.9.9")
    assert not is_newer_version("1.1.0", "1.1.0")
    assert not is_newer_version("1.0.9", "1.1.0")

    assert apply_mirror_url("https://github.com/a/b", "https://mirror.example") == "https://mirror.example/https://github.com/a/b"
    assert apply_mirror_url("http://192.168.1.5/m.json", "https://mirror.example") == "http://192.168.1.5/m.json"

    with tempfile.TemporaryDirectory() as td:
        td_p = Path(td)
        fake_pkg = td_p / "PMSM_Workbench-v1.2.0-Windows-x64-Setup.exe"
        fake_pkg.write_bytes(b"PMSM_FAKE_INSTALLER_PAYLOAD_V120")
        good_sha = _sha256_file(fake_pkg)

        manifest = {
            "schema_version": 1,
            "app_name": "PMSM Workbench",
            "version": "1.2.0",
            "tag": "v1.2.0",
            "published_at": "2026-12-15T00:00:00Z",
            "notes": "- 修复测试项\n- 新增功能",
            "platforms": {
                "win32-x64": {
                    "platform": "win32",
                    "arch": "x64",
                    "artifacts": [
                        {
                            "kind": "portable",
                            "artifact": "PMSM_Workbench-v1.2.0-Windows-x64-Portable.zip",
                            "size_bytes": 100,
                            "sha256": "0" * 64,
                            "download_url": "https://example.invalid/portable.zip",
                        },
                        {
                            "kind": "installer",
                            "artifact": fake_pkg.name,
                            "size_bytes": fake_pkg.stat().st_size,
                            "sha256": good_sha,
                            "download_url": fake_pkg.as_uri(),
                        },
                    ],
                },
                "darwin-arm64": {
                    "platform": "darwin",
                    "arch": "arm64",
                    "artifacts": [
                        {
                            "kind": "dmg",
                            "artifact": "PMSM_Workbench-v1.2.0-macOS-arm64.dmg",
                            "size_bytes": 200,
                            "sha256": good_sha,
                            "download_url": fake_pkg.as_uri(),
                        },
                    ],
                },
            },
        }

        # Windows 优先选择 installer 而非 portable
        res_win = parse_manifest_dict(manifest, current_version="1.1.0", plat="win32", machine="AMD64")
        assert res_win.status == "update_available" and res_win.info is not None
        assert res_win.info.artifact.kind == "installer"

        # macOS 选择 dmg
        res_mac = parse_manifest_dict(manifest, current_version="1.1.0", plat="darwin", machine="arm64")
        assert res_mac.status == "update_available" and res_mac.info is not None
        assert res_mac.info.artifact.kind == "dmg"

        # 同版本返回 up_to_date
        assert parse_manifest_dict(manifest, current_version="1.2.0", plat="win32", machine="AMD64").status == "up_to_date"

        # 正常下载 + SHA256 通过
        dl_dir = td_p / "dl"
        got = download_and_verify(res_win.info, dest_dir=dl_dir)
        assert got.is_file() and _sha256_file(got) == good_sha

        # 篡改 SHA256 必须拦截并清理 .part
        bad_art = OtaArtifact(
            kind="installer",
            artifact="tampered.exe",
            size_bytes=fake_pkg.stat().st_size,
            sha256="f" * 64,
            download_url=fake_pkg.as_uri(),
        )
        bad_info = UpdateInfo(
            app_name="PMSM Workbench",
            current_version="1.1.0",
            latest_version="1.2.0",
            tag="v1.2.0",
            published_at="",
            notes="",
            platform_key="win32-x64",
            artifact=bad_art,
            release_page_url="",
        )
        caught = False
        try:
            download_and_verify(bad_info, dest_dir=dl_dir)
        except OtaError:
            caught = True
        assert caught and not (dl_dir / "tampered.exe").exists() and not (dl_dir / "tampered.exe.part").exists()

        # macOS .app 路径解析、可替换性守卫与脱离脚本语法检查
        fake_app = td_p / "PMSM Workbench.app"
        fake_exe = fake_app / "Contents" / "MacOS" / "PMSM Workbench"
        fake_exe.parent.mkdir(parents=True, exist_ok=True)
        fake_exe.write_bytes(b"bin")
        assert resolve_macos_app_bundle(fake_exe) == fake_app
        assert resolve_macos_app_bundle(td_p / "python3") is None
        assert can_self_replace_macos_app(fake_app)
        assert not can_self_replace_macos_app(Path("/Volumes/PMSM/PMSM Workbench.app"))
        sh_txt = build_macos_self_update_script(
            dmg_path=td_p / "PMSM Workbench v1.2.0.dmg",
            target_app=fake_app,
            old_pid=0,
            relaunch=False,
            cleanup_dmg=True,
        )
        assert "hdiutil attach -nobrowse" in sh_txt and "ditto" in sh_txt and "fail_fallback" in sh_txt
        if sys.platform != "win32":
            sh_check = subprocess.run(["/bin/sh", "-n"], input=sh_txt, text=True, capture_output=True)
            assert sh_check.returncode == 0, f"Shell syntax error: {sh_check.stderr}"

    print("OTA_UPDATER_SELF_TEST_PASS (SemVer + 双平台产物优选 + 镜像重写 + SHA256 校验 + macOS 静默替换脚本校验)")
