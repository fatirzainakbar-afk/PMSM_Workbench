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
import shutil
import ssl
import subprocess
import sys
import tempfile
import threading
import time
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


_LOCAL_HTTPS_PROXY_RE = re.compile(
    r"^https://(127\.0\.0\.1|localhost|\[::1\])(?::(\d+))?(?:/.*)?$",
    re.IGNORECASE,
)
_SOCKS_SCHEME_RE = re.compile(r"^(socks4a?|socks5h?|socks)://(.+)$", re.IGNORECASE)
_CURL_STATUS_MARKER = b"\n__PMSM_HTTP_CODE__:"


def _http_headers(accept: str = "application/json, */*;q=0.8") -> dict[str, str]:
    return {
        "User-Agent": f"PMSM-Workbench/{ap.APP_VERSION}",
        "Accept": accept,
    }


def _normalize_socks_for_curl(proxy_url: str) -> str:
    """将 Windows 注册表或 WinHTTP 返回的 socks/socks4 代理统一规范为 curl 可用的 socks5h://。"""
    m = _SOCKS_SCHEME_RE.match(proxy_url.strip())
    if not m:
        return proxy_url.strip()
    scheme = m.group(1).lower()
    hostport = m.group(2).strip().rstrip("/")
    if scheme in ("socks", "socks4", "socks5"):
        return f"socks5h://{hostport}"
    return f"{scheme}://{hostport}"


def normalize_proxies_for_urllib(raw_proxies: dict[str, str]) -> tuple[dict[str, str], str | None]:
    """清洗 urllib 代理映射：修复 Windows 本地 https:// 代理 scheme 误判，并分离 urllib 不支持的 SOCKS 代理。"""
    clean: dict[str, str] = {}
    socks_proxy: str | None = None
    for k, v in raw_proxies.items():
        key = str(k or "").strip().lower()
        val = str(v or "").strip()
        if not key or not val:
            continue
        if _SOCKS_SCHEME_RE.match(val):
            if socks_proxy is None or key in ("https", "http", "all"):
                socks_proxy = _normalize_socks_for_curl(val)
            continue
        if key == "socks":
            if "://" not in val:
                socks_proxy = f"socks5h://{val.rstrip('/')}"
            else:
                socks_proxy = _normalize_socks_for_curl(val)
            continue
        m_loc = _LOCAL_HTTPS_PROXY_RE.match(val)
        if m_loc:
            host = m_loc.group(1)
            port = m_loc.group(2)
            val = f"http://{host}:{port}" if port else f"http://{host}"
        elif "://" not in val:
            val = f"http://{val}"
        if key in ("http", "https", "ftp"):
            clean[key] = val
    return clean, socks_proxy


def parse_winhttp_proxy_string(proxy_str: str) -> str | None:
    """解析 Windows WinHTTP / IE 代理配置串（兼容 PAC 返回的 PROXY/SOCKS 与注册表多协议串）。"""
    raw = str(proxy_str or "").strip()
    if not raw or raw.upper() == "DIRECT":
        return None

    # 1. PAC / WinHTTP 格式："PROXY 127.0.0.1:7890; DIRECT" 或 "SOCKS5 127.0.0.1:7891"
    http_cand: str | None = None
    socks_cand: str | None = None
    for part in raw.split(";"):
        tok = part.strip()
        if not tok or tok.upper() == "DIRECT":
            continue
        upper = tok.upper()
        if upper.startswith(("PROXY ", "HTTP ", "HTTPS ")):
            addr = tok.split(None, 1)[1].strip()
            if addr:
                http_cand = addr if "://" in addr else f"http://{addr}"
                break
        if upper.startswith(("SOCKS ", "SOCKS4 ", "SOCKS5 ")):
            addr = tok.split(None, 1)[1].strip()
            if addr and socks_cand is None:
                socks_cand = _normalize_socks_for_curl(addr if "://" in addr else f"socks://{addr}")
            continue
        if "=" in tok:
            proto, addr = tok.split("=", 1)
            p_low = proto.strip().lower()
            a_str = addr.strip()
            if not a_str:
                continue
            if p_low == "https":
                m_loc = _LOCAL_HTTPS_PROXY_RE.match(a_str)
                if m_loc:
                    h, pt = m_loc.group(1), m_loc.group(2)
                    http_cand = f"http://{h}:{pt}" if pt else f"http://{h}"
                else:
                    http_cand = a_str if "://" in a_str else f"http://{a_str}"
                break
            if p_low == "http" and http_cand is None:
                http_cand = a_str if "://" in a_str else f"http://{a_str}"
            elif p_low.startswith("socks") and socks_cand is None:
                socks_cand = _normalize_socks_for_curl(a_str if "://" in a_str else f"socks://{a_str}")
            continue
        # 裸 host:port
        if ":" in tok and " " not in tok and http_cand is None:
            m_loc = _LOCAL_HTTPS_PROXY_RE.match(tok)
            if m_loc:
                h, pt = m_loc.group(1), m_loc.group(2)
                http_cand = f"http://{h}:{pt}" if pt else f"http://{h}"
            else:
                http_cand = tok if "://" in tok else f"http://{tok}"
    return http_cand or socks_cand


def _resolve_windows_native_proxy(url: str) -> str | None:
    """Windows 专用：通过 WinHTTP API 解析系统代理与 PAC 自动配置脚本，与 Edge/Chrome 保持一致。"""
    if sys.platform != "win32":
        return None
    try:
        import ctypes
        from ctypes import wintypes

        class _WinHttpCurrentUserIEProxyConfig(ctypes.Structure):
            _fields_ = [
                ("fAutoDetect", wintypes.BOOL),
                ("lpszAutoConfigUrl", wintypes.LPWSTR),
                ("lpszProxy", wintypes.LPWSTR),
                ("lpszProxyBypass", wintypes.LPWSTR),
            ]

        class _WinHttpAutoProxyOptions(ctypes.Structure):
            _fields_ = [
                ("dwFlags", wintypes.DWORD),
                ("dwAutoDetectFlags", wintypes.DWORD),
                ("lpszAutoConfigUrl", wintypes.LPCWSTR),
                ("lpvReserved", ctypes.c_void_p),
                ("dwReserved", wintypes.DWORD),
                ("fAutoLogonIfChallenged", wintypes.BOOL),
            ]

        class _WinHttpProxyInfo(ctypes.Structure):
            _fields_ = [
                ("dwAccessType", wintypes.DWORD),
                ("lpszProxy", wintypes.LPWSTR),
                ("lpszProxyBypass", wintypes.LPWSTR),
            ]

        winhttp = ctypes.windll.winhttp
        kernel32 = ctypes.windll.kernel32
        kernel32.GlobalFree.argtypes = [ctypes.c_void_p]
        kernel32.GlobalFree.restype = ctypes.c_void_p

        winhttp.WinHttpGetIEProxyConfigForCurrentUser.argtypes = [
            ctypes.POINTER(_WinHttpCurrentUserIEProxyConfig),
        ]
        winhttp.WinHttpGetIEProxyConfigForCurrentUser.restype = wintypes.BOOL

        winhttp.WinHttpOpen.argtypes = [
            wintypes.LPCWSTR,
            wintypes.DWORD,
            wintypes.LPCWSTR,
            wintypes.LPCWSTR,
            wintypes.DWORD,
        ]
        winhttp.WinHttpOpen.restype = ctypes.c_void_p

        winhttp.WinHttpGetProxyForUrl.argtypes = [
            ctypes.c_void_p,
            wintypes.LPCWSTR,
            ctypes.POINTER(_WinHttpAutoProxyOptions),
            ctypes.POINTER(_WinHttpProxyInfo),
        ]
        winhttp.WinHttpGetProxyForUrl.restype = wintypes.BOOL

        winhttp.WinHttpCloseHandle.argtypes = [ctypes.c_void_p]
        winhttp.WinHttpCloseHandle.restype = wintypes.BOOL

        ie_cfg = _WinHttpCurrentUserIEProxyConfig()
        if not winhttp.WinHttpGetIEProxyConfigForCurrentUser(ctypes.byref(ie_cfg)):
            return None

        resolved: str | None = None
        try:
            auto_url = ie_cfg.lpszAutoConfigUrl or ""
            static_proxy = ie_cfg.lpszProxy or ""
            if auto_url or ie_cfg.fAutoDetect:
                h_sess = winhttp.WinHttpOpen(
                    f"PMSM-Workbench/{ap.APP_VERSION}",
                    1,  # WINHTTP_ACCESS_TYPE_NO_PROXY
                    None,
                    None,
                    0,
                )
                if h_sess:
                    try:
                        opts = _WinHttpAutoProxyOptions()
                        opts.dwFlags = (0x00000002 if auto_url else 0) | (0x00000001 if ie_cfg.fAutoDetect else 0)
                        opts.dwAutoDetectFlags = 0x00000001 | 0x00000002  # DHCP | DNS_A
                        opts.lpszAutoConfigUrl = auto_url if auto_url else None
                        opts.fAutoLogonIfChallenged = True
                        pinfo = _WinHttpProxyInfo()
                        if winhttp.WinHttpGetProxyForUrl(h_sess, url, ctypes.byref(opts), ctypes.byref(pinfo)):
                            try:
                                if pinfo.dwAccessType == 3 and pinfo.lpszProxy:  # WINHTTP_ACCESS_TYPE_NAMED_PROXY
                                    resolved = parse_winhttp_proxy_string(pinfo.lpszProxy)
                            finally:
                                if pinfo.lpszProxy:
                                    kernel32.GlobalFree(ctypes.cast(pinfo.lpszProxy, ctypes.c_void_p))
                                if pinfo.lpszProxyBypass:
                                    kernel32.GlobalFree(ctypes.cast(pinfo.lpszProxyBypass, ctypes.c_void_p))
                    finally:
                        winhttp.WinHttpCloseHandle(h_sess)
            if resolved is None and static_proxy:
                resolved = parse_winhttp_proxy_string(static_proxy)
            return resolved
        finally:
            for ptr in (ie_cfg.lpszAutoConfigUrl, ie_cfg.lpszProxy, ie_cfg.lpszProxyBypass):
                if ptr:
                    kernel32.GlobalFree(ctypes.cast(ptr, ctypes.c_void_p))
    except Exception:
        return None


def _win_curl_exe() -> str | None:
    if sys.platform != "win32":
        return None
    sys_root = os.environ.get("SystemRoot", r"C:\Windows")
    cand = Path(sys_root) / "System32" / "curl.exe"
    if cand.is_file():
        return str(cand)
    return shutil.which("curl.exe")


def _build_curl_cmd(
    curl_exe: str,
    url: str,
    *,
    timeout_s: float,
    accept: str,
    proxy: str | None = None,
    no_proxy: bool = False,
    out_file: Path | None = None,
    append_http_code: bool = False,
) -> list[str]:
    t_conn = max(3, min(15, int(round(timeout_s))))
    t_max = max(t_conn + 2, int(round(timeout_s)))
    cmd = [
        curl_exe,
        "-sSL",
        "--ssl-no-revoke",
        "--connect-timeout",
        str(t_conn),
        "--max-time",
        str(t_max),
        "-A",
        f"PMSM-Workbench/{ap.APP_VERSION}",
        "-H",
        f"Accept: {accept}",
    ]
    if no_proxy:
        cmd.extend(["--noproxy", "*"])
    elif proxy:
        cmd.extend(["-x", proxy])
    if out_file is not None:
        cmd.extend(["--fail", "-o", str(out_file)])
    elif append_http_code:
        cmd.extend(["-w", "\n__PMSM_HTTP_CODE__:%{http_code}"])
    cmd.append(url)
    return cmd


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


def _effective_network_proxies(url: str) -> tuple[dict[str, str], str | None]:
    """解析当前环境可用代理：清洗 urllib 代理，并在 Windows 下补充 WinHTTP/PAC 代理识别。"""
    raw = urllib.request.getproxies()
    clean, socks = normalize_proxies_for_urllib(raw)
    if sys.platform == "win32" and not clean and not socks:
        native = _resolve_windows_native_proxy(url)
        if native:
            if _SOCKS_SCHEME_RE.match(native):
                socks = _normalize_socks_for_curl(native)
            else:
                clean["http"] = native
                clean["https"] = native
    return clean, socks


def _urlopen(
    url: str,
    *,
    timeout_s: float,
    accept: str = "application/json, */*;q=0.8",
    proxies: dict[str, str] | None = None,
) -> Any:
    req = urllib.request.Request(url, headers=_http_headers(accept=accept))
    low = url.lower()
    if not low.startswith(("http://", "https://")):
        return urllib.request.urlopen(req, timeout=timeout_s)

    if proxies is None:
        clean_proxies, _ = _effective_network_proxies(url)
    else:
        clean_proxies = proxies
    handlers: list[Any] = [urllib.request.ProxyHandler(clean_proxies)]
    if low.startswith("https://"):
        handlers.append(urllib.request.HTTPSHandler(context=_build_ssl_context()))
    opener = urllib.request.build_opener(*handlers)
    return opener.open(req, timeout=timeout_s)


def _curl_fetch_bytes(
    url: str,
    *,
    timeout_s: float,
    accept: str,
    proxy: str | None = None,
    no_proxy: bool = False,
    max_bytes: int = 512 * 1024,
) -> tuple[bytes | None, int | None, str]:
    """Windows 原生 curl.exe (Schannel) 抓取字节流，返回 (payload, http_code, err_msg)。"""
    curl_exe = _win_curl_exe()
    if not curl_exe:
        return None, None, "系统未提供 curl.exe"
    cmd = _build_curl_cmd(
        curl_exe,
        url,
        timeout_s=timeout_s,
        accept=accept,
        proxy=proxy,
        no_proxy=no_proxy,
        append_http_code=True,
    )
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            timeout=max(timeout_s + 5.0, 12.0),
            creationflags=flags,
        )
    except subprocess.TimeoutExpired:
        return None, None, "连接更新源超时"
    except Exception as exc:
        return None, None, str(exc)

    out = proc.stdout or b""
    http_code: int | None = None
    body = out
    idx = out.rfind(_CURL_STATUS_MARKER)
    if idx >= 0:
        body = out[:idx]
        code_txt = out[idx + len(_CURL_STATUS_MARKER) :].decode("ascii", errors="ignore").strip()
        if code_txt.isdigit():
            http_code = int(code_txt)

    if proc.returncode == 0 and http_code is not None and 200 <= http_code < 300:
        return body[:max_bytes], http_code, ""
    if http_code is not None and http_code >= 400:
        return None, http_code, f"HTTP {http_code}"
    stderr_txt = (proc.stderr or b"").decode("utf-8", errors="ignore").strip()
    return None, http_code, stderr_txt or f"curl 退出码 {proc.returncode}"


def _fetch_url_bytes(
    url: str,
    *,
    timeout_s: float = 8.0,
    accept: str = "application/json, */*;q=0.8",
    max_bytes: int = 512 * 1024,
) -> tuple[bytes | None, str, str]:
    """统一拉取 URL 字节流：先走清洗代理后的 urllib，Windows 遇代理/HTTP/TLS 异常自动回退 WinHTTP + curl.exe。"""
    low = url.lower()
    if not low.startswith(("http://", "https://")):
        try:
            with _urlopen(url, timeout_s=timeout_s, accept=accept) as resp:
                return resp.read(max_bytes), "", "local"
        except Exception as exc:
            return None, f"读取更新清单失败: {exc}", "local"

    clean_proxies, socks_proxy = _effective_network_proxies(url)
    primary_proxy = socks_proxy or clean_proxies.get("https") or clean_proxies.get("http")
    proxy_tag = f"代理 {primary_proxy}" if primary_proxy else "直连"

    last_err = ""
    # 若系统仅配置了 SOCKS 代理，stdlib urllib 无法承载，Windows 直接走 curl.exe (socks5h + Schannel)
    if not (sys.platform == "win32" and socks_proxy and not clean_proxies):
        try:
            with _urlopen(url, timeout_s=timeout_s, accept=accept, proxies=clean_proxies) as resp:
                return resp.read(max_bytes), "", proxy_tag
        except urllib.error.HTTPError as exc:
            last_err = f"HTTP {exc.code} 获取更新清单失败 ({url})"
        except urllib.error.URLError as exc:
            last_err = f"网络连接失败: {exc.reason}"
        except TimeoutError:
            last_err = "连接更新源超时，可检查网络或配置镜像加速前缀"
        except Exception as exc:
            last_err = f"拉取更新清单失败: {exc}"

    # Windows 原生 Schannel + WinHTTP/PAC/SOCKS5 回退链
    if sys.platform == "win32" and _win_curl_exe():
        attempts: list[tuple[str | None, bool, str]] = []
        if primary_proxy:
            attempts.append((primary_proxy, False, f"原生通道·代理 {primary_proxy}"))
            attempts.append((None, True, "原生通道·直连"))
        else:
            attempts.append((None, False, "原生通道·直连"))
        for px, direct_flag, tag in attempts:
            body, code, c_err = _curl_fetch_bytes(
                url,
                timeout_s=timeout_s,
                accept=accept,
                proxy=px,
                no_proxy=direct_flag,
                max_bytes=max_bytes,
            )
            if body is not None:
                return body, "", tag
            if not last_err:
                last_err = f"HTTP {code} 获取更新清单失败 ({url})" if code else f"网络连接失败: {c_err}"

    return None, last_err or f"网络连接失败 ({url})", proxy_tag


def extract_manifest_url_from_github_api(api_payload: Any) -> str | None:
    """从 GitHub Releases API JSON 中提取 release_manifest.json 资产直链（备用查询通道）。"""
    if not isinstance(api_payload, dict):
        return None
    assets = api_payload.get("assets")
    if not isinstance(assets, list):
        return None
    for item in assets:
        if not isinstance(item, dict):
            continue
        if str(item.get("name", "")).strip() == "release_manifest.json":
            url = str(item.get("browser_download_url", "")).strip()
            if url:
                return url
    return None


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
    custom_url = manifest_url.strip()
    raw_url = custom_url or ap.DEFAULT_OTA_MANIFEST_URL
    eff_url = apply_mirror_url(raw_url, mirror_prefix)

    payload, err_msg, proxy_tag = _fetch_url_bytes(eff_url, timeout_s=timeout_s)

    # 默认 GitHub 通道失败时，追加 GitHub Releases API 备用查询通道（绕开 latest/download 302 跳转异常）
    if payload is None and not custom_url:
        api_payload, _api_err, _api_tag = _fetch_url_bytes(
            ap.GITHUB_RELEASES_API_URL,
            timeout_s=timeout_s,
            accept="application/vnd.github+json",
        )
        if api_payload is not None:
            try:
                api_obj = json.loads(api_payload.decode("utf-8"))
                alt_raw = extract_manifest_url_from_github_api(api_obj)
            except Exception:
                alt_raw = None
            if alt_raw:
                alt_url = apply_mirror_url(alt_raw, mirror_prefix)
                alt_bytes, alt_err, alt_tag = _fetch_url_bytes(alt_url, timeout_s=timeout_s)
                if alt_bytes is not None:
                    payload = alt_bytes
                elif alt_err:
                    err_msg = alt_err
                    proxy_tag = alt_tag

    if payload is None:
        diag = f" [{proxy_tag}]" if proxy_tag and proxy_tag != "local" else ""
        return UpdateCheckResult("error", current_version, error=f"{err_msg}{diag}")

    try:
        data = json.loads(payload.decode("utf-8"))
    except Exception as exc:
        return UpdateCheckResult("error", current_version, error=f"解析更新清单失败: {exc}")

    return parse_manifest_dict(data, current_version=current_version)


def _curl_download_file(
    url: str,
    part_path: Path,
    *,
    total: int,
    timeout_s: float,
    on_progress: Callable[[int, int], None] | None = None,
    cancel_evt: threading.Event | None = None,
) -> tuple[bool, str]:
    """Windows 原生 curl.exe (Schannel) 分块落盘回退下载器，支持进度轮询与即时取消。"""
    curl_exe = _win_curl_exe()
    if not curl_exe:
        return False, "系统未提供 curl.exe"

    clean_proxies, socks_proxy = _effective_network_proxies(url)
    primary_proxy = socks_proxy or clean_proxies.get("https") or clean_proxies.get("http")
    attempts: list[tuple[str | None, bool]] = (
        [(primary_proxy, False), (None, True)] if primary_proxy else [(None, False)]
    )
    flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    dl_max_s = max(600.0, float(timeout_s) * 10.0)
    last_err = ""

    for px, direct_flag in attempts:
        part_path.unlink(missing_ok=True)
        cmd = _build_curl_cmd(
            curl_exe,
            url,
            timeout_s=dl_max_s,
            accept="application/octet-stream, */*;q=0.8",
            proxy=px,
            no_proxy=direct_flag,
            out_file=part_path,
        )
        proc: subprocess.Popen[bytes] | None = None
        try:
            proc = subprocess.Popen(
                cmd,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                creationflags=flags,
            )
            while proc.poll() is None:
                if cancel_evt is not None and cancel_evt.is_set():
                    proc.terminate()
                    try:
                        proc.wait(timeout=2.0)
                    except Exception:
                        proc.kill()
                    part_path.unlink(missing_ok=True)
                    raise OtaError("用户已取消下载")
                if on_progress is not None and part_path.is_file():
                    try:
                        on_progress(part_path.stat().st_size, total)
                    except OSError:
                        pass
                time.sleep(0.12)

            stderr_b = proc.stderr.read() if proc.stderr is not None else b""
            if proc.returncode == 0 and part_path.is_file() and part_path.stat().st_size > 0:
                if on_progress is not None:
                    sz = part_path.stat().st_size
                    on_progress(sz, max(total, sz))
                return True, ""
            last_err = stderr_b.decode("utf-8", errors="ignore").strip() or f"curl 退出码 {proc.returncode}"
        except OtaError:
            raise
        except Exception as exc:
            last_err = str(exc)
        finally:
            if proc is not None and proc.stderr is not None:
                try:
                    proc.stderr.close()
                except Exception:
                    pass

    part_path.unlink(missing_ok=True)
    return False, last_err or "curl 下载失败"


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
    downloaded_via_curl = False

    try:
        is_http = eff_url.lower().startswith(("http://", "https://"))
        clean_proxies, socks_proxy = _effective_network_proxies(eff_url) if is_http else ({}, None)
        skip_urllib = sys.platform == "win32" and is_http and bool(socks_proxy) and not clean_proxies
        if skip_urllib:
            ok_c, err_c = _curl_download_file(
                eff_url,
                part_path,
                total=total,
                timeout_s=timeout_s,
                on_progress=on_progress,
                cancel_evt=cancel_evt,
            )
            if not ok_c:
                raise OtaError(f"下载失败: {err_c}")
            downloaded_via_curl = True
        else:
            try:
                with _urlopen(
                    eff_url,
                    timeout_s=timeout_s,
                    accept="application/octet-stream, */*;q=0.8",
                    proxies=(clean_proxies if is_http else None),
                ) as resp:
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
                raise
            except Exception as exc:
                part_path.unlink(missing_ok=True)
                if sys.platform == "win32" and is_http and _win_curl_exe():
                    ok_c, err_c = _curl_download_file(
                        eff_url,
                        part_path,
                        total=total,
                        timeout_s=timeout_s,
                        on_progress=on_progress,
                        cancel_evt=cancel_evt,
                    )
                    if ok_c:
                        downloaded_via_curl = True
                    else:
                        raise OtaError(f"下载失败: {exc}（原生回退亦失败: {err_c}）") from exc
                else:
                    raise OtaError(f"下载失败: {exc}") from exc
    except OtaError:
        part_path.unlink(missing_ok=True)
        raise

    actual_sha = _sha256_file(part_path) if downloaded_via_curl else hasher.hexdigest().lower()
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

    # Windows 代理规范化、WinHTTP/PAC 解析、curl.exe 参数构造与 GitHub API 备用资产提取自检
    c1, s1 = normalize_proxies_for_urllib({"https": "https://127.0.0.1:7890", "http": "127.0.0.1:7890"})
    assert c1 == {"https": "http://127.0.0.1:7890", "http": "http://127.0.0.1:7890"} and s1 is None
    c2, s2 = normalize_proxies_for_urllib({"https": "socks4://127.0.0.1:10808", "socks": "socks://127.0.0.1:10808"})
    assert c2 == {} and s2 == "socks5h://127.0.0.1:10808"
    assert parse_winhttp_proxy_string("PROXY 127.0.0.1:7890; DIRECT") == "http://127.0.0.1:7890"
    assert parse_winhttp_proxy_string("SOCKS5 127.0.0.1:7891; DIRECT") == "socks5h://127.0.0.1:7891"
    assert parse_winhttp_proxy_string("http=127.0.0.1:7890;https=https://127.0.0.1:7890") == "http://127.0.0.1:7890"
    assert parse_winhttp_proxy_string("DIRECT") is None
    curl_args = _build_curl_cmd(
        "curl.exe",
        "https://example.invalid/manifest.json",
        timeout_s=8.0,
        accept="application/json",
        proxy="socks5h://127.0.0.1:7891",
        append_http_code=True,
    )
    assert "--ssl-no-revoke" in curl_args and "-x" in curl_args and "socks5h://127.0.0.1:7891" in curl_args
    api_url = extract_manifest_url_from_github_api({
        "assets": [
            {"name": "app.exe", "browser_download_url": "https://example.invalid/app.exe"},
            {"name": "release_manifest.json", "browser_download_url": "https://example.invalid/release_manifest.json"},
        ]
    })
    assert api_url == "https://example.invalid/release_manifest.json"

    print("OTA_UPDATER_SELF_TEST_PASS (SemVer + 双平台产物优选 + 代理/PAC/curl回退 + API兜底 + SHA256 + macOS静默脚本)")
