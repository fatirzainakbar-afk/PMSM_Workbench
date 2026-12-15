# PMSM Workbench 跨平台独立软件打包与云端发版指南

本目录提供将 `PMSM Workbench` 打包为**零 Python 环境依赖、防止文件误改、点开即用**的独立桌面安装包所需的全套配置：

- [`requirements.txt`](requirements.txt)：最小运行依赖清单（`PySide6-Essentials`、`pyqtgraph`、`numpy`、`pyserial`、`pymodbus`）
- [`pmsm_workbench.spec`](pmsm_workbench.spec)：跨平台 PyInstaller `--onedir` 瘦身打包规范（自动内嵌三端图标与公开板卡字典，剔除 QtWebEngine 等冗余模块）
- [`pmsm_workbench.iss`](pmsm_workbench.iss)：Windows Inno Setup 标准安装向导脚本（默认用户目录安装、免管理员权限、支持 `/SILENT` 静默覆盖升级）
- [`build_app.py`](build_app.py)：本地与 CI 共用的一键构建脚本（输出安装包与带 SHA256 的清单文件）
- [`.github/workflows/release.yml`](../.github/workflows/release.yml)：GitHub Actions 双平台自动打包与 Release 发布流水线

---

## 1. 推荐方式：macOS 一键推标签，云端自动产出双平台安装包

无需在本地准备 Windows 电脑。将本仓库关联至 GitHub 后，只需在 macOS 执行：

```bash
# 1. 确认 app/_app_paths.py 中的 APP_VERSION 与即将发布的标签一致（如 "1.0.0"）
git tag v1.0.0
git push origin main --tags
```

GitHub Actions 会在约 3 分钟内并行完成：
- **macOS (`macos-latest` arm64)**：`PMSM_Workbench-v<版本>-macOS-arm64.dmg`（拖入 `Applications` 点开即用）
- **Windows (`windows-latest` x64)**：
  - `PMSM_Workbench-v<版本>-Windows-x64-Setup.exe`（标准安装向导，免管理员权限，支持桌面快捷方式与后续 OTA 覆盖升级）
  - `PMSM_Workbench-v<版本>-Windows-x64-Portable.zip`（免安装绿色便携包）
- **统一 OTA 元数据**：`release_manifest.json`（汇总双平台成品名称、下载链接、文件大小与 SHA256）

也可在 GitHub 网页端 **Actions → Release Cross-Platform Installers → Run workflow** 手动触发测试构建。

---

## 2. 本地手工打包（仅在需要离线构建或定制私有字典包时使用）

### macOS 本地构建（使用独立临时虚拟环境，不污染工作区 `.venv`）

```bash
# 1. 创建独立构建环境（Python 3.12）
/opt/homebrew/opt/python@3.12/bin/python3.12 -m venv /tmp/pmsm_pkg_venv
/tmp/pmsm_pkg_venv/bin/pip install -r PMSM_Workbench/packaging/requirements.txt pyinstaller

# 2. 构建公开版（自动内置 profiles/DEMO_od_profile.json）
/tmp/pmsm_pkg_venv/bin/python PMSM_Workbench/packaging/build_app.py --out-dir ~/Desktop/PMSM_Release

# 可选：为内部测试团队额外打入自有板卡字典（不污染公开仓库源码）
/tmp/pmsm_pkg_venv/bin/python PMSM_Workbench/packaging/build_app.py \
  --profile /path/to/board_a_od_profile.json \
  --profile /path/to/board_b_od_profile.json \
  --out-dir ~/Desktop/PMSM_Release
```

### Windows 本地构建

```powershell
py -3.12 -m venv C:\pmsm_pkg_venv
C:\pmsm_pkg_venv\Scripts\activate
pip install -r packaging\requirements.txt pyinstaller
python packaging\build_app.py --out-dir %USERPROFILE%\Desktop\PMSM_Release
```

> 若 Windows 机器安装了 Inno Setup 6 (`iscc`)，脚本会自动同时生成 `Setup.exe` 与 `Portable.zip`；未安装则只生成免安装 `Portable.zip`。

---

## 3. 安装与运行说明

- **Windows**：运行 `Setup.exe` 安装（或解压 `Portable.zip` 双击 `PMSM_Workbench.exe`）。首次运行如遇 SmartScreen 提示，点击 **「更多信息 → 仍要运行」**；若未识别 CH340/WCH 串口，安装一次 WCH `CH341SER.EXE` 驱动即可。
- **macOS**：双击 `.dmg` 将 `PMSM Workbench.app` 拖入 `Applications`。未签名应用首次在其他 Mac 打开如遇 Gatekeeper 提示，右键选择「打开」或执行一次 `xattr -cr "/Applications/PMSM Workbench.app"`。
- **用户数据目录**：自定义板卡字典放置于 `Documents/PMSM_Workbench/profiles/`，录波与实验归档自动落盘于 `Documents/PMSM_Workbench/measurements/`。
