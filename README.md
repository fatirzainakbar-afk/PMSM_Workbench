<div align="center">

<img src="app/workbench/assets/app_icon.png" alt="PMSM Workbench" width="116" height="116" />

# PMSM Workbench

**跨平台永磁同步电机（PMSM）实时示波、动态对象字典配置、台架标定与自动化实验桌面软件**

[简体中文](README.md) · [English](README.en.md)

[![Latest Release](https://img.shields.io/github/v/release/fatirzainakbar-afk/PMSM_Workbench?style=flat-square&color=0969da)](https://github.com/fatirzainakbar-afk/PMSM_Workbench/releases/latest)
[![Platform](https://img.shields.io/badge/Platform-macOS%20(arm64)%20%7C%20Windows%20(x64)-2ea043?style=flat-square)](#下载与安装)
[![Protocol](https://img.shields.io/badge/Open%20Protocol-v1.0.0-6f42c1?style=flat-square)](firmware_integration/protocol_spec.md)
[![License](https://img.shields.io/badge/License-Apache%202.0-orange?style=flat-square)](LICENSE)

[核心亮点](#核心亮点) · [下载与安装](#下载与安装) · [第三方固件接入](#第三方固件接入) · [自定义实验](#自定义自动化实验) · [源码开发](#源码运行与云端发版) · [开源许可](#开源许可与免责声明)

</div>

---

## 项目简介

**PMSM Workbench** 是一款面向永磁同步电机（PMSM / BLDC）驱动开发与台架测试的开源桌面调试工具，原生支持 **macOS (Apple Silicon)** 与 **Windows (x64)**。

它采用 **开放协议驱动 + 外部对象字典（PMSM-EDS）** 架构——软件本身不绑定任何特定 MCU 型号或私有电机库。无论是 STM32、CH32、GD32、TI C2000 还是任意裸机 C 固件，只需按开放协议实现单串口 Modbus RTU 及可选高速遥测通道，即可开箱获得实时高速示波、参数在线整定、台架标定验收与自动化工况批处理能力。

---

## 核心亮点

| 模块 | 能力说明 |
| :--- | :--- |
| **实时监控** | 默认 **60 Hz**（支持 `30 / 60 / 120 Hz` 切换）协议示波器，严格与板卡 `0x0106` 双向同步，支持 VOFA+ JustFloat 4ch 与 32 B 定点二进制科研帧（12 通道 + 拍号 + 状态标志 + CRC16）；内置静止态双光标、实时 FFT 频谱、`.npz` 无损录波与离线复盘、快捷控台、内嵌 Modbus 终端及彩色调试日志；界面随物理连接通道自动显隐。 |
| **参数配置（PMSM-EDS）** | 连板自动读取 `0xFE04 (BOARD_TAG)` 与 `0xFE22 (OD_SCHEMA_HASH)` 匹配 `od_profile.json` 外部对象字典，支持字段权限着色、逐行 Enter 权威下发、NVM 一键存盘与安全软复位，字典与软件彻底解耦。 |
| **标定与验收** | 五源统一能力与信任门禁驱动的 **标定与验收向导**（自适应 Hall / ABS / ABZ 传感器 5 阶段流水线，含无传感器依赖的 `OPEN_CURR` I/F 扫沿标定与自限流探压）、**验收用例与日志**，以及只读零参数写回的 **3 轮离线电机本体参数辨识（`Rs / Ld / Lq / ψf / J / B / Tc`）与闭环动态对比**，内置页内非阻塞安全门控条与一键复制 `.h` 参数宏。 |
| **自动化实验** | 内置全平台通用 [`exp_speed_step_response.py`](experiments/exp_speed_step_response.py) 速度阶跃响应模板；支持在界面点击 **「载入目录」** 动态挂载任意外部 `exp_*.py` 实验脚本目录并自动记忆。 |
| **串口终端** | 独立零握手通用串口助手，支持 ASCII / HEX 收发、定时发送及通用 JustFloat / ASCII CSV 实时波形绘图。 |

---

## 下载与安装

前往 [**Releases 页面**](https://github.com/fatirzainakbar-afk/PMSM_Workbench/releases/latest) 直接下载对应平台安装包（内置完整运行时，点开即用）：

| 平台 | 安装包文件 | 说明 |
| :--- | :--- | :--- |
| **macOS (Apple Silicon)** | `PMSM_Workbench-v<版本>-macOS-arm64.dmg` | 双击挂载后将 `PMSM Workbench.app` 拖入 `Applications` |
| **Windows (x64) 安装版** | `PMSM_Workbench-v<版本>-Windows-x64-Setup.exe` | **推荐**，免管理员权限安装，支持桌面快捷方式与 OTA 静默覆盖重启升级 |
| **Windows (x64) 便携版** | `PMSM_Workbench-v<版本>-Windows-x64-Portable.zip` | 免安装绿色版，解压双击 `PMSM_Workbench.exe` 即可运行 |

> **首次打开系统提示说明（未购买商业代码签名）**
> - **macOS**：首次打开若提示「无法验证开发者」或「已损坏」，可在终端执行一次放行命令：
>   ```bash
>   xattr -dr com.apple.quarantine "/Applications/PMSM Workbench.app"
>   ```
> - **Windows**：若出现 SmartScreen 防护提示，点击 **「更多信息 → 仍要运行」** 即可；使用 CH340 串口芯片时请确保已安装 WCH `CH341SER` 驱动。

---

## 第三方固件接入

任何 MCU / DSP 电机固件只需按需实现以下 3 级开放接口（单串口起即可工作）：

| 接入层级 | 物理通道 | 解锁的上位机功能 |
| :--- | :--- | :--- |
| **Level 1（必选）** | 1 路串口（Modbus RTU，`CMD`） | 自动识别设备、快捷控台、内嵌 Modbus 终端、外部 `od_profile.json` 参数表、NVM 存盘/复位、单口台架标定与验收 |
| **Level 2（可选）** | 1 路高速串口 / USB-CDC（`DATA`） | 高频协议示波器（JustFloat 4ch / 32 B 二进制 12ch）、实时 FFT、`.npz` 无损录波、离线电机参数辨识与自动化实验 |
| **Level 3（可选）** | 1 路只读串口（`LOG`） | 彩色固件调试日志流与同板 `UID32` 三口自动配对 |

完整接入资源：
- **开放协议完整规范**：[`firmware_integration/protocol_spec.md`](firmware_integration/protocol_spec.md)
- **声明式固件扩展包接入规范**：[`docs/固件扩展包接入规范.md`](docs/固件扩展包接入规范.md)（`0xFE2C / 0xFE2E` 扩展自描述 + `manifest.json` / `od_profile.json` / `telem_groups.json`）
- **零依赖纯 C99 最小参考从机**：[`firmware_integration/minimal_c_slave/README.md`](firmware_integration/minimal_c_slave/README.md)（可直接复制 `pmsm_wb_slave.{h,c}` 并在本机编译运行协议自测）
- **公开示例对象字典**：[`profiles/DEMO_od_profile.json`](profiles/DEMO_od_profile.json)

---

## 自定义自动化实验

除内置的通用速度阶跃测试外，你可以在电脑任意位置编写自己的 `exp_*.py` 工况脚本，然后在软件 **「自动化实验」** 页面点击 **「载入目录」** 选择该文件夹即可自动发现并持久化记忆，无需改动软件安装目录。

- 编写规范与 API 说明：[`experiments/README.md`](experiments/README.md)
- 通用示例脚本：[`experiments/exp_speed_step_response.py`](experiments/exp_speed_step_response.py)

---

## 源码运行与云端发版

### 本地源码运行（开发者模式）

推荐 Python 3.12 虚拟环境：

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r packaging/requirements.txt

# 启动桌面上位机
.venv/bin/python app/pmsm_workbench.py

# 运行离线协议 / 对象字典 / OTA 引擎全套自检
.venv/bin/python app/pmsm_cli.py self-test
```

### 双平台自动打包与发版

推送与 [`app/_app_paths.py`](app/_app_paths.py) 中 `APP_VERSION` 一致的 `v*` 标签即可触发 [`.github/workflows/release.yml`](.github/workflows/release.yml)，在 GitHub Actions 云端并行产出 macOS `.dmg`、Windows `Setup.exe` / `Portable.zip` 及含 SHA256 与变更日志的统一 `release_manifest.json`：

```bash
git tag v<版本>
git push origin main --tags
```

- 本地手动打包与私有字典注入说明：[`packaging/README.md`](packaging/README.md)
- 软件四层架构与模块边界说明：[`docs/上位机软件架构说明.md`](docs/上位机软件架构说明.md)（后续固定核心 + 扩展包演进规划见 [`docs/上位机固定核心与扩展包架构蓝图.md`](docs/上位机固定核心与扩展包架构蓝图.md)）

---

## 开源许可与免责声明

- 本项目基于 [**Apache License 2.0**](LICENSE) 开源；安装包内附带的第三方开源组件许可声明（含动态链接的 `PySide6 / Qt 6 (LGPL-3.0)`、`pyqtgraph (MIT)`、`NumPy / pySerial / pymodbus (BSD-3-Clause)`）见 [`NOTICE`](NOTICE)。
- **台架安全提示**：电机实机调试存在高速旋转、大电流与反电动势风险。使用本软件连接硬件台架前，请务必配置硬件级过流保护、母线限流电源与物理急停开关。软件内的急停快捷键（`Space` / `Esc` / `Ctrl+Space`）与退出停机护栏仅作辅助保护，不能替代硬件安全回路。
