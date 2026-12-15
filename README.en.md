<div align="center">

<img src="app/workbench/assets/app_icon.png" alt="PMSM Workbench" width="116" height="116" />

# PMSM Workbench

**Cross-platform desktop workbench for PMSM real-time telemetry, external object-dictionary tuning, bench calibration, and automated experiments.**

[简体中文](README.md) · [English](README.en.md)

[![Latest Release](https://img.shields.io/github/v/release/fatirzainakbar-afk/PMSM_Workbench?style=flat-square&color=0969da)](https://github.com/fatirzainakbar-afk/PMSM_Workbench/releases/latest)
[![Platform](https://img.shields.io/badge/Platform-macOS%20(arm64)%20%7C%20Windows%20(x64)-2ea043?style=flat-square)](#download--installation)
[![Protocol](https://img.shields.io/badge/Open%20Protocol-v1.0.0-6f42c1?style=flat-square)](firmware_integration/protocol_spec.md)
[![License](https://img.shields.io/badge/License-Apache%202.0-orange?style=flat-square)](LICENSE)

[Highlights](#highlights) · [Download](#download--installation) · [Firmware Integration](#third-party-firmware-integration) · [Experiments](#custom-automated-experiments) · [Development](#run-from-source--cloud-release) · [License](#license--safety-notice)

</div>

---

## Overview

**PMSM Workbench** is an open-source desktop debugging and test suite for Permanent Magnet Synchronous Motor (PMSM / BLDC) drives on **macOS (Apple Silicon)** and **Windows (x64)**.

Built around an **open wire protocol + external object dictionary (`PMSM-EDS`)**, the workbench is completely decoupled from any specific MCU family or proprietary motor library. Any firmware (STM32, CH32, GD32, TI C2000, ESP32, or bare-metal C) that implements the single-UART Modbus RTU contract—and optionally a high-speed telemetry stream—works out of the box.

---

## Highlights

| Module | Capabilities |
| :--- | :--- |
| **Live Monitor** | Protocol oscilloscope at **60 Hz** default (`30 / 60 / 120 Hz` selectable), synchronized with `0x0106` (VOFA+ JustFloat 4ch & 32-byte fixed-point binary 12ch frames with sequence counter, ISR flags, and CRC16); dual cursors, live FFT, lossless `.npz` recording & offline replay, quick console, embedded Modbus CLI, and colorized debug log. Panels auto-hide/show based on connected channels. |
| **Parameter Table (`PMSM-EDS`)** | Auto-matches external `od_profile.json` using `0xFE04 (BOARD_TAG)` and `0xFE22 (OD_SCHEMA_HASH)`, with permission color coding, Enter-to-commit writes, one-click NVM save, and safe soft reset. |
| **Calibration & Acceptance** | Single-UART Modbus bench polarity checks, Hall/encoder calibration, and staged functional acceptance tests with non-blocking safety gates and one-click C macro export. |
| **Automated Experiments** | Ships with universal [`exp_speed_step_response.py`](experiments/exp_speed_step_response.py); mount any external `exp_*.py` folder directly from the UI via **Load Directory** (persisted automatically). |
| **Serial Terminal** | Zero-handshake ASCII/HEX serial utility with periodic send and generic JustFloat / ASCII CSV waveform plotting. |
| **Automatic OTA Updates** | Checks [GitHub Releases](https://github.com/fatirzainakbar-afk/PMSM_Workbench/releases) silently on launch and automatically prompts when a newer release is available. One-click **Update Now** downloads with progress, verifies SHA256, runs the motor safe-shutdown guard, and silently replaces & auto-relaunches the updated app on both macOS and Windows (supports mirror prefix and custom manifest URLs). |

---

## Download & Installation

Grab the latest standalone installer from [**GitHub Releases**](https://github.com/fatirzainakbar-afk/PMSM_Workbench/releases/latest) (self-contained runtime):

| Platform | Artifact | Notes |
| :--- | :--- | :--- |
| **macOS (Apple Silicon)** | `PMSM_Workbench-v<ver>-macOS-arm64.dmg` | Mount and drag `PMSM Workbench.app` into `Applications` |
| **Windows (x64) Installer** | `PMSM_Workbench-v<ver>-Windows-x64-Setup.exe` | **Recommended** — per-user install (no admin required), supports silent OTA upgrades |
| **Windows (x64) Portable** | `PMSM_Workbench-v<ver>-Windows-x64-Portable.zip` | Extract and run `PMSM_Workbench.exe` directly |

> **First-Launch Security Notes (Unsigned Open-Source Builds)**
> - **macOS**: If Gatekeeper warns about an unverified developer, clear quarantine once in Terminal:
>   ```bash
>   xattr -dr com.apple.quarantine "/Applications/PMSM Workbench.app"
>   ```
> - **Windows**: Click **More info → Run anyway** on the SmartScreen prompt. Install the WCH `CH341SER` driver if using CH340 USB-UART adapters.

---

## Third-Party Firmware Integration

Implement only the tiers your board needs:

| Tier | Transport | Unlocked Workbench Features |
| :--- | :--- | :--- |
| **Level 1 (Required)** | 1× UART (`CMD`, Modbus RTU) | Auto-discovery, quick console, embedded Modbus CLI, external `od_profile.json` parameter tuning, NVM save/reset, single-UART calibration & acceptance |
| **Level 2 (Optional)** | 1× High-speed UART / USB-CDC (`DATA`) | High-rate oscilloscope (JustFloat 4ch / 32 B binary 12ch), live FFT, lossless `.npz` capture, automated experiments |
| **Level 3 (Optional)** | 1× Read-only UART (`LOG`) | Colorized firmware log stream & 3-channel `UID32` auto-pairing |

Integration kit included in this repository:
- **Open Protocol Specification**: [`firmware_integration/protocol_spec.md`](firmware_integration/protocol_spec.md)
- **Zero-Dependency C99 Reference Slave**: [`firmware_integration/minimal_c_slave/README.md`](firmware_integration/minimal_c_slave/README.md) (drop-in `pmsm_wb_slave.{h,c}` with native host self-test)
- **Public Example OD Profile**: [`profiles/DEMO_od_profile.json`](profiles/DEMO_od_profile.json)

---

## Custom Automated Experiments

Write your own `exp_*.py` bench test scripts in any folder on your machine and mount that folder directly in the **Automated Experiments** tab via **Load Directory**.

- Authoring guide: [`experiments/README.md`](experiments/README.md)
- Universal template: [`experiments/exp_speed_step_response.py`](experiments/exp_speed_step_response.py)

---

## Run from Source & Cloud Release

### Developer Mode (Python 3.12)

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r packaging/requirements.txt

# Launch desktop GUI
.venv/bin/python app/pmsm_workbench.py

# Run offline protocol, OD profile & OTA self-tests
.venv/bin/python app/pmsm_cli.py self-test
```

### Cross-Platform Cloud Build

Push a `v*` tag matching `APP_VERSION` in [`app/_app_paths.py`](app/_app_paths.py) to run [`.github/workflows/release.yml`](.github/workflows/release.yml), building macOS `.dmg`, Windows `Setup.exe` / `Portable.zip`, and unified SHA256 `release_manifest.json` in parallel:

```bash
git tag v1.0.0
git push origin main --tags
```

- Local packaging & custom profile bundling: [`packaging/README.md`](packaging/README.md)
- Architecture & layering reference (Chinese): [`docs/上位机软件架构说明.md`](docs/上位机软件架构说明.md)

---

## License & Safety Notice

- Licensed under the [**Apache License, Version 2.0**](LICENSE). Third-party open-source attributions—including dynamically linked `PySide6 / Qt 6 (LGPL-3.0)`, `pyqtgraph (MIT)`, and `NumPy / pySerial / pymodbus (BSD-3-Clause)`—are listed in [`NOTICE`](NOTICE).
- **Motor Bench Safety**: Always operate energized motor hardware behind a current-limited supply, hardware over-current protection, and a physical emergency-stop switch. Software hotkeys (`Space` / `Esc` / `Ctrl+Space`) and exit guards are supplementary safeguards only.
