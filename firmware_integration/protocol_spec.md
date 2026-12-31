# PMSM Workbench 开放通信协议规范（第三方固件接入指南）

> **协议契约版本**：`v1.0.0`（`0x00010000`）  
> **魔数**：`0x504D5333`（ASCII `"PMS3"`）  
> **适用对象**：任意 MCU / DSP / 电机控制固件（STM32、GD32、CH32、TI C2000、ESP32、裸机 C 或 RTOS 均可，不依赖任何特定电机库）

只要你的固件按本规范实现对应接口，即可零代码修改直接使用 **PMSM Workbench**（macOS / Windows 独立桌面软件）的全部可视化调试、参数配置、高速示波器与串口工具。最小可运行 C99 骨架代码见 [`minimal_c_slave/`](minimal_c_slave/README.md)。

---

## 1. 三级渐进式接入总览（按硬件资源裁剪）

上位机采用**物理连接态驱动**设计：你只需实现自己硬件具备的通道，未实现的通道上位机会根据 `0xFE0A (SYS_CHAN_CAPS)` 自动隐藏，绝不报错阻塞。

| 接入等级 | 所需物理接口 | 固件实现要点 | 解锁上位机能力 |
| --- | --- | --- | --- |
| **Level 1（最低门槛）** | **1 路任意双向串口**（TTL / RS-485 / USB-CDC，默认 `115200 8N1`） | 标准 Modbus RTU (`0x03`/`0x06`/`0x10`) + `0xFE00` 自描述区 + 域 0/域 1 核心寄存器 + 外部 `od_profile.json` | 自动扫描配对、顶栏实时状态条、快捷启停/模式/调速、全动态参数读写与导入导出、内嵌 Modbus 命令终端、串口终端 |
| **Level 2（高速波形）** | 额外 **1 路高速发口**（推荐 USB-CDC 或高速 UART） | 收到 `?PMSM:ID\n` 回复 32 B 二进制身份帧（`schema=0xFE`）；按 `0x0106` 组号输出 VOFA+ JustFloat 或 32 B 二进制科研帧 | 60 FPS 实时示波器、静止态双光标、实时 FFT 频谱、`.npz` 录波与离线复盘 |
| **Level 3（日志与持久化）** | 可选 **1 路只读日志口** + `0x011E SYS_CMD` | 日志口收到 `?PMSM:ID\n` 回复单行 ASCII 身份；`0x011E` 支持存盘/软复位魔数 | 彩色异步日志面板、一键存盘与软复位后自动全量重同步 |

---

## 2. Level 1：CMD 双向通道（Modbus RTU + 32 位对象字典）

### 2.1 链路层与 32 位寄存器字序

- **标准 Modbus RTU 帧**：`[SlaveID(1B)] [FuncCode(1B)] [Data(NB)] [CRC_L(1B)] [CRC_H(1B)]`
  - 从机站号默认 `1`（上位机支持在顶栏选择 `1..247`）；
  - CRC16-Modbus：多项式 `0xA001`，初值 `0xFFFF`，帧尾小端序（低字节在前）。
- **支持的功能码**：
  - `0x03`（Read Holding Registers）：读连续保持寄存器（支持单帧批量读，推荐单帧上限 ≥ 64 寄存器）；
  - `0x06`（Write Single Register）：写偶数基址寄存器（替换该 32 位参数的低 16 位）；
  - `0x10`（Write Multiple Registers）：写偶数基址、偶数长度寄存器（每 2 个寄存器拼装为 1 个 32 位参数）。
- **32 位偶数步进字序（关键约定）**：
  - 所有对象字典条目固定占用 **2 个连续的 16 位保持寄存器**（地址必为偶数，步进 `+2`）；
  - 单个 16 位寄存器在 Modbus 线上按标准大端发送（高字节在前）；
  - 两个 16 位寄存器组合成 32 位值采用 **小端字序（Low16 在低地址，High16 在高地址）**：
    ```c
    reg[base]     = (uint16_t)(val32 & 0xFFFFU);          /* Low16  */
    reg[base + 1] = (uint16_t)((val32 >> 16) & 0xFFFFU);  /* High16 */
    val32         = ((uint32_t)reg[base + 1] << 16) | (uint32_t)reg[base];
    ```
- **定点数 Q16 编码**：`Q16` 为有符号 32 位整数（`int32_t`），比例因子 `65536.0`（例如 `+0.25 PU = 16384 = 0x00004000`）。

### 2.2 地址空间划分

| 地址区间 | 归属 | 说明 |
| --- | --- | --- |
| `0x0000 ~ 0x0018` | **固定核心域 0（RO）** | 13 × U32（26 寄存器）：通用状态与实时物理反馈 |
| `0x0100 ~ 0x011E` | **固定核心域 1（RW/WO）** | 16 × U32：通用启停、模式、给定与系统维护命令 |
| `0x001A ~ 0x00FE`、`0x0120 ~ 0x01FE`、`0x0200 ~ 0xFDFF` | **开放业务区（自由定义）** | 用户自由划分域与地址，通过外部 `od_profile.json` 告知上位机 |
| `0xFE00 ~ 0xFE24` | **固定系统自描述区（RO）** | 19 × U32（38 寄存器）：连接强制握手帧与能力声明 |
| `0xFF00` | **可选协议安全锁（WO）** | U16：`0=UNLOCK, 1=LOCK, 2=FREEZE`（无需锁功能可返回 `0x02`） |

### 2.3 必选握手区：`0xFE00 ~ 0xFE24`（单帧 `0x03` 读 38 寄存器）

上位机连接 CMD 口时固定发送 `0x03 addr=0xFE00 count=38`。固件必须原样返回以下 19 个 32 位值（未用到的能力字段填 `0` 即可）：

| 基址 | 名称 | 类型 | 必填说明 |
| :---: | --- | :---: | --- |
| `0xFE00` | `SYS_MAGIC` | TAG4 | **必须填 `0x504D5333UL`**（ASCII `"PMS3"`，大端字节序 `('P'<<24)\|('M'<<16)\|('S'<<8)\|'3'`） |
| `0xFE02` | `SYS_PROTO_VER` | VER32 | 协议契约版本，**填 `0x00010000UL`**（`v1.0.0`，打包规则 `(maj<<16)\|(min<<8)\|pat`） |
| `0xFE04` | `SYS_BOARD_TAG` | TAG4 | 4 字节可见 ASCII 板型标识（如 `"DEMO"` = `0x44454D4FUL`），须与 `od_profile.json` 的 `board_tag` 一致 |
| `0xFE06` | `SYS_FW_VER` | VER32 | 你的应用固件版本号（如 `v1.0.0` = `0x00010000UL`） |
| `0xFE08` | `SYS_UID32` | U32 | 设备 32 位唯一 ID（用于 CMD/DATA/LOG 多口同板自动配对；无硬件 UID 时可填固定非零常量） |
| `0xFE0A` | `SYS_CHAN_CAPS` | BITS | 通信与系统能力位掩码：<br>`b0=CMD_MODBUS(必须置1)`、`b1=DATA_TELEM`、`b2=LOG_STREAM`、`b3=SYS_NVM`、`b4=SYS_RESET`、`b5=SYS_ABS_MTP`、`b6=TELEM_BIN32`、`b7=TELEM_JF4` |
| `0xFE0C` | `SYS_MOTOR_CAPS` | BITS | 电机能力位掩码（控制上位机下拉菜单显示哪些模式，与 `0x0104` 按 `bit(16+mode)` 1:1 对齐）：<br>`b0=HW_PHASE_CUR`、`b2=HW_TEMP`、`b5=HW_BRAKE`、`b8=FBK_ANGLE`<br>`b16=MODE_IDLE(0)`、`b17=MODE_LOCK_AXIS(1)`、`b18=MODE_OPEN_VOLT(2)`、`b19=MODE_OPEN_CURR(3)`、`b20=MODE_VOLTAGE(4)`、`b21=MODE_TORQUE(5)`、`b22=MODE_VELOCITY(6)`、`b23=MODE_POSITION(7)` |
| `0xFE0E` | `SYS_SENSOR_TYPE` | U32 | 当前位置传感器：`0=NONE, 1=HALL, 2=ABS_RAW, 3=EXTERNAL, 4=ABZ` |
| `0xFE10` | `SYS_SENSOR_MASK` | BITS | 支持传感器掩码（`1U << sensor_type`） |
| `0xFE12` | `SYS_FOC_FREQ_HZ` | U32 | 控制/采样基频（Hz，例如 `20000`；决定示波器时间轴） |
| `0xFE14` | `SYS_POLE_PAIRS` | U32 | 电机极对数（如 `7`） |
| `0xFE16` | `SYS_SPD_BASE_RPM` | U32 | 机械转速 1.0 PU 对应的基准转速（rpm，如 `3000`） |
| `0xFE18` | `SYS_SPD_MIN_PU` | Q16 | 速度模式最小有效目标幅值（PU；允许写 0 时填 `0`） |
| `0xFE1A` | `SYS_SPD_MAX_PU` | Q16 | 速度模式最大目标幅值（PU，如 `1.0 PU = 65536`） |
| `0xFE1C` | `SYS_REG_TYPES` | U32 | 调节器类型打包 `(Pos<<24)\|(Spd<<16)\|(Iq<<8)\|Id`（`0=NONE, 1=PI, 2=IP, 3=PD, 4=LSEF`） |
| `0xFE1E` | `OD_EPOCH` | U32 | 参数修订纪元号：上电初始化为 `1`，**每次有效改参后自增 1**（上位机据此按需刷新参数表，极大省带宽） |
| `0xFE20` | `NVM_STATE` | U32 | NVM 状态字：`b0..7=State(0=UNINIT,1=IDLE,2=PENDING,3=BUSY,4=ERROR,5=DEBOUNCING)`、`b8=Dirty`、`b16..23=LastResult`（无 NVM 填 `0`） |
| `0xFE22` | `OD_SCHEMA_HASH` | HEX32 | `od_profile.json` 的 32 位 FNV-1a 契约指纹（由 `pmsm_cli.py od-check --emit-schema` 生成；**填 `0` 表示跳过强指纹校验**，适合快速原型期） |
| `0xFE24` | `SYS_CORE_VER` | VER32 | 底层控制算法/内核版本（可选，无独立内核可填 `0`） |

> **可选物理基准与声明式扩展包自描述区（`0xFE26 ~ 0xFE2E`，单帧 `0x03 addr=0xFE26 count=10`，兼容早期固件自动回退 `count=6`）**：基础握手完成后，上位机会优先读取以下 5 个可选只读扩展项用于物理量纲换算、离线参数辨识与声明式扩展包匹配（未实现时直接按越界返回异常码 `0x02` 即可，不影响正常握手）：
> - `0xFE26` (`SYS_VBASE_MV`, U32)：基准相电压峰值（mV，通常为 $V_{\mathrm{rated}} / \sqrt{3}$）；
> - `0xFE28` (`SYS_IBASE_MA`, U32)：基准相电流峰值（mA）；
> - `0xFE2A` (`SYS_PWM_SCALE`, U32)：PWM 硬件刻度打包 `(PWMDeadtime_ns << 16) | PWMArr_ticks`；
> - `0xFE2C` (`SYS_EXT_PROFILE_ID`, TAG4)：声明式扩展包四字节 ASCII 身份标识（填 `0` 回退至 `BOARD_TAG`）；
> - `0xFE2E` (`SYS_EXT_CAP_MASK`, HEX32)：声明式扩展包能力位掩码（`b0=OD_PROFILE, b1=TELEM_GROUPS, b2=EXPERIMENTS, b3=CALIBRATION, b4=DIAG_VIEW`），详见 [`docs/固件扩展包接入规范.md`](../docs/固件扩展包接入规范.md)；
> - `0xFE40` (`SYS_OUTER_FREQ_HZ`, U32)：外环执行频率（Hz，未实现返回 `0x02` 或返回 `0` 时自动回退 `0xFE12 SYS_FOC_FREQ_HZ`）。

### 2.4 固定核心域 0（`0x0000 ~ 0x0018`, RO, 26 寄存器）

上位机每 200 ms 单帧读取 `0x03 addr=0x0000 count=26` 刷新顶栏与状态机（不具备某项传感器时对应项直接返回 `0`）：

| 基址 | 名称 | 类型 | 说明 |
| :---: | --- | :---: | --- |
| `0x0000` | `FAULT_CODE` | U32 | 故障码位掩码（`0` = 无故障） |
| `0x0002` | `MAIN_STATE` | U32 | 主状态机：`0=INIT, 1=DIAG, 2=CALIB, 3=IDLE, 4=READY, 5=RUN, 6=RAMPDN, 7=FAULT, 8=ALIGN` |
| `0x0004` | `SPD_FBK` | Q16 | 机械转速反馈（PU） |
| `0x0006` | `IQ_FBK` | Q16 | 交轴电流反馈 `Iq`（PU） |
| `0x0008` | `ID_FBK` | Q16 | 直轴电流反馈 `Id`（PU） |
| `0x000A` | `VBUS_FBK` | Q16 | 直流母线电压反馈（PU） |
| `0x000C` | `ELEC_ANGLE` | U32 | 电角度（`0..65535` 对应 `0..360°`） |
| `0x000E` | `MECH_ANGLE` | U32 | 单圈机械角（`0..65535` 对应 `0..360°`） |
| `0x0010` | `QUIESCENT` | U32 | 停稳静止空闲标志（`1` = 已停稳可安全改参/存盘，`0` = 运动中） |
| `0x0012` | `CAPS` | U32 | 同 `0xFE0C`（电机能力掩码） |
| `0x0014` | `STATUS_FLAGS` | U32 | 运行状态标志位（`b0=INITIALIZED, b1=PWM_ACTIVE, b7=QUIESCENT, b8=OFFSET_VALID, b9=ALIGN_ROUGH, b10=ALIGN_ABS`） |
| `0x0016` | `TEMP_DC` | S32 | 功率级温度（单位 `0.1 °C`，如 `265` 表示 `26.5 °C`） |
| `0x0018` | `POS_FBK` | S32 | 多圈累计连续机械角（ticks，每圈 `65536`） |

### 2.5 固定核心域 1（`0x0100 ~ 0x011E`, RW/WO）

仅需实现你支持的条目，未支持条目返回异常码 `0x02` 即可：

| 基址 | 名称 | 类型 | 访问 | 说明 |
| :---: | --- | :---: | :---: | --- |
| `0x0100` | `RUN_CMD` | U32 | RW | 运行使能（`0=停机`, `1=启动`） |
| `0x0102` | `FAULT_CLR` | U32 | WO | 写 `1` 清除故障（非故障态拒绝返回 `0x06`） |
| `0x0104` | `CTRL_MODE` | U32 | RW | 控制模式（`0=IDLE, 1=LOCK_AXIS, 2=OPEN_VOLT, 3=OPEN_CURR, 4=VOLTAGE, 5=TORQUE, 6=VELOCITY, 7=POSITION`；运行态拒绝返回 `0x06`） |
| `0x0106` | `TELEM_GROUP` | U32 | RW | 高频遥测组号（`0=关`；`1..5`=SDK 标准 JustFloat 4ch、`8..15`=板级自定义 JustFloat；`16..19`=SDK 标准 32 B 二进制、`32..63`=板级自定义 32 B 二进制） |
| `0x0108` | `SPD_TARGET` | Q16 | RW | 速度环目标给定（PU） |
| `0x010A` | `POS_TARGET` | S32 | RW | 位置环目标给定（ticks） |
| `0x010E`~`0x0114` | `ID/IQ/UD/UQ_SHADOW` | Q16 | RW | 电流/电压矢量影子给定（写入后经 `0x0116=1` 原子生效） |
| `0x0116` | `SYNC_TOKEN` | U32 | WO | 写 `1` 原子提交矢量影子给定 |
| `0x0118` | `OPEN_STEP` | Q16 | RW | 开环旋转模式（`OPEN_VOLT` / `OPEN_CURR`）单拍电角增量 |
| `0x011A` | `STOP_MODE` | U32 | RW | 停机策略（`0=FREE 滑行`, `1=BRAKE 电子刹车`） |
| `0x011C` | `TELEM_DIV` | U32 | RW | 遥测降采样分频（`1..20`） |
| `0x011E` | `SYS_CMD` | U32 | WO | 魔数维护命令：`0xA55A0001`=NVM 存盘、`0xA55A0002`=应答排空后软复位 |

### 2.6 标准异常码（上位机自动翻译中文提示）

- `0x01`：不支持的功能码
- `0x02`：非法地址 / 读只写项 / 写只读项 / 未激活功能
- `0x03`：非法数据值（越界 / 超步长 / 错误魔数）
- `0x04`：协议锁定或底层硬件故障
- `0x06`：运行态门控拒绝（需停机后修改）或 NVM 忙

### 2.7 可选能力裁剪速查表（能力驱动 UI 隐出 + 内部总线静默断链）

`0x011E (SYS_CMD)` 的地址与魔数（`0xA55A0001` 存盘 / `0xA55A0002` 软复位）、`0x0106/0x011C` 遥测控制及 `0x010E..0x0116` 矢量影子给定均为**标准化可选能力**，非强制实现。上位机建链读取 `0xFE0A (SYS_CHAN_CAPS)` 与 `0xFE0C (SYS_MOTOR_CAPS)` 后，将通过统一能力解析器同步完成**双层闭环**：**未声明能力的 UI 控件直接隐出，且内部引擎与后台轮询/安全退出彻底断链（零无效帧下发）**。

| 固件裁剪场景 | `0xFE0A / 0xFE0C` 位配置 | 上位机自动行为（L3 界面 + L1 总线引擎） |
| --- | --- | --- |
| **纯 RAM 在线调参（无 NVM）** | `0xFE0A` 清零 `b3 (SYS_NVM)` | 隐出「保存至 NVM」按钮与 NVM 脏态徽章，顶栏提示 `纯RAM`、权限列标 `可读写 (RW·RAM)`；200 ms 轮询不再读 `0xFE20`，台架 `nvm` 组自动 `SKIP`。**`stop_only` 运行态安全锁定不受影响**；建议搭配「导出/对比快照」留存参数后回写代码默认值。 |
| **无软复位（仅硬件复位/断电重启）** | `0xFE0A` 清零 `b4 (SYS_RESET)` | 隐出「软复位」按钮；「安全退出」流程自动跳过 `SYS_CMD=0xA55A0002` 步骤，不再发送软复位帧。 |
| **仅单口 Modbus（无高速示波/日志口）** | `0xFE0A` 清零 `b1 (DATA_TELEM)` / `b2 (LOG_STREAM)` | 隐出顶栏 `DATA` / `LOG` 入口、隐藏「自动化实验」页与示波器遥测源栏；200/600 ms 轮询、建链同步与安全退出均**零访问** `0x0106` / `0x011C`。 |
| **精简控制模式（如仅速度闭环，无刹车/矢量）** | `0xFE0C` 仅置位 `b22 (MODE_VELOCITY)`，清零 `b5 (HW_BRAKE)`、`b17..b21` | 隐出「停机策略」行、「电流/电压矢量展开区」及未声明模式；200/600 ms 轮询与安全退出不再读写 `0x011A` 及 `0x010E..0x0116`。 |
| **无相电流/温度传感器** | `0xFE0C` 清零 `b0 (HW_PHASE_CUR)` / `b2 (HW_TEMP)` | 顶栏自动隐出 `Iq` / `温度` 状态胶囊，避免恒显无意义的 `0.000` / `0.0 °C`。 |

> 防御兜底约定：即使第三方工具绕过 UI 手工写入未声明的 `SYS_CMD` 或未激活寄存器，固件侧也应返回 `0x02 (ILLEGAL DATA ADDRESS)`（参考 [`minimal_c_slave/pmsm_wb_slave.c`](minimal_c_slave/pmsm_wb_slave.c)）。若旧原型固件将 `0xFE0A` 或 `0xFE0C` 全填 `0`，上位机按宽松兼容策略保留全部入口。

---

## 3. Level 2：DATA 高速示波通道与身份握手

### 3.1 只读身份握手（`?PMSM:ID\n` → 32 B `schema=0xFE` 身份帧）

当上位机连接 `DATA` 串口时，会发送 9 字节 ASCII 探针 `?PMSM:ID\n`（兼容 `\r` 结尾）。固件在 `DATA` 口回复 1 帧 **32 字节二进制身份帧**（小端序）：

| 字节偏移 | 长度 | 字段 | 值 / 说明 |
| :---: | :---: | --- | --- |
| `0..1` | 2 B | `sync` | 固定 `0xAA, 0x55` |
| `2..3` | 2 B | `seq` | `0x0000` |
| `4` | 1 B | `schema_id` | 固定 `0xFE`（示波器自动透明跳过，不计丢帧） |
| `5` | 1 B | `role` | 固定 `2`（`CHAN_ROLE_DATA`） |
| `6..9` | 4 B | `magic` | `uint32_t` LE：`0x504D5333` |
| `10..13` | 4 B | `proto_ver` | `uint32_t` LE：`0x00010000` |
| `14..17` | 4 B | `board_tag` | `uint32_t` LE：同 `0xFE04` |
| `18..21` | 4 B | `fw_ver` | `uint32_t` LE：同 `0xFE06` |
| `22..25` | 4 B | `uid32` | `uint32_t` LE：同 `0xFE08`（用于与 CMD 同板配对） |
| `26..29` | 4 B | `chan_caps` | `uint32_t` LE：同 `0xFE0A` |
| `30..31` | 2 B | `crc16` | 对 `byte[0..29]` 计算 CRC16-Modbus，小端存储 |

### 3.2 高速遥测数据流格式与声明式分区（`0x0106`）

- **全局组号分区约定**（零跨板冲突，上位机无板型硬编码）：
  - `0`：关闭遥测；
  - `1..5`：**SDK 标准 VOFA+ JustFloat 4 通道**（`SYS_CHAN_CAPS` 置位 `b1 | b7`，每帧 20 B：`4×float32 LE + 00 00 80 7F`）：`1=SPEED (SpdRef, SpdCorr, SpdObs, Z2)`、`2=ADRC (SpdObs, Z2, IqRef, IqSync)`、`3=CURR (IqRef, IqFbk, IdFbk, UqRef)`、`4=PHASE (Ia, Ib, Ic, ElecAngle)`、`5=PWM (DutyA, DutyB, DutyC, Vbus)`；
  - `8..15`：**板级自定义 VOFA+ JustFloat 4 通道**（在工程 `od_profile.json` 的 `"telem_groups"."custom"` 中声明字段名、单位与换算）；
  - `16..19`：**SDK 标准 32 字节定点二进制科研帧**（`SYS_CHAN_CAPS` 置位 `b1 | b6`，`[0xAA, 0x55, seq(u16 LE), schema_id(u8), flags(u8), payload(24 B LE), crc16_modbus(u16 LE)]`，统一 `obs_v2` flags：`b[3:0]=MainState, b[5:4]=ObsMode, b[6]=NewEdge, b[7]=SpdValid`）：`16=BIN_ADRC/BIN_CTRL (12ch)`、`17=BIN_INNER (12ch 内环)`；
  - `32..63`：**板级/科研自定义 32 字节定点二进制帧**（在 `od_profile.json` 或独立 `telem_groups.json` 的 `"custom"` 中声明 24 B 字段表与 `flags_layout: "obs_v2" | "hall_v2"`，并可在 `"roles"` 中指定 `default_scope` / `ctrl` / `inner` 角色映射）。

---

## 4. Level 3：LOG 只读诊断日志通道握手

`LOG` 口日常自由打印任意 UTF-8/ASCII 调试日志即可；只需在 RX 收到 `?PMSM:ID\n` 时额外输出 1 行标准身份文本：

```text
[I][ID] PMSM3 CH=LOG TAG=DEMO VER=1.0.0 UID=12345678\r\n
```

其中 `TAG` 为 4 字符板型，`VER` 为 `X.Y.Z`，`UID` 为 8 位十六进制（与 `0xFE08` 一致）。

---

## 5. 编写外部业务字典 `od_profile.json` (PMSM-EDS v1)

你的任意自定义参数（地址落在 `0x0200..0xFDFF` 偶数地址，不得侵入 `0x0000..0x0018`、`0x0100..0x011E`、`0xFE00..0xFFFF`）均通过 JSON 声明，无需在 MCU Flash 中存元数据。完整示例见 [`../profiles/DEMO_od_profile.json`](../profiles/DEMO_od_profile.json)。

### 校验 JSON 并生成固件指纹头文件

```bash
python PMSM_Workbench/app/pmsm_cli.py od-check my_board_od_profile.json --emit-schema my_od_schema.h
```

- 将生成的 `APP_OD_SCHEMA_HASH` 填回固件 `0xFE22`（若暂不做指纹强校验，`0xFE22` 填 `0` 即可）；
- 在上位机「参数配置」页点击 **「载入描述文件」** 选中你的 JSON（或直接复制到 `Documents/PMSM_Workbench/profiles/` 实现开机自动匹配）。
