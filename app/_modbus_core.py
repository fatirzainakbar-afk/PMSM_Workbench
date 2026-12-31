#!/usr/bin/env python3
"""
PMSM SDK — L0 协议真源模块 (OD 寄存器表 / 编解码 / 格式化 / 跨平台串口扫描)
=============================================================================
纯无状态协议底座，严禁依赖 PySide6 / pyqtgraph / pymodbus / _bench_comm（彻底无循环导入）。
交互控制台与逐帧诊断/压测入口位于 `_modbus_cli.py`。
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

from __future__ import annotations

import errno
import os
from pathlib import Path
import shutil
import subprocess
import sys
from dataclasses import dataclass
from typing import Any

_APP_DIR = str(Path(__file__).resolve().parent)
if _APP_DIR not in sys.path:
    sys.path.insert(0, _APP_DIR)

import _telem_proto as tp  # noqa: E402


# ============================================================
# 默认通信配置（未传 -p 时启动自动扫描空闲串口供选择）
# ============================================================
DEFAULT_BAUDRATE = 115200
DEFAULT_SLAVE_ID = 1

SERIAL_PORT = ""
BAUDRATE    = DEFAULT_BAUDRATE
SLAVE_ID    = DEFAULT_SLAVE_ID


# ============================================================
# 寄存器地址与 SDK V3 对象字典元数据表（与 app_dict.h 1:1 对齐）
# ============================================================
REG_LOCK_CTRL   = 0xFF00  # WO U16: 协议安全锁 (仅 FC=0x06 拦截: 0=UNLOCK, 1=LOCK, 2=FREEZE)

# 域 0: 只读遥测与状态区 (0x0000..0x001E，通用核心 0x0000..0x0018 count=26，Eval 全量 count=32)
REG_FAULT_CODE      = 0x0000
REG_MAIN_STATE      = 0x0002
REG_SPD_OBS         = 0x0004
REG_IQ_FBK          = 0x0006
REG_ID_FBK          = 0x0008
REG_VBUS_FBK        = 0x000A
REG_ELEC_ANGLE      = 0x000C
REG_MECH_ANGLE      = 0x000E
REG_QUIESCENT       = 0x0010
REG_CAPS            = 0x0012  # V3
REG_STATUS_FLAGS    = 0x0014  # V3
REG_TEMP_DC         = 0x0016  # V3
REG_POS_FBK         = 0x0018  # V3
REG_IBUS_MEAS       = 0x001A  # Eval 扩展 (母线电流)
REG_SENSOR_TYPE     = 0x001C  # Eval 扩展 (当前生效传感器类型)
REG_SENSOR_CAP_MASK = 0x001E  # Eval 扩展 (固件支持的传感器位掩码)

# 域 1: 实时控制与系统维护区 (0x0100..0x011E, RW/WO)
REG_RUN_CMD      = 0x0100
REG_FAULT_CLR    = 0x0102
REG_CTRL_MODE    = 0x0104
REG_TELEM_GROUP  = 0x0106
REG_SPD_TARGET   = 0x0108
REG_POS_TARGET   = 0x010A
REG_ID_SHADOW    = 0x010E
REG_IQ_SHADOW    = 0x0110
REG_UD_SHADOW    = 0x0112
REG_UQ_SHADOW    = 0x0114
REG_SYNC_TOKEN   = 0x0116
REG_OPEN_STEP      = 0x0118  # V3
REG_STOP_MODE    = 0x011A  # V3
REG_TELEM_DIV    = 0x011C  # V3 (高频遥测采样分频 1..20)
REG_SYS_CMD      = 0x011E  # V3.1 WO U32: 带魔数系统维护命令

SYSCMD_NVM_SAVE       = 0xA55A0001
SYSCMD_SOFT_RESET     = 0xA55A0002
SYSCMD_ABS_MTP_PREFIX = 0xA55B0000

# 域 2: 电机物理、限幅与传感器在线标定区 (0x0200..0x021A, RW)
REG_LD_PU           = 0x0200
REG_LQ_PU           = 0x0202
REG_FLUX_PU         = 0x0204
REG_IQ_RAMP_STEP    = 0x0206
REG_VQ_RAMP_STEP    = 0x0208
REG_SPD_ACC_STEP    = 0x020A
REG_SPD_DEC_STEP    = 0x020C
REG_IQ_PULL_LIM     = 0x020E
REG_IQ_REGEN_LIM    = 0x0210
REG_ZERO_SPD_THD    = 0x0212
REG_OPEN_ACC        = 0x0214  # 开环旋转电角频率加减速斜率 (PU/s, 0=关闭斜坡)
REG_SENSOR_OFFSET   = 0x0216  # V3 (仅 ABS 可写存盘)
REG_SENSOR_INVERT   = 0x0218  # V3 (仅 ABZ/ABS，RAM 在线标定，不存 NVM)
REG_HALL_CW_SEQ     = 0x021A  # V3 (仅 HALL，RAM 在线标定，不存 NVM)

# 域 3: 控制环路增益与观测器同步整定区 (0x0300 ~ 0x030E, RW)
REG_SPD_PI_KP      = 0x0300
REG_SPD_PI_KI      = 0x0302
REG_IQ_PI_KP       = 0x0304
REG_IQ_PI_KI       = 0x0306
REG_ID_PI_KP       = 0x0308
REG_ID_PI_KI       = 0x030A
REG_SPD_LSEF_KP    = 0x030C
REG_SPD_SYNC_MODE  = 0x030E  # V3 (有感模式 RAM 在线切: 0=NONE,1=1ST,2=GEN_ZP,3=STEP_INT)

# SDK 统一高地址系统自描述区 (0xFE00..0xFE24, RO，紧邻 0xFF00 协议锁，全量 count=38 = 19×U32)
REG_SYS_BASE           = 0xFE00
REG_SYS_MAGIC          = 0xFE00  # RO U32: 权威魔数 0x504D5333 ("PMS3")
REG_SYS_PROTO_VER      = 0xFE02  # RO U32: 自描述通信协议契约版本 (0x00010000 = v1.0.0)
REG_SYS_BOARD_TAG      = 0xFE04  # RO U32: 四字节 ASCII 板型/产品标签
REG_SYS_FW_VER         = 0xFE06  # RO U32: 目标应用/产品固件版本号
REG_SYS_UID32          = 0xFE08  # RO U32: MCU 96 位 UID 的 32 位哈希指纹 (跨通道配对)
REG_SYS_CHAN_CAPS      = 0xFE0A  # RO U32: 物理通道与系统服务位掩码 (CHAN_CAP_*)
REG_SYS_MOTOR_CAPS     = 0xFE0C  # RO U32: 电机内核冻结能力掩码 MTR_CAP_*
REG_SYS_SENSOR_TYPE    = 0xFE0E  # RO U32: 当前生效传感器类型
REG_SYS_SENSOR_MASK    = 0xFE10  # RO U32: 固件支持传感器位掩码
REG_SYS_FOC_FREQ_HZ    = 0xFE12  # RO U32: FOC 高频控制中断频率 (Hz)
REG_SYS_POLE_PAIRS     = 0xFE14  # RO U32: 电机极对数
REG_SYS_SPD_BASE_RPM   = 0xFE16  # RO U32: 机械转速标幺基准 (rpm)
REG_SYS_SPD_MIN_PU     = 0xFE18  # RO Q16: 速度模式最小目标幅值下限 (PU)
REG_SYS_SPD_MAX_PU     = 0xFE1A  # RO Q16: 速度模式最大目标幅值上限 (PU)
REG_SYS_REG_TYPES      = 0xFE1C  # RO U32: 四环调节器类型打包 (Pos<<24|Spd<<16|Iq<<8|Id)
REG_SYS_OD_EPOCH       = 0xFE1E  # RO U32: 对象字典参数修订纪元号 (上电为 1)
REG_SYS_NVM_STATE      = 0xFE20  # RO U32: NVM 打包状态字 (b0..7=State, b8=Dirty, b16..23=LastRes)
REG_SYS_OD_SCHEMA_HASH = 0xFE22  # RO HEX32: 外部 od_profile.json FNV-1a 32 位契约指纹 (0=跳过强校验)
REG_SYS_CORE_VER       = 0xFE24  # RO U32: 电机控制内核版本号 (MTR_Core_GetVersion)
SYS_REG_COUNT          = 38

# SDK 可选物理基准、PWM 刻度与扩展包自描述区 (0xFE26..0xFE2E, RO)
#   - 早期固件仅实现 0xFE26..0xFE2A (count=6 = 3×U32)
#   - 新版扩展自描述固件实现 0xFE26..0xFE2E (count=10 = 5×U32)，含 EXT_PROFILE_ID / EXT_CAP_MASK
REG_SYS_EXT_BASE       = 0xFE26
REG_SYS_VBASE_MV       = 0xFE26  # RO U32: 基准相电压峰值 (mV)
REG_SYS_IBASE_MA       = 0xFE28  # RO U32: 基准相电流峰值 (mA)
REG_SYS_PWM_SCALE      = 0xFE2A  # RO U32: PWM 硬件刻度 ((PWMDeadtime_ns << 16) | PWMArr_ticks)
REG_SYS_EXT_PROFILE_ID = 0xFE2C  # RO TAG4: 声明式扩展包身份 4 字节 ASCII (0=未宣告，回退 BOARD_TAG)
REG_SYS_EXT_CAP_MASK   = 0xFE2E  # RO HEX32: 声明式扩展包能力位掩码 (EXT_CAP_*)
SYS_EXT_REG_COUNT_V1   = 6
SYS_EXT_REG_COUNT      = 10

# SDK 首因故障冻结黑匣子快照区 (0xFE30..0xFE3E, RO, count=16 = 8×U32)
REG_SYS_FAULT_BASE     = 0xFE30
REG_SYS_FAULT_META     = 0xFE30  # RO HEX32: (Align<<24)|(CtrlMode<<16)|(State<<8)|(Valid&1)
REG_SYS_FAULT_FIRST    = 0xFE32  # RO BITS:  首次触发跳闸的首因 MTR_FAULT_* 位掩码
REG_SYS_FAULT_SPD_FBK  = 0xFE34  # RO Q16:   跳闸首拍机械转速反馈 (PU)
REG_SYS_FAULT_SPD_REF  = 0xFE36  # RO Q16:   跳闸首拍速度斜坡参考 (PU)
REG_SYS_FAULT_IQ_FBK   = 0xFE38  # RO Q16:   跳闸首拍交轴电流反馈 (PU)
REG_SYS_FAULT_IQ_REF   = 0xFE3A  # RO Q16:   跳闸首拍交轴电流参考 (PU)
REG_SYS_FAULT_VBUS     = 0xFE3C  # RO Q16:   跳闸首拍直接量测母线电压 (PU)
REG_SYS_FAULT_AUX      = 0xFE3E  # RO HEX32: ((ElecAngleFbk_ticks << 16) | (uint16_t)Temp_dC)
SYS_FAULT_REG_COUNT    = 16

# SDK 可选控制环拓扑扩展自描述区 (0xFE40, RO)
REG_SYS_OUTER_FREQ_HZ  = 0xFE40  # RO U32: 外环执行频率 (Hz；未实现或返回 0 时回退 REG_SYS_FOC_FREQ_HZ)

REG_OD_EPOCH           = REG_SYS_OD_EPOCH
REG_NVM_STATE          = REG_SYS_NVM_STATE

SYS_MAGIC_VAL          = 0x504D5333  # "PMS3"
SYS_PROTO_VER_MIN      = 0x00010000  # 自描述协议契约 v1.0.0 起步

# 物理通道与维护服务位掩码 (KIT_OD_CHAN_CAP_*)
CHAN_CAP_CMD_MODBUS  = 1 << 0
CHAN_CAP_DATA_TELEM  = 1 << 1
CHAN_CAP_LOG_STREAM  = 1 << 2
CHAN_CAP_SYS_NVM     = 1 << 3
CHAN_CAP_SYS_RESET   = 1 << 4
CHAN_CAP_SYS_ABS_MTP = 1 << 5
CHAN_CAP_TELEM_BIN32 = 1 << 6
CHAN_CAP_TELEM_JF4   = 1 << 7

CHAN_CAP_BIT_NAMES: dict[int, str] = {
    0: "CMD_MODBUS",
    1: "DATA_TELEM",
    2: "LOG_STREAM",
    3: "SYS_NVM",
    4: "SYS_RESET",
    5: "SYS_ABS_MTP",
    6: "TELEM_BIN32",
    7: "TELEM_JF4",
}

# 声明式上位机扩展能力位掩码 (KIT_OD_EXT_CAP_*, 0xFE2E)
EXT_CAP_OD_PROFILE   = 1 << 0
EXT_CAP_TELEM_GROUPS = 1 << 1
EXT_CAP_EXPERIMENTS  = 1 << 2
EXT_CAP_CALIBRATION  = 1 << 3
EXT_CAP_DIAG_VIEW    = 1 << 4

EXT_CAP_BIT_NAMES: dict[int, str] = {
    0: "OD_PROFILE",
    1: "TELEM_GROUPS",
    2: "EXPERIMENTS",
    3: "CALIBRATION",
    4: "DIAG_VIEW",
}


@dataclass(frozen=True)
class RegMeta:
    addr: int
    name: str
    zone: int
    dtype: str   # "BITS" | "STATE" | "Q16" | "ANGLE" | "BOOL" | "U32" | "S32" | "MODE" | "TELEM"
    access: str  # "RO" | "RW" | "WO"
    desc: str


OD_REGS: tuple[RegMeta, ...] = (
    # Zone 0: 遥测与状态 (RO)
    RegMeta(REG_FAULT_CODE,   "FAULT_CODE",   0, "BITS",    "RO", "故障码位掩码 (0=无故障)"),
    RegMeta(REG_MAIN_STATE,   "MAIN_STATE",   0, "STATE",   "RO", "主状态机 (0=INIT..7=FAULT, 8=ALIGN)"),
    RegMeta(REG_SPD_OBS,      "SPD_OBS",      0, "Q16",     "RO", "观测机械转速 (PU)"),
    RegMeta(REG_IQ_FBK,       "IQ_FBK",       0, "Q16",     "RO", "交轴电流反馈 Iq (PU)"),
    RegMeta(REG_ID_FBK,       "ID_FBK",       0, "Q16",     "RO", "直轴电流反馈 Id (PU)"),
    RegMeta(REG_VBUS_FBK,     "VBUS_FBK",     0, "Q16",     "RO", "直流母线电压反馈 (PU)"),
    RegMeta(REG_ELEC_ANGLE,   "ELEC_ANGLE",   0, "ANGLE",   "RO", "归一化电角度 (0..65535 Ticks)"),
    RegMeta(REG_MECH_ANGLE,   "MECH_ANGLE",   0, "ANGLE",   "RO", "归一化机械角度 (0..65535 Ticks)"),
    RegMeta(REG_QUIESCENT,    "QUIESCENT",    0, "BOOL",    "RO", "广义静止空闲标志 (0/1)"),
    RegMeta(REG_CAPS,         "CAPS",         0, "CAPS",    "RO", "初始化冻结能力掩码 MTR_CAP_* (V3)"),
    RegMeta(REG_STATUS_FLAGS, "STATUS_FLAGS", 0, "STATBITS","RO", "动态运行状态掩码 MTR_STAT_* (V3)"),
    RegMeta(REG_TEMP_DC,      "TEMP_DC",      0, "TEMP_DC", "RO", "功率级温度 (0.1 °C, V3)"),
    RegMeta(REG_POS_FBK,         "POS_FBK",         0, "S32",      "RO", "多圈累计机械角 (Ticks, V3)"),
    RegMeta(REG_IBUS_MEAS,       "IBUS_MEAS",       0, "Q16",      "RO", "母线电流直接量测 (PU, V3)"),
    RegMeta(REG_SENSOR_TYPE,     "SENSOR_TYPE",     0, "SENSOR",   "RO", "当前生效位置传感器类型 (0=NONE..4=ABZ, V3)"),
    RegMeta(REG_SENSOR_CAP_MASK, "SENSOR_CAP_MASK", 0, "SENSCAPS", "RO", "固件支持的位置传感器位掩码 (V3)"),
    # Zone 1: 控制与给定 (RW/WO)
    RegMeta(REG_RUN_CMD,      "RUN_CMD",      1, "BOOL",    "RW", "运行使能 (0=停, 1=启)"),
    RegMeta(REG_FAULT_CLR,    "FAULT_CLR",    1, "U32",     "WO", "故障复位命令 (写1触发)"),
    RegMeta(REG_CTRL_MODE,    "CTRL_MODE",    1, "MODE",    "RW", "控制模式 (0=IDLE..7=POSITION)"),
    RegMeta(REG_TELEM_GROUP,  "TELEM_GROUP",  1, "TELEM",   "RW", "高频遥测分组 (0=关, 1..5=标准JF, 8..15=板级JF, 16..17=标准BIN32, 32..63=板级BIN32)"),
    RegMeta(REG_SPD_TARGET,   "SPD_TARGET",   1, "Q16",     "RW", "速度环目标给定 (PU, [-1, 1])"),
    RegMeta(REG_POS_TARGET,   "POS_TARGET",   1, "S32",     "RW", "位置环目标给定 (Ticks)"),
    RegMeta(REG_ID_SHADOW,    "ID_SHADOW",    1, "Q16",     "RW", "直轴电流影子给定 (PU, [-1, 1])"),
    RegMeta(REG_IQ_SHADOW,    "IQ_SHADOW",    1, "Q16",     "RW", "交轴电流影子给定 (PU, [-1, 1])"),
    RegMeta(REG_UD_SHADOW,    "UD_SHADOW",    1, "Q16",     "RW", "直轴电压影子给定 (PU, [-1, 1])"),
    RegMeta(REG_UQ_SHADOW,    "UQ_SHADOW",    1, "Q16",     "RW", "交轴电压影子给定 (PU, [-1, 1])"),
    RegMeta(REG_SYNC_TOKEN,   "SYNC_TOKEN",   1, "U32",     "WO", "矢量同步提交令牌 (写1原子生效)"),
    RegMeta(REG_OPEN_STEP,    "OPEN_STEP",    1, "Q16",     "RW", "开环旋转模式 (OPEN_VOLT/OPEN_CURR) 有符号单拍电角增量"),
    RegMeta(REG_STOP_MODE,    "STOP_MODE",    1, "STOPMODE","RW", "停机策略 (0=FREE, 1=BRAKE, V3)"),
    RegMeta(REG_TELEM_DIV,    "TELEM_DIV",    1, "U32",     "RW", "高频遥测采样分频 (1..20, 1=全速 FOC)"),
    RegMeta(REG_SYS_CMD,      "SYS_CMD",      1, "U32",     "WO", "系统维护命令 (0xA55A0001=存盘, 0xA55A0002=复位, 0xA55Bxxxx=ABS零点)"),
    # Zone 2: 电机物理与限幅配置 (RW, NVM)
    RegMeta(REG_LD_PU,        "LD_PU",        2, "Q16",     "RW", "D轴电感 (PU, [0, 10])"),
    RegMeta(REG_LQ_PU,        "LQ_PU",        2, "Q16",     "RW", "Q轴电感 (PU, [0, 10])"),
    RegMeta(REG_FLUX_PU,      "FLUX_PU",      2, "Q16",     "RW", "转子磁链 (PU, [0, 5])"),
    RegMeta(REG_IQ_RAMP_STEP, "IQ_RAMP_STEP", 2, "Q16",     "RW", "交轴电流爬坡步长 (PU/Tick)"),
    RegMeta(REG_VQ_RAMP_STEP, "VQ_RAMP_STEP", 2, "Q16",     "RW", "开环电压爬坡步长 (PU/Tick)"),
    RegMeta(REG_SPD_ACC_STEP, "SPD_ACC_STEP", 2, "Q16",     "RW", "速度环加速速率 (PU/s, [1, 100])"),
    RegMeta(REG_SPD_DEC_STEP, "SPD_DEC_STEP", 2, "Q16",     "RW", "速度环减速速率 (PU/s, [1, 100])"),
    RegMeta(REG_IQ_PULL_LIM,  "IQ_PULL_LIM",  2, "Q16",     "RW", "牵引最大电流限幅 (PU)"),
    RegMeta(REG_IQ_REGEN_LIM, "IQ_REGEN_LIM", 2, "Q16",     "RW", "回馈最大电流限幅 (PU)"),
    RegMeta(REG_ZERO_SPD_THD, "ZERO_SPD_THD", 2, "Q16",     "RW", "零速死区判定阈值 (PU)"),
    RegMeta(REG_OPEN_ACC,     "OPEN_ACC",     2, "Q16",     "RW", "开环旋转虚拟电角频率加减速斜率 (PU/s, 0=关闭斜坡)"),
    RegMeta(REG_SENSOR_OFFSET,   "SENSOR_OFFSET",   2, "ANGLE",   "RW", "ABS 电角度零偏 (0..65535 Ticks; 仅 ABS 可写存盘, V3)"),
    RegMeta(REG_SENSOR_INVERT,   "SENSOR_INVERT",   2, "BOOL",    "RW", "ABZ/ABS 方向取反 (0/1; 仅 ABZ/ABS, RAM 在线标定, 不存 NVM)"),
    RegMeta(REG_HALL_CW_SEQ,     "HALL_CW_SEQ",     2, "HALLSEQ", "RW", "Hall 6 扇区正转表 (0x00s0s1s2s3s4s5; 仅 HALL, RAM 标定, 不存 NVM)"),
    # Zone 3: 环路增益 (RW, NVM, pOps 守卫)
    RegMeta(REG_SPD_PI_KP,    "SPD_PI_KP",    3, "Q16",     "RW", "速度环 PI Kp ([0, 500], 步长10, 仅PI)"),
    RegMeta(REG_SPD_PI_KI,    "SPD_PI_KI",    3, "Q16",     "RW", "速度环 PI Ki ([0, 50], 步长2, 仅PI)"),
    RegMeta(REG_IQ_PI_KP,     "IQ_PI_KP",     3, "Q16",     "RW", "交轴电流 PI Kp ([0, 500], 步长20)"),
    RegMeta(REG_IQ_PI_KI,     "IQ_PI_KI",     3, "Q16",     "RW", "交轴电流 PI Ki ([0, 50], 步长5)"),
    RegMeta(REG_ID_PI_KP,     "ID_PI_KP",     3, "Q16",     "RW", "直轴电流 PI Kp ([0, 500], 步长20)"),
    RegMeta(REG_ID_PI_KI,     "ID_PI_KI",     3, "Q16",     "RW", "直轴电流 PI Ki ([0, 50], 步长5)"),
    RegMeta(REG_SPD_LSEF_KP,  "SPD_LSEF_KP",  3, "Q16",     "RW", "速度环 LSEF Kp ([0, 500], 仅LSEF)"),
    RegMeta(REG_SPD_SYNC_MODE,"SPD_SYNC_MODE",3, "SYNCMODE","RW", "观测输入延迟同步核 (0=关,1=一阶,2=广义7/12,3=离散步精确积分)"),
    # Zone 0xFE: SDK 统一高地址系统自描述区 (0xFE00..0xFE24, RO, count=38)
    RegMeta(REG_SYS_MAGIC,        "SYS_MAGIC",        0xFE, "TAG4",     "RO", "权威协议魔数 (0x504D5333 = 'PMS3')"),
    RegMeta(REG_SYS_PROTO_VER,    "SYS_PROTO_VER",    0xFE, "FWVER",    "RO", "自描述通信协议契约版本号"),
    RegMeta(REG_SYS_BOARD_TAG,    "SYS_BOARD_TAG",    0xFE, "TAG4",     "RO", "四字节 ASCII 板型/产品标签"),
    RegMeta(REG_SYS_FW_VER,       "SYS_FW_VER",       0xFE, "FWVER",    "RO", "目标应用/产品固件版本号"),
    RegMeta(REG_SYS_UID32,        "SYS_UID32",        0xFE, "HEX32",    "RO", "MCU 96 位 UID 32 位哈希指纹 (跨通道配对)"),
    RegMeta(REG_SYS_CHAN_CAPS,    "SYS_CHAN_CAPS",    0xFE, "CHANCAPS", "RO", "物理通道与维护服务能力位掩码"),
    RegMeta(REG_SYS_MOTOR_CAPS,   "SYS_MOTOR_CAPS",   0xFE, "CAPS",     "RO", "初始化冻结能力掩码 MTR_CAP_*"),
    RegMeta(REG_SYS_SENSOR_TYPE,  "SYS_SENSOR_TYPE",  0xFE, "SENSOR",   "RO", "编译冻结位置传感器类型"),
    RegMeta(REG_SYS_SENSOR_MASK,  "SYS_SENSOR_MASK",  0xFE, "SENSCAPS", "RO", "固件支持位置传感器掩码"),
    RegMeta(REG_SYS_FOC_FREQ_HZ,  "SYS_FOC_FREQ_HZ",  0xFE, "U32",      "RO", "FOC 高频控制中断频率 (Hz)"),
    RegMeta(REG_SYS_POLE_PAIRS,   "SYS_POLE_PAIRS",   0xFE, "U32",      "RO", "电机极对数"),
    RegMeta(REG_SYS_SPD_BASE_RPM, "SYS_SPD_BASE_RPM", 0xFE, "U32",      "RO", "机械转速标幺基准 (rpm)"),
    RegMeta(REG_SYS_SPD_MIN_PU,   "SYS_SPD_MIN_PU",   0xFE, "Q16",      "RO", "速度模式最小目标幅值下限 (PU)"),
    RegMeta(REG_SYS_SPD_MAX_PU,   "SYS_SPD_MAX_PU",   0xFE, "Q16",      "RO", "速度模式最大目标幅值上限 (PU)"),
    RegMeta(REG_SYS_REG_TYPES,    "SYS_REG_TYPES",    0xFE, "REGTYPES", "RO", "四环调节器激活类型打包 (Id/Iq/Spd/Pos)"),
    RegMeta(REG_SYS_OD_EPOCH,     "OD_EPOCH",         0xFE, "U32",      "RO", "对象字典参数修订纪元号 (每次有效改参/导入递增)"),
    RegMeta(REG_SYS_NVM_STATE,    "NVM_STATE",        0xFE, "NVMSTAT",  "RO", "NVM 状态字 (State / Dirty / LastResult)"),
    RegMeta(REG_SYS_OD_SCHEMA_HASH, "OD_SCHEMA_HASH",   0xFE, "HEX32",    "RO", "外部 od_profile.json 业务字典 FNV-1a 32 位契约指纹"),
    RegMeta(REG_SYS_CORE_VER,     "SYS_CORE_VER",     0xFE, "FWVER",    "RO", "电机控制内核版本号 (MTR_Core_GetVersion)"),
    RegMeta(REG_SYS_VBASE_MV,     "SYS_VBASE_MV",     0xFE, "U32",      "RO", "基准相电压峰值 (mV, 可选扩展)"),
    RegMeta(REG_SYS_IBASE_MA,     "SYS_IBASE_MA",     0xFE, "U32",      "RO", "基准相电流峰值 (mA, 可选扩展)"),
    RegMeta(REG_SYS_PWM_SCALE,    "SYS_PWM_SCALE",    0xFE, "HEX32",    "RO", "PWM 硬件刻度 ((Deadtime_ns<<16)|Arr_ticks, 可选扩展)"),
    RegMeta(REG_SYS_EXT_PROFILE_ID, "SYS_EXT_PROFILE_ID", 0xFE, "TAG4", "RO", "声明式扩展包四字节身份标识 (0=回退 BOARD_TAG)"),
    RegMeta(REG_SYS_EXT_CAP_MASK, "SYS_EXT_CAP_MASK", 0xFE, "EXTCAPS",  "RO", "声明式扩展包能力位掩码 (EXT_CAP_*)"),
    RegMeta(REG_SYS_FAULT_META,   "FAULT_SNAP_META",  0xFE, "HEX32",    "RO", "首因故障快照元信息 (Valid/State/Mode/Align)"),
    RegMeta(REG_SYS_FAULT_FIRST,  "FAULT_SNAP_FIRST", 0xFE, "BITS",     "RO", "首因故障位掩码 (FirstFault)"),
    RegMeta(REG_SYS_FAULT_SPD_FBK,"FAULT_SNAP_SPD",   0xFE, "Q16",      "RO", "跳闸首拍机械转速反馈 (PU)"),
    RegMeta(REG_SYS_FAULT_SPD_REF,"FAULT_SNAP_SREF",  0xFE, "Q16",      "RO", "跳闸首拍速度斜坡参考 (PU)"),
    RegMeta(REG_SYS_FAULT_IQ_FBK, "FAULT_SNAP_IQ",    0xFE, "Q16",      "RO", "跳闸首拍交轴电流反馈 (PU)"),
    RegMeta(REG_SYS_FAULT_IQ_REF, "FAULT_SNAP_IQREF", 0xFE, "Q16",      "RO", "跳闸首拍交轴电流参考 (PU)"),
    RegMeta(REG_SYS_FAULT_VBUS,   "FAULT_SNAP_VBUS",  0xFE, "Q16",      "RO", "跳闸首拍直接量测母线电压 (PU)"),
    RegMeta(REG_SYS_FAULT_AUX,    "FAULT_SNAP_AUX",   0xFE, "HEX32",    "RO", "跳闸首拍辅助现场 ((ElecTicks<<16)|Temp_dC)"),
    RegMeta(REG_SYS_OUTER_FREQ_HZ,"SYS_OUTER_FREQ_HZ",0xFE, "U32",      "RO", "外环执行频率 (Hz, 未实现时回退 SYS_FOC_FREQ_HZ)"),
)

REG_BY_ADDR: dict[int, RegMeta] = {r.addr: r for r in OD_REGS}
REG_BY_NAME: dict[str, RegMeta] = {r.name.lower(): r for r in OD_REGS}

MAIN_STATE_NAMES: dict[int, str] = tp.MAIN_STATE_NAMES

CTRL_MODE_IDLE      = 0
CTRL_MODE_LOCK_AXIS = 1
CTRL_MODE_OPEN_VOLT = 2
CTRL_MODE_OPEN_CURR = 3
CTRL_MODE_VOLTAGE   = 4
CTRL_MODE_TORQUE    = 5
CTRL_MODE_VELOCITY  = 6
CTRL_MODE_POSITION  = 7

CTRL_MODE_NAMES: dict[int, str] = {
    CTRL_MODE_IDLE:      "IDLE",
    CTRL_MODE_LOCK_AXIS: "LOCK_AXIS",
    CTRL_MODE_OPEN_VOLT: "OPEN_VOLT",
    CTRL_MODE_OPEN_CURR: "OPEN_CURR",
    CTRL_MODE_VOLTAGE:   "VOLTAGE",
    CTRL_MODE_TORQUE:    "TORQUE",
    CTRL_MODE_VELOCITY:  "VELOCITY",
    CTRL_MODE_POSITION:  "POSITION",
}

CTRL_MODE_ALIASES: dict[str, int] = {
    "idle": CTRL_MODE_IDLE,
    "lock": CTRL_MODE_LOCK_AXIS, "lock_axis": CTRL_MODE_LOCK_AXIS,
    "open": CTRL_MODE_OPEN_VOLT, "openvolt": CTRL_MODE_OPEN_VOLT, "open_volt": CTRL_MODE_OPEN_VOLT,
    "if": CTRL_MODE_OPEN_CURR, "opencurr": CTRL_MODE_OPEN_CURR, "open_curr": CTRL_MODE_OPEN_CURR,
    "volt": CTRL_MODE_VOLTAGE, "voltage": CTRL_MODE_VOLTAGE,
    "trq": CTRL_MODE_TORQUE, "torque": CTRL_MODE_TORQUE,
    "vel": CTRL_MODE_VELOCITY, "spd": CTRL_MODE_VELOCITY, "velocity": CTRL_MODE_VELOCITY,
    "pos": CTRL_MODE_POSITION, "position": CTRL_MODE_POSITION,
}

TELEM_GROUP_NAMES: dict[int, str] = {
    0: "OFF",
    1: "JF:SPEED",
    2: "JF:ADRC",
    3: "JF:CURR",
    4: "JF:PHASE",
    5: "JF:PWM",
    16: "BIN:STD_CTRL",
    17: "BIN:STD_INNER",
}

SPD_SYNC_MODE_NAMES: dict[int, str] = {
    0: "NONE",
    1: "FIRST_ORD",
    2: "GEN_ZP(7/12)",
    3: "STEP_INT",
}

STOP_MODE_NAMES: dict[int, str] = {
    0: "FREE",
    1: "BRAKE",
}

SENSOR_NONE = 0
SENSOR_HALL = 1
SENSOR_ABS_RAW = 2
SENSOR_EXTERNAL = 3
SENSOR_ABZ = 4

SENSOR_TYPE_NAMES: dict[int, str] = {
    SENSOR_NONE: "NONE",
    SENSOR_HALL: "HALL",
    SENSOR_ABS_RAW: "ABS_RAW",
    SENSOR_EXTERNAL: "EXTERNAL",
    SENSOR_ABZ: "ABZ",
}

CAP_BIT_NAMES: dict[int, str] = {
    0:  "HW_PHASE_CUR",
    1:  "HW_IBUS",
    2:  "HW_TEMP",
    3:  "HW_FAULT_IN",
    4:  "HW_BRIDGE_DIAG",
    5:  "HW_BRAKE",
    8:  "FBK_ANGLE",
    9:  "FBK_MECH_ABS",
    10: "FBK_SPD_DIRECT",
    16: "MODE_IDLE",
    17: "MODE_LOCK_AXIS",
    18: "MODE_OPEN_VOLT",
    19: "MODE_OPEN_CURR",
    20: "MODE_VOLTAGE",
    21: "MODE_TORQUE",
    22: "MODE_VELOCITY",
    23: "MODE_POSITION",
    24: "FEAT_OFFSET_CALIB",
    25: "FEAT_SW_OC",
    26: "FEAT_SW_STALL",
    27: "FEAT_SW_OT",
}

STATUS_BIT_NAMES: dict[int, str] = {
    0:  "INITIALIZED",
    1:  "PWM_ACTIVE",
    2:  "BRAKE_ACTIVE",
    3:  "DRIVE_ALLOWED",
    4:  "FAULTED",
    5:  "FAULT_RESETTABLE",
    6:  "SAFE_LOCKED",
    7:  "QUIESCENT",
    8:  "OFFSET_VALID",
    9:  "ALIGN_ROUGH",
    10: "ALIGN_ABS",
    16: "WARN_OC",
    17: "WARN_OT",
    18: "WARN_UV",
}

FAULT_BIT_NAMES: dict[int, str] = {
    0:  "OVER_VOLT",
    1:  "UNDER_VOLT",
    2:  "OVER_CURR",
    3:  "STALL",
    4:  "SHORT_U",
    5:  "SHORT_V",
    6:  "SHORT_W",
    7:  "ALIGN_FAILED",
    8:  "ENCODER/SENSOR",
    9:  "INTERNAL",
    10: "DRIVER",
    11: "HW_BREAK",
    12: "OVER_TEMP",
    13: "EXTERNAL",
    14: "CALIB_FAILED",
    15: "FAST_TIMEOUT",
    16: "OBSERVER_DIV",
    17: "OVER_SPEED",
    18: "RUNAWAY",
}

VALID_FAULT_MASK: int = sum(1 << bit for bit in FAULT_BIT_NAMES)

EXCEPTION_NAMES: dict[int, str] = {
    1: "非法功能码",
    2: "非法数据地址/无权限/分支未激活",
    3: "非法数据值/越界/超步长",
    4: "从机故障/协议锁定",
    6: "设备忙/当前状态拒绝",
}

NVM_STATE_NAMES: dict[int, str] = {
    0: "UNINIT",
    1: "IDLE",
    2: "PENDING",
    3: "BUSY",
    4: "ERROR",
    5: "DEBOUNCING",
}

REG_TYPE_NAMES: dict[int, str] = {
    0: "NONE",
    1: "PI",
    2: "IP",
    3: "PD",
    4: "LSEF",
}


def decode_fw_ver(u32: int) -> str:
    return f"v{(u32 >> 16) & 0xFF}.{(u32 >> 8) & 0xFF}.{u32 & 0xFF}"


def decode_board_tag(u32: int) -> str:
    raw = bytes(((u32 >> 24) & 0xFF, (u32 >> 16) & 0xFF, (u32 >> 8) & 0xFF, u32 & 0xFF))
    try:
        txt = raw.decode("ascii").strip("\x00 ")
        return txt if txt.isprintable() and txt else f"0x{u32:08X}"
    except UnicodeDecodeError:
        return f"0x{u32:08X}"


def decode_nvm_state(u32: int) -> tuple[int, bool, int]:
    """解包 0xFE20 NVM_STATE: 返回 (state_enum, dirty_bool, last_result_s8)。"""
    st = u32 & 0xFF
    dirty = bool((u32 >> 8) & 0x01)
    res_b = (u32 >> 16) & 0xFF
    res_s8 = res_b - 256 if res_b >= 128 else res_b
    return st, dirty, res_s8


def format_nvm_state(u32: int) -> str:
    st, dirty, res = decode_nvm_state(u32)
    name = NVM_STATE_NAMES.get(st, str(st))
    return f"{name}, Dirty={'1' if dirty else '0'}, LastRes={res}"


def decode_reg_types(u32: int) -> dict[str, int]:
    return {
        "id": u32 & 0xFF,
        "iq": (u32 >> 8) & 0xFF,
        "spd": (u32 >> 16) & 0xFF,
        "pos": (u32 >> 24) & 0xFF,
    }


def format_reg_types(u32: int) -> str:
    d = decode_reg_types(u32)
    return " / ".join(f"{k.upper()}:{REG_TYPE_NAMES.get(v, str(v))}" for k, v in d.items())


# ============================================================
# 编码/解码工具函数
# ============================================================
def crc16(data: bytes | bytearray | memoryview) -> int:
    """Modbus RTU 标准 CRC16 (多项式 0xA001, 初值 0xFFFF)，复用 _telem_proto 查表真源。"""
    return tp.crc16_modbus(data)


def fmt_hex(data: bytes) -> str:
    return " ".join(f"{b:02X}" for b in data)


def build_modbus_frame(slave: int, func: int, data: bytes = b"") -> bytes:
    """构造完整 Modbus RTU 帧（含小端 CRC16）"""
    raw = bytes([slave & 0xFF, func & 0xFF]) + data
    c = crc16(raw)
    return raw + bytes([c & 0xFF, c >> 8])


def regs_to_u32(lo: int, hi: int) -> int:
    return ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)


def u32_to_s32(u32: int) -> int:
    u32 &= 0xFFFFFFFF
    return u32 if u32 < 0x80000000 else u32 - 0x100000000


def s32_to_regs(val32: int) -> tuple[int, int]:
    u32 = val32 & 0xFFFFFFFF
    return (u32 & 0xFFFF, (u32 >> 16) & 0xFFFF)


def float_to_q16(val_pu: float) -> int:
    return int(round(val_pu * 65536.0))


def decode_bitmask(val32: int, bit_names: dict[int, str]) -> str:
    if val32 == 0:
        return "0 (NONE)"
    bits = []
    for b in range(32):
        if val32 & (1 << b):
            bits.append(bit_names.get(b, f"BIT{b}"))
    return f"0x{val32:08X} ({', '.join(bits)})"


def decode_fault_bits(val32: int) -> str:
    return decode_bitmask(val32, FAULT_BIT_NAMES)


@dataclass(frozen=True)
class FaultSnapshot:
    """SDK 统一首因故障冻结快照 (`0xFE30..0xFE3E`, 8 × U32 = 16 regs)。"""
    valid: bool
    state: int
    ctrl_mode: int
    align_status: int
    first_fault: int
    spd_fbk_pu: float
    spd_ref_pu: float
    iq_fbk_pu: float
    iq_ref_pu: float
    vbus_pu: float
    temp_c: float
    elec_ticks: int


def decode_fault_snapshot(regs: list[int]) -> FaultSnapshot | None:
    """将 0xFE30 起连续 16 个 16-bit 寄存器解码为 FaultSnapshot。"""
    if len(regs) < SYS_FAULT_REG_COUNT:
        return None
    u = [regs_to_u32(regs[2 * k], regs[2 * k + 1]) for k in range(8)]
    meta = u[0]
    aux = u[7]
    temp_raw = aux & 0xFFFF
    temp_s16 = temp_raw - 0x10000 if temp_raw >= 0x8000 else temp_raw
    return FaultSnapshot(
        valid=bool(meta & 0x01),
        state=(meta >> 8) & 0xFF,
        ctrl_mode=(meta >> 16) & 0xFF,
        align_status=(meta >> 24) & 0xFF,
        first_fault=u[1],
        spd_fbk_pu=u32_to_s32(u[2]) / 65536.0,
        spd_ref_pu=u32_to_s32(u[3]) / 65536.0,
        iq_fbk_pu=u32_to_s32(u[4]) / 65536.0,
        iq_ref_pu=u32_to_s32(u[5]) / 65536.0,
        vbus_pu=u32_to_s32(u[6]) / 65536.0,
        temp_c=temp_s16 / 10.0,
        elec_ticks=(aux >> 16) & 0xFFFF,
    )


def format_fault_snapshot(snap: FaultSnapshot) -> str:
    """将首因故障黑匣子快照格式化为紧凑可读摘要。"""
    if not snap.valid:
        return "无有效首因故障快照"
    st_name = MAIN_STATE_NAMES.get(snap.state, str(snap.state))
    md_name = CTRL_MODE_NAMES.get(snap.ctrl_mode, str(snap.ctrl_mode))
    return (
        f"首因: {decode_fault_bits(snap.first_fault)} | "
        f"跳闸态: {st_name}/{md_name} (align={snap.align_status}) | "
        f"Spd={snap.spd_fbk_pu:+.4f}/{snap.spd_ref_pu:+.4f} PU, "
        f"Iq={snap.iq_fbk_pu:+.4f}/{snap.iq_ref_pu:+.4f} PU, "
        f"Vbus={snap.vbus_pu:.3f} PU, Temp={snap.temp_c:.1f}°C, "
        f"θe={snap.elec_ticks * 360.0 / 65536.0:.1f}°"
    )


def pack_hall_seq(seq: tuple[int, ...] | list[int]) -> int:
    """将 6 字节霍尔正转序列打包为 0x00s0s1s2s3s4s5"""
    if len(seq) != 6 or sorted(seq) != [1, 2, 3, 4, 5, 6]:
        raise ValueError(f"非法 Hall 序列: {seq}")
    packed = 0
    for code in seq:
        packed = (packed << 4) | (int(code) & 0x0F)
    return packed


def unpack_hall_seq(packed: int) -> tuple[int, ...] | None:
    """解包 0x00s0s1s2s3s4s5 并校验 6 扇区码均为 1..6 且互异"""
    u32 = packed & 0xFFFFFFFF
    if (u32 >> 24) != 0:
        return None
    seq = tuple((u32 >> (20 - 4 * i)) & 0x0F for i in range(6))
    if sorted(seq) != [1, 2, 3, 4, 5, 6]:
        return None
    return seq


def format_hall_seq(packed: int) -> str:
    seq = unpack_hall_seq(packed)
    if seq is None:
        return f"0x{packed & 0xFFFFFFFF:08X} (INVALID)"
    return f"0x{packed & 0xFFFFFFFF:08X} ({list(seq)})"


def format_sensor_cap_mask(mask: int) -> str:
    return decode_bitmask(mask, SENSOR_TYPE_NAMES)


def format_chan_caps(mask: int) -> str:
    return decode_bitmask(mask, CHAN_CAP_BIT_NAMES)


def format_ext_caps(mask: int) -> str:
    return decode_bitmask(mask, EXT_CAP_BIT_NAMES)


def format_od_value(addr: int, val32: int) -> str:
    """根据寄存器元数据表将 32 位值格式化为可读字符串"""
    meta = REG_BY_ADDR.get(addr)
    sval32 = u32_to_s32(val32)
    if meta is None:
        return f"U32={val32} / S32={sval32} / Q16={sval32 / 65536.0:.6f} PU (0x{val32:08X})"

    dtype = meta.dtype
    if dtype == "Q16":
        return f"{sval32 / 65536.0:+.6f} PU (raw={sval32}, 0x{val32:08X})"
    if dtype == "TEMP_DC":
        return f"{sval32 / 10.0:+.1f} °C (raw={sval32}, 0x{val32:08X})"
    if dtype == "BITS":
        return decode_fault_bits(val32)
    if dtype == "CAPS":
        return decode_bitmask(val32, CAP_BIT_NAMES)
    if dtype == "STATBITS":
        return decode_bitmask(val32, STATUS_BIT_NAMES)
    if dtype == "STATE":
        return f"{val32} ({MAIN_STATE_NAMES.get(val32, 'UNKNOWN')})"
    if dtype == "MODE":
        return f"{val32} ({CTRL_MODE_NAMES.get(val32, 'UNKNOWN')})"
    if dtype == "STOPMODE":
        return f"{val32} ({STOP_MODE_NAMES.get(val32, 'UNKNOWN')})"
    if dtype == "TELEM":
        return f"{val32} ({TELEM_GROUP_NAMES.get(val32, 'CUSTOM')})"
    if dtype == "SENSOR":
        return f"{val32} ({SENSOR_TYPE_NAMES.get(val32, 'UNKNOWN')})"
    if dtype == "SENSCAPS":
        return format_sensor_cap_mask(val32)
    if dtype == "CHANCAPS":
        return format_chan_caps(val32)
    if dtype == "EXTCAPS":
        return format_ext_caps(val32)
    if dtype == "HEX32":
        return f"0x{val32 & 0xFFFFFFFF:08X}"
    if dtype == "HALLSEQ":
        return format_hall_seq(val32)
    if dtype == "SYNCMODE":
        return f"{val32} ({SPD_SYNC_MODE_NAMES.get(val32, 'UNKNOWN')})"
    if dtype == "FWVER":
        return f"{decode_fw_ver(val32)} (0x{val32:08X})"
    if dtype == "TAG4":
        return f"{decode_board_tag(val32)} (0x{val32:08X})"
    if dtype == "NVMSTAT":
        return f"{format_nvm_state(val32)} (0x{val32:08X})"
    if dtype == "REGTYPES":
        return f"{format_reg_types(val32)} (0x{val32:08X})"
    if dtype == "BOOL":
        return f"{val32} ({'YES/ON' if val32 else 'NO/OFF'})"
    if dtype == "ANGLE":
        deg = (val32 & 0xFFFF) * 360.0 / 65536.0
        return f"{val32} Ticks ({deg:.2f}°)"
    if dtype == "S32":
        return f"{sval32} (0x{val32:08X})"
    return f"{val32} (0x{val32:08X})"


def parse_uint(s: str) -> int:
    """解析十六进制 (0x...) 或十进制整数"""
    return int(s.strip(), 0)


def parse_reg_ref(token: str) -> int:
    """支持寄存器名称 (不区分大小写) 或十六进制/十进制地址"""
    key = token.strip().lower()
    if key in REG_BY_NAME:
        return REG_BY_NAME[key].addr
    if key in ("lock", "lock_ctrl"):
        return REG_LOCK_CTRL
    val = int(key, 0)
    if not (0 <= val <= 0xFFFF):
        raise ValueError(f"寄存器地址越界: {token}")
    return val


def is_modbus_exception(resp: Any) -> bool:
    """区分从机返回的 Modbus 异常帧 vs 串口超时/IO 错误"""
    exc = getattr(resp, "exception_code", None)
    return isinstance(exc, int) and exc != 0



# ============================================================
# 串口扫描、空闲检测与启动选择（零接触 lsof，不干扰 VOFA+ 等已占串口）
# ============================================================
_KNOWN_USB_CHIPS: dict[tuple[int, int], str] = {
    (0x1A86, 0x7523): "CH340",
    (0x1A86, 0x5523): "CH341",
    (0x1A86, 0x55D4): "CH9102",
    (0x1A86, 0xFE0C): "CH32-CDC",
    (0x0483, 0x5710): "STM32-CDC",
    (0x0483, 0x5740): "STM32-CDC",
    (0x1A86, 0x8010): "WCH-Link",
    (0x0403, 0x6001): "FT232R",
    (0x0403, 0x6010): "FT2232",
    (0x0403, 0x6015): "FT231X",
    (0x10C4, 0xEA60): "CP210x",
    (0x067B, 0x2303): "PL2303",
}

_RS485_PREFERRED_CHIPS: set[str] = {
    "CH340", "CH341", "CH9102", "FT232R", "FT2232", "FT231X", "CP210x", "PL2303",
}


@dataclass(frozen=True)
class SerialPortInfo:
    device: str
    description: str
    vid: int | None
    pid: int | None
    chip_tag: str
    is_usb: bool
    busy_by: str | None
    priority: int

    def label_detail(self) -> str:
        desc = self.description if self.description and self.description.lower() != "n/a" else ""
        vid_pid = f"{self.vid:04X}:{self.pid:04X}" if (self.vid is not None and self.pid is not None) else ""
        tag_parts = [p for p in (self.chip_tag, vid_pid) if p]
        tag = f"[{' '.join(tag_parts)}]" if tag_parts else ""
        return " ".join(p for p in (desc, tag) if p) or "系统串口"


def _probe_busy_ports_lsof(devices: list[str]) -> dict[str, str] | None:
    """macOS/Linux 下通过 lsof 只读查询占用进程，不 open 串口设备，避免触发 DTR/RTS 或干扰 VOFA+"""
    lsof_bin = shutil.which("lsof") or ("/usr/sbin/lsof" if os.path.exists("/usr/sbin/lsof") else None)
    if not lsof_bin or not devices:
        return None

    # macOS 需同时核查 /dev/cu.* 与对应的 /dev/tty.*，两者在内核中互斥
    alias_to_dev: dict[str, str] = {}
    query_paths: list[str] = []
    for dev in devices:
        if os.path.exists(dev):
            alias_to_dev[dev] = dev
            query_paths.append(dev)
        if dev.startswith("/dev/cu."):
            tty_dev = "/dev/tty." + dev[len("/dev/cu."):]
            if os.path.exists(tty_dev):
                alias_to_dev[tty_dev] = dev
                query_paths.append(tty_dev)

    if not query_paths:
        return {}

    try:
        res = subprocess.run(
            [lsof_bin, "-Fpcn", "--", *query_paths],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None

    busy_map: dict[str, list[str]] = {}
    cur_pid = ""
    cur_cmd = ""
    for line in res.stdout.splitlines():
        if not line:
            continue
        prefix, val = line[0], line[1:]
        if prefix == "p":
            cur_pid = val
            cur_cmd = ""
        elif prefix == "c":
            cur_cmd = val
        elif prefix == "n":
            mapped = alias_to_dev.get(val)
            if mapped is not None:
                owner = cur_cmd or f"pid:{cur_pid}"
                owners = busy_map.setdefault(mapped, [])
                if owner not in owners:
                    owners.append(owner)

    return {dev: ",".join(owners) for dev, owners in busy_map.items()}


def _probe_busy_port_fallback(device: str) -> str | None:
    """无 lsof 环境（如 Windows 或精简 Linux）下的保守占用探测"""
    if os.name == "nt":
        try:
            import serial  # type: ignore[import-untyped]
            s = serial.Serial()
            s.port = device
            s.timeout = 0
            s.dtr = False
            s.rts = False
            s.open()
            s.close()
            return None
        except Exception:
            return "其他程序"

    if not os.path.exists(device):
        return None
    flags = os.O_RDONLY | getattr(os, "O_NONBLOCK", 0) | getattr(os, "O_NOCTTY", 0)
    try:
        fd = os.open(device, flags)
        os.close(fd)
        return None
    except OSError as e:
        if e.errno in (errno.EBUSY, errno.EACCES, errno.EPERM):
            return "其他程序"
        return None


def _port_sort_key(info: SerialPortInfo) -> tuple[int, int, str]:
    dev_low = info.device.lower()
    if dev_low.startswith("com") and dev_low[3:].isdigit():
        return (info.priority, int(dev_low[3:]), dev_low)
    return (info.priority, 0, dev_low)


def scan_serial_ports(
    include_non_usb: bool = False,
    *,
    probe_busy: bool = True,
) -> tuple[list[SerialPortInfo], list[SerialPortInfo]]:
    """扫描当前串口并分离 (空闲列表, 已占用列表)，优先将 USB-RS485/UART 适配器排在最前。

    注意：Windows 下无只读 `lsof`，后台周期扫描应传 `probe_busy=False`，避免每拍 open/close 惊扰串口或重置 DTR。
    """
    try:
        from serial.tools import list_ports  # type: ignore[import-untyped]
        raw_ports = list(list_ports.comports())
    except Exception:
        return [], []

    candidates: list[tuple[Any, bool]] = []
    for p in raw_ports:
        dev_low = p.device.lower()
        is_win_com = dev_low.startswith("com") and dev_low[3:].isdigit()
        is_usb = (
            (p.vid is not None)
            or is_win_com
            or any(k in dev_low for k in ("usbserial", "usbmodem", "ttyacm", "ttyusb", "wchusb"))
        )
        candidates.append((p, is_usb))

    virt_env = os.environ.get("PMSM_VIRTUAL_PORTS", "").strip()
    virt_items: list[tuple[str, str]] = []
    if virt_env:
        seen_v: set[str] = set()
        for raw_tok in virt_env.split(","):
            tok = raw_tok.strip()
            if not tok:
                continue
            if "=" in tok:
                vdev, vdesc = tok.split("=", 1)
                vdev, vdesc = vdev.strip(), vdesc.strip()
            else:
                vdev, vdesc = tok, "PMSM Virtual Serial"
            if vdev and vdev not in seen_v and os.path.exists(vdev):
                seen_v.add(vdev)
                virt_items.append((vdev, vdesc or "PMSM Virtual Serial"))

    usb_only = [item for item in candidates if item[1]]
    if include_non_usb:
        selected = candidates
    elif usb_only:
        selected = usb_only
    elif virt_items:
        # 仅连接虚拟仿真串口且无真实 USB 串口时，不混入蓝牙/系统调试串口
        selected = []
    else:
        selected = candidates

    devices = [p.device for p, _ in selected]
    busy_lsof = _probe_busy_ports_lsof(devices) if probe_busy else {}

    free_ports: list[SerialPortInfo] = []
    busy_ports: list[SerialPortInfo] = []

    for p, is_usb in selected:
        chip_tag = _KNOWN_USB_CHIPS.get((p.vid, p.pid), "") if (p.vid is not None and p.pid is not None) else ""
        dev_low = p.device.lower()
        if "usbserial" in dev_low or chip_tag in _RS485_PREFERRED_CHIPS:
            prio = 0
        elif is_usb:
            prio = 1
        else:
            prio = 2

        if not probe_busy:
            busy_by = None
        elif busy_lsof is not None:
            busy_by = busy_lsof.get(p.device)
        else:
            busy_by = _probe_busy_port_fallback(p.device)

        info = SerialPortInfo(
            device=p.device,
            description=getattr(p, "description", "") or "",
            vid=p.vid,
            pid=p.pid,
            chip_tag=chip_tag,
            is_usb=is_usb,
            busy_by=busy_by,
            priority=prio,
        )
        if busy_by is None:
            free_ports.append(info)
        else:
            busy_ports.append(info)

    free_ports.sort(key=_port_sort_key)
    busy_ports.sort(key=_port_sort_key)

    # 注入开发/仿真虚拟串口（由仿真进程持有 PTY 从端保活，跳过 lsof 误报占用；通道互斥仍由上位机自身维护）
    if virt_items:
        seen_devs = {p.device for p in free_ports} | {p.device for p in busy_ports}
        for vdev, vdesc in reversed(virt_items):
            if vdev in seen_devs:
                continue
            seen_devs.add(vdev)
            free_ports.insert(
                0,
                SerialPortInfo(
                    device=vdev,
                    description=vdesc,
                    vid=None,
                    pid=None,
                    chip_tag="VIRT",
                    is_usb=True,
                    busy_by=None,
                    priority=0,
                ),
            )

    return free_ports, busy_ports


