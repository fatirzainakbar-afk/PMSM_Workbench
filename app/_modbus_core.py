#!/usr/bin/env python3
"""
PMSM SDK V3 — Modbus RTU 寄存器表、帧解析、单口交互控制台与链路压测核心模块
=============================================================================
目标: PMSM SDK V3 电机驱动器 (AppKit/2_comm/kit_modbus_rtu.c & app_dict.h，跨目标平台通用)
串口: TTL / RS-485 / USB-CDC (默认 115200/8N1)
从机地址: 1
OD 映射: 标准 32-bit 偶数步进保持寄存器 (每参数占 [base, base+1] 两个 16-bit 小端字, SubIndex=0)

用法 (通过统一入口 pmsm_cli.py 调用):
  python app/pmsm_cli.py console              # 单口交互控制台
  python app/pmsm_cli.py diag --detail        # 逐帧解析与开放协议自检
  python app/pmsm_cli.py stress               # 只读压测 (10ms 间隔)
  python app/pmsm_cli.py stress --rw          # 读写混合压测 (0x06 + 0x10)
  python app/pmsm_cli.py stress -s 0          # 全速压测 (0ms 间隔)

Modbus RTU 帧格式:
┌───────┬───────┬──────────────┬───────┬───────┐
│ 从机号 │ 功能码 │ 数据 (不定长)  │ CRC_L │ CRC_H │
│  1B   │  1B   │    N Bytes   │  1B   │  1B   │
└───────┴───────┴──────────────┴───────┴───────┘

异常码: 0x01=非法功能码  0x02=非法地址/无权限/分支未激活  0x03=非法数据值/越界/超步长  0x04=从机故障/协议锁定  0x06=设备忙/运行态拒绝
"""

# pyright: reportMissingParameterType=false, reportUnknownParameterType=false, reportUnknownVariableType=false, reportUnknownMemberType=false, reportUnknownArgumentType=false

import argparse
import errno
import logging
import os
import random
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Any

try:
    import readline  # noqa: F401  # 启用交互模式下方向键历史记录与行编辑
except ImportError:
    pass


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
REG_POS_MODE     = 0x010C
REG_ID_SHADOW    = 0x010E
REG_IQ_SHADOW    = 0x0110
REG_UD_SHADOW    = 0x0112
REG_UQ_SHADOW    = 0x0114
REG_SYNC_TOKEN   = 0x0116
REG_VF_STEP      = 0x0118  # V3
REG_STOP_MODE    = 0x011A  # V3
REG_TELEM_DIV    = 0x011C  # V3 (高频遥测采样分频 1..20)
REG_SYS_CMD      = 0x011E  # V3.1 WO U32: 带魔数系统维护命令

SYSCMD_NVM_SAVE       = 0xA55A0001
SYSCMD_SOFT_RESET     = 0xA55A0002
SYSCMD_ABS_MTP_PREFIX = 0xA55B0000

# 域 2: 电机物理、限幅与传感器在线标定区 (V2: 0x0200..0x0214; V3: ..0x021A, RW)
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
REG_POS_BASE        = 0x0214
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
REG_SPD_SYNC_MODE  = 0x030E  # V3 (仅 HALL, RAM 在线切: 0=NONE,1=1ST,2=GEN_ZP,3=SECTOR)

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

REG_OD_EPOCH           = REG_SYS_OD_EPOCH
REG_NVM_STATE          = REG_SYS_NVM_STATE

SYS_MAGIC_VAL          = 0x504D5333  # "PMS3"
SYS_PROTO_VER_MIN      = 0x00010000  # 自描述协议契约 v1.0.0 起步

# 物理通道与维护服务位掩码 (KIT_OD_CHAN_CAP_*)
CHAN_CAP_CMD_MODBUS  = 1 << 0
CHAN_CAP_DATA_TELEM  = 1 << 1
CHAN_CAP_LOG_UART    = 1 << 2
CHAN_CAP_SYS_NVM     = 1 << 3
CHAN_CAP_SYS_RESET   = 1 << 4
CHAN_CAP_SYS_ABS_MTP = 1 << 5
CHAN_CAP_TELEM_BIN32 = 1 << 6
CHAN_CAP_TELEM_JF4   = 1 << 7

CHAN_CAP_BIT_NAMES: dict[int, str] = {
    0: "CMD_MODBUS",
    1: "DATA_TELEM",
    2: "LOG_UART",
    3: "SYS_NVM",
    4: "SYS_RESET",
    5: "SYS_ABS_MTP",
    6: "TELEM_BIN32",
    7: "TELEM_JF4",
}


@dataclass(frozen=True)
class RegMeta:
    addr: int
    name: str
    zone: int
    dtype: str   # "BITS" | "STATE" | "Q16" | "ANGLE" | "BOOL" | "U32" | "S32" | "MODE" | "TELEM" | "POSMODE"
    access: str  # "RO" | "RW" | "WO"
    desc: str


OD_REGS: tuple[RegMeta, ...] = (
    # Zone 0: 遥测与状态 (RO)
    RegMeta(REG_FAULT_CODE,   "FAULT_CODE",   0, "BITS",    "RO", "故障码位掩码 (0=无故障)"),
    RegMeta(REG_MAIN_STATE,   "MAIN_STATE",   0, "STATE",   "RO", "主状态机 (0=INIT..7=FAULT)"),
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
    RegMeta(REG_CTRL_MODE,    "CTRL_MODE",    1, "MODE",    "RW", "控制模式 (0=IDLE..6=LOCK_AXIS)"),
    RegMeta(REG_TELEM_GROUP,  "TELEM_GROUP",  1, "TELEM",   "RW", "高频遥测分组 (0=关, 1..6=VOFA+4ch, 16..18=32B二进制)"),
    RegMeta(REG_SPD_TARGET,   "SPD_TARGET",   1, "Q16",     "RW", "速度环目标给定 (PU, [-1, 1])"),
    RegMeta(REG_POS_TARGET,   "POS_TARGET",   1, "S32",     "RW", "位置环目标给定 (Ticks)"),
    RegMeta(REG_POS_MODE,     "POS_MODE",     1, "POSMODE", "RW", "定位模式 (0=ABS, 1=SHORTEST, 2=VIA_BASE)"),
    RegMeta(REG_ID_SHADOW,    "ID_SHADOW",    1, "Q16",     "RW", "直轴电流影子给定 (PU, [-1, 1])"),
    RegMeta(REG_IQ_SHADOW,    "IQ_SHADOW",    1, "Q16",     "RW", "交轴电流影子给定 (PU, [-1, 1])"),
    RegMeta(REG_UD_SHADOW,    "UD_SHADOW",    1, "Q16",     "RW", "直轴电压影子给定 (PU, [-1, 1])"),
    RegMeta(REG_UQ_SHADOW,    "UQ_SHADOW",    1, "Q16",     "RW", "交轴电压影子给定 (PU, [-1, 1])"),
    RegMeta(REG_SYNC_TOKEN,   "SYNC_TOKEN",   1, "U32",     "WO", "矢量同步提交令牌 (写1原子生效)"),
    RegMeta(REG_VF_STEP,      "VF_STEP",      1, "Q16",     "RW", "开环 V/F 有符号单拍电角增量 (V3)"),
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
    RegMeta(REG_POS_BASE,        "POS_BASE",        2, "S32",     "RW", "位置环基准锚定角 (Ticks, V2)"),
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
    RegMeta(REG_SPD_SYNC_MODE,"SPD_SYNC_MODE",3, "SYNCMODE","RW", "Hall 观测输入同步核 (0=关,1=一阶,2=广义7/12,3=扇区积分)"),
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
)

REG_BY_ADDR: dict[int, RegMeta] = {r.addr: r for r in OD_REGS}
REG_BY_NAME: dict[str, RegMeta] = {r.name.lower(): r for r in OD_REGS}

MAIN_STATE_NAMES: dict[int, str] = {
    0: "INIT",
    1: "DIAG",
    2: "CALIB",
    3: "IDLE",
    4: "READY",
    5: "RUN",
    6: "RAMPDN",
    7: "FAULT",
}

CTRL_MODE_NAMES: dict[int, str] = {
    0: "IDLE",
    1: "TORQUE",
    2: "VELOCITY",
    3: "POSITION",
    4: "VOLTAGE",
    5: "OPEN_VF",
    6: "LOCK_AXIS",
}

CTRL_MODE_ALIASES: dict[str, int] = {
    "idle": 0,
    "trq": 1, "torque": 1,
    "vel": 2, "spd": 2, "velocity": 2,
    "pos": 3, "position": 3,
    "volt": 4, "voltage": 4,
    "vf": 5, "openvf": 5, "open_vf": 5,
    "lock": 6, "lock_axis": 6,
}

POS_MODE_NAMES: dict[int, str] = {
    0: "ABSOLUTE",
    1: "SHORTEST",
    2: "VIA_BASE",
}

POS_MODE_ALIASES: dict[str, int] = {
    "abs": 0, "absolute": 0,
    "short": 1, "shortest": 1,
    "base": 2, "via_base": 2,
}

TELEM_GROUP_NAMES: dict[int, str] = {
    0: "OFF",
    1: "JF:SPEED",
    2: "JF:ADRC",
    3: "JF:CURR",
    4: "JF:PHASE",
    5: "JF:PWM",
    6: "JF:HALL",
    16: "BIN:ADRC_12CH",
    17: "BIN:HALL_GEO",
    18: "BIN:FOC_INNER",
}

SPD_SYNC_MODE_NAMES: dict[int, str] = {
    0: "NONE",
    1: "FIRST_ORD",
    2: "GEN_ZP(7/12)",
    3: "SECTOR_INT",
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
    17: "MODE_OPEN_VF",
    18: "MODE_LOCK_AXIS",
    19: "MODE_VOLTAGE",
    20: "MODE_TORQUE",
    21: "MODE_VELOCITY",
    22: "MODE_POSITION",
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
def crc16(data: bytes) -> int:
    """Modbus RTU 标准 CRC16 (多项式 0xA001, 初值 0xFFFF)"""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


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
    if dtype == "POSMODE":
        return f"{val32} ({POS_MODE_NAMES.get(val32, 'UNKNOWN')})"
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
# 统一收发帧打印（事务框包围，安全处理超时与异常）
# ============================================================
_BOX_W   = 56
_BOX_TOP = "╔" + "═" * _BOX_W + "╗"
_BOX_BOT = "╚" + "═" * _BOX_W + "╝"


def _print_tx_read(addr: int, count: int) -> bytes:
    req_data = bytes([addr >> 8, addr & 0xFF, count >> 8, count & 0xFF])
    raw = build_modbus_frame(SLAVE_ID, 0x03, req_data)
    meta = REG_BY_ADDR.get(addr)
    tag = f" ({meta.name})" if meta else ""
    print(_BOX_TOP)
    print(f"║  [发送] {fmt_hex(raw)}")
    print(f"║         Addr={SLAVE_ID:02X} FC=03 StartReg=0x{addr:04X}{tag} Count={count}")
    return raw


def _print_tx_write(addr: int, val16: int) -> bytes:
    val16 &= 0xFFFF
    req_data = bytes([addr >> 8, addr & 0xFF, val16 >> 8, val16 & 0xFF])
    raw = build_modbus_frame(SLAVE_ID, 0x06, req_data)
    meta = REG_BY_ADDR.get(addr)
    tag = f" ({meta.name})" if meta else (" (LOCK_CTRL)" if addr == REG_LOCK_CTRL else "")
    print(_BOX_TOP)
    print(f"║  [发送] {fmt_hex(raw)}")
    print(f"║         Addr={SLAVE_ID:02X} FC=06 Reg=0x{addr:04X}{tag} Val=0x{val16:04X} ({val16})")
    return raw


def _print_tx_write_multi(addr: int, regs: list[int]) -> bytes:
    cnt = len(regs)
    payload = bytearray([addr >> 8, addr & 0xFF, cnt >> 8, cnt & 0xFF, (cnt * 2) & 0xFF])
    for r in regs:
        payload.extend([(r >> 8) & 0xFF, r & 0xFF])
    raw = build_modbus_frame(SLAVE_ID, 0x10, bytes(payload))
    meta = REG_BY_ADDR.get(addr)
    tag = f" ({meta.name})" if meta else ""
    reg_list = ", ".join(f"0x{r & 0xFFFF:04X}" for r in regs)
    print(_BOX_TOP)
    print(f"║  [发送] {fmt_hex(raw)}")
    print(f"║         Addr={SLAVE_ID:02X} FC=10 StartReg=0x{addr:04X}{tag} Count={cnt} [{reg_list}]")
    return raw


def _print_rx_error(resp: Any) -> None:
    """安全打印从机异常响应或串口超时/IO 错误（绝不因缺字段崩溃）"""
    if is_modbus_exception(resp):
        fc = getattr(resp, "function_code", 0x80)
        exc = resp.exception_code
        raw = build_modbus_frame(SLAVE_ID, fc, bytes([exc]))
        print(f"║  [接收] {fmt_hex(raw)}")
        print(f"║         Addr={SLAVE_ID:02X} Err=0x{fc:02X} Code=0x{exc:02X} ({EXCEPTION_NAMES.get(exc, '未知')})")
    else:
        print(f"║  [错误] 无有效应答/通信超时: {resp}")
    print(_BOX_BOT)


def _print_rx_read(addr: int, registers: list[int]) -> None:
    """统一打印 0x03 响应帧，支持单字、双字 32-bit 与任意多参数连续展开"""
    byte_cnt = len(registers) * 2
    resp_data = bytearray([byte_cnt])
    for v in registers:
        resp_data.extend([(v >> 8) & 0xFF, v & 0xFF])
    raw = build_modbus_frame(SLAVE_ID, 0x03, bytes(resp_data))
    print(f"║  [接收] {fmt_hex(raw)}")
    print(f"║         Addr={SLAVE_ID:02X} FC=03 ByteCnt={byte_cnt} Regs={len(registers)}")

    # 偶数起始且长度 >= 2 时按 32-bit 步进成对展开；尾部单字或奇数起点逐字打印
    idx = 0
    cur = addr
    while idx < len(registers):
        if (cur & 1) == 0 and (idx + 1) < len(registers):
            lo, hi = registers[idx], registers[idx + 1]
            v32 = regs_to_u32(lo, hi)
            meta = REG_BY_ADDR.get(cur)
            label = meta.name if meta else f"0x{cur:04X}"
            if len(registers) == 2:
                print(f"║         低16=0x{lo:04X}  高16=0x{hi:04X}  32-bit=0x{v32:08X}")
            print(f"║         [0x{cur:04X}] {label:<12s} = {format_od_value(cur, v32)}")
            idx += 2
            cur += 2
        else:
            v16 = registers[idx]
            print(f"║         [0x{cur:04X}] Reg16 = 0x{v16:04X} ({v16})")
            idx += 1
            cur += 1
    print(_BOX_BOT)


def _print_rx_write_single(addr: int, val16: int) -> None:
    val16 &= 0xFFFF
    raw = build_modbus_frame(SLAVE_ID, 0x06, bytes([addr >> 8, addr & 0xFF, val16 >> 8, val16 & 0xFF]))
    print(f"║  [接收] {fmt_hex(raw)}")
    print(f"║         Addr={SLAVE_ID:02X} FC=06 Reg=0x{addr:04X} Val=0x{val16:04X} → 写入成功")
    print(_BOX_BOT)


def _print_rx_write_multi(addr: int, count: int) -> None:
    """打印真正的 8 字节 0x10 应答帧（不再误打请求帧）"""
    raw = build_modbus_frame(SLAVE_ID, 0x10, bytes([addr >> 8, addr & 0xFF, count >> 8, count & 0xFF]))
    print(f"║  [接收] {fmt_hex(raw)}")
    print(f"║         Addr={SLAVE_ID:02X} FC=10 StartReg=0x{addr:04X} Count={count} → 写入成功")
    print(_BOX_BOT)


# ============================================================
# 底层事务封装（供逐帧解析与交互控制台共用）
# ============================================================
def tx_read_regs(client: Any, addr: int, count: int, show_raw: bool = True) -> tuple[bool, list[int] | None, Any]:
    if show_raw:
        _print_tx_read(addr, count)
    rr = client.read_holding_registers(address=addr, count=count, device_id=SLAVE_ID)
    if rr.isError():
        if show_raw:
            _print_rx_error(rr)
        return False, None, rr
    regs = list(getattr(rr, "registers", []))
    if len(regs) != count:
        if show_raw:
            print(f"║  [错误] 返回寄存器数不符: 期望 {count}, 实际 {len(regs)}")
            print(_BOX_BOT)
        return False, None, rr
    if show_raw:
        _print_rx_read(addr, regs)
    return True, regs, rr


def tx_write_u16(client: Any, addr: int, val16: int, show_raw: bool = True) -> tuple[bool, Any]:
    val16 &= 0xFFFF
    if show_raw:
        _print_tx_write(addr, val16)
    wr = client.write_register(address=addr, value=val16, device_id=SLAVE_ID)
    if wr.isError():
        if show_raw:
            _print_rx_error(wr)
        return False, wr
    if show_raw:
        _print_rx_write_single(addr, val16)
    return True, wr


def tx_write_multi(client: Any, addr: int, regs: list[int], show_raw: bool = True) -> tuple[bool, Any]:
    if show_raw:
        _print_tx_write_multi(addr, regs)
    wr = client.write_registers(address=addr, values=regs, device_id=SLAVE_ID)
    if wr.isError():
        if show_raw:
            _print_rx_error(wr)
        return False, wr
    if show_raw:
        _print_rx_write_multi(addr, len(regs))
    return True, wr


def tx_write_u32(client: Any, addr: int, val32: int, show_raw: bool = True) -> tuple[bool, Any]:
    lo, hi = s32_to_regs(val32)
    return tx_write_multi(client, addr, [lo, hi], show_raw=show_raw)


# ============================================================
# 模式 1：逐帧解析与 SDK V3 协议自检
# ============================================================
def run_detailed_test(client: Any) -> bool:
    """逐帧解析 + SDK V3 协议与对象字典关键回归验收（返回全部通过与否）"""
    passed = 0
    failed = 0

    def check(label: str, cond: bool, detail: str = "") -> None:
        nonlocal passed, failed
        if cond:
            passed += 1
            print(f"  [PASS] {label}{f' ({detail})' if detail else ''}")
        else:
            failed += 1
            print(f"  [FAIL] {label}{f' ({detail})' if detail else ''}")

    # 1. 状态与整型 32-bit 读（count=2）
    print("═══ 1. 整型/状态条目 (count=2, 32-bit) ═══")
    for reg in (REG_FAULT_CODE, REG_MAIN_STATE, REG_QUIESCENT, REG_CTRL_MODE):
        meta = REG_BY_ADDR[reg]
        print(f"\n{'─' * 60}\n【读】{meta.name} (0x{reg:04X})")
        ok, regs, _ = tx_read_regs(client, reg, 2, show_raw=True)
        check(f"读 {meta.name}", ok and regs is not None)
        time.sleep(0.03)

    # 2. Q16 物理量与掉电配置/增益抽检（count=2）
    print("\n\n═══ 2. Q16 遥测与配置/增益抽检 (count=2, 32-bit) ═══")
    for reg in (REG_SPD_OBS, REG_IQ_FBK, REG_ID_FBK, REG_VBUS_FBK, REG_LD_PU, REG_IQ_PI_KP, REG_SPD_LSEF_KP):
        meta = REG_BY_ADDR[reg]
        print(f"\n{'─' * 60}\n【读】{meta.name} (0x{reg:04X})")
        ok, regs, _ = tx_read_regs(client, reg, 2, show_raw=True)
        check(f"读 {meta.name}", ok and regs is not None)
        time.sleep(0.03)

    # 3. 域 0 全平台通用核心批量读 (0x0000..0x0018, count=18 与 count=26)
    print(f"\n{'─' * 60}\n【批量读】域 0 基础遥测 (0x0000, count=18, 9 项 32-bit)")
    ok, burst_regs, _ = tx_read_regs(client, REG_FAULT_CODE, 18, show_raw=True)
    check("域 0 单帧 18 寄存器连续批量读", ok and burst_regs is not None and len(burst_regs) == 18)
    time.sleep(0.03)

    print(f"\n{'─' * 60}\n【探测】域 0 通用核心全量批量读 (0x0000..0x0018, count=26, 含 CAPS 0x{REG_CAPS:04X})")
    ok_caps, caps_regs, _ = tx_read_regs(client, REG_CAPS, 2, show_raw=True)
    if ok_caps and caps_regs is not None:
        caps_val = regs_to_u32(caps_regs[0], caps_regs[1])
        check("读 CAPS (0x0012)", True)
        time.sleep(0.03)
        ok_b26, b26_regs, _ = tx_read_regs(client, REG_FAULT_CODE, 26, show_raw=True)
        check("域 0 通用核心 26 寄存器连续批量读 (0x0000..0x0018)", ok_b26 and b26_regs is not None and len(b26_regs) == 26)
        time.sleep(0.03)
        if (caps_val & (1 << 8)) != 0:
            ok_off, off_regs, _ = tx_read_regs(client, REG_SENSOR_OFFSET, 2, show_raw=True)
            check("读 SENSOR_OFFSET (0x0216)", ok_off and off_regs is not None)
            time.sleep(0.03)
    else:
        check("探测 SDK V3 CAPS (0x0012)", False)
    time.sleep(0.03)

    # 3.2 高地址系统自描述区 (0xFE00..0xFE24, count=38)
    print(f"\n{'─' * 60}\n【自描述】系统身份块 (0xFE00, count={SYS_REG_COUNT})")
    ok_sys, sys_regs, _ = tx_read_regs(client, REG_SYS_BASE, SYS_REG_COUNT, show_raw=True)
    sys_ok = ok_sys and sys_regs is not None and len(sys_regs) == SYS_REG_COUNT
    if sys_ok:
        magic = regs_to_u32(sys_regs[0], sys_regs[1])
        schema_hash = regs_to_u32(sys_regs[34], sys_regs[35])
        check("0xFE00 系统自描述区 Magic=='PMS3'", magic == SYS_MAGIC_VAL, f"0x{magic:08X}")
        check("0xFE22 外部业务字典指纹 OD_SCHEMA_HASH 可读", True, f"0x{schema_hash:08X}")
    else:
        check(f"0xFE00 系统自描述区单帧读 (count={SYS_REG_COUNT})", False)
    time.sleep(0.03)

    # 4. 32-bit 写回环测试 (FC=0x10 写回原 CtrlMode，不改变运行配置)
    print(f"\n{'─' * 60}\n【写回环】CtrlMode (0x{REG_CTRL_MODE:04X}, FC=0x10 count=2)")
    ok_rd, cm_regs, _ = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=False)
    if ok_rd and cm_regs is not None:
        ok_wr, _ = tx_write_multi(client, REG_CTRL_MODE, cm_regs, show_raw=True)
        check("FC=0x10 写 32-bit 保持寄存器", ok_wr)
    else:
        check("FC=0x10 写 32-bit 保持寄存器 (前置读失败)", False)
    time.sleep(0.03)

    # 5. SDK V3 负向安全门禁检查
    print("\n\n═══ 3. SDK V3 负向安全校验与协议锁闭环 ═══")

    # 5.1 未映射地址读应返回 0x02
    print(f"\n{'─' * 60}\n【负向】读未映射寄存器 (0x00FE, count=2, 期望异常 0x02)")
    ok_bad_rd, _, resp_bad_rd = tx_read_regs(client, 0x00FE, 2, show_raw=True)
    check(
        "未映射寄存器读拒绝 (0x02)",
        (not ok_bad_rd) and is_modbus_exception(resp_bad_rd) and resp_bad_rd.exception_code == 0x02,
    )
    time.sleep(0.03)

    # 5.2 奇数地址写应返回 0x02
    print(f"\n{'─' * 60}\n【负向】奇数地址写拒绝 (0x0105, FC=0x06, 期望异常 0x02)")
    ok_odd_wr, resp_odd_wr = tx_write_u16(client, 0x0105, 0, show_raw=True)
    check(
        "奇数地址写拒绝 (0x02)",
        (not ok_odd_wr) and is_modbus_exception(resp_odd_wr) and resp_odd_wr.exception_code == 0x02,
    )
    time.sleep(0.03)

    # 5.3 速度环 PI 分支激活守卫探测 (LSEF 固件下 0x0300 应返回 0x02)
    print(f"\n{'─' * 60}\n【分支守卫】读 SPD_PI_KP (0x0300, LSEF 激活时应返回异常 0x02)")
    ok_pi, _, resp_pi = tx_read_regs(client, REG_SPD_PI_KP, 2, show_raw=True)
    if (not ok_pi) and is_modbus_exception(resp_pi) and resp_pi.exception_code == 0x02:
        check("SpdCtrl union 分支守卫生效 (LSEF 激活, PI 拒绝 0x02)", True)
    elif ok_pi:
        check("SpdCtrl 当前激活分支为 PI (0x0300 可读)", True)
    else:
        check("SpdCtrl 分支守卫探测超时/异常", False)
    time.sleep(0.03)

    # 5.4 协议安全锁 0xFF00 (FC=0x06) 锁定 -> 允许读 -> 拦截写(0x04) -> 解锁
    print(f"\n{'─' * 60}\n【协议锁】0xFF00 (FC=0x06) 锁定 → 读放行 → 写拦截(0x04) → 解锁")
    locked = False
    try:
        ok_lk, _ = tx_write_u16(client, REG_LOCK_CTRL, 0x0001, show_raw=True)
        locked = ok_lk
        check("0xFF00 写入 LOCK (0x0001)", ok_lk)
        time.sleep(0.03)

        ok_rd_lk, _, _ = tx_read_regs(client, REG_MAIN_STATE, 2, show_raw=True)
        check("LOCKED 态读保持寄存器放行", ok_rd_lk)
        time.sleep(0.03)

        ok_wr_lk, resp_wr_lk = tx_write_u16(client, REG_CTRL_MODE, cm_regs[0] if cm_regs else 0, show_raw=True)
        check(
            "LOCKED 态写寄存器被拦截 (0x04)",
            (not ok_wr_lk) and is_modbus_exception(resp_wr_lk) and resp_wr_lk.exception_code == 0x04,
        )
        time.sleep(0.03)
    finally:
        if locked:
            ok_unlk, _ = tx_write_u16(client, REG_LOCK_CTRL, 0x0000, show_raw=True)
            check("0xFF00 写入 UNLOCK (0x0000)", ok_unlk)

    print(f"\n{'=' * 60}")
    print(f"  自检汇总: 通过 {passed} 项 / 失败 {failed} 项")
    print("=" * 60)
    return failed == 0


# ============================================================
# 模式 2~4：高频轮询压测（覆盖 count=2、count=18、0x06、0x10）
# ============================================================
def _start_macos_caffeinate() -> subprocess.Popen[bytes] | None:
    """macOS 压测期间启动 caffeinate -i -w <pid>，抑制系统空闲休眠与定时合并导致的假超时"""
    if sys.platform != "darwin":
        return None
    caffeinate_bin = shutil.which("caffeinate")
    if not caffeinate_bin:
        return None
    try:
        return subprocess.Popen(
            [caffeinate_bin, "-i", "-w", str(os.getpid())],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except OSError:
        return None


def _stop_macos_caffeinate(proc: subprocess.Popen[bytes] | None) -> None:
    if proc is None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=1.0)
    except Exception:
        pass


def run_stress_test(client: Any, sleep_ms: int, rw_mode: bool) -> bool:
    """高频轮询压测：随机 32-bit 读 + 18 寄存器长帧批量读 + (可选) 0x06/0x10 混合写"""
    from pymodbus.exceptions import ModbusIOException

    ctrl_regs: list[int] | None = None
    if rw_mode:
        ok_init, ctrl_regs, resp_init = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=False)
        if not ok_init or ctrl_regs is None:
            print(f"\n❌ 读写压测启动失败: 无法读取初始 CtrlMode (0x{REG_CTRL_MODE:04X}): {resp_init}")
            return False
        print(f"  初始 CtrlMode 快照: {regs_to_u32(ctrl_regs[0], ctrl_regs[1])} "
              f"({CTRL_MODE_NAMES.get(ctrl_regs[0], '?')})，将原值安全回写")

    # 压测读任务池: (addr, count, label)
    read_pool: list[tuple[int, int, str]] = [
        (REG_FAULT_CODE, 2,  "FaultCode"),
        (REG_MAIN_STATE, 2,  "MainState"),
        (REG_QUIESCENT,  2,  "Quiescent"),
        (REG_FAULT_CODE, 18, "Zone0Burst18"),
    ]

    stats = {
        "total":        0,
        "success":      0,
        "drive_fault":  0,
        "data_corrupt": 0,
        "timeout":      0,
        "exception":    0,
        "crash":        0,
        "total_rw":     0,
        "rw_success":   0,
        "rw_fail":      0,
    }

    import _bench_comm as bc

    caffeinate_proc = _start_macos_caffeinate()
    last_fault_mask = 0
    start = time.time()
    print(f"🚀 压测开始 | 间隔={sleep_ms}ms | "
          f"{'随机32位+18字批量读' if not rw_mode else '读写混合(0x03/0x06/0x10)'} | 按 q 或 Ctrl+C 停止\n")

    pending = False
    try:
        with bc.KeyWatcher() as kw:
            kw.drain()
            while True:
                ch = kw.poll_key()
                if ch in ("q", "Q", "\x03"):
                    print("\n\n🛑 手动终止")
                    break
                reg_addr, cnt, label = random.choice(read_pool)
                stats["total"] += 1
                pending = True

                try:
                    rr = client.read_holding_registers(address=reg_addr, count=cnt, device_id=SLAVE_ID)
                    if rr.isError():
                        if is_modbus_exception(rr):
                            stats["exception"] += 1
                        else:
                            stats["timeout"] += 1
                    elif hasattr(rr, "registers") and len(rr.registers) == cnt:
                        regs = rr.registers
                        valid = False
                        obs_fault: int | None = None
                        if cnt == 18:
                            fault = regs_to_u32(regs[0], regs[1])
                            state = regs_to_u32(regs[2], regs[3])
                            elec  = regs_to_u32(regs[12], regs[13])
                            mech  = regs_to_u32(regs[14], regs[15])
                            quies = regs_to_u32(regs[16], regs[17])
                            valid = (
                                (fault & ~VALID_FAULT_MASK) == 0
                                and 0 <= state <= 7
                                and elec <= 65535
                                and mech <= 65535
                                and quies in (0, 1)
                            )
                            if valid:
                                obs_fault = fault
                        else:
                            v32 = regs_to_u32(regs[0], regs[1])
                            if label == "FaultCode":
                                valid = ((v32 & ~VALID_FAULT_MASK) == 0)
                                if valid:
                                    obs_fault = v32
                            elif label == "MainState":
                                valid = (0 <= v32 <= 7)
                            elif label == "Quiescent":
                                valid = (v32 in (0, 1))

                        if valid:
                            stats["success"] += 1
                            if obs_fault is not None:
                                if obs_fault != 0:
                                    stats["drive_fault"] += 1
                                if obs_fault != last_fault_mask:
                                    elapsed_evt = time.time() - start
                                    if obs_fault != 0:
                                        print(f"[{elapsed_evt:7.1f}s] ⚠️ 驱动器故障上报: {decode_fault_bits(obs_fault)}")
                                    else:
                                        print(f"[{elapsed_evt:7.1f}s] ✅ 驱动器故障清除: {decode_fault_bits(obs_fault)}")
                                    last_fault_mask = obs_fault
                        else:
                            stats["data_corrupt"] += 1
                    else:
                        stats["data_corrupt"] += 1
                except ModbusIOException:
                    stats["timeout"] += 1
                except Exception:
                    stats["crash"] += 1
                pending = False

                if rw_mode and ctrl_regs is not None:
                    stats["total_rw"] += 1
                    try:
                        # 交替压测 0x06 单字写与 0x10 双字 32-bit 写
                        if (stats["total_rw"] & 1) == 1:
                            wr = client.write_register(address=REG_CTRL_MODE, value=ctrl_regs[0], device_id=SLAVE_ID)
                        else:
                            wr = client.write_registers(address=REG_CTRL_MODE, values=ctrl_regs, device_id=SLAVE_ID)
                        if wr.isError():
                            stats["rw_fail"] += 1
                            if is_modbus_exception(wr):
                                stats["exception"] += 1
                            else:
                                stats["timeout"] += 1
                        else:
                            stats["rw_success"] += 1
                    except ModbusIOException:
                        stats["rw_fail"] += 1
                        stats["timeout"] += 1
                    except Exception:
                        stats["rw_fail"] += 1
                        stats["crash"] += 1

                if stats["total"] % 500 == 0:
                    elapsed = time.time() - start
                    qps = stats["total"] / elapsed if elapsed > 0 else 0.0
                    line = (
                        f"[{elapsed:7.1f}s] 读帧={stats['total']:>8} | "
                        f"✅={stats['success']:>7} | "
                        f"⏱️={stats['timeout']:>4} | "
                        f"❗={stats['exception']:>4} | "
                        f"💥={stats['data_corrupt']:>3} | "
                        f"💀={stats['crash']:>3} | "
                        f"⚠️={stats['drive_fault']:>4} | "
                        f"{qps:.1f} fps"
                    )
                    if rw_mode:
                        line += f" | 写 {stats['rw_success']}/{stats['total_rw']}"
                    print(line)

                if sleep_ms > 0:
                    time.sleep(sleep_ms / 1000.0)

    except KeyboardInterrupt:
        print("\n\n🛑 手动终止")
    finally:
        _stop_macos_caffeinate(caffeinate_proc)
        if pending:
            stats["total"] -= 1

        elapsed = time.time() - start
        total = max(stats["total"], 1)
        print()
        print("=" * 60)
        print(f"  持续时间    : {elapsed:.1f}s")
        print(f"  总读帧数    : {stats['total']}")
        print(f"  读成功      : {stats['success']} ({stats['success'] * 100.0 / total:.2f}%)")
        print(f"  超时/丢包   : {stats['timeout']}")
        print(f"  异常响应    : {stats['exception']}")
        print(f"  数据错乱    : {stats['data_corrupt']}")
        print(f"  客户端崩溃  : {stats['crash']}")
        print(f"  驱动器故障帧: {stats['drive_fault']} (合法非零 FaultCode，不计入数据错乱)")
        if rw_mode:
            rw_total = max(stats["total_rw"], 1)
            print(f"  写操作      : {stats['rw_success']}/{stats['total_rw']} "
                  f"({stats['rw_success'] * 100.0 / rw_total:.2f}%, 失败={stats['rw_fail']})")
        print("=" * 60)
        all_ok = (
            stats["total"] > 0
            and stats["timeout"] == 0
            and stats["data_corrupt"] == 0
            and stats["exception"] == 0
            and stats["crash"] == 0
            and stats["rw_fail"] == 0
        )
        if all_ok:
            if stats["drive_fault"] > 0:
                print(f"  结论: ✅ 通信全部通过，无丢帧/无异常/无数据错乱/无崩溃（期间观测到 {stats['drive_fault']} 帧驱动器合法故障上报）")
            else:
                print("  结论: ✅ 全部通过，无丢帧/无异常/无数据错乱/无崩溃")
        else:
            print("  结论: ❌ 存在异常或未完成有效帧，请检查上述统计")

    return all_ok


# ============================================================
# 模式 5：交互式上位机控制台
# ============================================================
def _print_regs_table(zone_filter: int | None = None) -> None:
    zone_titles = {
        0: "域 0：只读遥测区 (RO, 核心 0x0000..0x0018 count=26; Eval 全量 ..0x001E count=32)",
        1: "域 1：实时控制与系统维护区 (RW/WO, 0x0100..0x011E)",
        2: "域 2：电机物理、限幅与传感器在线标定区 (RW, 0x0200..0x021A)",
        3: "域 3：控制环路增益与观测器同步区 (RW, 0x0300..0x030E)",
        0xFE: "系统自描述区 (RO, 0xFE00..0xFE24, count=38; 业务字典由外部 od_profile.json 描述)",
    }
    print()
    for z in (0, 1, 2, 3, 0xFE):
        if zone_filter is not None and z != zone_filter:
            continue
        print(f"  ── {zone_titles[z]} ──")
        for r in OD_REGS:
            if r.zone == z:
                print(f"    0x{r.addr:04X}  {r.name:<16s} [{r.access:<2s}][{r.dtype:<8s}]  {r.desc}")
    if zone_filter is None:
        print("  ── 协议保留 ──")
        print(f"    0x{REG_LOCK_CTRL:04X}  {'LOCK_CTRL':<16s} [WO][U16     ]  协议安全锁 (仅 FC=0x06: 0=解锁, 1=锁, 2=冻结)")
    print()


def _cmd_stat(client: Any, show_raw: bool) -> None:
    """全景状态快照：全平台通用域 0 核心 (0x0000..0x0018, count=26) + 0xFE1E (OD_EPOCH/NVM_STATE) + CtrlMode"""
    ok_z0, z0_regs, resp_z0 = tx_read_regs(client, REG_FAULT_CODE, 26, show_raw=show_raw)
    ok_meta, meta_regs, _ = tx_read_regs(client, REG_SYS_OD_EPOCH, 4, show_raw=show_raw)
    ok_cm, cm_regs, resp_cm = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=show_raw)

    print("\n  ┌──────────────────────── 驱动器实时快照 ────────────────────────┐")
    if ok_z0 and z0_regs is not None:
        z0_items = [r for r in OD_REGS if r.zone == 0][: len(z0_regs) // 2]
        for k, meta in enumerate(z0_items):
            v32 = regs_to_u32(z0_regs[2 * k], z0_regs[2 * k + 1])
            print(f"  │  0x{meta.addr:04X} {meta.name:<16s} : {format_od_value(meta.addr, v32)}")
    else:
        print(f"  │  域 0 批量读失败: {resp_z0}")

    if ok_meta and meta_regs is not None and len(meta_regs) == 4:
        ep = regs_to_u32(meta_regs[0], meta_regs[1])
        nvm = regs_to_u32(meta_regs[2], meta_regs[3])
        print(f"  │  0x{REG_OD_EPOCH:04X} {'OD_EPOCH':<16s} : {format_od_value(REG_OD_EPOCH, ep)}")
        print(f"  │  0x{REG_NVM_STATE:04X} {'NVM_STATE':<16s} : {format_od_value(REG_NVM_STATE, nvm)}")

    if ok_cm and cm_regs is not None:
        cm_val = regs_to_u32(cm_regs[0], cm_regs[1])
        print(f"  │  0x{REG_CTRL_MODE:04X} {'CTRL_MODE':<16s} : {format_od_value(REG_CTRL_MODE, cm_val)}")
    else:
        print(f"  │  CtrlMode 读失败: {resp_cm}")
    print("  └──────────────────────────────────────────────────────────────┘\n")


def _cmd_id(client: Any, show_raw: bool) -> None:
    """单帧读取高地址系统自描述区 (0xFE00..0xFE24, count=38)"""
    ok, regs, resp = tx_read_regs(client, REG_SYS_BASE, SYS_REG_COUNT, show_raw=show_raw)
    print("\n  ┌──────────────────── SDK 系统自描述铭牌 (0xFE00) ──────────────────┐")
    if ok and regs is not None and len(regs) >= SYS_REG_COUNT:
        sys_items = [r for r in OD_REGS if r.zone == 0xFE][: len(regs) // 2]
        for k, meta in enumerate(sys_items):
            v32 = regs_to_u32(regs[2 * k], regs[2 * k + 1])
            print(f"  │  0x{meta.addr:04X} {meta.name:<16s} : {format_od_value(meta.addr, v32)}")
    else:
        print(f"  │  系统自描述区 (0xFE00) 读取失败: {resp}")
    print("  └─────────────────────────────────────────────────────────────────┘\n")


def _cmd_dump_zone(client: Any, zone: int, title: str, show_raw: bool) -> None:
    print(f"\n  ── {title} ──")
    sensor_cfg_regs = (
        REG_POS_BASE,
        REG_SENSOR_OFFSET,
        REG_SENSOR_INVERT,
        REG_HALL_CW_SEQ,
    )
    for r in OD_REGS:
        if r.zone != zone:
            continue
        ok, regs, resp = tx_read_regs(client, r.addr, 2, show_raw=show_raw)
        if ok and regs is not None:
            v32 = regs_to_u32(regs[0], regs[1])
            print(f"    0x{r.addr:04X} {r.name:<15s} = {format_od_value(r.addr, v32)}")
        elif is_modbus_exception(resp) and resp.exception_code == 0x02 and zone == 3:
            print(f"    0x{r.addr:04X} {r.name:<15s} = [INACTIVE / 未激活算法分支]")
        elif is_modbus_exception(resp) and resp.exception_code == 0x02 and r.addr in sensor_cfg_regs:
            print(f"    0x{r.addr:04X} {r.name:<15s} = [INACTIVE / 非当前传感器或未映射]")
        else:
            print(f"    0x{r.addr:04X} {r.name:<15s} = [ERROR: {resp}]")
    print()


def _print_interactive_help() -> None:
    print("""
  状态与观测:
    stat                           全景快照 (域 0 遥测 + 0xFE1E OD_EPOCH/NVM_STATE + CtrlMode)
    id | info                      单帧读取 0xFE00 系统自描述铭牌 (魔数/板型/UID32/通道能力/电机规格)
    r <addr|name> [count=2]        读保持寄存器 (支持寄存器名, 自动按类型解码)
    spd [float_pu]                 无参读转速; 带参写速度给定 (如: spd 0.25 / spd -0.5)
    vbus                           读直流母线电压 (PU)
    params                         导出域 2 电机/限幅/传感配置
    gains                          导出域 3 全部控制增益与同步核 (自动标注未激活分支)
    regs [0|1|2|3|0xFE]            查看 OD 寄存器速查表

  运行控制与科研调试:
    en | dis                       电机使能 / 停机 (0x0100 = 1 / 0)
    clr                            故障复位 (0x0102 = 1)
    mode [0..6|idle|trq|vel|pos|volt|vf|lock]
                                   无参读模式; 带参切换控制模式 (0x0104)
    stopmode [0|1|free|brake]      无参读停机策略; 带参切换 FREE / BRAKE (0x011A)
    sync [0..3]                    无参读同步核; 带参切 Hall 同步核 (0x030E)
    telem [0..6|16..18]            无参读分组; 带参切 VOFA+(1..6) 或 32B二进制(16..18) (0x0106)
    div [1..20]                    无参读分频; 带参设置遥测分频 (0x011C)
    udq <ud_pu> <uq_pu>            单帧 0x10 原子写 Ud + Uq + SyncToken=1 (如: udq 0.2 0.05)
    idq <id_pu> <iq_pu>            写 Id + Iq (0x10) 并触发 SyncToken=1 (如: idq 0.2 0.05)
    pos <ticks> [abs|short|base]   写位置目标 (可选同时切定位模式)

  系统维护 (0x011E SYS_CMD, 魔数保护):
    save | nvm                     触发异步 NVM 存盘并轮询 0xFE20 确认落盘 (0xA55A0001)
    reset | reboot                 触发延迟安全软复位 (0xA55A0002)

  底层通用写:
    w <addr|name> <val16>          FC=0x06 写单寄存器低 16 位 (枚举/标志)
    w32 <addr|name> <val32>        FC=0x10 写 32-bit 整数 (支持负数与 0x)
    wq <addr|name> <float_pu>      FC=0x10 按 Q16 浮点 PU 写 32-bit 寄存器

  协议安全锁 (0xFF00, FC=0x06):
    lock | unlock | freeze         锁定(仅读) / 解锁 / 冻结

  其他:
    raw [on|off]                   开关收发帧 HEX 事务框打印
    h | help                       显示本帮助
    q | quit | exit                退出
""")


def run_interactive(client: Any) -> None:
    """交互式 Modbus RTU 上位机控制台"""
    show_raw = True

    print("""
  ╔══════════════════════════════════════════════════════╗
  ║   PMSM FOC — Modbus RTU 交互式上位机控制台           ║
  ║   支持寄存器名/0x地址/浮点PU直写 | ↑↓ 历史命令       ║
  ╚══════════════════════════════════════════════════════╝
""")
    print("  常用: stat | en | dis | clr | mode <vel|vf|lock> | spd <pu> | udq <d> <q> | telem <0..6>")
    print("  通用: r <addr|name> [cnt=2] | w / w32 / wq | params | gains | regs | lock/unlock | h | q")
    print()

    while True:
        try:
            line = input("modbus> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break

        if not line:
            continue

        parts = line.split()
        cmd = parts[0].lower()

        if cmd in ("q", "quit", "exit"):
            break
        if cmd in ("h", "help", "?"):
            _print_interactive_help()
            continue

        try:
            # ── 原始帧打印开关 ──
            if cmd == "raw":
                if len(parts) >= 2:
                    show_raw = parts[1].lower() in ("1", "on", "true", "yes")
                else:
                    show_raw = not show_raw
                print(f"  HEX 帧明细显示: {'ON' if show_raw else 'OFF'}")

            # ── 寄存器速查表 ──
            elif cmd == "regs":
                zf = int(parts[1], 0) if len(parts) >= 2 else None
                _print_regs_table(zf)

            # ── 全景快照 / 域导出 ──
            elif cmd == "stat":
                _cmd_stat(client, show_raw)
            elif cmd in ("id", "info"):
                _cmd_id(client, show_raw)
            elif cmd == "params":
                _cmd_dump_zone(client, 2, "域 2：电机物理与限幅配置 (NVM)", show_raw)
            elif cmd == "gains":
                _cmd_dump_zone(client, 3, "域 3：控制环路增益 (NVM)", show_raw)

            # ── 通用读 (默认 count=2) ──
            elif cmd in ("r", "read"):
                if len(parts) < 2:
                    print("  ❌ 用法: r <addr|name> [count=2]")
                    continue
                addr = parse_reg_ref(parts[1])
                count = parse_uint(parts[2]) if len(parts) >= 3 else 2
                if not (1 <= count <= 125):
                    print("  ❌ count 须在 1..125 之间")
                    continue
                ok, regs, resp = tx_read_regs(client, addr, count, show_raw=show_raw)
                if not show_raw:
                    if ok and regs is not None:
                        if count == 2 and (addr & 1) == 0:
                            v32 = regs_to_u32(regs[0], regs[1])
                            meta = REG_BY_ADDR.get(addr)
                            nm = meta.name if meta else f"0x{addr:04X}"
                            print(f"  {nm} = {format_od_value(addr, v32)}")
                        else:
                            print(f"  regs = {[f'0x{x:04X}' for x in regs]}")
                    else:
                        print(f"  ❌ 读失败: {resp}")

            # ── 通用写 16-bit (FC=0x06) ──
            elif cmd in ("w", "write"):
                if len(parts) < 3:
                    print("  ❌ 用法: w <addr|name> <val16>")
                    continue
                addr = parse_reg_ref(parts[1])
                val16 = parse_uint(parts[2])
                if not (0 <= val16 <= 0xFFFF):
                    print("  ❌ FC=0x06 仅支持 0..65535 (0x0000..0xFFFF)，写 32-bit 请用 w32 或 wq")
                    continue
                meta = REG_BY_ADDR.get(addr)
                if meta is not None and meta.dtype in ("Q16", "S32"):
                    print(f"  ⚠️ 提示: {meta.name} 为有符号 32-bit ({meta.dtype})，建议优先使用 w32 / wq 写满高 16 位")
                ok, resp = tx_write_u16(client, addr, val16, show_raw=show_raw)
                if not show_raw:
                    print("  ✅ 写入成功" if ok else f"  ❌ 写入失败: {resp}")

            # ── 通用写 32-bit 整数 (FC=0x10, count=2) ──
            elif cmd == "w32":
                if len(parts) < 3:
                    print("  ❌ 用法: w32 <addr|name> <val32>")
                    continue
                addr = parse_reg_ref(parts[1])
                val32 = int(parts[2], 0)
                ok, resp = tx_write_u32(client, addr, val32, show_raw=show_raw)
                if not show_raw:
                    print(f"  ✅ 写入 0x{addr:04X} = {val32}" if ok else f"  ❌ 写入失败: {resp}")

            # ── 通用写 Q16 标幺浮点 (FC=0x10, count=2) ──
            elif cmd == "wq":
                if len(parts) < 3:
                    print("  ❌ 用法: wq <addr|name> <float_pu>")
                    continue
                addr = parse_reg_ref(parts[1])
                val_pu = float(parts[2])
                q16 = float_to_q16(val_pu)
                ok, resp = tx_write_u32(client, addr, q16, show_raw=show_raw)
                if ok:
                    print(f"  ✅ 0x{addr:04X} ← {val_pu:+.6f} PU (Q16={q16}, 0x{q16 & 0xFFFFFFFF:08X})")
                elif not show_raw:
                    print(f"  ❌ 写入失败: {resp}")

            # ── 电机启停与故障复位 ──
            elif cmd in ("en", "enable", "start"):
                ok, resp = tx_write_u16(client, REG_RUN_CMD, 1, show_raw=show_raw)
                print("  ✅ 已发送电机使能 (RunCmd=1)" if ok else f"  ❌ 使能失败: {resp}")

            elif cmd in ("dis", "disable", "stop"):
                ok, resp = tx_write_u16(client, REG_RUN_CMD, 0, show_raw=show_raw)
                print("  ✅ 已发送电机停机 (RunCmd=0)" if ok else f"  ❌ 停机失败: {resp}")

            elif cmd in ("clr", "clear", "faultclr"):
                ok, resp = tx_write_u16(client, REG_FAULT_CLR, 1, show_raw=show_raw)
                print("  ✅ 已触发故障复位 (FaultClr=1)" if ok else f"  ❌ 故障复位被拒绝(仅 FAULT 态可写): {resp}")

            # ── 控制模式读/切 ──
            elif cmd == "mode":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_CTRL_MODE, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        m = regs_to_u32(regs[0], regs[1])
                        print(f"  当前控制模式: {m} ({CTRL_MODE_NAMES.get(m, 'UNKNOWN')})")
                    elif not show_raw:
                        print(f"  ❌ 读取失败: {resp}")
                else:
                    tok = parts[1].lower()
                    m = CTRL_MODE_ALIASES[tok] if tok in CTRL_MODE_ALIASES else parse_uint(tok)
                    ok, resp = tx_write_u16(client, REG_CTRL_MODE, m, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ 控制模式已切换为 {m} ({CTRL_MODE_NAMES.get(m, 'UNKNOWN')})")
                    elif not show_raw:
                        print(f"  ❌ 模式切换失败: {resp}")

            # ── VOFA+ 遥测分组读/切 ──
            elif cmd == "telem":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_TELEM_GROUP, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        g = regs_to_u32(regs[0], regs[1])
                        print(f"  当前 VOFA+ 遥测分组: {g} ({TELEM_GROUP_NAMES.get(g, 'CUSTOM')})")
                    elif not show_raw:
                        print(f"  ❌ 读取失败: {resp}")
                else:
                    g = parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_TELEM_GROUP, g, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ VOFA+ 遥测分组已切换为 {g} ({TELEM_GROUP_NAMES.get(g, 'CUSTOM')})")
                    elif not show_raw:
                        print(f"  ❌ 切换失败: {resp}")

            # ── 转速读/写 ──
            elif cmd in ("spd", "speed"):
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_SPD_OBS, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        v32 = regs_to_u32(regs[0], regs[1])
                        print(f"  SPD_OBS = {format_od_value(REG_SPD_OBS, v32)}")
                    elif not show_raw:
                        print(f"  ❌ 读取失败: {resp}")
                else:
                    val_pu = float(parts[1])
                    q16 = float_to_q16(val_pu)
                    ok, resp = tx_write_u32(client, REG_SPD_TARGET, q16, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ SPD_TARGET ← {val_pu:+.4f} PU (Q16={q16})")
                    elif not show_raw:
                        print(f"  ❌ 写转速目标失败: {resp}")

            # ── 母线电压读 ──
            elif cmd == "vbus":
                ok, regs, resp = tx_read_regs(client, REG_VBUS_FBK, 2, show_raw=show_raw)
                if ok and regs is not None:
                    v32 = regs_to_u32(regs[0], regs[1])
                    print(f"  VBUS_FBK = {format_od_value(REG_VBUS_FBK, v32)}")
                elif not show_raw:
                    print(f"  ❌ 读取失败: {resp}")

            # ── Ud/Uq 单帧原子下发 + SyncToken=1 ──
            elif cmd == "udq":
                if len(parts) < 3:
                    print("  ❌ 用法: udq <ud_pu> <uq_pu>  (例如: udq 0.2 0.05)")
                    continue
                ud_pu, uq_pu = float(parts[1]), float(parts[2])
                ud_lo, ud_hi = s32_to_regs(float_to_q16(ud_pu))
                uq_lo, uq_hi = s32_to_regs(float_to_q16(uq_pu))
                # 0x0112 (UD) + 0x0114 (UQ) + 0x0116 (SYNC_TOKEN=1) 连续 6 寄存器一帧原子提交
                ok, resp = tx_write_multi(client, REG_UD_SHADOW, [ud_lo, ud_hi, uq_lo, uq_hi, 1, 0], show_raw=show_raw)
                if ok:
                    print(f"  ✅ 原子同步生效: Ud={ud_pu:+.4f} PU, Uq={uq_pu:+.4f} PU")
                elif not show_raw:
                    print(f"  ❌ 下发失败: {resp}")

            # ── Id/Iq 写入 + SyncToken=1（不覆盖 Ud/Uq 影子）──
            elif cmd == "idq":
                if len(parts) < 3:
                    print("  ❌ 用法: idq <id_pu> <iq_pu>  (例如: idq 0.2 0.05)")
                    continue
                id_pu, iq_pu = float(parts[1]), float(parts[2])
                id_lo, id_hi = s32_to_regs(float_to_q16(id_pu))
                iq_lo, iq_hi = s32_to_regs(float_to_q16(iq_pu))
                ok1, resp1 = tx_write_multi(client, REG_ID_SHADOW, [id_lo, id_hi, iq_lo, iq_hi], show_raw=show_raw)
                if not ok1:
                    if not show_raw:
                        print(f"  ❌ 写 Id/Iq 影子失败: {resp1}")
                    continue
                ok2, resp2 = tx_write_u16(client, REG_SYNC_TOKEN, 1, show_raw=show_raw)
                if ok2:
                    print(f"  ✅ 同步生效: Id={id_pu:+.4f} PU, Iq={iq_pu:+.4f} PU")
                elif not show_raw:
                    print(f"  ❌ 写 SyncToken 失败: {resp2}")

            # ── 位置目标与定位模式 ──
            elif cmd == "pos":
                if len(parts) < 2:
                    print("  ❌ 用法: pos <ticks> [abs|short|base|0|1|2]")
                    continue
                ticks = int(parts[1], 0)
                if len(parts) >= 3:
                    pm_tok = parts[2].lower()
                    pm = POS_MODE_ALIASES[pm_tok] if pm_tok in POS_MODE_ALIASES else parse_uint(pm_tok)
                    ok_m, resp_m = tx_write_u16(client, REG_POS_MODE, pm, show_raw=show_raw)
                    if not ok_m:
                        if not show_raw:
                            print(f"  ❌ 写定位模式失败: {resp_m}")
                        continue
                ok_p, resp_p = tx_write_u32(client, REG_POS_TARGET, ticks, show_raw=show_raw)
                if ok_p:
                    print(f"  ✅ POS_TARGET ← {ticks} Ticks ({(ticks & 0xFFFF) * 360.0 / 65536.0:.2f}°)")
                elif not show_raw:
                    print(f"  ❌ 写位置目标失败: {resp_p}")

            # ── 协议安全锁 (严格走 FC=0x06 写 0xFF00) ──
            elif cmd in ("lock", "unlock", "freeze"):
                lock_map = {
                    "unlock": (0x0000, "解锁"),
                    "lock":   (0x0001, "锁定"),
                    "freeze": (0x0002, "冻结"),
                }
                val16, cn = lock_map[cmd]
                ok, resp = tx_write_u16(client, REG_LOCK_CTRL, val16, show_raw=show_raw)
                if ok:
                    print(f"  ✅ 协议已{cn} (0xFF00 ← 0x{val16:04X})")
                elif not show_raw:
                    print(f"  ❌ 协议{cn}失败: {resp}")

            elif cmd == "stopmode":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_STOP_MODE, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        print(f"  ✅ STOP_MODE = {format_od_value(REG_STOP_MODE, regs_to_u32(regs[0], regs[1]))}")
                    elif not show_raw:
                        print(f"  ❌ 读停机策略失败: {resp}")
                else:
                    sm_alias = {"free": 0, "brake": 1}
                    sm_val = sm_alias[parts[1].lower()] if parts[1].lower() in sm_alias else parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_STOP_MODE, sm_val, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ STOP_MODE ← {format_od_value(REG_STOP_MODE, sm_val)}")
                    elif not show_raw:
                        print(f"  ❌ 切换停机策略失败: {resp}")

            elif cmd == "sync":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_SPD_SYNC_MODE, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        print(f"  ✅ SPD_SYNC_MODE = {format_od_value(REG_SPD_SYNC_MODE, regs_to_u32(regs[0], regs[1]))}")
                    elif not show_raw:
                        print(f"  ❌ 读同步核失败: {resp}")
                else:
                    sv = parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_SPD_SYNC_MODE, sv, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ SPD_SYNC_MODE ← {format_od_value(REG_SPD_SYNC_MODE, sv)}")
                    elif not show_raw:
                        print(f"  ❌ 切换同步核失败: {resp}")

            elif cmd == "div":
                if len(parts) == 1:
                    ok, regs, resp = tx_read_regs(client, REG_TELEM_DIV, 2, show_raw=show_raw)
                    if ok and regs is not None:
                        print(f"  ✅ TELEM_DIV = {regs_to_u32(regs[0], regs[1])}")
                    elif not show_raw:
                        print(f"  ❌ 读遥测分频失败: {resp}")
                else:
                    dv = parse_uint(parts[1])
                    ok, resp = tx_write_u16(client, REG_TELEM_DIV, dv, show_raw=show_raw)
                    if ok:
                        print(f"  ✅ TELEM_DIV ← {dv}")
                    elif not show_raw:
                        print(f"  ❌ 设置分频失败: {resp}")

            elif cmd in ("save", "nvm"):
                ok, resp = tx_write_u32(client, REG_SYS_CMD, SYSCMD_NVM_SAVE, show_raw=show_raw)
                if not ok:
                    if not show_raw:
                        print(f"  ❌ NVM 存盘命令被拒: {resp}")
                else:
                    t_end = time.monotonic() + 2.5
                    done = False
                    while time.monotonic() < t_end:
                        time.sleep(0.05)
                        ok_s, r_s, _ = tx_read_regs(client, REG_NVM_STATE, 2, show_raw=False)
                        if ok_s and r_s is not None:
                            st, dirty, res = decode_nvm_state(regs_to_u32(r_s[0], r_s[1]))
                            if st == 1 and dirty == 0 and res == 0:
                                print("  ✅ NVM 存盘完成 (NVM_STATE=IDLE, Dirty=0)")
                                done = True
                                break
                            if st == 4:
                                print(f"  ❌ NVM 存盘出错 (res={res})")
                                done = True
                                break
                    if not done:
                        print("  ⚠ NVM 存盘请求已受理，等待完成超时")

            elif cmd in ("reset", "reboot"):
                ok, resp = tx_write_u32(client, REG_SYS_CMD, SYSCMD_SOFT_RESET, show_raw=show_raw)
                if ok:
                    print("  ✅ 已下发安全软复位指令 (SYS_CMD=0xA55A0002)，板卡将在应答排空后重启")
                elif not show_raw:
                    print(f"  ❌ 软复位被拒: {resp}")

            else:
                print(f"  ❌ 未知命令: {cmd} (输入 h 查看帮助)")

        except Exception as e:
            print(f"  💀 命令异常: {e}")

    print("\n  交互模式结束")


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

    usb_only = [item for item in candidates if item[1]]
    selected = candidates if (include_non_usb or not usb_only) else usb_only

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
    return free_ports, busy_ports


def _select_diag_mode_interactive() -> tuple[bool, bool, int]:
    """二级菜单：选择逐帧协议自检或链路压测模式，返回 (stress_mode, rw_mode, sleep_ms)。"""
    import _bench_comm as bc

    print("""
  ── Modbus RTU 帧诊断与链路压测 ──
    [1] 逐帧解析与 SDK V3 协议自检   (十六进制原始收发帧 + 负向门禁 + 协议锁)
    [2] 只读压测 (10 ms 间隔)        (含域 0 批量读)
    [3] 读写混合压测 (10 ms 间隔)    (0x03 + 0x06 + 0x10)
    [4] 全速只读压测 (0 ms 间隔)     (探测物理链路极限吞吐)""")
    while True:
        try:
            raw = input("  输入选项 [默认 1 | q=返回]: ").strip() or "1"
        except (EOFError, KeyboardInterrupt):
            raise bc.UserQuitError()
        low = raw.lower()
        if low in ("q", "quit", "b", "back"):
            raise bc.UserQuitError()
        if raw == "1":
            return False, False, 10
        if raw == "2":
            return True, False, 10
        if raw == "3":
            return True, True, 10
        if raw == "4":
            return True, False, 0
        print("  无效输入，请输入 1~4 或 q 返回。")


def _run_session(
    *,
    port: str | None,
    baud: int,
    slave_id: int,
    mode_label: str,
    timeout: float,
    debug: bool,
    propagate_cancel: bool,
    runner: Any,
) -> int:
    global SERIAL_PORT, BAUDRATE, SLAVE_ID
    import _bench_comm as bc
    from pymodbus.client import ModbusSerialClient

    BAUDRATE = baud
    SLAVE_ID = slave_id

    if port:
        SERIAL_PORT = port
    else:
        try:
            SERIAL_PORT = bc.select_port("选择 Modbus RTU 串口 (TTL / RS-485 / USB-CDC)")
        except bc.UserQuitError:
            if propagate_cancel:
                raise
            print("  已取消启动。")
            return 0
        except (EOFError, KeyboardInterrupt):
            print("\n  已取消启动。")
            return 0

    logging.basicConfig(format="%(levelname)s:%(name)s:%(message)s")
    log = logging.getLogger("pymodbus")
    log.setLevel(logging.DEBUG if debug else logging.WARNING)

    print("=" * 60)
    print("  PMSM SDK V3 — Modbus RTU 协议栈测试与交互")
    print(f"  端口: {SERIAL_PORT}  @ {BAUDRATE}bps  从机号: {SLAVE_ID}")
    print(f"  模式: {mode_label}")
    print("=" * 60)

    client = ModbusSerialClient(
        port=SERIAL_PORT,
        baudrate=BAUDRATE,
        parity="N",
        stopbits=1,
        bytesize=8,
        timeout=timeout,
    )

    if not client.connect():
        print(f"\n❌ 无法打开串口: {SERIAL_PORT}")
        free_ports, busy_ports = scan_serial_ports(include_non_usb=False)
        if free_ports:
            print("   当前空闲 USB 串口:")
            for info in free_ports:
                print(f"     - {info.device}  {info.label_detail()}")
        if busy_ports:
            print("   当前已占用 USB 串口:")
            for info in busy_ports:
                print(f"     - {info.device}  {info.label_detail()} (被 {info.busy_by} 占用)")
        return 1

    ok = True
    try:
        ok = bool(runner(client))
    finally:
        client.close()
    return 0 if ok else 1


def run_console(argv: list[str] | None = None, *, propagate_cancel: bool = False) -> int:
    """单口 Modbus RTU 交互式上位机控制台入口。"""
    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py console",
        description="PMSM SDK V3 — 单口 Modbus RTU 交互控制台",
    )
    parser.add_argument("-p", "--port", default=None, help="串口设备路径 (不指定则扫描空闲串口供选择)")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUDRATE, help=f"波特率 (默认: {DEFAULT_BAUDRATE})")
    parser.add_argument("--id", type=int, default=DEFAULT_SLAVE_ID, help=f"Modbus 从机地址 (默认: {DEFAULT_SLAVE_ID})")
    parser.add_argument("--debug", action="store_true", help="开启 pymodbus 底层收发 DEBUG 日志")
    args = parser.parse_args(argv)

    def _run(client: Any) -> bool:
        run_interactive(client)
        return True

    return _run_session(
        port=args.port,
        baud=args.baud,
        slave_id=args.id,
        mode_label="交互式上位机控制台",
        timeout=1.0,
        debug=args.debug,
        propagate_cancel=propagate_cancel,
        runner=_run,
    )


def run_diag(argv: list[str] | None = None, *, propagate_cancel: bool = False) -> int:
    """单口 Modbus RTU 逐帧协议自检与链路压测入口。"""
    import _bench_comm as bc

    parser = argparse.ArgumentParser(
        prog="pmsm_cli.py diag",
        description="PMSM SDK V3 — 单口 Modbus RTU 逐帧自检与链路压测",
    )
    parser.add_argument("-p", "--port", default=None, help="串口设备路径 (不指定则扫描空闲串口供选择)")
    parser.add_argument("-b", "--baud", type=int, default=DEFAULT_BAUDRATE, help=f"波特率 (默认: {DEFAULT_BAUDRATE})")
    parser.add_argument("--id", type=int, default=DEFAULT_SLAVE_ID, help=f"Modbus 从机地址 (默认: {DEFAULT_SLAVE_ID})")
    parser.add_argument("--detail", action="store_true", help="直接执行逐帧解析与 SDK V3 协议自检")
    parser.add_argument("--stress", action="store_true", help="直接进入高频压测模式")
    parser.add_argument("--rw", action="store_true", help="压测时启用读写混合 (0x03 + 0x06 + 0x10)")
    parser.add_argument("-s", "--sleep", type=int, default=10, help="压测帧间隔 ms (默认: 10, 0=全速)")
    parser.add_argument("--debug", action="store_true", help="开启 pymodbus 底层收发 DEBUG 日志")
    args = parser.parse_args(argv)

    stress_mode = args.stress
    detail_mode = args.detail
    rw_mode = args.rw
    sleep_ms = max(args.sleep, 0)

    if not (stress_mode or detail_mode):
        try:
            stress_mode, rw_mode, sleep_ms = _select_diag_mode_interactive()
            detail_mode = not stress_mode
        except bc.UserQuitError:
            if propagate_cancel:
                raise
            print("  已取消启动。")
            return 0

    if stress_mode:
        label = f"压测 ({'读写混合' if rw_mode else '只读'})  间隔: {sleep_ms}ms"

        def _run_stress(client: Any) -> bool:
            return run_stress_test(client, sleep_ms, rw_mode)

        return _run_session(
            port=args.port,
            baud=args.baud,
            slave_id=args.id,
            mode_label=label,
            timeout=0.5,
            debug=args.debug,
            propagate_cancel=propagate_cancel,
            runner=_run_stress,
        )

    def _run_detail(client: Any) -> bool:
        ok = run_detailed_test(client)
        print()
        if ok:
            print("  结果: Modbus RTU 协议栈与 SDK V3 自检全部通过 ✅")
        else:
            print("  结果: 存在未通过项，请检查上方 [FAIL] 明细 ❌")
        return ok

    return _run_session(
        port=args.port,
        baud=args.baud,
        slave_id=args.id,
        mode_label="逐帧解析与 SDK V3 协议自检",
        timeout=1.0,
        debug=args.debug,
        propagate_cancel=propagate_cancel,
        runner=_run_detail,
    )


if __name__ == "__main__":
    sys.exit(run_console())
