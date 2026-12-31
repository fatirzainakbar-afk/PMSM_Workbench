/**
 * @file      pmsm_wb_slave.h
 * @brief     PMSM Workbench 零依赖纯 C99 第三方固件最小接入协议栈
 * @note
 * - 仅依赖标准头文件 <stdint.h> / <stddef.h> / <stdbool.h>，无动态内存分配、无全局变量；
 * - 适用于 STM32 HAL / GD32 / CH32 / TI C2000 / ESP32 / 裸机 C 或任意 RTOS 电机固件；
 * - 实现 Level 1 (Modbus RTU + 0xFE00 自描述 + 核心域 0/1 + 业务区回调)、
 *        Level 2 (DATA 32 B schema=0xFE 握手 + JustFloat 4ch 封包)、
 *        Level 3 (LOG ASCII 身份握手 + SYS_CMD 回调)。
 */

#ifndef PMSM_WB_SLAVE_H
#define PMSM_WB_SLAVE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 1. 协议常量与版本号打包工具
 * ============================================================ */
#define PMSM_WB_MAGIC_PMS3              (0x504D5333UL)
#define PMSM_WB_VER_PACK(maj, min, pat) ((((uint32_t)(maj) & 0xFFUL) << 16) | \
                                         (((uint32_t)(min) & 0xFFUL) << 8)  | \
                                         ((uint32_t)(pat) & 0xFFUL))
#define PMSM_WB_TAG4(c0, c1, c2, c3)    ((((uint32_t)(uint8_t)(c0)) << 24) | \
                                         (((uint32_t)(uint8_t)(c1)) << 16) | \
                                         (((uint32_t)(uint8_t)(c2)) << 8)  | \
                                         ((uint32_t)(uint8_t)(c3)))
#define PMSM_WB_PROTO_VER_V1            PMSM_WB_VER_PACK(1U, 0U, 0U)
#define PMSM_WB_Q16_FROM_FLOAT(f)       ((int32_t)((f) * 65536.0f))

/* 通道与系统服务能力掩码 (0xFE0A SYS_CHAN_CAPS) */
#define PMSM_WB_CHAN_CMD_MODBUS         (1UL << 0)
#define PMSM_WB_CHAN_DATA_TELEM         (1UL << 1)
#define PMSM_WB_CHAN_LOG_STREAM         (1UL << 2)
#define PMSM_WB_CHAN_SYS_NVM            (1UL << 3)
#define PMSM_WB_CHAN_SYS_RESET          (1UL << 4)
#define PMSM_WB_CHAN_SYS_ABS_MTP        (1UL << 5)
#define PMSM_WB_CHAN_TELEM_BIN32        (1UL << 6)
#define PMSM_WB_CHAN_TELEM_JF4          (1UL << 7)

/* 电机能力位掩码 (0xFE0C SYS_MOTOR_CAPS) */
#define PMSM_WB_CAP_HW_PHASE_CUR        (1UL << 0)
#define PMSM_WB_CAP_HW_IBUS             (1UL << 1)
#define PMSM_WB_CAP_HW_TEMP             (1UL << 2)
#define PMSM_WB_CAP_HW_BRAKE            (1UL << 5)
#define PMSM_WB_CAP_FBK_ANGLE           (1UL << 8)
#define PMSM_WB_CAP_MODE_IDLE           (1UL << 16)
#define PMSM_WB_CAP_MODE_LOCK_AXIS      (1UL << 17)
#define PMSM_WB_CAP_MODE_OPEN_VOLT      (1UL << 18)
#define PMSM_WB_CAP_MODE_OPEN_CURR      (1UL << 19)
#define PMSM_WB_CAP_MODE_VOLTAGE        (1UL << 20)
#define PMSM_WB_CAP_MODE_TORQUE         (1UL << 21)
#define PMSM_WB_CAP_MODE_VELOCITY       (1UL << 22)
#define PMSM_WB_CAP_MODE_POSITION       (1UL << 23)

/* 主状态机枚举 (0x0002 MAIN_STATE) */
typedef enum
{
    PMSM_WB_STATE_INIT   = 0U,
    PMSM_WB_STATE_DIAG   = 1U,
    PMSM_WB_STATE_CALIB  = 2U,
    PMSM_WB_STATE_IDLE   = 3U,
    PMSM_WB_STATE_READY  = 4U,
    PMSM_WB_STATE_RUN    = 5U,
    PMSM_WB_STATE_RAMPDN = 6U,
    PMSM_WB_STATE_FAULT  = 7U,
    PMSM_WB_STATE_ALIGN  = 8U
} PMSM_WB_MainState_e;

/* 控制模式枚举 (0x0104 CTRL_MODE，与 PMSM_WB_CAP_MODE_* 按 bit(16+mode) 1:1 对齐) */
typedef enum
{
    PMSM_WB_MODE_IDLE      = 0U,
    PMSM_WB_MODE_LOCK_AXIS = 1U,
    PMSM_WB_MODE_OPEN_VOLT = 2U,
    PMSM_WB_MODE_OPEN_CURR = 3U,
    PMSM_WB_MODE_VOLTAGE   = 4U,
    PMSM_WB_MODE_TORQUE    = 5U,
    PMSM_WB_MODE_VELOCITY  = 6U,
    PMSM_WB_MODE_POSITION  = 7U
} PMSM_WB_CtrlMode_e;

/* 传感器类型 (0xFE0E SYS_SENSOR_TYPE) */
typedef enum
{
    PMSM_WB_SENSOR_NONE     = 0U,
    PMSM_WB_SENSOR_HALL     = 1U,
    PMSM_WB_SENSOR_ABS_RAW  = 2U,
    PMSM_WB_SENSOR_EXTERNAL = 3U,
    PMSM_WB_SENSOR_ABZ      = 4U
} PMSM_WB_SensorType_e;

/* 调节器类型打包 (0xFE1C SYS_REG_TYPES) */
#define PMSM_WB_REG_NONE                (0UL)
#define PMSM_WB_REG_PI                  (1UL)
#define PMSM_WB_REG_IP                  (2UL)
#define PMSM_WB_REG_PD                  (3UL)
#define PMSM_WB_REG_LSEF                (4UL)
#define PMSM_WB_PACK_REG_TYPES(id, iq, spd, pos) \
    (((uint32_t)(pos) << 24) | ((uint32_t)(spd) << 16) | ((uint32_t)(iq) << 8) | (uint32_t)(id))

/* SYS_CMD (0x011E) 魔数常量 */
#define PMSM_WB_SYSCMD_NVM_SAVE         (0xA55A0001UL)
#define PMSM_WB_SYSCMD_SOFT_RESET       (0xA55A0002UL)

/* 标准 Modbus 异常码 (0 = 成功) */
#define PMSM_WB_EXC_OK                  (0x00U)
#define PMSM_WB_EXC_ILLEGAL_FUNC        (0x01U)
#define PMSM_WB_EXC_ILLEGAL_ADDR        (0x02U)
#define PMSM_WB_EXC_ILLEGAL_VAL         (0x03U)
#define PMSM_WB_EXC_SLAVE_FAIL          (0x04U)
#define PMSM_WB_EXC_BUSY_OR_STATE       (0x06U)

/* 固定核心区地址常量 */
#define PMSM_WB_REG_FAULT_CODE          (0x0000U)
#define PMSM_WB_REG_MAIN_STATE          (0x0002U)
#define PMSM_WB_REG_SPD_FBK             (0x0004U)
#define PMSM_WB_REG_IQ_FBK              (0x0006U)
#define PMSM_WB_REG_ID_FBK              (0x0008U)
#define PMSM_WB_REG_VBUS_FBK            (0x000AU)
#define PMSM_WB_REG_ELEC_ANGLE          (0x000CU)
#define PMSM_WB_REG_MECH_ANGLE          (0x000EU)
#define PMSM_WB_REG_QUIESCENT           (0x0010U)
#define PMSM_WB_REG_CAPS                (0x0012U)
#define PMSM_WB_REG_STATUS_FLAGS        (0x0014U)
#define PMSM_WB_REG_TEMP_DC             (0x0016U)
#define PMSM_WB_REG_POS_FBK             (0x0018U)

#define PMSM_WB_REG_RUN_CMD             (0x0100U)
#define PMSM_WB_REG_FAULT_CLR           (0x0102U)
#define PMSM_WB_REG_CTRL_MODE           (0x0104U)
#define PMSM_WB_REG_TELEM_GROUP         (0x0106U)
#define PMSM_WB_REG_SPD_TARGET          (0x0108U)
#define PMSM_WB_REG_POS_TARGET          (0x010AU)
#define PMSM_WB_REG_ID_SHADOW           (0x010EU)
#define PMSM_WB_REG_IQ_SHADOW           (0x0110U)
#define PMSM_WB_REG_UD_SHADOW           (0x0112U)
#define PMSM_WB_REG_UQ_SHADOW           (0x0114U)
#define PMSM_WB_REG_SYNC_TOKEN          (0x0116U)
#define PMSM_WB_REG_OPEN_STEP             (0x0118U)
#define PMSM_WB_REG_STOP_MODE           (0x011AU)
#define PMSM_WB_REG_TELEM_DIV           (0x011CU)
#define PMSM_WB_REG_SYS_CMD             (0x011EU)

#define PMSM_WB_REG_SYS_BASE            (0xFE00U)
#define PMSM_WB_REG_LOCK_CTRL           (0xFF00U)

#define PMSM_WB_DATA_ID_FRAME_BYTES     (32U)
#define PMSM_WB_JUSTFLOAT_FRAME_BYTES   (20U)

/* ============================================================
 * 2. 数据结构与回调表
 * ============================================================ */

/** 静态板卡身份配置（上电初始化填写一次） */
typedef struct
{
    uint8_t  SlaveId;        /**< Modbus 从机站号 (1..247, 默认 1) */
    uint32_t BoardTag;       /**< PMSM_WB_TAG4('D','E','M','O') */
    uint32_t FwVer;          /**< PMSM_WB_VER_PACK(maj, min, pat) */
    uint32_t CoreVer;        /**< 底层控制算法版本 (可选, 填 0 即可) */
    uint32_t Uid32;          /**< 32 位唯一 ID (用于 CMD/DATA/LOG 自动配对) */
    uint32_t ChanCaps;       /**< PMSM_WB_CHAN_* 组合 */
    uint32_t MotorCaps;      /**< PMSM_WB_CAP_* 组合 */
    uint32_t SensorType;     /**< PMSM_WB_SensorType_e */
    uint32_t SensorMask;     /**< 1UL << SensorType */
    uint32_t FocFreqHz;      /**< FOC 采样频率 (Hz, 如 20000) */
    uint32_t PolePairs;      /**< 电机极对数 */
    uint32_t SpdBaseRpm;     /**< 1.0 PU 对应基准机械转速 (rpm) */
    int32_t  SpdMin_q16;     /**< 速度模式最小幅值下限 (Q16, 允许 0 则填 0) */
    int32_t  SpdMax_q16;     /**< 速度模式最大幅值上限 (Q16, 如 65536) */
    uint32_t RegTypes;       /**< PMSM_WB_PACK_REG_TYPES(id, iq, spd, pos) */
    uint32_t OdSchemaHash;   /**< 外部 od_profile.json 指纹 (填 0 跳过强校验) */
} PMSM_WB_SysInfo_t;

/** 域 0 实时遥测快照（由你的控制循环刷新） */
typedef struct
{
    uint32_t FaultCode;      /**< 0x0000 */
    uint32_t MainState;      /**< 0x0002 PMSM_WB_MainState_e */
    int32_t  SpdFbk_q16;     /**< 0x0004 机械转速反馈 (Q16 PU) */
    int32_t  IqFbk_q16;      /**< 0x0006 交轴电流反馈 (Q16 PU) */
    int32_t  IdFbk_q16;      /**< 0x0008 直轴电流反馈 (Q16 PU) */
    int32_t  VbusFbk_q16;    /**< 0x000A 母线电压反馈 (Q16 PU) */
    uint32_t ElecAngle;      /**< 0x000C 电角度 0..65535 */
    uint32_t MechAngle;      /**< 0x000E 机械角 0..65535 */
    uint32_t Quiescent;      /**< 0x0010 1=已停稳空闲, 0=运动中 */
    uint32_t StatusFlags;    /**< 0x0014 b0=INIT, b1=PWM_ACTIVE */
    int32_t  Temp_dc;        /**< 0x0016 温度 (0.1 degC) */
    int32_t  PosFbk_ticks;   /**< 0x0018 多圈机械角 (ticks) */
} PMSM_WB_Telemetry_t;

/** 域 1 控制命令缓存（上位机写入，你的电机状态机消费） */
typedef struct
{
    uint32_t RunCmd;         /**< 0x0100 0=停, 1=启 */
    uint32_t CtrlMode;       /**< 0x0104 PMSM_WB_CtrlMode_e */
    uint32_t TelemGroup;     /**< 0x0106 0=关, 1..5=标准JF, 8..15=板级JF, 16..19=标准BIN32, 32..63=板级BIN32 */
    int32_t  SpdTarget_q16;  /**< 0x0108 */
    int32_t  PosTarget_ticks;/**< 0x010A */
    int32_t  IdShadow_q16;   /**< 0x010E */
    int32_t  IqShadow_q16;   /**< 0x0110 */
    int32_t  UdShadow_q16;   /**< 0x0112 */
    int32_t  UqShadow_q16;   /**< 0x0114 */
    int32_t  OpenStep_q16;     /**< 0x0118 */
    uint32_t StopMode;       /**< 0x011A 0=FREE, 1=BRAKE */
    uint32_t TelemDiv;       /**< 0x011C 1..20 */
} PMSM_WB_Control_t;

/** 用户自定义业务区及动作回调表（均可为 NULL） */
typedef struct
{
    /** 读开放业务区地址 (0x0200..0xFDFF 等)，返回 PMSM_WB_EXC_* */
    uint8_t (*ReadUserReg)(void *pUserCtx, uint16_t addr, uint32_t *pOutVal);

    /** 写开放业务区地址，返回 PMSM_WB_EXC_*（返回 OK 时协议栈自动递增 OdEpoch） */
    uint8_t (*WriteUserReg)(void *pUserCtx, uint16_t addr, uint32_t val);

    /** 收到 FAULT_CLR=1 回调，返回 PMSM_WB_EXC_OK 或 PMSM_WB_EXC_BUSY_OR_STATE */
    uint8_t (*OnFaultClear)(void *pUserCtx);

    /** 收到 SYNC_TOKEN=1 回调（原子提交 Id/Iq/Ud/Uq 影子给定） */
    uint8_t (*OnSyncCommit)(void *pUserCtx);

    /** 收到 SYS_CMD (0xA55A0001 存盘 / 0xA55A0002 软复位) 回调 */
    uint8_t (*OnSysCmd)(void *pUserCtx, uint32_t magic_cmd);
} PMSM_WB_Ops_t;

/** 协议栈句柄（零动态内存，可静态分配） */
typedef struct
{
    PMSM_WB_SysInfo_t   Sys;
    PMSM_WB_Telemetry_t Telem;
    PMSM_WB_Control_t   Ctrl;
    PMSM_WB_Ops_t       Ops;
    void               *pUserCtx;
    uint32_t            OdEpoch;    /**< 上电为 1，每次有效业务写参自增 */
    uint32_t            NvmState;   /**< 0xFE20 NVM 状态字 */
    uint16_t            LockState;  /**< 0=UNLOCK, 1=LOCK, 2=FREEZE */
} PMSM_WB_Slave_t;

/** `?PMSM:ID\n` 文本探针逐字节匹配状态 */
typedef struct
{
    uint8_t MatchLen;
} PMSM_WB_ProbeMatcher_t;

/* ============================================================
 * 3. 公开 API
 * ============================================================ */

void PMSM_WB_Init(PMSM_WB_Slave_t *pSlave,
                  const PMSM_WB_SysInfo_t *pSys,
                  const PMSM_WB_Ops_t *pOps,
                  void *pUserCtx);

uint16_t PMSM_WB_CRC16(const uint8_t *pData, size_t len);

/**
 * @brief  处理一整帧收到的 Modbus RTU 请求，构造应答帧写入 pTxBuf
 * @return 需发送的应答字节数（0 表示地址不匹配、CRC 错误或广播帧无需应答）
 */
size_t PMSM_WB_HandleModbusFrame(PMSM_WB_Slave_t *pSlave,
                                 const uint8_t *pRxBuf,
                                 size_t rx_len,
                                 uint8_t *pTxBuf,
                                 size_t tx_cap);

/** 逐字节喂入 DATA/LOG 口 RX 数据，完整识别 `?PMSM:ID\n`（或 `\r`）时返回 true */
bool PMSM_WB_FeedIdProbeByte(PMSM_WB_ProbeMatcher_t *pMatcher, uint8_t byte);

/** 构造 DATA 口 32 B 二进制身份应答帧 (schema=0xFE, CRC16-Modbus) */
size_t PMSM_WB_BuildDataIdFrame(const PMSM_WB_Slave_t *pSlave,
                                uint8_t out_frame[PMSM_WB_DATA_ID_FRAME_BYTES]);

/** 构造 LOG 口 ASCII 身份应答行 (`[I][ID] PMSM3 CH=LOG TAG=... VER=... UID=...\r\n`) */
size_t PMSM_WB_BuildLogIdLine(const PMSM_WB_Slave_t *pSlave,
                              char *pOutBuf,
                              size_t out_cap);

/** 构造 4 通道 VOFA+ JustFloat 遥测帧 (20 B: 4×float32 LE + 00 00 80 7F) */
size_t PMSM_WB_BuildJustFloatFrame(float ch0,
                                   float ch1,
                                   float ch2,
                                   float ch3,
                                   uint8_t out_frame[PMSM_WB_JUSTFLOAT_FRAME_BYTES]);

#ifdef __cplusplus
}
#endif

#endif /* PMSM_WB_SLAVE_H */
