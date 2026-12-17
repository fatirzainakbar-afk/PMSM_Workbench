/**
 * @file      test_minimal_slave.c
 * @brief     第三方固件最小接入示例与宿主端协议自测程序
 *
 * 编译运行 (macOS / Linux / MinGW):
 *   cc -std=c99 -Wall -Wextra -Werror pmsm_wb_slave.c test_minimal_slave.c -o /tmp/test_minimal_slave
 *   /tmp/test_minimal_slave
 */

#include "demo_od_schema.h"
#include "pmsm_wb_slave.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

/* ============================================================
 * 示例：用户自己的业务参数结构体（完全不依赖任何外部库）
 * ============================================================ */
typedef struct
{
    int32_t  Ld_q16;
    int32_t  Lq_q16;
    int32_t  Flux_q16;
    int32_t  SpdAcc_q16;
    int32_t  SpdDec_q16;
    int32_t  IqLim_q16;
    int32_t  SpdKp_q16;
    int32_t  SpdKi_q16;
    int32_t  IqKp_q16;
    int32_t  IqKi_q16;
    uint32_t WorkMode;
    uint32_t Timeout_ms;
    uint32_t NvmSaveCount;
    uint32_t SoftResetCount;
} DemoParams_t;

static uint8_t _Demo_ReadUserReg(void *pCtx, uint16_t addr, uint32_t *pOutVal)
{
    const DemoParams_t *p = (const DemoParams_t *)pCtx;
    switch (addr)
    {
        case 0x0200U: *pOutVal = (uint32_t)p->Ld_q16;     return PMSM_WB_EXC_OK;
        case 0x0202U: *pOutVal = (uint32_t)p->Lq_q16;     return PMSM_WB_EXC_OK;
        case 0x0204U: *pOutVal = (uint32_t)p->Flux_q16;   return PMSM_WB_EXC_OK;
        case 0x020AU: *pOutVal = (uint32_t)p->SpdAcc_q16; return PMSM_WB_EXC_OK;
        case 0x020CU: *pOutVal = (uint32_t)p->SpdDec_q16; return PMSM_WB_EXC_OK;
        case 0x020EU: *pOutVal = (uint32_t)p->IqLim_q16;  return PMSM_WB_EXC_OK;
        case 0x0300U: *pOutVal = (uint32_t)p->SpdKp_q16;  return PMSM_WB_EXC_OK;
        case 0x0302U: *pOutVal = (uint32_t)p->SpdKi_q16;  return PMSM_WB_EXC_OK;
        case 0x0304U: *pOutVal = (uint32_t)p->IqKp_q16;   return PMSM_WB_EXC_OK;
        case 0x0306U: *pOutVal = (uint32_t)p->IqKi_q16;   return PMSM_WB_EXC_OK;
        case 0x0400U: *pOutVal = p->WorkMode;             return PMSM_WB_EXC_OK;
        case 0x0402U: *pOutVal = p->Timeout_ms;           return PMSM_WB_EXC_OK;
        default:      return PMSM_WB_EXC_ILLEGAL_ADDR;
    }
}

static uint8_t _Demo_WriteUserReg(void *pCtx, uint16_t addr, uint32_t val)
{
    DemoParams_t *p = (DemoParams_t *)pCtx;
    switch (addr)
    {
        case 0x0200U: p->Ld_q16     = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0202U: p->Lq_q16     = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0204U: p->Flux_q16   = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x020AU: p->SpdAcc_q16 = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x020CU: p->SpdDec_q16 = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x020EU: p->IqLim_q16  = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0300U: p->SpdKp_q16  = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0302U: p->SpdKi_q16  = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0304U: p->IqKp_q16   = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0306U: p->IqKi_q16   = (int32_t)val; return PMSM_WB_EXC_OK;
        case 0x0400U:
            if (val > 2U)
            {
                return PMSM_WB_EXC_ILLEGAL_VAL;
            }
            p->WorkMode = val;
            return PMSM_WB_EXC_OK;
        case 0x0402U:
            if ((val < 100U) || (val > 60000U))
            {
                return PMSM_WB_EXC_ILLEGAL_VAL;
            }
            p->Timeout_ms = val;
            return PMSM_WB_EXC_OK;
        default:
            return PMSM_WB_EXC_ILLEGAL_ADDR;
    }
}

static uint8_t _Demo_OnSysCmd(void *pCtx, uint32_t cmd)
{
    DemoParams_t *p = (DemoParams_t *)pCtx;
    if (cmd == PMSM_WB_SYSCMD_NVM_SAVE)
    {
        p->NvmSaveCount++;
        return PMSM_WB_EXC_OK;
    }
    if (cmd == PMSM_WB_SYSCMD_SOFT_RESET)
    {
        p->SoftResetCount++;
        return PMSM_WB_EXC_OK;
    }
    return PMSM_WB_EXC_ILLEGAL_VAL;
}

/* 辅助：构建标准 Modbus RTU 请求并自动附 CRC16 */
static size_t _AppendCrc(uint8_t *buf, size_t payload_len)
{
    uint16_t crc = PMSM_WB_CRC16(buf, payload_len);
    buf[payload_len]     = (uint8_t)(crc & 0xFFU);
    buf[payload_len + 1] = (uint8_t)((crc >> 8) & 0xFFU);
    return payload_len + 2U;
}

static uint32_t _ExtractReg32FromFc03(const uint8_t *resp, size_t word_pair_idx)
{
    size_t off = 3U + word_pair_idx * 4U;
    uint16_t lo16 = (uint16_t)(((uint16_t)resp[off] << 8) | resp[off + 1U]);
    uint16_t hi16 = (uint16_t)(((uint16_t)resp[off + 2U] << 8) | resp[off + 3U]);
    return ((uint32_t)hi16 << 16) | (uint32_t)lo16;
}

static void _PrintHex(const char *label, const uint8_t *buf, size_t len)
{
    size_t i;
    printf("%s=", label);
    for (i = 0U; i < len; i++)
    {
        printf("%02X", buf[i]);
    }
    printf("\n");
}

int main(void)
{
    DemoParams_t params = {
        .Ld_q16     = PMSM_WB_Q16_FROM_FLOAT(0.15f),
        .Lq_q16     = PMSM_WB_Q16_FROM_FLOAT(0.18f),
        .Flux_q16   = PMSM_WB_Q16_FROM_FLOAT(0.08f),
        .SpdAcc_q16 = PMSM_WB_Q16_FROM_FLOAT(10.0f),
        .SpdDec_q16 = PMSM_WB_Q16_FROM_FLOAT(10.0f),
        .IqLim_q16  = PMSM_WB_Q16_FROM_FLOAT(0.60f),
        .SpdKp_q16  = PMSM_WB_Q16_FROM_FLOAT(12.0f),
        .SpdKi_q16  = PMSM_WB_Q16_FROM_FLOAT(1.5f),
        .IqKp_q16   = PMSM_WB_Q16_FROM_FLOAT(8.0f),
        .IqKi_q16   = PMSM_WB_Q16_FROM_FLOAT(0.8f),
        .WorkMode   = 0U,
        .Timeout_ms = 2000U,
    };

    PMSM_WB_SysInfo_t sys = {
        .SlaveId      = 1U,
        .BoardTag     = PMSM_WB_TAG4('D', 'E', 'M', 'O'),
        .FwVer        = PMSM_WB_VER_PACK(1U, 0U, 0U),
        .CoreVer      = PMSM_WB_VER_PACK(1U, 0U, 0U),
        .Uid32        = 0x12345678UL,
        .ChanCaps     = PMSM_WB_CHAN_CMD_MODBUS | PMSM_WB_CHAN_DATA_TELEM |
                        PMSM_WB_CHAN_LOG_STREAM | PMSM_WB_CHAN_SYS_NVM |
                        PMSM_WB_CHAN_SYS_RESET | PMSM_WB_CHAN_TELEM_JF4,
        .MotorCaps    = PMSM_WB_CAP_HW_PHASE_CUR | PMSM_WB_CAP_HW_TEMP |
                        PMSM_WB_CAP_FBK_ANGLE | PMSM_WB_CAP_MODE_IDLE |
                        PMSM_WB_CAP_MODE_VELOCITY | PMSM_WB_CAP_MODE_TORQUE,
        .SensorType   = PMSM_WB_SENSOR_HALL,
        .SensorMask   = (1UL << PMSM_WB_SENSOR_HALL),
        .FocFreqHz    = 20000UL,
        .PolePairs    = 7UL,
        .SpdBaseRpm   = 3000UL,
        .SpdMin_q16   = 0,
        .SpdMax_q16   = PMSM_WB_Q16_FROM_FLOAT(1.0f),
        .RegTypes     = PMSM_WB_PACK_REG_TYPES(PMSM_WB_REG_PI, PMSM_WB_REG_PI,
                                               PMSM_WB_REG_PI, PMSM_WB_REG_NONE),
        .OdSchemaHash = APP_OD_SCHEMA_HASH,
    };

    PMSM_WB_Ops_t ops = {
        .ReadUserReg  = _Demo_ReadUserReg,
        .WriteUserReg = _Demo_WriteUserReg,
        .OnSysCmd     = _Demo_OnSysCmd,
    };

    PMSM_WB_Slave_t slave;
    uint8_t req[64];
    uint8_t resp[256];
    size_t rlen;

    PMSM_WB_Init(&slave, &sys, &ops, &params);
    slave.Telem.VbusFbk_q16 = PMSM_WB_Q16_FROM_FLOAT(1.0f);
    slave.Telem.Temp_dc     = 265; /* 26.5 degC */

    /* 1. 读 0xFE00 系统自描述块 (38 regs = 19 x U32) */
    req[0] = 1U; req[1] = 0x03U; req[2] = 0xFEU; req[3] = 0x00U; req[4] = 0x00U; req[5] = 0x26U;
    rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 6U), resp, sizeof(resp));
    assert(rlen == 3U + 76U + 2U);
    assert(_ExtractReg32FromFc03(resp, 0U) == PMSM_WB_MAGIC_PMS3);
    assert(_ExtractReg32FromFc03(resp, 2U) == PMSM_WB_TAG4('D', 'E', 'M', 'O'));
    assert(_ExtractReg32FromFc03(resp, 4U) == 0x12345678UL);
    assert(_ExtractReg32FromFc03(resp, 17U) == APP_OD_SCHEMA_HASH);

    /* 2. 读域 0 核心状态块 (0x0000, count=26) */
    req[0] = 1U; req[1] = 0x03U; req[2] = 0x00U; req[3] = 0x00U; req[4] = 0x00U; req[5] = 0x1AU;
    rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 6U), resp, sizeof(resp));
    assert(rlen == 3U + 52U + 2U);
    assert(_ExtractReg32FromFc03(resp, 1U) == PMSM_WB_STATE_READY);
    assert(_ExtractReg32FromFc03(resp, 11U) == 265U);

    /* 3. FC=0x10 写自定义业务参数 0x0402 USER_TIMEOUT_MS = 5000 (0x00001388) */
    req[0] = 1U; req[1] = 0x10U; req[2] = 0x04U; req[3] = 0x02U;
    req[4] = 0x00U; req[5] = 0x02U; req[6] = 0x04U;
    req[7] = 0x13U; req[8] = 0x88U; /* Low16 BE */
    req[9] = 0x00U; req[10] = 0x00U; /* High16 BE */
    rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 11U), resp, sizeof(resp));
    assert(rlen == 8U);
    assert(params.Timeout_ms == 5000U);
    assert(slave.OdEpoch == 2U);

    /* 4. 越界写 0x0400 = 99 -> 必须返回异常码 0x03 */
    req[0] = 1U; req[1] = 0x06U; req[2] = 0x04U; req[3] = 0x00U; req[4] = 0x00U; req[5] = 99U;
    rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 6U), resp, sizeof(resp));
    assert((rlen == 5U) && (resp[1] == 0x86U) && (resp[2] == PMSM_WB_EXC_ILLEGAL_VAL));

    /* 5. SYS_CMD 写 NVM 保存魔数 0xA55A0001 */
    req[0] = 1U; req[1] = 0x10U; req[2] = 0x01U; req[3] = 0x1EU;
    req[4] = 0x00U; req[5] = 0x02U; req[6] = 0x04U;
    req[7] = 0x00U; req[8] = 0x01U; /* Low16 BE */
    req[9] = 0xA5U; req[10] = 0x5AU; /* High16 BE */
    rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 11U), resp, sizeof(resp));
    assert((rlen == 8U) && (params.NvmSaveCount == 1U));

    /* 5b. 纯 RAM / 无软复位裁剪：清零 SYS_NVM 与 SYS_RESET 位后必须返回 0x02 且不触发回调 */
    {
        uint32_t orig_caps = slave.Sys.ChanCaps;
        slave.Sys.ChanCaps &= ~(PMSM_WB_CHAN_SYS_NVM | PMSM_WB_CHAN_SYS_RESET);

        req[0] = 1U; req[1] = 0x10U; req[2] = 0x01U; req[3] = 0x1EU;
        req[4] = 0x00U; req[5] = 0x02U; req[6] = 0x04U;
        req[7] = 0x00U; req[8] = 0x01U; req[9] = 0xA5U; req[10] = 0x5AU;
        rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 11U), resp, sizeof(resp));
        assert((rlen == 5U) && (resp[1] == 0x90U) && (resp[2] == PMSM_WB_EXC_ILLEGAL_ADDR));
        assert(params.NvmSaveCount == 1U);

        req[7] = 0x00U; req[8] = 0x02U; req[9] = 0xA5U; req[10] = 0x5AU;
        rlen = PMSM_WB_HandleModbusFrame(&slave, req, _AppendCrc(req, 11U), resp, sizeof(resp));
        assert((rlen == 5U) && (resp[1] == 0x90U) && (resp[2] == PMSM_WB_EXC_ILLEGAL_ADDR));
        assert(params.SoftResetCount == 0U);

        slave.Sys.ChanCaps = orig_caps;
    }

    /* 6. DATA / LOG `?PMSM:ID\n` 探针识别与应答构造 */
    {
        const char *probe = "noise?PMSM:ID\n";
        PMSM_WB_ProbeMatcher_t matcher = {0U};
        bool matched = false;
        size_t i;
        uint8_t data_id[PMSM_WB_DATA_ID_FRAME_BYTES];
        uint8_t jf[PMSM_WB_JUSTFLOAT_FRAME_BYTES];
        char log_id[96];

        for (i = 0U; probe[i] != '\0'; i++)
        {
            if (PMSM_WB_FeedIdProbeByte(&matcher, (uint8_t)probe[i]))
            {
                matched = true;
            }
        }
        assert(matched);

        assert(PMSM_WB_BuildDataIdFrame(&slave, data_id) == 32U);
        assert(PMSM_WB_BuildLogIdLine(&slave, log_id, sizeof(log_id)) > 0U);
        assert(PMSM_WB_BuildJustFloatFrame(0.25f, 0.24f, 0.10f, 0.09f, jf) == 20U);

        _PrintHex("DATA_ID_HEX", data_id, sizeof(data_id));
        printf("LOG_ID_LINE=%s", log_id);
        _PrintHex("JF_HEX", jf, sizeof(jf));
    }

    printf("MINIMAL_C_SLAVE_SELF_TEST_PASS\n");
    return 0;
}
