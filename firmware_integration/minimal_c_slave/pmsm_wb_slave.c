/**
 * @file      pmsm_wb_slave.c
 * @brief     PMSM Workbench 零依赖纯 C99 第三方固件最小接入协议栈实现
 */

#include "pmsm_wb_slave.h"
#include <string.h>

/* ============================================================
 * 内部辅助函数
 * ============================================================ */
static uint16_t _ReadBE16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void _WriteBE16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)((v >> 8) & 0xFFU);
    p[1] = (uint8_t)(v & 0xFFU);
}

static void _WriteLE32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static bool _IsMotorStopped(const PMSM_WB_Slave_t *pSlave)
{
    return (pSlave->Telem.MainState != PMSM_WB_STATE_RUN) &&
           (pSlave->Telem.MainState != PMSM_WB_STATE_RAMPDN) &&
           (pSlave->Telem.MainState != PMSM_WB_STATE_CALIB);
}

static size_t _BuildException(uint8_t slave_id,
                              uint8_t func,
                              uint8_t exc_code,
                              uint8_t *pTxBuf,
                              size_t tx_cap)
{
    uint16_t crc;
    if (tx_cap < 5U)
    {
        return 0U;
    }
    pTxBuf[0] = slave_id;
    pTxBuf[1] = (uint8_t)(func | 0x80U);
    pTxBuf[2] = exc_code;
    crc = PMSM_WB_CRC16(pTxBuf, 3U);
    pTxBuf[3] = (uint8_t)(crc & 0xFFU);
    pTxBuf[4] = (uint8_t)((crc >> 8) & 0xFFU);
    return 5U;
}

static uint8_t _ReadReg32(const PMSM_WB_Slave_t *pSlave, uint16_t addr, uint32_t *pVal)
{
    if ((addr & 1U) != 0U)
    {
        return PMSM_WB_EXC_ILLEGAL_ADDR;
    }

    /* 1. 高位系统自描述区 0xFE00..0xFE24 (RO) */
    if (addr >= 0xFE00U && addr <= 0xFE24U)
    {
        switch (addr)
        {
            case 0xFE00U: *pVal = PMSM_WB_MAGIC_PMS3;   return PMSM_WB_EXC_OK;
            case 0xFE02U: *pVal = PMSM_WB_PROTO_VER_V1; return PMSM_WB_EXC_OK;
            case 0xFE04U: *pVal = pSlave->Sys.BoardTag; return PMSM_WB_EXC_OK;
            case 0xFE06U: *pVal = pSlave->Sys.FwVer;    return PMSM_WB_EXC_OK;
            case 0xFE08U: *pVal = pSlave->Sys.Uid32;    return PMSM_WB_EXC_OK;
            case 0xFE0AU: *pVal = pSlave->Sys.ChanCaps; return PMSM_WB_EXC_OK;
            case 0xFE0CU: *pVal = pSlave->Sys.MotorCaps;return PMSM_WB_EXC_OK;
            case 0xFE0EU: *pVal = pSlave->Sys.SensorType;return PMSM_WB_EXC_OK;
            case 0xFE10U: *pVal = pSlave->Sys.SensorMask;return PMSM_WB_EXC_OK;
            case 0xFE12U: *pVal = pSlave->Sys.FocFreqHz;return PMSM_WB_EXC_OK;
            case 0xFE14U: *pVal = pSlave->Sys.PolePairs;return PMSM_WB_EXC_OK;
            case 0xFE16U: *pVal = pSlave->Sys.SpdBaseRpm;return PMSM_WB_EXC_OK;
            case 0xFE18U: *pVal = (uint32_t)pSlave->Sys.SpdMin_q16; return PMSM_WB_EXC_OK;
            case 0xFE1AU: *pVal = (uint32_t)pSlave->Sys.SpdMax_q16; return PMSM_WB_EXC_OK;
            case 0xFE1CU: *pVal = pSlave->Sys.RegTypes; return PMSM_WB_EXC_OK;
            case 0xFE1EU: *pVal = pSlave->OdEpoch;      return PMSM_WB_EXC_OK;
            case 0xFE20U: *pVal = pSlave->NvmState;     return PMSM_WB_EXC_OK;
            case 0xFE22U: *pVal = pSlave->Sys.OdSchemaHash; return PMSM_WB_EXC_OK;
            case 0xFE24U: *pVal = pSlave->Sys.CoreVer;  return PMSM_WB_EXC_OK;
            default:      return PMSM_WB_EXC_ILLEGAL_ADDR;
        }
    }

    /* 2. 固定核心域 0: 0x0000..0x0018 (RO) */
    if (addr <= PMSM_WB_REG_POS_FBK)
    {
        switch (addr)
        {
            case PMSM_WB_REG_FAULT_CODE:   *pVal = pSlave->Telem.FaultCode;            return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_MAIN_STATE:   *pVal = pSlave->Telem.MainState;            return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_SPD_FBK:      *pVal = (uint32_t)pSlave->Telem.SpdFbk_q16; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_IQ_FBK:       *pVal = (uint32_t)pSlave->Telem.IqFbk_q16;  return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_ID_FBK:       *pVal = (uint32_t)pSlave->Telem.IdFbk_q16;  return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_VBUS_FBK:     *pVal = (uint32_t)pSlave->Telem.VbusFbk_q16;return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_ELEC_ANGLE:   *pVal = pSlave->Telem.ElecAngle;            return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_MECH_ANGLE:   *pVal = pSlave->Telem.MechAngle;            return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_QUIESCENT:    *pVal = pSlave->Telem.Quiescent;            return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_CAPS:         *pVal = pSlave->Sys.MotorCaps;              return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_STATUS_FLAGS: *pVal = pSlave->Telem.StatusFlags;          return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_TEMP_DC:      *pVal = (uint32_t)pSlave->Telem.Temp_dc;    return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_POS_FBK:      *pVal = (uint32_t)pSlave->Telem.PosFbk_ticks;return PMSM_WB_EXC_OK;
            default:                       return PMSM_WB_EXC_ILLEGAL_ADDR;
        }
    }

    /* 3. 固定核心域 1: 0x0100..0x011E */
    if (addr >= 0x0100U && addr <= 0x011EU)
    {
        switch (addr)
        {
            case PMSM_WB_REG_RUN_CMD:     *pVal = pSlave->Ctrl.RunCmd;                 return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_CTRL_MODE:   *pVal = pSlave->Ctrl.CtrlMode;               return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_TELEM_GROUP: *pVal = pSlave->Ctrl.TelemGroup;             return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_SPD_TARGET:  *pVal = (uint32_t)pSlave->Ctrl.SpdTarget_q16;return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_POS_TARGET:  *pVal = (uint32_t)pSlave->Ctrl.PosTarget_ticks;return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_ID_SHADOW:   *pVal = (uint32_t)pSlave->Ctrl.IdShadow_q16; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_IQ_SHADOW:   *pVal = (uint32_t)pSlave->Ctrl.IqShadow_q16; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_UD_SHADOW:   *pVal = (uint32_t)pSlave->Ctrl.UdShadow_q16; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_UQ_SHADOW:   *pVal = (uint32_t)pSlave->Ctrl.UqShadow_q16; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_OPEN_STEP:     *pVal = (uint32_t)pSlave->Ctrl.OpenStep_q16;   return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_STOP_MODE:   *pVal = pSlave->Ctrl.StopMode;               return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_TELEM_DIV:   *pVal = pSlave->Ctrl.TelemDiv;               return PMSM_WB_EXC_OK;
            default:                      return PMSM_WB_EXC_ILLEGAL_ADDR; /* WO 或未映射 */
        }
    }

    /* 4. 开放业务区 -> 委托给用户回调 */
    if (pSlave->Ops.ReadUserReg != NULL)
    {
        return pSlave->Ops.ReadUserReg(pSlave->pUserCtx, addr, pVal);
    }
    return PMSM_WB_EXC_ILLEGAL_ADDR;
}

static uint8_t _WriteReg32(PMSM_WB_Slave_t *pSlave, uint16_t addr, uint32_t val)
{
    uint8_t exc;

    if ((addr & 1U) != 0U)
    {
        return PMSM_WB_EXC_ILLEGAL_ADDR;
    }

    /* 固定只读区拒绝写入 */
    if ((addr <= PMSM_WB_REG_POS_FBK) || (addr >= 0xFE00U))
    {
        return PMSM_WB_EXC_ILLEGAL_ADDR;
    }

    /* 固定核心域 1: 0x0100..0x011E */
    if (addr >= 0x0100U && addr <= 0x011EU)
    {
        switch (addr)
        {
            case PMSM_WB_REG_RUN_CMD:
                if (val > 1U)
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                if ((val == 1U) && (pSlave->Telem.MainState == PMSM_WB_STATE_FAULT))
                {
                    return PMSM_WB_EXC_BUSY_OR_STATE;
                }
                pSlave->Ctrl.RunCmd = val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_FAULT_CLR:
                if (val != 1U)
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                if (pSlave->Telem.MainState != PMSM_WB_STATE_FAULT)
                {
                    return PMSM_WB_EXC_BUSY_OR_STATE;
                }
                if (pSlave->Ops.OnFaultClear != NULL)
                {
                    return pSlave->Ops.OnFaultClear(pSlave->pUserCtx);
                }
                pSlave->Telem.FaultCode = 0U;
                pSlave->Telem.MainState = PMSM_WB_STATE_READY;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_CTRL_MODE:
                if (val > PMSM_WB_MODE_POSITION)
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                if (!_IsMotorStopped(pSlave))
                {
                    return PMSM_WB_EXC_BUSY_OR_STATE;
                }
                pSlave->Ctrl.CtrlMode = val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_TELEM_GROUP:
                if (!((val <= 5U) || (val >= 8U && val <= 15U) || (val >= 16U && val <= 19U) || (val >= 32U && val <= 63U)))
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                pSlave->Ctrl.TelemGroup = val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_SPD_TARGET:
            {
                int32_t s = (int32_t)val;
                int32_t mag = (s < 0) ? -s : s;
                if ((mag > pSlave->Sys.SpdMax_q16) || (mag < pSlave->Sys.SpdMin_q16))
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                pSlave->Ctrl.SpdTarget_q16 = s;
                return PMSM_WB_EXC_OK;
            }

            case PMSM_WB_REG_POS_TARGET:
                pSlave->Ctrl.PosTarget_ticks = (int32_t)val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_ID_SHADOW: pSlave->Ctrl.IdShadow_q16 = (int32_t)val; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_IQ_SHADOW: pSlave->Ctrl.IqShadow_q16 = (int32_t)val; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_UD_SHADOW: pSlave->Ctrl.UdShadow_q16 = (int32_t)val; return PMSM_WB_EXC_OK;
            case PMSM_WB_REG_UQ_SHADOW: pSlave->Ctrl.UqShadow_q16 = (int32_t)val; return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_SYNC_TOKEN:
                if (val > 1U)
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                if ((val == 1U) && (pSlave->Ops.OnSyncCommit != NULL))
                {
                    return pSlave->Ops.OnSyncCommit(pSlave->pUserCtx);
                }
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_OPEN_STEP:
                pSlave->Ctrl.OpenStep_q16 = (int32_t)val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_STOP_MODE:
                if (val > 1U)
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                pSlave->Ctrl.StopMode = val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_TELEM_DIV:
                if ((val < 1U) || (val > 20U))
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                pSlave->Ctrl.TelemDiv = val;
                return PMSM_WB_EXC_OK;

            case PMSM_WB_REG_SYS_CMD:
                if ((val != PMSM_WB_SYSCMD_NVM_SAVE) && (val != PMSM_WB_SYSCMD_SOFT_RESET))
                {
                    return PMSM_WB_EXC_ILLEGAL_VAL;
                }
                if (pSlave->Sys.ChanCaps != 0U)
                {
                    uint32_t need_bit = (val == PMSM_WB_SYSCMD_NVM_SAVE)
                                            ? PMSM_WB_CHAN_SYS_NVM
                                            : PMSM_WB_CHAN_SYS_RESET;
                    if ((pSlave->Sys.ChanCaps & need_bit) == 0U)
                    {
                        return PMSM_WB_EXC_ILLEGAL_ADDR;
                    }
                }
                if (!_IsMotorStopped(pSlave))
                {
                    return PMSM_WB_EXC_BUSY_OR_STATE;
                }
                if (pSlave->Ops.OnSysCmd != NULL)
                {
                    return pSlave->Ops.OnSysCmd(pSlave->pUserCtx, val);
                }
                return PMSM_WB_EXC_ILLEGAL_ADDR;

            default:
                return PMSM_WB_EXC_ILLEGAL_ADDR;
        }
    }

    /* 开放业务区 -> 委托用户回调并自动维护 OD_EPOCH */
    if (pSlave->Ops.WriteUserReg != NULL)
    {
        exc = pSlave->Ops.WriteUserReg(pSlave->pUserCtx, addr, val);
        if (exc == PMSM_WB_EXC_OK)
        {
            pSlave->OdEpoch++;
        }
        return exc;
    }
    return PMSM_WB_EXC_ILLEGAL_ADDR;
}

static size_t _AppendUintDec(char *pDst, size_t cap, size_t pos, uint32_t v)
{
    char tmp[12];
    size_t n = 0U;
    if (v == 0U)
    {
        tmp[n++] = '0';
    }
    else
    {
        while (v > 0U && n < sizeof(tmp))
        {
            tmp[n++] = (char)('0' + (v % 10U));
            v /= 10U;
        }
    }
    while (n > 0U && pos + 1U < cap)
    {
        pDst[pos++] = tmp[--n];
    }
    return pos;
}

static size_t _AppendStr(char *pDst, size_t cap, size_t pos, const char *pStr)
{
    while (*pStr != '\0' && pos + 1U < cap)
    {
        pDst[pos++] = *pStr++;
    }
    return pos;
}

/* ============================================================
 * 公开 API 实现
 * ============================================================ */
void PMSM_WB_Init(PMSM_WB_Slave_t *pSlave,
                  const PMSM_WB_SysInfo_t *pSys,
                  const PMSM_WB_Ops_t *pOps,
                  void *pUserCtx)
{
    if (pSlave == NULL)
    {
        return;
    }
    memset(pSlave, 0, sizeof(*pSlave));
    if (pSys != NULL)
    {
        pSlave->Sys = *pSys;
    }
    if (pSlave->Sys.SlaveId == 0U)
    {
        pSlave->Sys.SlaveId = 1U;
    }
    pSlave->Sys.ChanCaps |= PMSM_WB_CHAN_CMD_MODBUS;
    if (pOps != NULL)
    {
        pSlave->Ops = *pOps;
    }
    pSlave->pUserCtx        = pUserCtx;
    pSlave->OdEpoch         = 1U;
    pSlave->Telem.MainState = PMSM_WB_STATE_READY;
    pSlave->Telem.Quiescent = 1U;
    pSlave->Ctrl.CtrlMode   = PMSM_WB_MODE_VELOCITY;
    pSlave->Ctrl.TelemDiv   = 1U;
}

uint16_t PMSM_WB_CRC16(const uint8_t *pData, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t i;
    uint8_t bit;
    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)pData[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1U) != 0U)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            }
            else
            {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

size_t PMSM_WB_HandleModbusFrame(PMSM_WB_Slave_t *pSlave,
                                 const uint8_t *pRxBuf,
                                 size_t rx_len,
                                 uint8_t *pTxBuf,
                                 size_t tx_cap)
{
    uint8_t slave_id;
    uint8_t func;
    bool is_broadcast;
    uint16_t rx_crc;
    uint16_t calc_crc;

    if ((pSlave == NULL) || (pRxBuf == NULL) || (pTxBuf == NULL) || (rx_len < 4U))
    {
        return 0U;
    }

    slave_id = pRxBuf[0];
    is_broadcast = (slave_id == 0U);
    if (!is_broadcast && (slave_id != pSlave->Sys.SlaveId))
    {
        return 0U;
    }

    rx_crc = (uint16_t)pRxBuf[rx_len - 2U] | ((uint16_t)pRxBuf[rx_len - 1U] << 8);
    calc_crc = PMSM_WB_CRC16(pRxBuf, rx_len - 2U);
    if (rx_crc != calc_crc)
    {
        return 0U;
    }

    func = pRxBuf[1];

    /* 协议安全锁 0xFF00 穿透 (仅 FC=0x06) */
    if ((func == 0x06U) && (rx_len == 8U) && (_ReadBE16(&pRxBuf[2]) == PMSM_WB_REG_LOCK_CTRL))
    {
        uint16_t lock_val = _ReadBE16(&pRxBuf[4]);
        if (lock_val > 2U)
        {
            return is_broadcast ? 0U : _BuildException(slave_id, func, PMSM_WB_EXC_ILLEGAL_VAL, pTxBuf, tx_cap);
        }
        pSlave->LockState = lock_val;
        if (is_broadcast || tx_cap < 8U)
        {
            return 0U;
        }
        memcpy(pTxBuf, pRxBuf, 8U);
        return 8U;
    }

    if (pSlave->LockState == 2U)
    {
        return is_broadcast ? 0U : _BuildException(slave_id, func, PMSM_WB_EXC_SLAVE_FAIL, pTxBuf, tx_cap);
    }

    /* FC=0x03: Read Holding Registers */
    if (func == 0x03U)
    {
        uint16_t start_addr;
        uint16_t count;
        uint16_t i;
        size_t resp_len;

        if (is_broadcast || (rx_len != 8U))
        {
            return 0U;
        }
        start_addr = _ReadBE16(&pRxBuf[2]);
        count = _ReadBE16(&pRxBuf[4]);
        if ((count == 0U) || (count > 125U) || ((start_addr & 1U) != 0U) || ((count & 1U) != 0U))
        {
            return _BuildException(slave_id, func, PMSM_WB_EXC_ILLEGAL_ADDR, pTxBuf, tx_cap);
        }

        resp_len = 3U + (size_t)count * 2U + 2U;
        if (tx_cap < resp_len)
        {
            return _BuildException(slave_id, func, PMSM_WB_EXC_SLAVE_FAIL, pTxBuf, tx_cap);
        }

        pTxBuf[0] = slave_id;
        pTxBuf[1] = 0x03U;
        pTxBuf[2] = (uint8_t)(count * 2U);

        for (i = 0U; i < count; i = (uint16_t)(i + 2U))
        {
            uint32_t v32 = 0U;
            uint8_t exc = _ReadReg32(pSlave, (uint16_t)(start_addr + i), &v32);
            if (exc != PMSM_WB_EXC_OK)
            {
                return _BuildException(slave_id, func, exc, pTxBuf, tx_cap);
            }
            /* 小端字序：低 16 位在前，高 16 位在后；每个 16 位字在 Modbus 线上为大端 */
            _WriteBE16(&pTxBuf[3U + (size_t)i * 2U],      (uint16_t)(v32 & 0xFFFFU));
            _WriteBE16(&pTxBuf[3U + (size_t)i * 2U + 2U], (uint16_t)((v32 >> 16) & 0xFFFFU));
        }

        calc_crc = PMSM_WB_CRC16(pTxBuf, 3U + (size_t)count * 2U);
        pTxBuf[3U + (size_t)count * 2U]      = (uint8_t)(calc_crc & 0xFFU);
        pTxBuf[3U + (size_t)count * 2U + 1U] = (uint8_t)((calc_crc >> 8) & 0xFFU);
        return resp_len;
    }

    /* 写类功能码检查 LOCKED (1) */
    if (pSlave->LockState == 1U)
    {
        return is_broadcast ? 0U : _BuildException(slave_id, func, PMSM_WB_EXC_SLAVE_FAIL, pTxBuf, tx_cap);
    }

    /* FC=0x06: Write Single Register (偶数地址替换低 16 位) */
    if (func == 0x06U)
    {
        uint16_t addr;
        uint16_t low16;
        uint32_t cur_val = 0U;
        uint32_t new_val;
        uint8_t exc;

        if (rx_len != 8U)
        {
            return 0U;
        }
        addr = _ReadBE16(&pRxBuf[2]);
        low16 = _ReadBE16(&pRxBuf[4]);
        if ((addr & 1U) != 0U)
        {
            return is_broadcast ? 0U : _BuildException(slave_id, func, PMSM_WB_EXC_ILLEGAL_ADDR, pTxBuf, tx_cap);
        }
        if (_ReadReg32(pSlave, addr, &cur_val) != PMSM_WB_EXC_OK)
        {
            cur_val = 0U; /* WO 寄存器高 16 位默认补 0 */
        }
        new_val = (cur_val & 0xFFFF0000UL) | (uint32_t)low16;
        exc = _WriteReg32(pSlave, addr, new_val);
        if (exc != PMSM_WB_EXC_OK)
        {
            return is_broadcast ? 0U : _BuildException(slave_id, func, exc, pTxBuf, tx_cap);
        }
        if (is_broadcast || tx_cap < 8U)
        {
            return 0U;
        }
        memcpy(pTxBuf, pRxBuf, 8U);
        return 8U;
    }

    /* FC=0x10: Write Multiple Registers (32 位偶数对齐批量写) */
    if (func == 0x10U)
    {
        uint16_t start_addr;
        uint16_t count;
        uint8_t byte_cnt;
        uint16_t i;

        if (rx_len < 9U)
        {
            return 0U;
        }
        start_addr = _ReadBE16(&pRxBuf[2]);
        count = _ReadBE16(&pRxBuf[4]);
        byte_cnt = pRxBuf[6];
        if ((count == 0U) || ((start_addr & 1U) != 0U) || ((count & 1U) != 0U) ||
            (byte_cnt != (uint8_t)(count * 2U)) || (rx_len != (size_t)9U + byte_cnt))
        {
            return is_broadcast ? 0U : _BuildException(slave_id, func, PMSM_WB_EXC_ILLEGAL_ADDR, pTxBuf, tx_cap);
        }

        for (i = 0U; i < count; i = (uint16_t)(i + 2U))
        {
            uint16_t lo16 = _ReadBE16(&pRxBuf[7U + (size_t)i * 2U]);
            uint16_t hi16 = _ReadBE16(&pRxBuf[7U + (size_t)i * 2U + 2U]);
            uint32_t v32  = ((uint32_t)hi16 << 16) | (uint32_t)lo16;
            uint8_t exc   = _WriteReg32(pSlave, (uint16_t)(start_addr + i), v32);
            if (exc != PMSM_WB_EXC_OK)
            {
                return is_broadcast ? 0U : _BuildException(slave_id, func, exc, pTxBuf, tx_cap);
            }
        }

        if (is_broadcast || tx_cap < 8U)
        {
            return 0U;
        }
        pTxBuf[0] = slave_id;
        pTxBuf[1] = 0x10U;
        _WriteBE16(&pTxBuf[2], start_addr);
        _WriteBE16(&pTxBuf[4], count);
        calc_crc = PMSM_WB_CRC16(pTxBuf, 6U);
        pTxBuf[6] = (uint8_t)(calc_crc & 0xFFU);
        pTxBuf[7] = (uint8_t)((calc_crc >> 8) & 0xFFU);
        return 8U;
    }

    return is_broadcast ? 0U : _BuildException(slave_id, func, PMSM_WB_EXC_ILLEGAL_FUNC, pTxBuf, tx_cap);
}

bool PMSM_WB_FeedIdProbeByte(PMSM_WB_ProbeMatcher_t *pMatcher, uint8_t byte)
{
    static const char s_Prefix[8] = "?PMSM:ID";
    if (pMatcher == NULL)
    {
        return false;
    }
    if (pMatcher->MatchLen == 8U)
    {
        pMatcher->MatchLen = 0U;
        if ((byte == (uint8_t)'\n') || (byte == (uint8_t)'\r'))
        {
            return true;
        }
    }
    if (byte == (uint8_t)s_Prefix[pMatcher->MatchLen])
    {
        pMatcher->MatchLen++;
    }
    else
    {
        pMatcher->MatchLen = (byte == (uint8_t)'?') ? 1U : 0U;
    }
    return false;
}

size_t PMSM_WB_BuildDataIdFrame(const PMSM_WB_Slave_t *pSlave,
                                uint8_t out_frame[PMSM_WB_DATA_ID_FRAME_BYTES])
{
    uint16_t crc;
    if ((pSlave == NULL) || (out_frame == NULL))
    {
        return 0U;
    }
    out_frame[0] = 0xAAU;
    out_frame[1] = 0x55U;
    out_frame[2] = 0x00U; /* seq L */
    out_frame[3] = 0x00U; /* seq H */
    out_frame[4] = 0xFEU; /* schema_id = CHAN_ID */
    out_frame[5] = 0x02U; /* role = DATA */
    _WriteLE32(&out_frame[6],  PMSM_WB_MAGIC_PMS3);
    _WriteLE32(&out_frame[10], PMSM_WB_PROTO_VER_V1);
    _WriteLE32(&out_frame[14], pSlave->Sys.BoardTag);
    _WriteLE32(&out_frame[18], pSlave->Sys.FwVer);
    _WriteLE32(&out_frame[22], pSlave->Sys.Uid32);
    _WriteLE32(&out_frame[26], pSlave->Sys.ChanCaps);
    crc = PMSM_WB_CRC16(out_frame, 30U);
    out_frame[30] = (uint8_t)(crc & 0xFFU);
    out_frame[31] = (uint8_t)((crc >> 8) & 0xFFU);
    return PMSM_WB_DATA_ID_FRAME_BYTES;
}

size_t PMSM_WB_BuildLogIdLine(const PMSM_WB_Slave_t *pSlave,
                              char *pOutBuf,
                              size_t out_cap)
{
    static const char s_Hex[16] = "0123456789ABCDEF";
    size_t pos = 0U;
    uint32_t tag;
    uint32_t ver;
    uint32_t uid;
    int shift;

    if ((pSlave == NULL) || (pOutBuf == NULL) || (out_cap < 64U))
    {
        return 0U;
    }

    tag = pSlave->Sys.BoardTag;
    ver = pSlave->Sys.FwVer;
    uid = pSlave->Sys.Uid32;

    pos = _AppendStr(pOutBuf, out_cap, pos, "[I][ID] PMSM3 CH=LOG TAG=");
    for (shift = 24; shift >= 0; shift -= 8)
    {
        uint8_t ch = (uint8_t)((tag >> (unsigned)shift) & 0xFFU);
        if (pos + 1U < out_cap)
        {
            pOutBuf[pos++] = (ch >= 0x20U && ch <= 0x7EU) ? (char)ch : '?';
        }
    }
    pos = _AppendStr(pOutBuf, out_cap, pos, " VER=");
    pos = _AppendUintDec(pOutBuf, out_cap, pos, (ver >> 16) & 0xFFU);
    pos = _AppendStr(pOutBuf, out_cap, pos, ".");
    pos = _AppendUintDec(pOutBuf, out_cap, pos, (ver >> 8) & 0xFFU);
    pos = _AppendStr(pOutBuf, out_cap, pos, ".");
    pos = _AppendUintDec(pOutBuf, out_cap, pos, ver & 0xFFU);
    pos = _AppendStr(pOutBuf, out_cap, pos, " UID=");
    for (shift = 28; shift >= 0; shift -= 4)
    {
        if (pos + 1U < out_cap)
        {
            pOutBuf[pos++] = s_Hex[(uid >> (unsigned)shift) & 0x0FU];
        }
    }
    pos = _AppendStr(pOutBuf, out_cap, pos, "\r\n");
    pOutBuf[pos] = '\0';
    return pos;
}

size_t PMSM_WB_BuildJustFloatFrame(float ch0,
                                   float ch1,
                                   float ch2,
                                   float ch3,
                                   uint8_t out_frame[PMSM_WB_JUSTFLOAT_FRAME_BYTES])
{
    float vals[4];
    if (out_frame == NULL)
    {
        return 0U;
    }
    vals[0] = ch0;
    vals[1] = ch1;
    vals[2] = ch2;
    vals[3] = ch3;
    memcpy(out_frame, vals, 16U);
    out_frame[16] = 0x00U;
    out_frame[17] = 0x00U;
    out_frame[18] = 0x80U;
    out_frame[19] = 0x7FU;
    return PMSM_WB_JUSTFLOAT_FRAME_BYTES;
}
