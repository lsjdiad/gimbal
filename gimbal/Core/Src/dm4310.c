/**
 * @file    dm4310.c
 * @brief   Damiao DM4310 MIT-mode CAN driver.
 */
#include "dm4310.h"
#include "gimbal_config.h"
#include <string.h>

DM4310_t dm4310 = {0};

static float clampf(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static uint16_t float_to_uint(float value, float min_value, float max_value, uint8_t bits)
{
    const float span = max_value - min_value;
    const uint32_t max_int = (1UL << bits) - 1UL;
    value = clampf(value, min_value, max_value);
    return (uint16_t)((value - min_value) * (float)max_int / span + 0.5f);
}

static float uint_to_float(uint16_t value, float min_value, float max_value, uint8_t bits)
{
    const float span = max_value - min_value;
    const uint32_t max_int = (1UL << bits) - 1UL;
    return ((float)value * span / (float)max_int) + min_value;
}

static HAL_StatusTypeDef dm4310_send(const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef txh;

    memset(&txh, 0, sizeof(txh));
    txh.Identifier = DM4310_CAN_ID;
    txh.IdType = FDCAN_STANDARD_ID;
    txh.TxFrameType = FDCAN_DATA_FRAME;
    txh.DataLength = FDCAN_DLC_BYTES_8;
    txh.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txh.BitRateSwitch = FDCAN_BRS_OFF;
    txh.FDFormat = FDCAN_CLASSIC_CAN;
    txh.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txh.MessageMarker = 0;

    return HAL_FDCAN_AddMessageToTxFifoQ(DM4310_CAN_HANDLE, &txh, (uint8_t *)data);
}

void DM4310_Init(void)
{
    FDCAN_FilterTypeDef sf;

    memset(&sf, 0, sizeof(sf));
    sf.IdType = FDCAN_STANDARD_ID;
    sf.FilterIndex = 0;
    sf.FilterType = FDCAN_FILTER_MASK;
    sf.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sf.FilterID1 = 0x000U;
    sf.FilterID2 = 0x000U; /* mask=0 accepts all standard frames on this bus */

    if (HAL_FDCAN_ConfigFilter(DM4310_CAN_HANDLE, &sf) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ConfigGlobalFilter(DM4310_CAN_HANDLE,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE,
                                     FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_Start(DM4310_CAN_HANDLE) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(DM4310_CAN_HANDLE,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                       0) != HAL_OK)
    {
        Error_Handler();
    }

    dm4310.can_id = DM4310_CAN_ID;
    dm4310.enabled = 0;
}

HAL_StatusTypeDef DM4310_Enable(void)
{
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    HAL_StatusTypeDef status = dm4310_send(data);
    if (status == HAL_OK) dm4310.enabled = 1;
    return status;
}

HAL_StatusTypeDef DM4310_Disable(void)
{
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    HAL_StatusTypeDef status = dm4310_send(data);
    if (status == HAL_OK) dm4310.enabled = 0;
    return status;
}

HAL_StatusTypeDef DM4310_SetZeroPosition(void)
{
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    return dm4310_send(data);
}

HAL_StatusTypeDef DM4310_MitControl(float position_rad,
                                    float velocity_rad_s,
                                    float kp,
                                    float kd,
                                    float torque_nm)
{
    uint8_t data[8];
    uint16_t p = float_to_uint(position_rad, DM4310_P_MIN, DM4310_P_MAX, 16);
    uint16_t v = float_to_uint(velocity_rad_s, DM4310_V_MIN, DM4310_V_MAX, 12);
    uint16_t kp_i = float_to_uint(kp, DM4310_KP_MIN, DM4310_KP_MAX, 12);
    uint16_t kd_i = float_to_uint(kd, DM4310_KD_MIN, DM4310_KD_MAX, 12);
    uint16_t t = float_to_uint(torque_nm, DM4310_T_MIN, DM4310_T_MAX, 12);

    data[0] = (uint8_t)(p >> 8);
    data[1] = (uint8_t)p;
    data[2] = (uint8_t)(v >> 4);
    data[3] = (uint8_t)(((v & 0x0FU) << 4) | (kp_i >> 8));
    data[4] = (uint8_t)kp_i;
    data[5] = (uint8_t)(kd_i >> 4);
    data[6] = (uint8_t)(((kd_i & 0x0FU) << 4) | (t >> 8));
    data[7] = (uint8_t)t;

    return dm4310_send(data);
}

void DM4310_Damping(void)
{
    (void)DM4310_MitControl(0.0f, 0.0f, 0.0f, 0.8f, 0.0f);
}

void DM4310_HandleRx(FDCAN_HandleTypeDef *hfdcan,
                     const FDCAN_RxHeaderTypeDef *rxh,
                     const uint8_t data[8])
{
    uint16_t p;
    uint16_t v;
    uint16_t t;

    if (hfdcan != DM4310_CAN_HANDLE) return;
    if (rxh->IdType != FDCAN_STANDARD_ID) return;
    if (rxh->Identifier != DM4310_MASTER_ID) return;

    dm4310.can_id = data[0] & 0x0FU;
    dm4310.err = (data[0] >> 4) & 0x0FU;
    if (dm4310.can_id != DM4310_CAN_ID) return;

    p = ((uint16_t)data[1] << 8) | data[2];
    v = ((uint16_t)data[3] << 4) | (data[4] >> 4);
    t = ((uint16_t)(data[4] & 0x0FU) << 8) | data[5];

    dm4310.position_rad = uint_to_float(p, DM4310_P_MIN, DM4310_P_MAX, 16);
    dm4310.velocity_rad_s = uint_to_float(v, DM4310_V_MIN, DM4310_V_MAX, 12);
    dm4310.torque_nm = uint_to_float(t, DM4310_T_MIN, DM4310_T_MAX, 12);
    dm4310.mos_temperature = data[6];
    dm4310.rotor_temperature = data[7];
    dm4310.rx_count++;
    dm4310.last_rx_tick = HAL_GetTick();
    dm4310.online = 1;
}

void DM4310_TimeoutCheck(void)
{
    if (HAL_GetTick() - dm4310.last_rx_tick > GIMBAL_MOTOR_TIMEOUT_MS)
    {
        dm4310.online = 0;
    }
}
