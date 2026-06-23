/**
 * @file    gm6020.c
 * @brief   DJI GM6020 driver, FDCAN1 feedback + current command.
 */
#include "gm6020.h"
#include "dm4310.h"
#include <string.h>

GM6020_t gm6020 = {0};

void GM6020_Init(void)
{
    /* === 1. 配置接收滤波：精确匹配 0x205 -> RX FIFO0 === */
    FDCAN_FilterTypeDef sf;
    sf.IdType       = FDCAN_STANDARD_ID;
    sf.FilterIndex  = 0;
    sf.FilterType   = FDCAN_FILTER_MASK;
    sf.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sf.FilterID1    = GM6020_RX_ID;     // 期望 ID
    sf.FilterID2    = 0x7FFU;           // 全 1 掩码 = 精确匹配
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sf) != HAL_OK)
    {
        Error_Handler();
    }

    /* === 2. 不在滤波器内的全部丢弃，远程帧丢弃 === */
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                     FDCAN_REJECT,
                                     FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE,
                                     FDCAN_FILTER_REMOTE) != HAL_OK)
    {
        Error_Handler();
    }

    /* === 3. 启动并打开 FIFO0 新帧中断 === */
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        Error_Handler();
    }
    if (HAL_FDCAN_ActivateNotification(&hfdcan1,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                       0) != HAL_OK)
    {
        Error_Handler();
    }

    gm6020.first_frame = 1;
    gm6020.target_current = 0;
}

/**
 * 多圈累计角度：监测 0 / 8191 边界跨越
 * 例如：8000 -> 100 视为正向跨过 0，圈数+1
 */
static void update_total_angle(void)
{
    if (gm6020.first_frame)
    {
        gm6020.last_raw_angle = gm6020.raw_angle;
        gm6020.first_frame = 0;
        return;
    }

    int32_t delta = (int32_t)gm6020.raw_angle - (int32_t)gm6020.last_raw_angle;
    if (delta > 4096)        delta -= 8192;   // 反向跨 0
    else if (delta < -4096)  delta += 8192;   // 正向跨 0

    gm6020.total_angle_deg += delta * (360.0f / 8192.0f);
    gm6020.last_raw_angle  = gm6020.raw_angle;
}

/* ============================================================
 *  HAL FDCAN RX 回调（弱定义，重写在这里）
 *  所有 FDCAN 实例的 FIFO0 都进这个回调，用 hfdcan 区分
 * ============================================================ */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U) return;

    FDCAN_RxHeaderTypeDef rxh;
    uint8_t data[8];

    /* 把 FIFO0 里所有未读帧都取空，避免溢出 */
    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rxh, data) != HAL_OK)
            break;

        GM6020_HandleRx(hfdcan, &rxh, data);
        DM4310_HandleRx(hfdcan, &rxh, data);
    }
}

void GM6020_TimeoutCheck(void)
{
    if (HAL_GetTick() - gm6020.last_rx_tick > GM6020_OFFLINE_MS)
        gm6020.online = 0;
}

HAL_StatusTypeDef GM6020_SetCurrent(int16_t current)
{
    FDCAN_TxHeaderTypeDef txh;
    uint8_t data[8] = {0};

    if (current > GM6020_CURRENT_MAX) current = GM6020_CURRENT_MAX;
    if (current < -GM6020_CURRENT_MAX) current = -GM6020_CURRENT_MAX;

    data[0] = (uint8_t)((uint16_t)current >> 8);
    data[1] = (uint8_t)((uint16_t)current);

    memset(&txh, 0, sizeof(txh));
    txh.Identifier = GM6020_TX_ID_VOLT;
    txh.IdType = FDCAN_STANDARD_ID;
    txh.TxFrameType = FDCAN_DATA_FRAME;
    txh.DataLength = FDCAN_DLC_BYTES_8;
    txh.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    txh.BitRateSwitch = FDCAN_BRS_OFF;
    txh.FDFormat = FDCAN_CLASSIC_CAN;
    txh.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    txh.MessageMarker = 0;

    gm6020.target_current = current;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &txh, data);
}

void GM6020_Stop(void)
{
    (void)GM6020_SetCurrent(0);
}

void GM6020_HandleRx(FDCAN_HandleTypeDef *hfdcan,
                     const FDCAN_RxHeaderTypeDef *rxh,
                     const uint8_t data[8])
{
    if (hfdcan != &hfdcan1) return;
    if (rxh->IdType != FDCAN_STANDARD_ID) return;
    if (rxh->Identifier != GM6020_RX_ID) return;

    gm6020.raw_angle   = ((uint16_t)data[0] << 8) | data[1];
    gm6020.raw_rpm     = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    gm6020.raw_current = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
    gm6020.temperature = data[6];

    gm6020.angle_deg = (float)gm6020.raw_angle * (360.0f / 8192.0f);
    gm6020.rpm       = (float)gm6020.raw_rpm;

    update_total_angle();

    gm6020.rx_count++;
    gm6020.last_rx_tick = HAL_GetTick();
    gm6020.online       = 1;
}
