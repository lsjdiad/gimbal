/**
 * @file    gm6020.h
 * @brief   DJI RoboMaster GM6020 brushless motor driver (CAN1 / FDCAN1)
 *
 * 协议要点（ID=1，新固件，电流控制）：
 *   反馈帧 ID  = 0x205         (= 0x204 + ID)
 *   电流命令 ID = 0x1FE        (新固件，控制 motor1~4 的电流，单位约 mA，范围 ±16384)
 *   电压命令 ID = 0x1FF        (老固件，控制 motor1~4 的电压，范围 ±30000)
 *
 * 反馈帧 8 字节（大端）：
 *   [0:1] 机械角度  uint16  0~8191    -> 0~360°
 *   [2:3] 转子转速  int16   RPM
 *   [4:5] 实际转矩电流 int16
 *   [6]   电机温度  uint8   °C
 *   [7]   保留
 */
#ifndef __GM6020_H
#define __GM6020_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "fdcan.h"
#include <stdint.h>

#define GM6020_ID            1U                      // 拨码设定的 ID
#define GM6020_RX_ID         (0x204U + GM6020_ID)    // = 0x205
#define GM6020_TX_ID_VOLT    0x1FFU                  // 老固件电压命令 (motors 1~4)
#define GM6020_TX_ID_CURR    0x1FEU                  // 新固件电流命令 (motors 1~4)
#define GM6020_OFFLINE_MS    100U                    // 超过 100ms 无反馈视为离线
#define GM6020_CURRENT_MAX   30000

typedef struct
{
    /* 原始反馈 */
    uint16_t raw_angle;        // 0 ~ 8191
    int16_t  raw_rpm;          // RPM
    int16_t  raw_current;      // 实际转矩电流 (单位与厂家固件相关)
    uint8_t  temperature;      // °C

    /* 工程量 */
    float    angle_deg;        // 0.0 ~ 360.0  机械角度
    float    rpm;              // 转速 RPM

    /* 多圈累计角度（手动旋转测试用） */
    float    total_angle_deg;  // 累计角度，可正可负
    int32_t  round_cnt;        // 圈数
    uint16_t last_raw_angle;   // 上一帧的 raw_angle，用于跨 0 检测
    uint8_t  first_frame;      // 第一帧标志

    /* 链路状态 */
    uint32_t rx_count;         // 累计收到的有效帧数
    uint32_t last_rx_tick;     // 最近一次收到帧的 HAL_GetTick()
    uint8_t  online;           // 1=最近 OFFLINE_MS 内有帧

    /* 最近一次下发的控制量 */
    int16_t  target_current;
} GM6020_t;

extern GM6020_t gm6020;

/**
 * @brief 初始化 FDCAN1 滤波器并启动接收（必须在 MX_FDCAN1_Init() 之后调用）
 */
void GM6020_Init(void);

/**
 * @brief 周期性调用（建议主循环 10ms 一次），更新 online 状态
 */
void GM6020_TimeoutCheck(void);

/**
 * @brief 发送 GM6020 新固件电流控制命令。
 * @param current 电流控制量，范围会限制到 +/- GM6020_CURRENT_MAX
 */
HAL_StatusTypeDef GM6020_SetCurrent(int16_t current);

/**
 * @brief 停止 GM6020 输出。
 */
void GM6020_Stop(void);

/**
 * @brief 从 FDCAN FIFO 回调中分发 GM6020 反馈帧。
 */
void GM6020_HandleRx(FDCAN_HandleTypeDef *hfdcan,
                     const FDCAN_RxHeaderTypeDef *rxh,
                     const uint8_t data[8]);

#ifdef __cplusplus
}
#endif

#endif /* __GM6020_H */
