/**
 * @file    dm4310.h
 * @brief   Damiao DM4310 MIT-mode CAN driver.
 */
#ifndef __DM4310_H
#define __DM4310_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "fdcan.h"
#include <stdint.h>

typedef struct
{
    uint8_t  can_id;
    uint8_t  err;
    float    position_rad;
    float    velocity_rad_s;
    float    torque_nm;
    uint8_t  mos_temperature;
    uint8_t  rotor_temperature;
    uint32_t rx_count;
    uint32_t last_rx_tick;
    uint8_t  online;
    uint8_t  enabled;
} DM4310_t;

extern DM4310_t dm4310;

void DM4310_Init(void);
void DM4310_TimeoutCheck(void);
HAL_StatusTypeDef DM4310_Enable(void);
HAL_StatusTypeDef DM4310_Disable(void);
HAL_StatusTypeDef DM4310_SetZeroPosition(void);
HAL_StatusTypeDef DM4310_MitControl(float position_rad,
                                    float velocity_rad_s,
                                    float kp,
                                    float kd,
                                    float torque_nm);
void DM4310_Damping(void);
void DM4310_HandleRx(FDCAN_HandleTypeDef *hfdcan,
                     const FDCAN_RxHeaderTypeDef *rxh,
                     const uint8_t data[8]);

#ifdef __cplusplus
}
#endif

#endif /* __DM4310_H */
