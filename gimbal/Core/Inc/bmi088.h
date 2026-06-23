/**
 * @file    bmi088.h
 * @brief   BMI088 SPI IMU driver for DM-MC02.
 */
#ifndef __BMI088_H
#define __BMI088_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef struct
{
    float gyro_rad_s[3];
    float accel_g[3];
    float temperature_c;
    float yaw_delta_deg;
    float pitch_delta_rad;
    uint8_t init_error;
    uint8_t online;
    uint32_t update_count;
    uint32_t last_update_tick;
} BMI088_State_t;

extern BMI088_State_t bmi088_state;

uint8_t BMI088_Init(void);
uint8_t BMI088_Update(float dt_s);
void BMI088_ResetIntegral(void);
uint8_t BMI088_IsOnline(void);

#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H */
