/**
 * @file    gimbal_control.h
 * @brief   Two-axis vision gimbal control.
 */
#ifndef __GIMBAL_CONTROL_H
#define __GIMBAL_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef enum
{
    GIMBAL_MODE_SAFE = 0,
    GIMBAL_MODE_TRACK,
    GIMBAL_MODE_TEST_YAW,
    GIMBAL_MODE_TEST_PITCH,
    GIMBAL_MODE_TEST_BOTH,
    GIMBAL_MODE_STABILIZE
} GimbalMode_t;

typedef struct
{
    GimbalMode_t mode;
    float yaw_target_deg;
    float pitch_target_rad;
    float yaw_current_cmd;
    uint32_t last_vision_count;
    uint32_t safe_count;
    uint32_t track_count;
} GimbalStatus_t;

extern GimbalStatus_t gimbal_status;

void Gimbal_Init(void);
void Gimbal_Update(void);
void Gimbal_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_CONTROL_H */
