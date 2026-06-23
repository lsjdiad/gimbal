/**
 * @file    gimbal_debug.h
 * @brief   UART debug/test command parser for gimbal bring-up.
 */
#ifndef __GIMBAL_DEBUG_H
#define __GIMBAL_DEBUG_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

typedef enum
{
    G_TEST_MODE_NORMAL = 0,
    G_TEST_MODE_YAW = 1,
    G_TEST_MODE_PITCH = 2,
    G_TEST_MODE_BOTH = 3,
    G_TEST_MODE_STABILIZE = 4,
    G_TEST_MODE_STOP = 5
} GimbalTestMode_t;

typedef struct
{
    volatile GimbalTestMode_t mode;
    volatile uint32_t command_count;
    volatile uint32_t bad_command_count;
    volatile uint32_t mode_start_tick;
} GimbalDebug_t;

extern GimbalDebug_t gimbal_debug;

void GimbalDebug_Init(void);
void GimbalDebug_ParseByte(uint8_t byte);
GimbalTestMode_t GimbalDebug_GetMode(void);
void GimbalDebug_SetMode(GimbalTestMode_t mode);

#ifdef __cplusplus
}
#endif

#endif /* __GIMBAL_DEBUG_H */
