#ifndef __GIMBAL_CONFIG_H
#define __GIMBAL_CONFIG_H

#include "fdcan.h"

/* Axis wiring defaults:
 *   yaw   -> DJI GM6020 on FDCAN1, motor ID 1
 *   pitch -> Damiao DM4310 on FDCAN2, motor CAN ID 1
 */
#define GIMBAL_YAW_SIGN              (1.0f)
#define GIMBAL_PITCH_SIGN            (1.0f)

#define GIMBAL_CONTROL_PERIOD_MS     5U
#define GIMBAL_JETSON_TIMEOUT_MS     200U
#define GIMBAL_MOTOR_TIMEOUT_MS      100U

/* Jetson sends camera-space angular error in degrees.
 * A positive sign convention can be flipped with GIMBAL_*_SIGN above.
 */
#define GIMBAL_YAW_ERROR_LIMIT_DEG   20.0f
#define GIMBAL_PITCH_ERROR_LIMIT_DEG 20.0f

/* GM6020 yaw current-loop outer PID. Unit: current command per degree. */
#define GIMBAL_YAW_KP                200.0f
#define GIMBAL_YAW_KI                0.0f
#define GIMBAL_YAW_KD                15.0f
#define GIMBAL_YAW_CURRENT_LIMIT     30000.0f
#define GIMBAL_YAW_I_LIMIT           1000.0f

/* DM4310 pitch MIT-mode hold gains. */
#define GIMBAL_PITCH_KP              18.0f
#define GIMBAL_PITCH_KD              0.8f
#define GIMBAL_PITCH_TARGET_MIN_RAD  (-0.75f)
#define GIMBAL_PITCH_TARGET_MAX_RAD  (0.75f)
#define GIMBAL_PITCH_CORR_LIMIT_RAD  (0.35f)

/* IMU axis mapping for self-stabilize mode. Adjust after checking board mounting.
 * Axis index: 0=x, 1=y, 2=z. Gyro units are rad/s.
 */
#define GIMBAL_IMU_YAW_AXIS           2U
#define GIMBAL_IMU_PITCH_AXIS         1U
#define GIMBAL_IMU_YAW_SIGN           (1.0f)
#define GIMBAL_IMU_PITCH_SIGN         (1.0f)

/* Damiao DM4310 defaults. Master ID is the feedback CAN ID set in Damiao tool.
 * DM-J4310-2EC V1.2 manual says Master ID defaults to 0.
 */
#define DM4310_CAN_ID                0x01U
#define DM4310_MASTER_ID             0xF1U
#define DM4310_CAN_HANDLE            (&hfdcan2)

/* Startup test mode (no Jetson / no UART needed).
 * 0 = NORMAL (requires Jetson), 1 = YAW only, 2 = PITCH only,
 * 3 = BOTH motors, 4 = STABILIZE (IMU self-stabilize).
 * Set to 3 for two-motor sine-wave bring-up test.
 */
#define GIMBAL_STARTUP_TEST_MODE      0U

/* DM-J4310-2EC MIT-mode mapping ranges. Adjust to match Damiao assistant. */
#define DM4310_P_MIN                 (-12.5f)
#define DM4310_P_MAX                 (12.5f)
#define DM4310_V_MIN                 (-45.0f)
#define DM4310_V_MAX                 (45.0f)
#define DM4310_T_MIN                 (-18.0f)
#define DM4310_T_MAX                 (18.0f)
#define DM4310_KP_MIN                (0.0f)
#define DM4310_KP_MAX                (500.0f)
#define DM4310_KD_MIN                (0.0f)
#define DM4310_KD_MAX                (5.0f)

#endif /* __GIMBAL_CONFIG_H */
