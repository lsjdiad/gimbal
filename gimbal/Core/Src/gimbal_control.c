/**
 * @file    gimbal_control.c
 * @brief   Vision-guided two-axis gimbal controller.
 */
#include "gimbal_control.h"
#include "gimbal_config.h"
#include "gm6020.h"
#include "dm4310.h"
#include "jetson_protocol.h"
#include "gimbal_debug.h"
#include "bmi088.h"
#include <math.h>

GimbalStatus_t gimbal_status = {0};

static float yaw_integral = 0.0f;
static uint8_t dm4310_enable_sent = 0;
static uint32_t last_dm4310_enable_tick = 0;
static GimbalTestMode_t last_test_mode = G_TEST_MODE_NORMAL;
static float test_yaw_center_deg = 0.0f;
static float test_pitch_center_rad = 0.0f;

static float clampf(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static int16_t clamp_current(float current)
{
    current = clampf(current, -GIMBAL_YAW_CURRENT_LIMIT, GIMBAL_YAW_CURRENT_LIMIT);
    if (current >= 0.0f) return (int16_t)(current + 0.5f);
    return (int16_t)(current - 0.5f);
}

static void update_targets_from_vision(const JetsonTarget_t *target)
{
    const float deg_to_rad = 0.01745329252f;
    float yaw_correction_deg;
    float pitch_correction_rad;

    yaw_correction_deg = clampf(target->yaw_error_deg,
                                -GIMBAL_YAW_ERROR_LIMIT_DEG,
                                GIMBAL_YAW_ERROR_LIMIT_DEG);
    pitch_correction_rad = clampf(target->pitch_error_deg,
                                  -GIMBAL_PITCH_ERROR_LIMIT_DEG,
                                  GIMBAL_PITCH_ERROR_LIMIT_DEG) * deg_to_rad;
    pitch_correction_rad = clampf(pitch_correction_rad,
                                  -GIMBAL_PITCH_CORR_LIMIT_RAD,
                                  GIMBAL_PITCH_CORR_LIMIT_RAD);

    gimbal_status.yaw_target_deg = gm6020.total_angle_deg + GIMBAL_YAW_SIGN * yaw_correction_deg;
    if (dm4310.online)
    {
        gimbal_status.pitch_target_rad = dm4310.position_rad + GIMBAL_PITCH_SIGN * pitch_correction_rad;
    }
    else
    {
        gimbal_status.pitch_target_rad += GIMBAL_PITCH_SIGN * pitch_correction_rad;
    }
    gimbal_status.pitch_target_rad = clampf(gimbal_status.pitch_target_rad,
                                            GIMBAL_PITCH_TARGET_MIN_RAD,
                                            GIMBAL_PITCH_TARGET_MAX_RAD);
}

static void run_safe_output(void)
{
    yaw_integral = 0.0f;
    gimbal_status.mode = GIMBAL_MODE_SAFE;
    gimbal_status.safe_count++;
    gimbal_status.yaw_current_cmd = 0.0f;
    GM6020_Stop();
    DM4310_Damping();
}

static void run_track_output(void)
{
    const float dt = (float)GIMBAL_CONTROL_PERIOD_MS * 0.001f;
    float yaw_error_deg;
    float yaw_rate_deg_s;
    float yaw_current;

    gimbal_status.mode = GIMBAL_MODE_TRACK;
    gimbal_status.track_count++;

    yaw_error_deg = gimbal_status.yaw_target_deg - gm6020.total_angle_deg;
    yaw_integral += yaw_error_deg * dt;
    yaw_integral = clampf(yaw_integral, -GIMBAL_YAW_I_LIMIT, GIMBAL_YAW_I_LIMIT);

    yaw_rate_deg_s = gm6020.rpm * 6.0f;
    yaw_current = GIMBAL_YAW_KP * yaw_error_deg +
                  GIMBAL_YAW_KI * yaw_integral -
                  GIMBAL_YAW_KD * yaw_rate_deg_s;
    yaw_current = (float)clamp_current(yaw_current);
    gimbal_status.yaw_current_cmd = yaw_current;

    if (gm6020.online)
        (void)GM6020_SetCurrent((int16_t)yaw_current);
    else
        GM6020_Stop();

    if ((dm4310_enable_sent == 0U) ||
        ((HAL_GetTick() - last_dm4310_enable_tick) > 500U))
    {
        (void)DM4310_Enable();
        dm4310_enable_sent = 1U;
        last_dm4310_enable_tick = HAL_GetTick();
    }
    (void)DM4310_MitControl(gimbal_status.pitch_target_rad,
                            0.0f,
                            GIMBAL_PITCH_KP,
                            GIMBAL_PITCH_KD,
                            0.0f);
}

static float test_sine(uint32_t elapsed_ms, uint32_t period_ms)
{
    const float two_pi = 6.28318530718f;
    float phase = (float)(elapsed_ms % period_ms) / (float)period_ms;
    return sinf(two_pi * phase);
}

static void capture_test_center(GimbalTestMode_t mode)
{
    if (mode == last_test_mode) return;

    test_yaw_center_deg = gm6020.total_angle_deg;
    test_pitch_center_rad = dm4310.online ? dm4310.position_rad : gimbal_status.pitch_target_rad;
    gimbal_status.yaw_target_deg = test_yaw_center_deg;
    gimbal_status.pitch_target_rad = clampf(test_pitch_center_rad,
                                            GIMBAL_PITCH_TARGET_MIN_RAD,
                                            GIMBAL_PITCH_TARGET_MAX_RAD);
    yaw_integral = 0.0f;
    BMI088_ResetIntegral();
    last_test_mode = mode;
}

static void run_test_mode(GimbalTestMode_t mode)
{
    uint32_t elapsed = HAL_GetTick() - gimbal_debug.mode_start_tick;
    float s = test_sine(elapsed, 4000U);

    capture_test_center(mode);

    switch (mode)
    {
    case G_TEST_MODE_YAW:
        gimbal_status.yaw_target_deg = test_yaw_center_deg + 10.0f * s;
        gimbal_status.pitch_target_rad = test_pitch_center_rad;
        break;

    case G_TEST_MODE_PITCH:
        gimbal_status.yaw_target_deg = test_yaw_center_deg;
        gimbal_status.pitch_target_rad = test_pitch_center_rad + 0.12f * s;
        break;

    case G_TEST_MODE_BOTH:
        gimbal_status.yaw_target_deg = test_yaw_center_deg + 8.0f * s;
        gimbal_status.pitch_target_rad = test_pitch_center_rad +
                                         0.10f * test_sine(elapsed + 1000U, 4000U);
        break;

    case G_TEST_MODE_STABILIZE:
        gimbal_status.yaw_target_deg = test_yaw_center_deg - bmi088_state.yaw_delta_deg;
        gimbal_status.pitch_target_rad = test_pitch_center_rad - bmi088_state.pitch_delta_rad;
        break;

    case G_TEST_MODE_STOP:
    default:
        run_safe_output();
        return;
    }

    gimbal_status.pitch_target_rad = clampf(gimbal_status.pitch_target_rad,
                                            GIMBAL_PITCH_TARGET_MIN_RAD,
                                            GIMBAL_PITCH_TARGET_MAX_RAD);
    run_track_output();

    if (mode == G_TEST_MODE_YAW)
        gimbal_status.mode = GIMBAL_MODE_TEST_YAW;
    else if (mode == G_TEST_MODE_PITCH)
        gimbal_status.mode = GIMBAL_MODE_TEST_PITCH;
    else if (mode == G_TEST_MODE_BOTH)
        gimbal_status.mode = GIMBAL_MODE_TEST_BOTH;
    else if (mode == G_TEST_MODE_STABILIZE)
        gimbal_status.mode = GIMBAL_MODE_STABILIZE;

    if (mode == G_TEST_MODE_YAW)
        DM4310_Damping();
    else if (mode == G_TEST_MODE_PITCH)
        GM6020_Stop();
}

void Gimbal_Init(void)
{
    GimbalDebug_Init();
#if GIMBAL_STARTUP_TEST_MODE != 0
    GimbalDebug_SetMode((GimbalTestMode_t)GIMBAL_STARTUP_TEST_MODE);
#endif
    GM6020_Init();
    DM4310_Init();
    (void)BMI088_Init();
    JetsonProtocol_Init();

    gimbal_status.mode = GIMBAL_MODE_SAFE;
    gimbal_status.yaw_target_deg = 0.0f;
    gimbal_status.pitch_target_rad = 0.0f;
    gimbal_status.yaw_current_cmd = 0.0f;
    gimbal_status.last_vision_count = 0;
    gimbal_status.safe_count = 0;
    gimbal_status.track_count = 0;

    HAL_Delay(500);
    (void)DM4310_Enable();
    dm4310_enable_sent = 1U;
    last_dm4310_enable_tick = HAL_GetTick();
}

void Gimbal_Update(void)
{
    JetsonTarget_t target;
    GimbalTestMode_t test_mode;
    uint8_t has_target;
    uint8_t fresh;

    GM6020_TimeoutCheck();
    DM4310_TimeoutCheck();
    (void)BMI088_Update((float)GIMBAL_CONTROL_PERIOD_MS * 0.001f);

    test_mode = GimbalDebug_GetMode();
    if (test_mode != G_TEST_MODE_NORMAL)
    {
        run_test_mode(test_mode);
        return;
    }
    capture_test_center(G_TEST_MODE_NORMAL);

    has_target = JetsonProtocol_GetTarget(&target);
    fresh = JetsonProtocol_IsFresh(GIMBAL_JETSON_TIMEOUT_MS);

    if ((has_target == 0U) || (fresh == 0U) || (target.target_valid == 0U))
    {
        run_safe_output();
        return;
    }

    if (target.rx_count != gimbal_status.last_vision_count)
    {
        update_targets_from_vision(&target);
        gimbal_status.last_vision_count = target.rx_count;
    }

    run_track_output();
}

void Gimbal_Stop(void)
{
    run_safe_output();
}
