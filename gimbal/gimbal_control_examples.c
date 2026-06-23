/*
 * Example snippets only. This file is not wired into the current firmware.
 * It shows search-mode, yaw minimum output, and UART seq-gap ideas.
 */

#include <stdint.h>
#include <math.h>

typedef struct
{
    float yaw_target_deg;
    float pitch_target_rad;
    float yaw_current_cmd;
} GimbalStatusExample;

typedef struct
{
    uint8_t target_valid;
    uint8_t seq;
    float yaw_error_deg;
    float pitch_error_deg;
} JetsonTargetExample;

static float clampf_example(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

static float apply_yaw_min_output_example(float current, float error_deg)
{
    const float deadband_deg = 0.06f;
    const float min_current = 250.0f;

    if (fabsf(error_deg) < deadband_deg)
        return 0.0f;

    if (current > 0.0f && current < min_current)
        return min_current;
    if (current < 0.0f && current > -min_current)
        return -min_current;
    return current;
}

static float calc_yaw_current_example(float yaw_target_deg,
                                      float yaw_now_deg,
                                      float yaw_rate_deg_s,
                                      float dt_s)
{
    static float yaw_integral = 0.0f;

    const float kp = 200.0f;
    const float ki = 8.0f;
    const float kd = 8.0f;
    const float i_limit = 80.0f;
    const float current_limit = 30000.0f;

    const float error = yaw_target_deg - yaw_now_deg;
    yaw_integral += error * dt_s;
    yaw_integral = clampf_example(yaw_integral, -i_limit, i_limit);

    float current = kp * error + ki * yaw_integral - kd * yaw_rate_deg_s;
    current = apply_yaw_min_output_example(current, error);
    return clampf_example(current, -current_limit, current_limit);
}

static void run_search_output_example(GimbalStatusExample *status,
                                      float yaw_now_deg,
                                      float pitch_now_rad,
                                      uint32_t lost_ms)
{
    const float yaw_amp_deg = 12.0f;
    const float pitch_step_rad = 0.08f;
    const float pitch_min_rad = -0.35f;
    const float pitch_max_rad = 0.35f;
    const uint32_t sweep_period_ms = 2400U;
    const uint32_t pitch_layer_ms = 2400U;

    uint32_t t = lost_ms % sweep_period_ms;
    float phase = (float)t / (float)sweep_period_ms;
    float triangle = (phase < 0.5f) ? (phase * 4.0f - 1.0f)
                                    : (3.0f - phase * 4.0f);

    int32_t layer = (int32_t)(lost_ms / pitch_layer_ms) % 5 - 2;

    status->yaw_target_deg = yaw_now_deg + yaw_amp_deg * triangle;
    status->pitch_target_rad = pitch_now_rad + pitch_step_rad * (float)layer;
    status->pitch_target_rad = clampf_example(status->pitch_target_rad,
                                              pitch_min_rad,
                                              pitch_max_rad);
}

typedef struct
{
    uint8_t have_last_seq;
    uint8_t last_seq;
    uint32_t seq_gap_count;
} UartSeqMonitorExample;

static void update_seq_monitor_example(UartSeqMonitorExample *mon,
                                       const JetsonTargetExample *target)
{
    if (mon->have_last_seq)
    {
        uint8_t expected = (uint8_t)(mon->last_seq + 1U);
        if (target->seq != expected)
            mon->seq_gap_count++;
    }
    mon->last_seq = target->seq;
    mon->have_last_seq = 1U;
}
