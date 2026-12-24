#pragma once

#include <math.h>
#include <stdint.h>
#include "general_def.h"

// 由上板电机任务在 DJI 发送前调用，保留原驱动的急停、离线和打包限幅。
void SmallYawMotorTick(void);

// 角度沿用整车的度制接口，控制律内使用 rad、rad/s、rad/s²。
enum { YAW_LEGACY, YAW_VISION };
enum { YAW_LIMIT_CURRENT = 1, YAW_LIMIT_SLEW = 2, YAW_INVALID = 4 };

typedef struct {
    float angle_deg, rate_rad_s, accel_rad_s2;
    uint32_t stamp_ms;
    uint8_t source;
    uint8_t stale;
} YawAimRef;

// 本车 GM6020 电流模式：±16384 计数对应 ±3 A，标称转矩常数 0.741 N·m/A。
#define YAW_AIM_CURRENT_LIMIT 16384.0f
#define YAW_AIM_REVERSAL_S 0.020f // 电流指令从负满幅到正满幅的最短时间
#define YAW_AIM_COUNTS_PER_NM (YAW_AIM_CURRENT_LIMIT / (3.0f * 0.741f))
// 只用于小 Yaw 视觉自瞄，不改原串级 PID。
#define YAW_AIM_K_ANGLE_DEFAULT 45.0f  // N·m/rad
#define YAW_AIM_K_RATE_DEFAULT 1.4f    // N·m·s/rad
#define YAW_AIM_CURRENT_TO_ACCEL_DEFAULT (1.0f / 120.0f)

typedef struct {
    float k_angle_nm_rad, k_rate_nms_rad;
    float current_to_accel_gain; // (rad/s²)/计数，独立于反馈力矩换算
    uint8_t ff_enable;
} YawAimGains;

typedef struct {
    float meas_deg, meas_rad_s;
    float error_deg, rate_error, torque_feedback_nm;
    float feedback, feedforward, current_pre_limit, command; // 电流指令计数
    uint8_t flags;
} YawAimOutput;

// 仅电机任务更新。切换来源或反馈中断后，不沿用上次的电流。
typedef struct {
    float previous;
    uint8_t source;
} YawAimState;

static inline YawAimOutput YawAimStep(YawAimState *state, YawAimRef ref,
                                       YawAimGains gain, float angle_deg, float rate,
                                       float dt, uint32_t now_ms, int feedback_ok)
{
    YawAimOutput out = {0};
    if (ref.source == YAW_LEGACY) {
        *state = (YawAimState){0};
        return out;
    }
    if (ref.source != YAW_VISION ||
        ref.stale || !feedback_ok || now_ms - ref.stamp_ms > 5u ||
        !isfinite(dt) || dt <= 0.0f || dt > 0.005f ||
        !isfinite(angle_deg) || !isfinite(rate) || !isfinite(ref.angle_deg) ||
        !isfinite(ref.rate_rad_s) || !isfinite(ref.accel_rad_s2) ||
        !isfinite(gain.k_angle_nm_rad) || gain.k_angle_nm_rad < 0.0f ||
        !isfinite(gain.k_rate_nms_rad) || gain.k_rate_nms_rad < 0.0f ||
        !isfinite(gain.current_to_accel_gain) || gain.current_to_accel_gain <= 1.0e-9f ||
        gain.ff_enable > 1u) {
        *state = (YawAimState){0};
        return (YawAimOutput){.flags = YAW_INVALID};
    }
    out.meas_deg = angle_deg;
    out.meas_rad_s = rate;
    out.error_deg = remainderf(ref.angle_deg - angle_deg, 360.0f);
    out.rate_error = ref.rate_rad_s - rate;
    out.torque_feedback_nm = gain.k_angle_nm_rad * (out.error_deg * DEGREE_2_RAD)
                           + gain.k_rate_nms_rad * out.rate_error;
    out.feedback = out.torque_feedback_nm * YAW_AIM_COUNTS_PER_NM;
    if (gain.ff_enable) out.feedforward = ref.accel_rad_s2 / gain.current_to_accel_gain;
    const float raw = out.feedback + out.feedforward;
    if (!isfinite(raw)) {
        *state = (YawAimState){0};
        return (YawAimOutput){.flags = YAW_INVALID};
    }

    out.current_pre_limit = raw;
    const float limit = YAW_AIM_CURRENT_LIMIT;
    const float max_delta = (2.0f * limit / YAW_AIM_REVERSAL_S) * dt;
    const float last = state->source == ref.source ? state->previous : 0.0f;
    const float limited = fminf(limit, fmaxf(-limit, raw));
    out.command = fminf(last + max_delta, fmaxf(last - max_delta, limited));
    if (limited != raw) out.flags |= YAW_LIMIT_CURRENT;
    if (out.command != limited) out.flags |= YAW_LIMIT_SLEW;
    state->source = ref.source;
    state->previous = out.command;
    return out;
}
