#pragma once

#include <math.h>
#include <stdint.h>

// 仅上板：在 DM 电机发送前更新 Pitch，非自瞄仍使用原串级 PID。
void PitchMotorTick(void);

typedef struct {
    float angle_rad, rate_rad_s, accel_rad_s2;
    uint32_t stamp_ms;
    uint8_t active;
} PitchAimRef;

typedef struct {
    float kp, kd, ka, gc, gs;
} PitchAimGains;

// DM4310 直接使用 N·m。动态项共用原速度环的 ±3 N·m 额度，重力只补一次。
static inline float PitchAimTorque(PitchAimRef ref, PitchAimGains k, float angle,
                                   float rate, float pos, float lower, float upper)
{
    if (!isfinite(ref.angle_rad) || !isfinite(ref.rate_rad_s) || !isfinite(ref.accel_rad_s2) ||
        !isfinite(angle) || !isfinite(rate) || !isfinite(pos) ||
        !isfinite(k.kp) || !isfinite(k.kd) || !isfinite(k.ka) || !isfinite(k.gc) || !isfinite(k.gs) ||
        k.kp < 0.0f || k.kd < 0.0f || k.ka < 0.0f)
        return NAN;

    // CMD 已限位。用最新编码器复核剩余行程，限位处不能靠前馈继续向外推。
    const float up = upper - pos, down = lower - pos;
    const float error = fminf(up, fmaxf(down, ref.angle_rad - angle));
    if (pos >= upper || error >= up - 1e-5f) {
        ref.rate_rad_s = fminf(0.0f, ref.rate_rad_s);
        ref.accel_rad_s2 = fminf(0.0f, ref.accel_rad_s2);
    }
    if (pos <= lower || error <= down + 1e-5f) {
        ref.rate_rad_s = fmaxf(0.0f, ref.rate_rad_s);
        ref.accel_rad_s2 = fmaxf(0.0f, ref.accel_rad_s2);
    }
    float dynamic = k.kp * error + k.kd * (ref.rate_rad_s - rate) + k.ka * ref.accel_rad_s2;
    const float gravity = k.gc * cosf(angle) + k.gs * sinf(angle);
    if (!isfinite(dynamic) || !isfinite(gravity)) return NAN;
    if (pos >= upper) dynamic = fminf(0.0f, dynamic);
    if (pos <= lower) dynamic = fmaxf(0.0f, dynamic);
    const float torque = gravity + fminf(3.0f, fmaxf(-3.0f, dynamic));
    return fminf(4.0f, fmaxf(-4.0f, torque));
}
