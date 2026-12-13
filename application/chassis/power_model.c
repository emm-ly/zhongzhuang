#include "power_model.h"
#include "power_config.h"
#include <math.h>

const float drive_gear_ratio[POWER_WHEELS] = {
    POWER_LF_GEAR_RATIO, POWER_RF_GEAR_RATIO, POWER_RB_GEAR_RATIO, POWER_LB_GEAR_RATIO
};

float PowerBusBudget(PowerSources s)
{
    float limit = POWER_LOCAL_LIMIT_W;
    if (s.referee_online) {
        if (!isfinite(s.referee_limit_w) || !isfinite(s.buffer_j)) return 0.0f;
        float deficit_j = fmaxf(0.0f, POWER_BUFFER_TARGET_J - s.buffer_j);
        limit = fmaxf(0.0f, s.referee_limit_w - deficit_j / POWER_BUFFER_RECOVERY_S);
    }
    if (!isfinite(s.cap_extra_w)) return 0.0f;
    limit += fmaxf(0.0f, s.cap_extra_w);
    return isfinite(limit) ? fmaxf(0.0f, limit) : 0.0f;
}

void PowerFeedbackUpdate(PowerFeedback *s, float measured, float limit, float dt)
{
    //严重超功率停机
    if (!isfinite(measured) || !(limit > 0.0f) || measured >= limit * POWER_TRIP_RATIO)
        s->tripped = 1u;
    else if (measured <= limit * POWER_RELEASE_RATIO)
        s->tripped = 0u;
    float target = fmaxf(0.0f, limit - POWER_MARGIN_W);
    float error = measured - target;
    s->integral_w = fminf(target, fmaxf(0.0f, s->integral_w + POWER_FEEDBACK_KI * error * dt));
    s->trim_w = fminf(target, fmaxf(0.0f, s->integral_w + POWER_FEEDBACK_KP * error));
}

/* Form the four-wheel sums before applying the shared parameters. Each wheel
 * retains its own signed torque and rotor speed. The branch idle term occurs once. */
uint8_t PowerModelCurve(const PowerMotion *motion, PowerCurve *curve)
{
    if (!isfinite(SHARED_POWER_KT) || SHARED_POWER_KT <= 0.0f ||
        !isfinite(SHARED_POWER_K1) || SHARED_POWER_K1 < 0.0f ||
        !isfinite(SHARED_POWER_K2) || SHARED_POWER_K2 < 0.0f ||
        !isfinite(SHARED_POWER_IDLE_W)) return 0;

    PowerCurve result = { .fixed_w = SHARED_POWER_IDLE_W };
    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        float omega = motion->drive_omega[i];
        float torque = SHARED_POWER_KT * motion->drive_current[i];
        float mechanical = torque * omega;
        result.fixed_w += SHARED_POWER_K1 * fabsf(omega);
        result.mechanical_w += mechanical;
        result.motoring_w += fmaxf(0.0f, mechanical);
        result.copper_w += SHARED_POWER_K2 * torque * torque;
    }
    if (!isfinite(result.fixed_w) || !isfinite(result.mechanical_w) ||
        !isfinite(result.motoring_w) || !isfinite(result.copper_w)) return 0;
    *curve = result;
    return 1;
}

float PowerModelWatts(const PowerCurve *curve, float scale)
{
    return curve->fixed_w + scale * (curve->mechanical_w + scale * curve->copper_w);
}

/* Keep the requested torque ratios. For allocation only, never borrow a braking
 * wheel's predicted regeneration or a negative fitted meter intercept. */
float PowerCurrentScale(const PowerCurve *curve, float budget_w)
{
    float fixed_w = curve->fixed_w - fminf(0.0f, SHARED_POWER_IDLE_W);
    float room = budget_w - fixed_w;
    float demand = curve->motoring_w + curve->copper_w;
    if (!isfinite(room) || !isfinite(demand) || room <= 0.0f || budget_w <= 0.0f) return 0.0f;
    if (demand <= room) return 1.0f;
    if (curve->copper_w == 0.0f) return room / demand;

    /* Positive root of A*s^2 + B*s = room. Normalize first and avoid
     * subtracting nearly equal numbers when copper losses are small. */
    float a = curve->copper_w / demand;
    float b = curve->motoring_w / demand;
    float r = room / demand;
    if (r == 0.0f) return 0.0f;
    return fminf(1.0f, 2.0f * r / (b + sqrtf(b*b + 4.0f*a*r)));
}
