#ifndef CHASSIS_POWER_MODEL_H
#define CHASSIS_POWER_MODEL_H
#include <stdint.h>

enum { POWER_WHEELS = 4 };
/* LF, RF, RB, LB. Mechanical reductions are independent of the power fit. */
extern const float drive_gear_ratio[POWER_WHEELS];

typedef struct {
    float drive_current[POWER_WHEELS];   /* Requested C620 torque current, A. */
    float drive_omega[POWER_WHEELS];     /* Measured rotor velocity, rad/s. */
} PowerMotion;

typedef struct {
    uint8_t referee_online;
    float referee_limit_w, buffer_j, cap_extra_w;
} PowerSources;
typedef struct {
    float integral_w, trim_w;
    uint8_t tripped;
} PowerFeedback;

float PowerBusBudget(PowerSources sources);
void PowerFeedbackUpdate(PowerFeedback *state, float measured_w, float limit_w, float dt_s);
/* Power at current scale s = fixed_w + s*mechanical_w + s*s*copper_w. */
typedef struct {
    float fixed_w, mechanical_w, copper_w;
    float motoring_w;  /* Sum of positive mechanical powers for the limiter. */
} PowerCurve;

uint8_t PowerModelCurve(const PowerMotion *motion, PowerCurve *curve);
float PowerModelWatts(const PowerCurve *curve, float scale);
float PowerCurrentScale(const PowerCurve *curve, float budget_w);
#endif
