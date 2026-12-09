#ifndef CHASSIS_POWER_H
#define CHASSIS_POWER_H
#include "dji_motor.h"
#include "dmmotor.h"
#include "power_model.h"

typedef enum { POWER_IDLE = 0, POWER_MANUAL = 3, POWER_DISABLED = 4 } PowerMode;
/* Live debugger values. A negative age indicates that no frame has arrived. */
typedef struct {
    float limit_w, model_budget_w, measured_w, scale;
    float meter_raw_w, requested_model_w, applied_model_w, feedback_model_w;
    /* Order: LF, RF, RB, LB. The four channels share the branch scale. */
    float drive_scale[POWER_WHEELS];
    int16_t requested_raw[POWER_WHEELS], applied_raw[POWER_WHEELS];
    int16_t feedback_raw[POWER_WHEELS], rotor_rpm[POWER_WHEELS];
    int32_t meter_age_ms;
    PowerMode mode;
    uint8_t meter_valid, motors_online, tripped, ready;
} ChassisPowerStatus;
extern volatile ChassisPowerStatus chassis_power_status;
void ChassisPowerInit(DJIMotorInstance *const drive[4], DMMotorInstance *const steer[4]);
void ChassisPowerPrepare(void);
uint8_t ChassisPowerReady(void);
uint8_t ChassisSteerLimited(unsigned i);
void ChassisPowerCommand(PowerMode mode, const float speed_ref[4], const float steer_nm[4]);
/* Optional energy sources. Call with fresh values or a zero struct on disconnect. */
void ChassisPowerSetSources(PowerSources sources);
#endif
