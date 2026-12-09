#include "chassis_power.h"
#include "power_config.h"
#include "power_meter.h"
#include "robot_def.h"
#include "bsp_can.h"
#include "general_def.h"
#include <math.h>

typedef struct {
    uint32_t at_ms;
    PowerMode mode;
    float speed[POWER_WHEELS], torque[POWER_WHEELS];
} ChassisCommand;

static DJIMotorInstance *drive_motor[POWER_WHEELS];
static DMMotorInstance *steer_motor[POWER_WHEELS];
volatile ChassisPowerStatus chassis_power_status;
static ChassisCommand command = { .mode = POWER_DISABLED }, active;
static PowerSources sources, active_sources;
static PowerFeedback feedback;
static uint32_t previous_packet, previous_rx;
static float previous_limit;
static uint8_t initialized, drive_enabled;
static volatile uint8_t steer_limited[POWER_WHEELS];

/* Capture each motor's unfiltered feedback while the CAN IRQs cannot overwrite it. */
static uint8_t read_motors(ChassisPowerStatus *status, PowerMotion *motion)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    uint8_t online = !can_busoff_flag[0] && !can_busoff_flag[1];
    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        DJIMotorInstance *drive = drive_motor[i];
        DMMotorInstance *steer = steer_motor[i];
        status->rotor_rpm[i] = drive->measure.feedback_rpm;
        status->feedback_raw[i] = drive->measure.feedback_current;
        if (!DJIMotorPIReady(drive, now) || !steer->motor_daemon->reload_cnt ||
            !DaemonIsOnline(steer->motor_daemon) || steer->measure.state != 1u ||
            !isfinite(steer->measure.velocity) || !isfinite(steer->measure.continuous_position))
            online = 0;
    }
    __set_PRIMASK(irq);
    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        motion->drive_current[i] = status->feedback_raw[i] * POWER_C620_A_PER_COUNT;
        motion->drive_omega[i] = status->rotor_rpm[i] * RPM_2_RAD_PER_SEC;
    }
    return online;
}

uint8_t ChassisPowerReady(void) { return chassis_power_status.ready; }
uint8_t ChassisSteerLimited(unsigned i) { return steer_limited[i]; }

void ChassisPowerSetSources(PowerSources s)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    sources = s;
    __set_PRIMASK(irq);
}

/* 500 Hz producer. Only the motor task changes the drive PIs. */
void ChassisPowerCommand(PowerMode mode, const float speed[4], const float torque[4])
{
    ChassisCommand next = { .mode = POWER_DISABLED };
    if (mode == POWER_IDLE) next.mode = POWER_IDLE;
    if (mode == POWER_MANUAL && speed && torque) {
        next.mode = POWER_MANUAL;
        for (unsigned i = 0; i < POWER_WHEELS; ++i) {
            if (!isfinite(speed[i]) || !isfinite(torque[i])) {
                next.mode = POWER_DISABLED;
                break;
            }
            next.speed[i] = speed[i];
            next.torque[i] = torque[i];
        }
    }
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    next.at_ms = HAL_GetTick();
    command = next;
    __set_PRIMASK(irq);
}

/* 1 kHz consumer, immediately before DJIMotorControl. The CAN output hook
 * rechecks interlocks using the same command and the newest sensor data. */
void ChassisPowerPrepare(void)
{
    if (!initialized) return;
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    active = command;
    active_sources = sources;
    __set_PRIMASK(irq);
    drive_enabled = ChassisPowerReady() && active.mode == POWER_MANUAL &&
                    HAL_GetTick() - active.at_ms <= POWER_COMMAND_TIMEOUT_MS;
    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        if (drive_enabled) {
            DJIMotorSetRef(drive_motor[i], active.speed[i]);
            DJIMotorEnable(drive_motor[i]);
        } else {
            DJIMotorStop(drive_motor[i]);
        }
    }
}

static void update_budget(ChassisPowerStatus *s)
{
    PowerMeterSample meter;
    s->meter_valid = PowerMeterRead(&meter) && !can_busoff_flag[2] && isfinite(SHARED_POWER_METER_ZERO_W);
    s->meter_age_ms = meter.packets ? (int32_t)(HAL_GetTick() - meter.received_ms) : -1;
    s->meter_raw_w = meter.power_mW * 0.001f;
    s->measured_w = s->meter_raw_w - SHARED_POWER_METER_ZERO_W;
    s->limit_w = PowerBusBudget(active_sources);
    if (!s->meter_valid) {
        feedback.integral_w = feedback.trim_w = 0.0f;
        previous_packet = 0; /* Keep a hard trip latched through a meter dropout. */
    } else if (meter.packets != previous_packet || s->limit_w != previous_limit) {
        float dt = previous_packet ? fminf((meter.received_ms - previous_rx) * 0.001f, 0.12f) : 0.0f;
        PowerFeedbackUpdate(&feedback, s->measured_w, s->limit_w, dt);
        previous_packet = meter.packets;
        previous_rx = meter.received_ms;
        previous_limit = s->limit_w;
    }
    s->tripped = feedback.tripped;
    s->model_budget_w = fmaxf(0.0f, s->limit_w - POWER_MARGIN_W - feedback.trim_w);
}

/* After the speed PIs and before CAN1 0x200 is packed. CAN2 steering contributes
 * no terms to the model. All eight actuator commands obey the chassis interlock. */
static void apply_power(void)
{
    ChassisPowerStatus s = { .mode = active.mode };
    PowerMotion actual;
    s.motors_online = read_motors(&s, &actual);
    update_budget(&s);

    PowerCurve sensed, requested;
    uint8_t sensed_ok = PowerModelCurve(&actual, &sensed);
    s.feedback_model_w = s.motors_online && sensed_ok ? PowerModelWatts(&sensed, 1.0f) : NAN;
    PowerMotion demand = actual;
    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        s.requested_raw[i] = drive_motor[i]->set_value;  /* pre-limiter, held by the PI between RX frames */
        demand.drive_current[i] = s.requested_raw[i] * POWER_C620_A_PER_COUNT;
    }
    uint8_t request_ok = PowerModelCurve(&demand, &requested);
    s.requested_model_w = s.motors_online && request_ok ? PowerModelWatts(&requested, 1.0f) : NAN;
    s.ready = s.motors_online && s.meter_valid && !s.tripped && s.limit_w > 0.0f &&
              isfinite(s.feedback_model_w) && isfinite(s.requested_model_w);
    if (!s.ready || HAL_GetTick() - active.at_ms > POWER_COMMAND_TIMEOUT_MS ||
        (s.mode == POWER_MANUAL && !drive_enabled)) s.mode = POWER_DISABLED;
    if (s.mode == POWER_MANUAL) s.scale = PowerCurrentScale(&requested, s.model_budget_w);

    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        DJIMotorInstance *motor = drive_motor[i];
        int16_t raw = (int16_t)(s.scale * s.requested_raw[i]);
        if (s.mode != POWER_MANUAL) {
            DJIMotorStop(motor);
        } else if (motor->pi_updated) {
            /* Reject only this sample's integral increment when it pushes
             * further into the downstream power clamp. Allow it to unwind. */
            PIDInstance *pi = &motor->motor_controller.speed_PID;
            if ((s.requested_raw[i] - raw) * pi->ITerm > 0.0f) {
                pi->Iout -= pi->ITerm;
                pi->Last_ITerm = pi->ITerm = 0.0f;
            }
        }
        motor->set_value = s.applied_raw[i] = raw;
        s.drive_scale[i] = s.scale;
        demand.drive_current[i] = raw * POWER_C620_A_PER_COUNT;

        float torque = s.mode == POWER_MANUAL ?
            fmaxf(-STEER_TORQUE_LIMIT_NM, fminf(STEER_TORQUE_LIMIT_NM, active.torque[i])) : 0.0f;
        steer_limited[i] = fabsf(torque - active.torque[i]) > 0.001f;
        DMMotorSetTorque(steer_motor[i], torque);
    }
    PowerCurve applied;
    s.applied_model_w = s.motors_online && PowerModelCurve(&demand, &applied) ?
                        PowerModelWatts(&applied, 1.0f) : NAN;
    chassis_power_status = s;
}

void ChassisPowerInit(DJIMotorInstance *const drive[4], DMMotorInstance *const steer[4])
{
    for (unsigned i = 0; i < POWER_WHEELS; ++i) {
        if (!drive[i] || !steer[i] || !isfinite(drive_gear_ratio[i]) || drive_gear_ratio[i] <= 0.0f) return;
        drive_motor[i] = drive[i];
        steer_motor[i] = steer[i];
    }
    PowerMeterInit();
    initialized = 1;
    DJIMotorSetOutputHook(apply_power);
}
