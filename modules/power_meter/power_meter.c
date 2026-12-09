#include "power_meter.h"
#include "power_config.h"
#include "robot_def.h"
#include "bsp_can.h"

static PowerMeterSample latest;
static uint32_t status_ms;
static uint8_t adc_valid;

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 |
           (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void receive_status(CANInstance *can)
{
    if (can->rx_len != 8u) return;
    uint16_t state = (uint16_t)can->rx_buff[6] | (uint16_t)can->rx_buff[7] << 8;
    uint32_t now = HAL_GetTick();
    /* States 0..5 still sample the motor shunt. State 6 retains old ADC values. */
    adc_valid = state <= 5u;
    if (!adc_valid || now - status_ms > POWER_METER_TIMEOUT_MS)
        latest.status = POWER_METER_INVALID;
    status_ms = now;
}

static void receive_load(CANInstance *can)
{
    if (can->rx_len != 8u) return;
    uint32_t now = HAL_GetTick();
    PowerMeterSample sample = {0};
    sample.received_ms = now;
    sample.rx_interval_ms = latest.packets ? now - latest.received_ms : 0u;
    sample.packets = latest.packets + 1u;
    if (!sample.packets) sample.packets = 1u;

    sample.voltage_mV = read_u32_le(can->rx_buff);
    uint32_t raw = read_u32_le(can->rx_buff + 4);
    int64_t centiwatts = raw;
    if (raw & 0x80000000u) centiwatts -= INT64_C(4294967296);
    int64_t milliwatts = centiwatts * 10;
    sample.status = POWER_METER_INVALID;
    if (sample.voltage_mV && milliwatts >= INT32_MIN && milliwatts <= INT32_MAX) {
        /* 0x2C9 has no current field. I[mA] = P[mW] * 1000 / U[mV]. */
        int64_t milliamps = milliwatts * 1000 / sample.voltage_mV;
        if (milliamps >= INT32_MIN && milliamps <= INT32_MAX) {
            sample.power_mW = (int32_t)milliwatts;
            sample.current_mA = (int32_t)milliamps;
            if (adc_valid && now - status_ms <= POWER_METER_TIMEOUT_MS)
                sample.status = POWER_METER_VALID;
        }
    }
    latest = sample;
}

void PowerMeterInit(void)
{
    /* Receive only. Both filters share a FIFO so callbacks retain bus order. */
    CAN_Init_Config_s cfg = {
        .can_handle = CHASSIS_METER_CAN,
        .rx_id = SUPERCAP_STATUS_ID,
        .can_module_callback = receive_status
    };
    CANRegister(&cfg);
    cfg.rx_id = SUPERCAP_MOTOR_POWER_ID;
    cfg.can_module_callback = receive_load;
    CANRegister(&cfg);
}

uint8_t PowerMeterRead(PowerMeterSample *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = latest;
    uint32_t now = HAL_GetTick();
    uint8_t fresh = adc_valid && now - status_ms <= POWER_METER_TIMEOUT_MS &&
                    now - out->received_ms <= POWER_METER_TIMEOUT_MS;
    __set_PRIMASK(mask);
    if (!out->packets) out->status = POWER_METER_WAITING;
    else if (!fresh) out->status = POWER_METER_INVALID;
    return out->status == POWER_METER_VALID;
}
