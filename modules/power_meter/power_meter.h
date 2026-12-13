#ifndef CHASSIS_POWER_METER_H
#define CHASSIS_POWER_METER_H
#include <stdint.h>

enum { POWER_METER_WAITING = 0, POWER_METER_VALID = 1, POWER_METER_INVALID = 2 };
typedef struct {
    uint32_t received_ms, rx_interval_ms, packets; /* DMC02 clock and local frame counter */
    uint32_t voltage_mV;
    int32_t power_mW, current_mA; /* Current inferred from motor power and bus voltage. */
    uint8_t status;
} PowerMeterSample;

void PowerMeterInit(void);
/* Copies the latest frame. Returns 1 when it is valid and fresh. */
uint8_t PowerMeterRead(PowerMeterSample *out);
#endif
