#ifndef HEAVY_CHASSIS_CAL_H
#define HEAVY_CHASSIS_CAL_H

#include <stdbool.h>
#include <stdint.h>

enum {
    MAIN_WHEEL_COUNT = 4,
    SUPPORT_AXIS_COUNT = 4,
    CAL_SAVE_WHEELS = 1u,
    CAL_SAVE_SUPPORT = 2u,
};

typedef struct {
    float support_rad[SUPPORT_AXIS_COUNT];
    int8_t wheel_sign[MAIN_WHEEL_COUNT];
    uint8_t valid;
} HeavyCalibration;

bool heavy_cal_load(HeavyCalibration *cal);
bool heavy_cal_save(const HeavyCalibration *cal);

#endif
