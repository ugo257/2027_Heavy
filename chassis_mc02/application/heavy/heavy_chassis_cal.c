#include "heavy_chassis_cal.h"

#include "heavy_link.h"
#include "main.h"
#include <stddef.h>
#include <string.h>

extern const uint8_t __heavy_calibration_start, __heavy_calibration_end;

#define CAL_MAGIC UINT32_C(0x48435631)

/* Append one H723 Flash word per save to retain the previous record. */
typedef struct {
    uint32_t magic;
    float support_rad[SUPPORT_AXIS_COUNT];
    int8_t wheel_sign[MAIN_WHEEL_COUNT];
    uint8_t valid;
    uint8_t reserved[5];
    uint16_t crc;
} CalibrationRecord;

_Static_assert(sizeof(CalibrationRecord) == 32, "H723 Flash word size");

static uint16_t checksum(const CalibrationRecord *record)
{
    return heavy_link_crc((const uint8_t *)record, offsetof(CalibrationRecord, crc));
}

bool heavy_cal_load(HeavyCalibration *cal)
{
    const uintptr_t start = (uintptr_t)&__heavy_calibration_start;
    const uintptr_t end = (uintptr_t)&__heavy_calibration_end;
    for (uintptr_t address = end; address > start;) {
        address -= sizeof(CalibrationRecord);
        const CalibrationRecord *record = (const CalibrationRecord *)address;
        if (record->magic != CAL_MAGIC || record->crc != checksum(record) ||
            !record->valid || (record->valid & ~(CAL_SAVE_WHEELS | CAL_SAVE_SUPPORT))) continue;
        memcpy(cal->support_rad, record->support_rad, sizeof(cal->support_rad));
        memcpy(cal->wheel_sign, record->wheel_sign, sizeof(cal->wheel_sign));
        cal->valid = record->valid;
        return true;
    }
    return false;
}

bool heavy_cal_save(const HeavyCalibration *cal)
{
    const uintptr_t start = (uintptr_t)&__heavy_calibration_start;
    const uintptr_t end = (uintptr_t)&__heavy_calibration_end;
    CalibrationRecord record = {.magic = CAL_MAGIC, .valid = cal->valid};
    memcpy(record.support_rad, cal->support_rad, sizeof(record.support_rad));
    memcpy(record.wheel_sign, cal->wheel_sign, sizeof(record.wheel_sign));
    record.crc = checksum(&record);

    uintptr_t address = end;
    while (address > start) {
        size_t i = 0;
        const uint8_t *word = (const uint8_t *)(address - sizeof(record));
        while (i < sizeof(record) && word[i] == UINT8_MAX) ++i;
        if (i != sizeof(record)) break;
        address -= sizeof(record);
    }
    if (address == end || HAL_FLASH_Unlock() != HAL_OK) return false;
    const HAL_StatusTypeDef result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                                                     address, (uintptr_t)&record);
    HAL_FLASH_Lock();
    return result == HAL_OK && memcmp((const void *)address, &record, sizeof(record)) == 0;
}
