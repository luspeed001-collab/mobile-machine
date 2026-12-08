#include "steer_calibration.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* STM32H743 2 MiB flash, bank 2 sector 7. The scatter file keeps this sector
 * outside the application image. One flash word is sufficient for the record. */
#define CAL_ADDRESS 0x081E0000UL
#define CAL_MAGIC 0x4C5A4552UL /* "LZER" */
#define CAL_FORMAT 1UL

typedef struct {
    uint32_t magic;
    uint32_t format;
    uint32_t sequence;
    int32_t zero[STEER_CAL_AXES];
    uint32_t crc;
} CalibrationRecord;

static SteerCalibrationStatus status;

static uint32_t crc32_bytes(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL, i, bit;
    for (i = 0; i < length; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8U; ++bit)
            crc = (crc >> 1) ^ (0xEDB88320UL & (0U - (crc & 1U)));
    }
    return ~crc;
}

static uint32_t record_valid(const CalibrationRecord *r)
{
    if (r->magic != CAL_MAGIC || r->format != CAL_FORMAT) return 0U;
    return r->crc == crc32_bytes((const uint8_t *)r,
                                 (uint32_t)offsetof(CalibrationRecord, crc));
}

void SteerCalibration_Init(void)
{
    const CalibrationRecord *r = (const CalibrationRecord *)CAL_ADDRESS;
    uint32_t i;
    memset(&status, 0, sizeof(status));
    if (!record_valid(r)) return;
    status.valid = 1U;
    status.sequence = r->sequence;
    for (i = 0; i < STEER_CAL_AXES; ++i) status.zero[i] = r->zero[i];
}

uint32_t SteerCalibration_IsValid(void) { return status.valid; }

int32_t SteerCalibration_Zero(uint32_t axis)
{
    return axis < STEER_CAL_AXES ? status.zero[axis] : 0;
}

const SteerCalibrationStatus *SteerCalibration_Status(void) { return &status; }

static HAL_StatusTypeDef erase_sector(void)
{
    FLASH_EraseInitTypeDef erase = {0};
    uint32_t error = 0;
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_2;
    erase.Sector = FLASH_SECTOR_7;
    erase.NbSectors = 1;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
    return HAL_FLASHEx_Erase(&erase, &error);
}

HAL_StatusTypeDef SteerCalibration_Save(const int32_t zero[STEER_CAL_AXES])
{
    uint32_t flashword[8] = {0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL,
                             0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL, 0xFFFFFFFFUL};
    CalibrationRecord *r = (CalibrationRecord *)flashword;
    HAL_StatusTypeDef result;
    uint32_t i;
    r->magic = CAL_MAGIC;
    r->format = CAL_FORMAT;
    r->sequence = status.sequence + 1U;
    for (i = 0; i < STEER_CAL_AXES; ++i) r->zero[i] = zero[i];
    r->crc = crc32_bytes((const uint8_t *)r, (uint32_t)offsetof(CalibrationRecord, crc));

    if (HAL_FLASH_Unlock() != HAL_OK) return HAL_ERROR;
    result = erase_sector();
    if (result == HAL_OK)
        result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, CAL_ADDRESS,
                                   (uint32_t)(uintptr_t)flashword);
    (void)HAL_FLASH_Lock();
    if (result == HAL_OK) SteerCalibration_Init();
    return result;
}

HAL_StatusTypeDef SteerCalibration_Clear(void)
{
    HAL_StatusTypeDef result;
    if (HAL_FLASH_Unlock() != HAL_OK) return HAL_ERROR;
    result = erase_sector();
    (void)HAL_FLASH_Lock();
    if (result == HAL_OK) memset(&status, 0, sizeof(status));
    return result;
}
