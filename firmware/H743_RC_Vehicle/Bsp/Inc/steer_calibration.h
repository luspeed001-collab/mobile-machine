#ifndef STEER_CALIBRATION_H
#define STEER_CALIBRATION_H

#include "stm32h7xx_hal.h"

#define STEER_CAL_AXES 4U

typedef struct {
    uint32_t valid;
    uint32_t sequence;
    int32_t zero[STEER_CAL_AXES];
} SteerCalibrationStatus;

void SteerCalibration_Init(void);
uint32_t SteerCalibration_IsValid(void);
int32_t SteerCalibration_Zero(uint32_t axis);
const SteerCalibrationStatus *SteerCalibration_Status(void);
HAL_StatusTypeDef SteerCalibration_Save(const int32_t zero[STEER_CAL_AXES]);
HAL_StatusTypeDef SteerCalibration_Clear(void);

#endif
