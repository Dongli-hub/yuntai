#ifndef MSPM0_IMU_H
#define MSPM0_IMU_H

#include "main.h"

#define IMU_GYRO_Z_SIGN             (+1.0f)

uint8_t IMU_Init(void);
void IMU_CalibrateGyro(uint16_t samples, uint32_t sample_period_ms);
void IMU_Update(void);
void IMU_TrimBias(void);
float IMU_GetYawDeg(void);
float IMU_GetGyroZDps(void);
void IMU_ResetYaw(void);
uint8_t IMU_IsOnline(void);
uint8_t IMU_GetWhoAmI(void);
uint8_t IMU_IsExpected(void);
uint8_t IMU_GetAddress(void);
uint8_t IMU_BusCheck(void);
uint8_t IMU_ProbeBus(uint8_t *list, uint8_t max_count);
uint16_t IMU_GetErrorCount(void);

#endif
