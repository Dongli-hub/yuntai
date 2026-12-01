#ifndef MSPM0_LINE_SENSOR_H
#define MSPM0_LINE_SENSOR_H

#include "main.h"

#define LINE_CH_NUM                 8
#define LINE_ONLINE_TIMEOUT_MS      400u

void LineSensor_Init(void);
void LineSensor_Maintenance(void);
void LineSensor_UartByte(uint8_t byte);
uint8_t LineSensor_GetMask(void);
uint8_t LineSensor_GetRaw(void);
uint8_t LineSensor_IsOnline(void);
uint16_t LineSensor_GetFrameCount(void);
uint16_t LineSensor_GetBadFrameCount(void);
uint32_t LineSensor_GetLastOkTick(void);
uint8_t LineSensor_GetLastFrame(char *out, uint8_t max);
uint8_t LineSensor_PopCount(uint8_t value);

#endif
