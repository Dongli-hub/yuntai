#ifndef MSPM0_BOARD_H
#define MSPM0_BOARD_H

#include "main.h"

#define BOARD_CONTROL_PERIOD_MS      5u
#define BOARD_TELEMETRY_PERIOD_MS    20u
#define BOARD_LINK_TIMEOUT_MS        300u

typedef void (*Board_ControlCallback)(void);

/*
 * Development default: keep the CPU out of WFI so low-cost ST-LINK probes can
 * reconnect while the application is running. Set to 1 after debugging is no
 * longer needed and lower idle power is required.
 */
#define BOARD_ENABLE_WFI             0u

void Board_Init(void);
void Board_Tick(void);
void Board_DelayMs(uint32_t ms);
void Board_WaitForTick(void);
void Board_SetControlCallback(Board_ControlCallback callback);
uint8_t Board_MotorEnableSwitch(void);
uint8_t Board_ImuInterruptAsserted(void);

#endif
