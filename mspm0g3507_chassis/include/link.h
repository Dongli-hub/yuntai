#ifndef MSPM0_LINK_H
#define MSPM0_LINK_H

#include "main.h"

#define LINK_CHASSIS_TELEMETRY_PERIOD_MS  20u
#define LINK_CHASSIS_FRAME_SIZE           22u
#define LINK_CHASSIS_VERSION              5u
#define LINK_CHASSIS_TYPE                 0x31u

#define LINK_PHASE_STRAIGHT               0u
#define LINK_PHASE_PRE_TURN               1u
#define LINK_PHASE_TURNING                2u
#define LINK_PHASE_TURN_EXIT              3u
#define LINK_PHASE_FAULT                  4u

#define LINK_DISTANCE_UNKNOWN             0u
#define LINK_DISTANCE_NEAR                1u
#define LINK_DISTANCE_FAR                 2u
#define LINK_DISTANCE_TRANSITION          3u

#define LINK_FLAG_CONTROL_VALID           0x01u
#define LINK_FLAG_TURN_DIR_VALID          0x02u
#define LINK_FLAG_AUTO_TRACKING           0x04u
#define LINK_FLAG_FAULT                   0x08u

void Link_Init(void);
void Link_Poll(void);
void Link_UartByte(uint8_t byte);
void Link_SendBytes(const uint8_t *data, uint16_t len);
uint16_t Link_Crc16CcittFalse(const uint8_t *data, uint16_t len);
void Link_SendChassisFrame(uint16_t seq,
                           uint8_t phase,
                           int8_t turn_dir,
                           uint8_t flags,
                           uint8_t distance_zone,
                           int16_t speed_mm_s,
                           int16_t yaw_rate_deci_dps,
                           uint8_t corner_count,
                           uint32_t sample_ms);
void Link_Printf(const char *format, ...);

#endif
