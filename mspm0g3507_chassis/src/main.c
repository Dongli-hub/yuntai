#include "board.h"
#include "imu.h"
#include "line_sensor.h"
#include "link.h"
#include "motor.h"
#include "oled.h"
#include "track.h"

#include <stdio.h>

static volatile uint32_t g_chassis_oled_refresh_count;

static int32_t rounded_i32(float value)
{
    return (int32_t)(value + ((value >= 0.0f) ? 0.5f : -0.5f));
}

static const char *track_state_name(TrackState state)
{
    switch (state) {
    case TRACK_LINE:      return "LINE";
    case TRACK_PRE_TURN:  return "PRE";
    case TRACK_TURN:      return "TURN";
    case TRACK_REACQUIRE: return "REACQ";
    case TRACK_LOST:      return "LOST";
    case TRACK_STOP:      return "STOP";
    default:              return "?";
    }
}

static void rounded_tenths_string(char *out, size_t size, float value)
{
    int32_t tenths = (int32_t)(value * 10.0f +
                              ((value >= 0.0f) ? 0.5f : -0.5f));
    int32_t absolute = (tenths < 0) ? -tenths : tenths;

    (void)snprintf(out, size, "%s%ld.%ld",
                   (tenths < 0) ? "-" : "",
                   (long)(absolute / 10),
                   (long)(absolute % 10));
}

static void chassis_oled_status(void)
{
    char line[22];
    char yaw[12];
    int speed_mm_s =
        rounded_i32(Track_GetBodyMeasuredMps() * 1000.0f);
    int left_target = rounded_i32(Motor_GetTargetPercent(MOTOR_LEFT));
    int right_target = rounded_i32(Motor_GetTargetPercent(MOTOR_RIGHT));
    int left_output = rounded_i32(Motor_GetOutputPercent(MOTOR_LEFT));
    int right_output = rounded_i32(Motor_GetOutputPercent(MOTOR_RIGHT));
    int left_percent = rounded_i32(Motor_GetMeasuredPercent(MOTOR_LEFT));
    int right_percent = rounded_i32(Motor_GetMeasuredPercent(MOTOR_RIGHT));
    int error_mm = rounded_i32(Track_GetError());

    g_chassis_oled_refresh_count++;
    rounded_tenths_string(yaw, sizeof(yaw), IMU_GetYawDeg());
    (void)snprintf(line, sizeof(line), "RUN:%luS",
                   (unsigned long)(HAL_GetTick() / 1000u));
    OLED_WriteLine(0u, line);
    (void)snprintf(line, sizeof(line), "EN:%s IMU:%s",
                   (Motor_IsEnabled() != 0u) ? "ON" : "OFF",
                   (IMU_IsOnline() != 0u) ? "OK" : "ERR");
    OLED_WriteLine(1u, line);
    (void)snprintf(line, sizeof(line), "LINE:%s F:%lu",
                   (LineSensor_IsOnline() != 0u) ? "OK" : "LOST",
                   (unsigned long)LineSensor_GetFrameCount());
    OLED_WriteLine(2u, line);
    (void)snprintf(line, sizeof(line), "M:%02X R:%02X E:%d",
                   (unsigned int)LineSensor_GetMask(),
                   (unsigned int)LineSensor_GetRaw(), error_mm);
    OLED_WriteLine(3u, line);
    (void)snprintf(line, sizeof(line), "V:%dMM/S M:%d/%d",
                   speed_mm_s, left_percent, right_percent);
    OLED_WriteLine(4u, line);
    (void)snprintf(line, sizeof(line), "T:%d/%d O:%d/%d",
                   left_target, right_target, left_output, right_output);
    OLED_WriteLine(5u, line);
    (void)snprintf(line, sizeof(line), "YAW:%s", yaw);
    OLED_WriteLine(6u, line);
    (void)snprintf(line, sizeof(line), "ST:%s C:%u",
                   track_state_name(Track_GetState()),
                   (unsigned int)Track_GetRouteCornerCount());
    OLED_WriteLine(7u, line);
}

static void chassis_telemetry(void)
{
    static uint16_t sequence;
    TrackState state = Track_GetState();
    int8_t raw_turn_dir = Track_GetTurnDir();
    int8_t turn_dir = 0;
    uint8_t phase;
    uint8_t flags = 0u;
    uint8_t fault;
    uint8_t direction_valid;
    uint8_t turn_exit_active = Track_IsTurnExitActive();
    uint8_t distance_zone = Track_GetDistanceZone();
    uint8_t corner_count = Track_GetRouteCornerCount();
    uint8_t motor_enabled = Motor_IsEnabled();
    uint8_t imu_online = IMU_IsOnline();
    int32_t speed_mm_s;
    int32_t yaw_rate_deci_dps;

    switch (state) {
    case TRACK_LINE:
        phase = (turn_exit_active != 0u)
            ? LINK_PHASE_TURN_EXIT : LINK_PHASE_STRAIGHT;
        break;
    case TRACK_PRE_TURN:
        phase = LINK_PHASE_PRE_TURN;
        break;
    case TRACK_TURN:
        phase = LINK_PHASE_TURNING;
        break;
    case TRACK_REACQUIRE:
        phase = LINK_PHASE_TURN_EXIT;
        break;
    case TRACK_LOST:
    case TRACK_STOP:
    default:
        phase = LINK_PHASE_FAULT;
        break;
    }

    direction_valid =
        ((phase == LINK_PHASE_PRE_TURN) ||
         (phase == LINK_PHASE_TURNING) ||
         (phase == LINK_PHASE_TURN_EXIT)) &&
        ((raw_turn_dir == 1) || (raw_turn_dir == -1));
    if (direction_valid != 0u) {
        turn_dir = raw_turn_dir;
        flags |= LINK_FLAG_TURN_DIR_VALID;
    }

    fault = (uint8_t)(
        (phase == LINK_PHASE_FAULT) ||
        (Motor_GetStallFlag() != 0u) ||
        (imu_online == 0u) ||
        (LineSensor_IsOnline() == 0u) ||
        (((phase == LINK_PHASE_PRE_TURN) ||
          (phase == LINK_PHASE_TURNING) ||
          (phase == LINK_PHASE_TURN_EXIT)) &&
         (direction_valid == 0u)));
    if ((motor_enabled != 0u) && (fault == 0u)) {
        flags |= LINK_FLAG_CONTROL_VALID;
    }
    if (state != TRACK_STOP) {
        flags |= LINK_FLAG_AUTO_TRACKING;
    }
    if (fault != 0u) {
        phase = LINK_PHASE_FAULT;
        flags |= LINK_FLAG_FAULT;
    }

    speed_mm_s = rounded_i32(Track_GetBodyMeasuredMps() * 1000.0f);
    if (speed_mm_s > 32767) speed_mm_s = 32767;
    if (speed_mm_s < -32768) speed_mm_s = -32768;

    yaw_rate_deci_dps = rounded_i32(IMU_GetGyroZDps() * 10.0f);
    if (yaw_rate_deci_dps > 32767) yaw_rate_deci_dps = 32767;
    if (yaw_rate_deci_dps < -32768) yaw_rate_deci_dps = -32768;

    Link_SendChassisFrame(sequence, phase, turn_dir, flags, distance_zone,
                          (int16_t)speed_mm_s,
                          (int16_t)yaw_rate_deci_dps,
                          corner_count, HAL_GetTick());
    sequence++;
}

static void chassis_control_tick(void)
{
    /*
     * Match the F103 control architecture: all time-sensitive control runs
     * from the hardware 1 ms tick every fifth tick, independent of OLED,
     * telemetry and main-loop execution time.
     */
    IMU_Update();
    Track_Update();
    Motor_ControlUpdate();
}

int main(void)
{
    uint32_t last_tick;
    uint32_t last_telemetry_ms;
    uint32_t last_oled_ms;

    Board_Init();
    Link_Init();
    Motor_Init();
    LineSensor_Init();

    if (IMU_Init() != 0u) {
        IMU_CalibrateGyro(500u, 2u);
    }
    OLED_Init();

    Track_Init();
    last_tick = HAL_GetTick();
    last_telemetry_ms = last_tick;
    last_oled_ms = last_tick;
    Board_SetControlCallback(chassis_control_tick);
    chassis_oled_status();

    while (1) {
        uint32_t now;

        Board_WaitForTick();
        now = HAL_GetTick();
        if (now == last_tick) {
            continue;
        }
        last_tick = now;

        Link_Poll();
        LineSensor_Maintenance();

        if ((uint32_t)(now - last_telemetry_ms) >=
            BOARD_TELEMETRY_PERIOD_MS) {
            last_telemetry_ms = now;
            chassis_telemetry();
        }

        if ((uint32_t)(now - last_oled_ms) >= 250u) {
            last_oled_ms = now;
            chassis_oled_status();
        }
    }
}
