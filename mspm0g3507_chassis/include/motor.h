#ifndef MSPM0_MOTOR_H
#define MSPM0_MOTOR_H

#include "main.h"

typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT
} MotorID;

#define MOTOR_CTRL_DT              0.005f
#define MOTOR_PWM_PERIOD           1600.0f
#define MOTOR_ENCODER_CPR          1560.0f
#define MOTOR_RPM_AT_FULL          342.0f
#define MOTOR_WHEEL_DIAMETER_CM    6.7f
#define MOTOR_WHEEL_RADIUS_CM      (MOTOR_WHEEL_DIAMETER_CM * 0.5f)
#define MOTOR_CNT_PER_CM           (MOTOR_ENCODER_CPR / (6.2831853f * MOTOR_WHEEL_RADIUS_CM))

/*
 * Logical wheel-speed convention is identical on both sides: positive means
 * vehicle forward. The right drive assembly is mechanically mirrored, so its
 * PWM polarity and encoder polarity must be inverted as a pair. Inverting only
 * one of them turns the speed loop into positive feedback.
 */
#define MOTOR_LEFT_DRIVE_SIGN      (+1.0f)
#define MOTOR_RIGHT_DRIVE_SIGN     (-1.0f)
#define MOTOR_LEFT_ENC_SIGN        (-1.0f)
#define MOTOR_RIGHT_ENC_SIGN       (+1.0f)

#define MOTOR_SPEED_KP             6.00f
#define MOTOR_SPEED_KI             1.60f
#define MOTOR_SPEED_KD             0.06f
#define MOTOR_SPEED_MAX_INT        100.0f
#define MOTOR_SPEED_FILTER         0.45f
#define MOTOR_SPEED_D_FILTER       0.15f

#define MOTOR_FF_BASE_PERCENT      55.0f
#define MOTOR_FF_SLOPE_PER_PCT     0.45f
#define MOTOR_FF_FADE_PCT          5.0f

#define MOTOR_BRAKE_MAX_PERCENT    100.0f
#define MOTOR_BRAKE_MIN_PERCENT    5.0f
#define MOTOR_BRAKE_GAIN           2.0f
#define MOTOR_STALL_TICKS          400u
#define MOTOR_STALL_CLEAR_TARGET_PCT 0.05f
#define MOTOR_TARGET_SLEW          2.5f
#define MOTOR_OUT_UP_SLEW          1.5f
#define MOTOR_INTEGRAL_RESET_BELOW_PCT 5.0f

void Motor_Init(void);
void Motor_ControlUpdate(void);
void Motor_SetTargetPercent(MotorID motor, float percent);
void Motor_Stop(void);
void Motor_Brake(void);
void Motor_SetDutyHold(MotorID motor, float duty_percent);
void Motor_SetBrakeHold(MotorID motor, uint8_t on);

float Motor_GetDistanceMeters(MotorID motor);
float Motor_GetMeasuredPercent(MotorID motor);
float Motor_GetOutputPercent(MotorID motor);
float Motor_GetTargetPercent(MotorID motor);
float Motor_GetRampedTargetPercent(MotorID motor);
float Motor_GetIntegralPercent(MotorID motor);
int16_t Motor_GetDeltaCounts(MotorID motor);
uint8_t Motor_IsEnabled(void);
uint8_t Motor_GetStallFlag(void);

#endif
