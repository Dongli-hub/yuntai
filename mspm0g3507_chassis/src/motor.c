#include "motor.h"
#include "board.h"

#include <math.h>

static volatile int32_t g_encoder_count[2];
static volatile uint32_t g_encoder_events[2];
static int32_t g_encoder_delta[2];
static uint8_t g_encoder_state[2];

static float g_measured_percent[2];
static float g_output_percent[2];
static float g_target_percent[2];
static float g_ramped_percent[2];
static float g_integral_percent[2];
static float g_speed_d_filtered[2];
static float g_brake_percent[2];
static uint16_t g_stall_count[2];
static uint8_t g_stall_flag;
static uint8_t g_hold_on[2];
static float g_hold_duty[2];
static uint8_t g_brake_hold[2];

static const int8_t g_quadrature_delta[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

static void motor_write_pwm(MotorID motor, float command_percent)
{
    uint32_t compare;
    uint32_t in1_compare;
    uint32_t in2_compare;
    float drive_percent =
        command_percent *
        ((motor == MOTOR_LEFT) ? MOTOR_LEFT_DRIVE_SIGN
                               : MOTOR_RIGHT_DRIVE_SIGN);
    float magnitude = fabsf(command_percent);

    if (magnitude > 100.0f) {
        magnitude = 100.0f;
    }
    compare = (uint32_t)((magnitude * MOTOR_PWM_PERIOD) / 100.0f + 0.5f);

    if (drive_percent > 0.0f) {
        /*
         * Same truth as the F103 dual-PWM driver:
         * forward = IN1 PWM, IN2 = 0.
         */
        in1_compare = compare;
        in2_compare = 0u;
    } else if (drive_percent < 0.0f) {
        /* reverse = IN1 = 0, IN2 PWM. */
        in1_compare = 0u;
        in2_compare = compare;
    } else {
        /* Zero target releases both half bridges, matching F103. */
        in1_compare = 0u;
        in2_compare = 0u;
    }

    if (motor == MOTOR_LEFT) {
        DL_Timer_setCaptureCompareValue(
            PWM_LEFT_INST, in2_compare, DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareValue(
            PWM_LEFT_INST, in1_compare, DL_TIMER_CC_1_INDEX);
    } else {
        DL_Timer_setCaptureCompareValue(
            PWM_RIGHT_INST, in2_compare, DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareValue(
            PWM_RIGHT_IN1_INST, in1_compare, DL_TIMER_CC_0_INDEX);
    }
    g_output_percent[motor] = command_percent;
    g_brake_percent[motor] = 0.0f;
}

static void motor_short_brake(MotorID motor, float percent)
{
    if (percent > MOTOR_BRAKE_MAX_PERCENT) {
        percent = MOTOR_BRAKE_MAX_PERCENT;
    }
    if (motor == MOTOR_LEFT) {
        DL_Timer_setCaptureCompareValue(
            PWM_LEFT_INST, (uint32_t)MOTOR_PWM_PERIOD,
            DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareValue(
            PWM_LEFT_INST, (uint32_t)MOTOR_PWM_PERIOD,
            DL_TIMER_CC_1_INDEX);
    } else {
        DL_Timer_setCaptureCompareValue(
            PWM_RIGHT_INST, (uint32_t)MOTOR_PWM_PERIOD,
            DL_TIMER_CC_0_INDEX);
        DL_Timer_setCaptureCompareValue(
            PWM_RIGHT_IN1_INST, (uint32_t)MOTOR_PWM_PERIOD,
            DL_TIMER_CC_0_INDEX);
    }
    g_output_percent[motor] = 0.0f;
    g_brake_percent[motor] = percent;
}

static float motor_feedforward(float percent)
{
    float magnitude = fabsf(percent);
    float offset = MOTOR_FF_BASE_PERCENT;
    float output;

    if (magnitude < 0.0001f) {
        return 0.0f;
    }
    if (magnitude < MOTOR_FF_FADE_PCT) {
        offset *= magnitude / MOTOR_FF_FADE_PCT;
    }
    output = offset + magnitude * MOTOR_FF_SLOPE_PER_PCT;
    return (percent > 0.0f) ? output : -output;
}

static float motor_clamp(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static uint8_t motor_read_pin(uint32_t pin)
{
    return (DL_GPIO_readPins(GPIOB, pin) != 0u) ? 1u : 0u;
}

static void motor_encoder_irq(void)
{
    uint32_t status = DL_GPIO_getEnabledInterruptStatus(
        GPIOB,
        GPIO_ENCODERS_ENC_LEFT_A_PIN | GPIO_ENCODERS_ENC_LEFT_B_PIN |
        GPIO_ENCODERS_ENC_RIGHT_A_PIN | GPIO_ENCODERS_ENC_RIGHT_B_PIN);
    uint8_t current;
    uint8_t index;
    int8_t delta;

    if ((status & (GPIO_ENCODERS_ENC_LEFT_A_PIN |
                   GPIO_ENCODERS_ENC_LEFT_B_PIN)) != 0u) {
        current = (uint8_t)(
            motor_read_pin(GPIO_ENCODERS_ENC_LEFT_A_PIN) |
            (motor_read_pin(GPIO_ENCODERS_ENC_LEFT_B_PIN) << 1));
        index = (uint8_t)((g_encoder_state[MOTOR_LEFT] << 2) | current);
        delta = g_quadrature_delta[index & 0x0Fu];
        g_encoder_count[MOTOR_LEFT] +=
            (int32_t)((float)delta * MOTOR_LEFT_ENC_SIGN);
        g_encoder_state[MOTOR_LEFT] = current;
        g_encoder_events[MOTOR_LEFT]++;
    }
    if ((status & (GPIO_ENCODERS_ENC_RIGHT_A_PIN |
                   GPIO_ENCODERS_ENC_RIGHT_B_PIN)) != 0u) {
        current = (uint8_t)(
            motor_read_pin(GPIO_ENCODERS_ENC_RIGHT_A_PIN) |
            (motor_read_pin(GPIO_ENCODERS_ENC_RIGHT_B_PIN) << 1));
        index = (uint8_t)((g_encoder_state[MOTOR_RIGHT] << 2) | current);
        delta = g_quadrature_delta[index & 0x0Fu];
        g_encoder_count[MOTOR_RIGHT] +=
            (int32_t)((float)delta * MOTOR_RIGHT_ENC_SIGN);
        g_encoder_state[MOTOR_RIGHT] = current;
        g_encoder_events[MOTOR_RIGHT]++;
    }

    DL_GPIO_clearInterruptStatus(GPIOB, status);
}

void GROUP1_IRQHandler(void)
{
    motor_encoder_irq();
}

static void motor_read_encoder_speed(MotorID motor)
{
    int32_t now;
    uint32_t primask;
    float rpm;
    float percent;
    float previous;

    primask = __get_PRIMASK();
    __disable_irq();
    now = g_encoder_count[motor];
    __set_PRIMASK(primask);

    {
        static int32_t last_total[2];
        int32_t delta_ticks = now - last_total[motor];
        last_total[motor] = now;
        g_encoder_delta[motor] = delta_ticks;
    }

    rpm = (float)g_encoder_delta[motor] *
          (60.0f / (MOTOR_ENCODER_CPR * MOTOR_CTRL_DT));
    percent = rpm * 100.0f / MOTOR_RPM_AT_FULL;
    previous = g_measured_percent[motor];
    g_measured_percent[motor] +=
        (percent - g_measured_percent[motor]) * MOTOR_SPEED_FILTER;
    g_speed_d_filtered[motor] +=
        (((g_measured_percent[motor] - previous) / MOTOR_CTRL_DT) -
         g_speed_d_filtered[motor]) * MOTOR_SPEED_D_FILTER;
}

void Motor_Init(void)
{
    uint8_t motor;

    for (motor = 0u; motor < 2u; motor++) {
        g_encoder_count[motor] = 0;
        g_encoder_events[motor] = 0u;
        g_encoder_delta[motor] = 0;
        g_measured_percent[motor] = 0.0f;
        g_output_percent[motor] = 0.0f;
        g_target_percent[motor] = 0.0f;
        g_ramped_percent[motor] = 0.0f;
        g_integral_percent[motor] = 0.0f;
        g_speed_d_filtered[motor] = 0.0f;
        g_brake_percent[motor] = 0.0f;
        g_stall_count[motor] = 0u;
        g_hold_on[motor] = 0u;
        g_hold_duty[motor] = 0.0f;
        g_brake_hold[motor] = 0u;
    }
    g_stall_flag = 0u;
    g_encoder_state[MOTOR_LEFT] = (uint8_t)(
        motor_read_pin(GPIO_ENCODERS_ENC_LEFT_A_PIN) |
        (motor_read_pin(GPIO_ENCODERS_ENC_LEFT_B_PIN) << 1));
    g_encoder_state[MOTOR_RIGHT] = (uint8_t)(
        motor_read_pin(GPIO_ENCODERS_ENC_RIGHT_A_PIN) |
        (motor_read_pin(GPIO_ENCODERS_ENC_RIGHT_B_PIN) << 1));

    motor_write_pwm(MOTOR_LEFT, 0.0f);
    motor_write_pwm(MOTOR_RIGHT, 0.0f);
}

void Motor_SetTargetPercent(MotorID motor, float percent)
{
    float old_abs;
    float new_abs;

    if ((unsigned)motor >= 2u) {
        return;
    }
    if (fabsf(percent) > 0.0001f) {
        g_hold_on[motor] = 0u;
        g_brake_hold[motor] = 0u;
    }
    old_abs = fabsf(g_target_percent[motor]);
    g_target_percent[motor] = motor_clamp(percent, -100.0f, 100.0f);
    new_abs = fabsf(g_target_percent[motor]);
    if ((new_abs < MOTOR_INTEGRAL_RESET_BELOW_PCT) &&
        (old_abs >= MOTOR_INTEGRAL_RESET_BELOW_PCT)) {
        g_integral_percent[motor] = 0.0f;
        g_speed_d_filtered[motor] = 0.0f;
    }
}

void Motor_SetDutyHold(MotorID motor, float duty_percent)
{
    if ((unsigned)motor >= 2u) {
        return;
    }
    g_hold_on[motor] = 1u;
    g_hold_duty[motor] = motor_clamp(duty_percent, -100.0f, 100.0f);
    g_brake_hold[motor] = 0u;
}

void Motor_SetBrakeHold(MotorID motor, uint8_t on)
{
    if ((unsigned)motor >= 2u) {
        return;
    }
    g_brake_hold[motor] = (on != 0u) ? 1u : 0u;
    if (on != 0u) {
        g_target_percent[motor] = 0.0f;
        g_ramped_percent[motor] = 0.0f;
        g_integral_percent[motor] = 0.0f;
        g_speed_d_filtered[motor] = 0.0f;
        g_hold_on[motor] = 0u;
    }
}

void Motor_ControlUpdate(void)
{
    uint8_t motor;
    uint8_t enabled = Board_MotorEnableSwitch();

    if (enabled == 0u) {
        g_stall_flag = 0u;
        for (motor = 0u; motor < 2u; motor++) {
            g_ramped_percent[motor] = 0.0f;
            g_integral_percent[motor] = 0.0f;
            g_speed_d_filtered[motor] = 0.0f;
            motor_write_pwm((MotorID)motor, 0.0f);
        }
        return;
    }

    if ((g_stall_flag != 0u) &&
        (fabsf(g_target_percent[MOTOR_LEFT]) <
         MOTOR_STALL_CLEAR_TARGET_PCT) &&
        (fabsf(g_target_percent[MOTOR_RIGHT]) <
         MOTOR_STALL_CLEAR_TARGET_PCT)) {
        g_stall_flag = 0u;
        g_stall_count[MOTOR_LEFT] = 0u;
        g_stall_count[MOTOR_RIGHT] = 0u;
    }
    if (g_stall_flag != 0u) {
        for (motor = 0u; motor < 2u; motor++) {
            g_ramped_percent[motor] = 0.0f;
            g_integral_percent[motor] = 0.0f;
            g_speed_d_filtered[motor] = 0.0f;
            motor_write_pwm((MotorID)motor, 0.0f);
        }
        return;
    }

    for (motor = 0u; motor < 2u; motor++) {
        float target;
        float feedforward;
        float error;
        float output;
        float next_integral;
        float brake_command;

        motor_read_encoder_speed((MotorID)motor);

        if (g_brake_hold[motor] != 0u) {
            motor_short_brake((MotorID)motor, 100.0f);
            continue;
        }
        if (g_hold_on[motor] != 0u) {
            motor_write_pwm((MotorID)motor, g_hold_duty[motor]);
            continue;
        }

        target = g_ramped_percent[motor];
        if (g_target_percent[motor] > target + MOTOR_TARGET_SLEW) {
            target += MOTOR_TARGET_SLEW;
        } else if (g_target_percent[motor] < target - MOTOR_TARGET_SLEW) {
            target -= MOTOR_TARGET_SLEW;
        } else {
            target = g_target_percent[motor];
        }
        g_ramped_percent[motor] = target;

        if (fabsf(target) < 0.0001f) {
            g_integral_percent[motor] = 0.0f;
            g_speed_d_filtered[motor] = 0.0f;
            g_stall_count[motor] = 0u;
            motor_write_pwm((MotorID)motor, 0.0f);
            continue;
        }

        feedforward = motor_feedforward(target);
        error = target - g_measured_percent[motor];
        next_integral = g_integral_percent[motor] +
                        error * MOTOR_SPEED_KI * MOTOR_CTRL_DT;
        next_integral = motor_clamp(
            next_integral,
            -MOTOR_SPEED_MAX_INT, MOTOR_SPEED_MAX_INT);
        output = feedforward + MOTOR_SPEED_KP * error +
                 next_integral -
                 MOTOR_SPEED_KD * g_speed_d_filtered[motor];

        if (target > 0.0f) {
            if (output > 100.0f) {
                output = 100.0f;
                next_integral = g_integral_percent[motor];
            } else if (output < 0.0f) {
                brake_command = -output;
                if (brake_command >= MOTOR_BRAKE_MIN_PERCENT) {
                    motor_short_brake(
                        (MotorID)motor,
                        fminf(brake_command * MOTOR_BRAKE_GAIN, 100.0f));
                } else {
                    motor_write_pwm((MotorID)motor, 0.0f);
                }
                continue;
            }
        } else {
            if (output < -100.0f) {
                output = -100.0f;
                next_integral = g_integral_percent[motor];
            } else if (output > 0.0f) {
                brake_command = output;
                if (brake_command >= MOTOR_BRAKE_MIN_PERCENT) {
                    motor_short_brake(
                        (MotorID)motor,
                        fminf(brake_command * MOTOR_BRAKE_GAIN, 100.0f));
                } else {
                    motor_write_pwm((MotorID)motor, 0.0f);
                }
                continue;
            }
        }
        g_integral_percent[motor] = next_integral;

        if ((fabsf(output) > fabsf(g_output_percent[motor])) &&
            (fabsf(output - g_output_percent[motor]) > MOTOR_OUT_UP_SLEW)) {
            output = g_output_percent[motor] +
                copysignf(MOTOR_OUT_UP_SLEW, output);
        }
        motor_write_pwm((MotorID)motor, output);

        if ((fabsf(g_measured_percent[motor]) < 2.0f) &&
            (fabsf(target) > 5.0f) &&
            (fabsf(g_integral_percent[motor]) >=
             (MOTOR_SPEED_MAX_INT - 0.1f))) {
            if (g_stall_count[motor] < MOTOR_STALL_TICKS) {
                g_stall_count[motor]++;
            }
            if (g_stall_count[motor] >= MOTOR_STALL_TICKS) {
                g_stall_flag |= (uint8_t)(1u << motor);
            }
        } else {
            g_stall_count[motor] = 0u;
        }
    }
}

void Motor_Stop(void)
{
    Motor_SetTargetPercent(MOTOR_LEFT, 0.0f);
    Motor_SetTargetPercent(MOTOR_RIGHT, 0.0f);
    g_brake_hold[MOTOR_LEFT] = 0u;
    g_brake_hold[MOTOR_RIGHT] = 0u;
    g_hold_on[MOTOR_LEFT] = 0u;
    g_hold_on[MOTOR_RIGHT] = 0u;
    g_integral_percent[MOTOR_LEFT] = 0.0f;
    g_integral_percent[MOTOR_RIGHT] = 0.0f;
    motor_write_pwm(MOTOR_LEFT, 0.0f);
    motor_write_pwm(MOTOR_RIGHT, 0.0f);
}

void Motor_Brake(void)
{
    Motor_SetTargetPercent(MOTOR_LEFT, 0.0f);
    Motor_SetTargetPercent(MOTOR_RIGHT, 0.0f);
    motor_short_brake(MOTOR_LEFT, 100.0f);
    motor_short_brake(MOTOR_RIGHT, 100.0f);
}

float Motor_GetDistanceMeters(MotorID motor)
{
    int32_t count;
    uint32_t primask;

    if ((unsigned)motor >= 2u) {
        return 0.0f;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    count = g_encoder_count[motor];
    __set_PRIMASK(primask);

    return ((float)count / MOTOR_ENCODER_CPR) *
           (6.2831853f * MOTOR_WHEEL_RADIUS_CM / 100.0f);
}

float Motor_GetMeasuredPercent(MotorID motor) {
    return ((unsigned)motor < 2u) ? g_measured_percent[motor] : 0.0f;
}
float Motor_GetOutputPercent(MotorID motor) {
    return ((unsigned)motor < 2u) ? g_output_percent[motor] : 0.0f;
}
float Motor_GetTargetPercent(MotorID motor) {
    return ((unsigned)motor < 2u) ? g_target_percent[motor] : 0.0f;
}
float Motor_GetRampedTargetPercent(MotorID motor) {
    return ((unsigned)motor < 2u) ? g_ramped_percent[motor] : 0.0f;
}
float Motor_GetIntegralPercent(MotorID motor) {
    return ((unsigned)motor < 2u) ? g_integral_percent[motor] : 0.0f;
}
int16_t Motor_GetDeltaCounts(MotorID motor) {
    return ((unsigned)motor < 2u) ? (int16_t)g_encoder_delta[motor] : 0;
}
uint8_t Motor_IsEnabled(void) {
    return Board_MotorEnableSwitch();
}
uint8_t Motor_GetStallFlag(void) {
    return g_stall_flag;
}
