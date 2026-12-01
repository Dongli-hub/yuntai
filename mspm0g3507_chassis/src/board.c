#include "board.h"

static volatile uint32_t g_tick_ms;
static volatile uint8_t g_control_divider;
static Board_ControlCallback g_control_callback;
static uint8_t g_motor_enable_state;
static uint8_t g_motor_enable_raw;
static uint8_t g_motor_enable_count;
static uint32_t g_motor_enable_tick;

uint32_t HAL_GetTick(void)
{
    return g_tick_ms;
}

void Board_Tick(void)
{
    g_tick_ms++;
    if (g_control_callback != NULL) {
        g_control_divider++;
        if (g_control_divider >= BOARD_CONTROL_PERIOD_MS) {
            g_control_divider = 0u;
            g_control_callback();
        }
    }
}

void Board_SetControlCallback(Board_ControlCallback callback)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_control_callback = callback;
    g_control_divider = 0u;
    __set_PRIMASK(primask);
}

void Board_DelayMs(uint32_t ms)
{
    uint32_t start = g_tick_ms;

    while ((uint32_t)(g_tick_ms - start) < ms) {
#if BOARD_ENABLE_WFI
        __WFI();
#else
        __NOP();
#endif
    }
}

void Board_WaitForTick(void)
{
#if BOARD_ENABLE_WFI
    __WFI();
#else
    __NOP();
#endif
}

void Board_Init(void)
{
    SYSCFG_DL_init();

    g_tick_ms = 0u;
    (void)SysTick_Config(CPUCLK_FREQ / 1000u);

    DL_Timer_startCounter(PWM_LEFT_INST);
    DL_Timer_startCounter(PWM_RIGHT_INST);
    DL_Timer_startCounter(PWM_RIGHT_IN1_INST);

    NVIC_ClearPendingIRQ(GPIO_ENCODERS_INT_IRQN);
    NVIC_EnableIRQ(GPIO_ENCODERS_INT_IRQN);
    /*
     * UART0 is chassis telemetry TX to H723.  Its RX interrupt must remain
     * disabled: an unpowered/floating H723 TX line is otherwise able to keep
     * the CPU inside the RX ISR and freeze OLED, switch polling and control.
     */
    DL_UART_Main_disableInterrupt(
        UART_BOARD_INST, DL_UART_MAIN_INTERRUPT_RX);
    NVIC_DisableIRQ(UART_BOARD_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_BOARD_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(UART_IR_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_IR_INST_INT_IRQN);

    g_motor_enable_raw =
        (DL_GPIO_readPins(GPIOA, GPIO_BOARD_IN_MOTOR_ENABLE_PIN) == 0u)
        ? 1u : 0u;
    g_motor_enable_state = g_motor_enable_raw;
    g_motor_enable_count = 4u;
    g_motor_enable_tick = 0u;
}

uint8_t Board_MotorEnableSwitch(void)
{
    uint32_t now = g_tick_ms;

    if (now != g_motor_enable_tick) {
        uint8_t raw;

        g_motor_enable_tick = now;
        /* Schematic: PA16 is pulled up; switch closed to GND enables. */
        raw = (DL_GPIO_readPins(
                   GPIOA, GPIO_BOARD_IN_MOTOR_ENABLE_PIN) == 0u)
            ? 1u : 0u;
        if (raw == g_motor_enable_raw) {
            if (g_motor_enable_count < 255u) {
                g_motor_enable_count++;
            }
        } else {
            g_motor_enable_raw = raw;
            g_motor_enable_count = 0u;
        }
        if (g_motor_enable_count >= 4u) {
            g_motor_enable_state = g_motor_enable_raw;
        }
    }
    return g_motor_enable_state;
}

uint8_t Board_ImuInterruptAsserted(void)
{
    return (DL_GPIO_readPins(GPIOA, GPIO_BOARD_IN_IMU_INT_PIN) != 0u)
        ? 1u : 0u;
}

void SysTick_Handler(void)
{
    Board_Tick();
}
