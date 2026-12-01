#include "line_sensor.h"
#include "board.h"

#include <string.h>

#define LS_FRAME_SIZE       64u
#define LS_CMD_RETRY_MS     500u
#define LS_CMD_TIMEOUT_MS   6000u
#define LS_POWER_ON_WAIT_MS 1000u

static const uint8_t g_digital_command[] = "$0,0,1#";
#define LS_CMD_LEN          (sizeof(g_digital_command) - 1u)

static volatile uint8_t  g_mask;
static volatile uint8_t  g_raw_bits;
static volatile uint16_t g_ok_frames;
static volatile uint16_t g_bad_frames;
static volatile uint32_t g_last_ok_tick;

static char    g_frame[LS_FRAME_SIZE];
static uint8_t g_frame_len;
static uint8_t g_in_frame;
static char    g_last_frame[LS_FRAME_SIZE];
static uint8_t g_last_frame_len;
static uint32_t g_last_cmd_tick;
static uint8_t g_cmd_done;

static void line_send_command(void)
{
    uint32_t i;

    for (i = 0u; i < LS_CMD_LEN; i++) {
        DL_UART_Main_transmitDataBlocking(UART_IR_INST,
                                         g_digital_command[i]);
    }
}

static void line_parse_frame(void)
{
    uint8_t i = 0u;
    uint8_t mask = 0u;
    uint8_t raw = 0u;
    const char *p;

    g_frame[g_frame_len] = '\0';
    memcpy(g_last_frame, g_frame, (size_t)g_frame_len + 1u);
    g_last_frame_len = g_frame_len;

    if ((g_frame_len < 3u) || (g_frame[0] != '$')) {
        g_bad_frames++;
        return;
    }
    if (g_frame[1] != 'D') {
        return;
    }

    for (p = g_frame; *p != '\0'; p++) {
        if (*p == ':') {
            p++;
            if (i < LINE_CH_NUM) {
                uint8_t value = (uint8_t)((*p == '1') ? 1u : 0u);
                if (value != 0u) {
                    raw |= (uint8_t)(1u << i);
                }
                /* IR module reports 0 for black line. */
                if (value == 0u) {
                    mask |= (uint8_t)(1u << i);
                }
                i++;
            }
        }
    }

    if (i < LINE_CH_NUM) {
        g_bad_frames++;
        return;
    }

    g_raw_bits = raw;
    g_mask = mask;
    g_last_ok_tick = HAL_GetTick();
    if (g_ok_frames < 0xFFFFu) {
        g_ok_frames++;
    }
}

void LineSensor_UartByte(uint8_t byte)
{
    if (byte == (uint8_t)'$') {
        g_in_frame = 1u;
        g_frame_len = 0u;
    } else if (g_in_frame == 0u) {
        return;
    }

    if (g_frame_len >= (LS_FRAME_SIZE - 1u)) {
        g_in_frame = 0u;
        g_frame_len = 0u;
        g_bad_frames++;
        return;
    }

    g_frame[g_frame_len++] = (char)byte;
    if (byte == (uint8_t)'#') {
        g_in_frame = 0u;
        line_parse_frame();
        g_frame_len = 0u;
    }
}

void LineSensor_Init(void)
{
    g_mask = 0u;
    g_raw_bits = 0u;
    g_ok_frames = 0u;
    g_bad_frames = 0u;
    g_last_ok_tick = 0u;
    g_frame_len = 0u;
    g_in_frame = 0u;
    g_last_frame_len = 0u;
    g_cmd_done = 0u;
    g_last_cmd_tick = HAL_GetTick() - LS_CMD_RETRY_MS;

    Board_DelayMs(LS_POWER_ON_WAIT_MS);
    line_send_command();
    g_last_cmd_tick = HAL_GetTick();
}

void LineSensor_Maintenance(void)
{
    uint32_t now = HAL_GetTick();

    if (g_cmd_done != 0u) {
        return;
    }
    if (g_ok_frames != 0u) {
        g_cmd_done = 1u;
        return;
    }
    if ((uint32_t)(now - g_last_cmd_tick) < LS_CMD_RETRY_MS) {
        return;
    }
    g_last_cmd_tick = now;
    if (now > LS_CMD_TIMEOUT_MS) {
        g_cmd_done = 1u;
        return;
    }
    line_send_command();
}

uint8_t LineSensor_GetMask(void)
{
    return g_mask;
}

uint8_t LineSensor_GetRaw(void)
{
    return g_raw_bits;
}

uint8_t LineSensor_IsOnline(void)
{
    if (g_last_ok_tick == 0u) {
        return 0u;
    }
    return ((uint32_t)(HAL_GetTick() - g_last_ok_tick) <=
            LINE_ONLINE_TIMEOUT_MS) ? 1u : 0u;
}

uint16_t LineSensor_GetFrameCount(void)
{
    return g_ok_frames;
}

uint16_t LineSensor_GetBadFrameCount(void)
{
    return g_bad_frames;
}

uint32_t LineSensor_GetLastOkTick(void)
{
    return g_last_ok_tick;
}

uint8_t LineSensor_GetLastFrame(char *out, uint8_t max_len)
{
    uint8_t n;

    if ((out == NULL) || (max_len == 0u)) {
        return 0u;
    }
    n = g_last_frame_len;
    if (n >= max_len) {
        n = (uint8_t)(max_len - 1u);
    }
    memcpy(out, g_last_frame, n);
    out[n] = '\0';
    return n;
}

uint8_t LineSensor_PopCount(uint8_t value)
{
    uint8_t count = 0u;

    while (value != 0u) {
        count++;
        value = (uint8_t)(value & (uint8_t)(value - 1u));
    }
    return count;
}

void UART_IR_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_IR_INST)) {
    case DL_UART_MAIN_IIDX_RX:
        /*
         * Bound one ISR pass.  A stuck-low RX line must not hold the CPU in
         * this loop forever and starve the control/display main loop.
         */
        for (uint8_t count = 0u;
             (count < 64u) && (!DL_UART_Main_isRXFIFOEmpty(UART_IR_INST));
             count++) {
            LineSensor_UartByte(DL_UART_Main_receiveData(UART_IR_INST));
        }
        break;
    default:
        break;
    }
}
