#include "link.h"

#define LINK_TX_BUFFER_SIZE 128u

static uint8_t g_tx_buffer[LINK_TX_BUFFER_SIZE];
static uint16_t g_tx_head;
static uint16_t g_tx_tail;
static uint16_t g_tx_dropped_frames;

static void link_store_le16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static void link_store_le32(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
    dst[2] = (uint8_t)(value >> 16);
    dst[3] = (uint8_t)(value >> 24);
}

void Link_Init(void)
{
    /*
     * The H723 direction is receive-only in the current integration.  Keeping
     * UART0 RX interrupt disabled prevents a floating/disconnected peer TX
     * line from creating an interrupt storm that starves the main loop.
     */
    DL_UART_Main_disableInterrupt(
        UART_BOARD_INST, DL_UART_MAIN_INTERRUPT_RX);
    while (!DL_UART_Main_isRXFIFOEmpty(UART_BOARD_INST)) {
        (void)DL_UART_Main_receiveData(UART_BOARD_INST);
    }
    g_tx_head = 0u;
    g_tx_tail = 0u;
    g_tx_dropped_frames = 0u;
}

void Link_Poll(void)
{
    while ((g_tx_tail != g_tx_head) &&
           (!DL_UART_isTXFIFOFull(UART_BOARD_INST))) {
        uint8_t byte = g_tx_buffer[g_tx_tail];

        g_tx_tail = (uint16_t)((g_tx_tail + 1u) % LINK_TX_BUFFER_SIZE);
        DL_UART_transmitData(UART_BOARD_INST, byte);
    }
}

void Link_UartByte(uint8_t byte)
{
    /*
     * H723 currently sends no chassis-side commands.  Consume bytes here so a
     * peer reset cannot leave the UART/FIFO in an overrun state.
     */
    (void)byte;
}

void Link_SendBytes(const uint8_t *data, uint16_t length)
{
    uint16_t i;
    uint16_t used;
    uint16_t free_bytes;

    if ((data == NULL) || (length == 0u)) {
        return;
    }
    used = (uint16_t)((g_tx_head + LINK_TX_BUFFER_SIZE - g_tx_tail) %
                      LINK_TX_BUFFER_SIZE);
    free_bytes = (uint16_t)(LINK_TX_BUFFER_SIZE - 1u - used);
    if (length > free_bytes) {
        if (g_tx_dropped_frames < 0xFFFFu) {
            g_tx_dropped_frames++;
        }
        return;
    }
    for (i = 0u; i < length; i++) {
        g_tx_buffer[g_tx_head] = data[i];
        g_tx_head = (uint16_t)((g_tx_head + 1u) % LINK_TX_BUFFER_SIZE);
    }
}

uint16_t Link_Crc16CcittFalse(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint8_t bit;

    while (length-- != 0u) {
        crc ^= (uint16_t)(*data++) << 8;
        for (bit = 0u; bit < 8u; bit++) {
            crc = ((crc & 0x8000u) != 0u)
                ? (uint16_t)(((uint32_t)crc << 1) ^ 0x1021u)
                : (uint16_t)((uint32_t)crc << 1);
        }
    }
    return crc;
}

void Link_SendChassisFrame(uint16_t seq,
                           uint8_t phase,
                           int8_t turn_dir,
                           uint8_t flags,
                           uint8_t distance_zone,
                           int16_t speed_mm_s,
                           int16_t yaw_rate_deci_dps,
                           uint8_t corner_count,
                           uint32_t sample_ms)
{
    uint8_t frame[LINK_CHASSIS_FRAME_SIZE];

    frame[0] = 0xAAu;
    frame[1] = 0x55u;
    frame[2] = LINK_CHASSIS_VERSION;
    frame[3] = LINK_CHASSIS_TYPE;
    link_store_le16(&frame[4], seq);
    frame[6] = phase;
    frame[7] = (uint8_t)turn_dir;
    frame[8] = flags;
    frame[9] = distance_zone;
    link_store_le16(&frame[10], (uint16_t)speed_mm_s);
    link_store_le16(&frame[12], (uint16_t)yaw_rate_deci_dps);
    frame[14] = corner_count;
    frame[15] = 0u;
    link_store_le32(&frame[16], sample_ms);
    link_store_le16(
        &frame[20], Link_Crc16CcittFalse(frame, 20u));
    Link_SendBytes(frame, sizeof(frame));
}

void Link_Printf(const char *format, ...)
{
    (void)format;
}

void UART_BOARD_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(UART_BOARD_INST)) {
    case DL_UART_MAIN_IIDX_RX:
        while (!DL_UART_Main_isRXFIFOEmpty(UART_BOARD_INST)) {
            Link_UartByte(DL_UART_Main_receiveData(UART_BOARD_INST));
        }
        break;
    default:
        break;
    }
}
