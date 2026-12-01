#include "oled.h"

#include "board.h"

static void oled_sclk(uint8_t high)
{
    if (high != 0u) {
        DL_GPIO_setPins(GPIOB, GPIO_OLED_OLED_SCLK_PIN);
    } else {
        DL_GPIO_clearPins(GPIOB, GPIO_OLED_OLED_SCLK_PIN);
    }
}

static void oled_mosi(uint8_t high)
{
    if (high != 0u) {
        DL_GPIO_setPins(GPIOB, GPIO_OLED_OLED_MOSI_PIN);
    } else {
        DL_GPIO_clearPins(GPIOB, GPIO_OLED_OLED_MOSI_PIN);
    }
}

static void oled_write_spi_byte(uint8_t value)
{
    uint8_t bit;

    for (bit = 0u; bit < 8u; bit++) {
        oled_mosi((uint8_t)((value & 0x80u) != 0u));
        value <<= 1;
        delay_cycles(4u);
        oled_sclk(1u);
        delay_cycles(4u);
        oled_sclk(0u);
    }
}

/*
 * The fitted six-pin OLED exposes GND/VCC/SCL/SDA/RES/DC and has no CS pin.
 * PB10 is therefore wired to OLED RESET, not chip select.  Keep the reset
 * line high during all transfers; asserting it during every byte prevents
 * the display controller from ever starting.
 */
static void oled_reset(uint8_t asserted)
{
    if (asserted != 0u) {
        DL_GPIO_clearPins(GPIOB, GPIO_OLED_OLED_CS_PIN);
    } else {
        DL_GPIO_setPins(GPIOB, GPIO_OLED_OLED_CS_PIN);
    }
}

void OLED_Select(uint8_t selected)
{
    (void)selected;
    oled_reset(0u);
}

void OLED_DataMode(uint8_t data_mode)
{
    if (data_mode != 0u) {
        DL_GPIO_setPins(GPIOA, GPIO_OLED_OLED_DC_PIN);
    } else {
        DL_GPIO_clearPins(GPIOA, GPIO_OLED_OLED_DC_PIN);
    }
}

void OLED_WriteBytes(const uint8_t *data, uint16_t length)
{
    uint16_t i;

    if (data == NULL) {
        return;
    }
    for (i = 0u; i < length; i++) {
        oled_write_spi_byte(data[i]);
    }
}

void OLED_Command(uint8_t command)
{
    OLED_DataMode(0u);
    OLED_Select(1u);
    OLED_WriteBytes(&command, 1u);
    OLED_Select(0u);
}

void OLED_Init(void)
{
    static const uint8_t init_commands[] = {
        0xAEu,
        0xD5u, 0x80u,
        0xA8u, 0x3Fu,
        0xD3u, 0x00u,
        0x40u,
        0x8Du, 0x14u,
        0x20u, 0x00u,
        0xA1u,
        0xC8u,
        0xDAu, 0x12u,
        0x81u, 0xCFu,
        0xD9u, 0xF1u,
        0xDBu, 0x40u,
        0xA4u,
        0xA6u,
        0x2Eu,
        0xAFu
    };
    uint16_t i;

    oled_reset(1u);
    Board_DelayMs(10u);
    oled_reset(0u);
    OLED_DataMode(0u);
    Board_DelayMs(20u);
    for (i = 0u; i < sizeof(init_commands); i++) {
        OLED_Command(init_commands[i]);
    }
    OLED_Clear();
}

void OLED_Clear(void)
{
    uint8_t zeroes[128] = {0};
    uint8_t page;

    for (page = 0u; page < 8u; page++) {
        OLED_Command((uint8_t)(0xB0u | page));
        OLED_Command(0x00u);
        OLED_Command(0x10u);
        OLED_DataMode(1u);
        OLED_Select(1u);
        OLED_WriteBytes(zeroes, sizeof(zeroes));
        OLED_Select(0u);
    }
}

void OLED_SetCursor(uint8_t page, uint8_t column)
{
    if ((page >= 8u) || (column >= 128u)) {
        return;
    }
    OLED_Command((uint8_t)(0xB0u | page));
    OLED_Command((uint8_t)(column & 0x0Fu));
    OLED_Command((uint8_t)(0x10u | (column >> 4)));
}

static void oled_glyph(char character, uint8_t glyph[5])
{
    const uint8_t *source = NULL;
    static const uint8_t digits[10][5] = {
        {0x3Eu, 0x51u, 0x49u, 0x45u, 0x3Eu},
        {0x00u, 0x42u, 0x7Fu, 0x40u, 0x00u},
        {0x42u, 0x61u, 0x51u, 0x49u, 0x46u},
        {0x21u, 0x41u, 0x45u, 0x4Bu, 0x31u},
        {0x18u, 0x14u, 0x12u, 0x7Fu, 0x10u},
        {0x27u, 0x45u, 0x45u, 0x45u, 0x39u},
        {0x3Cu, 0x4Au, 0x49u, 0x49u, 0x30u},
        {0x01u, 0x71u, 0x09u, 0x05u, 0x03u},
        {0x36u, 0x49u, 0x49u, 0x49u, 0x36u},
        {0x06u, 0x49u, 0x49u, 0x29u, 0x1Eu}
    };
    static const uint8_t letters[26][5] = {
        {0x7Eu, 0x11u, 0x11u, 0x11u, 0x7Eu},
        {0x7Fu, 0x49u, 0x49u, 0x49u, 0x36u},
        {0x3Eu, 0x41u, 0x41u, 0x41u, 0x22u},
        {0x7Fu, 0x41u, 0x41u, 0x22u, 0x1Cu},
        {0x7Fu, 0x49u, 0x49u, 0x49u, 0x41u},
        {0x7Fu, 0x09u, 0x09u, 0x09u, 0x01u},
        {0x3Eu, 0x41u, 0x49u, 0x49u, 0x7Au},
        {0x7Fu, 0x08u, 0x08u, 0x08u, 0x7Fu},
        {0x00u, 0x41u, 0x7Fu, 0x41u, 0x00u},
        {0x20u, 0x40u, 0x41u, 0x3Fu, 0x01u},
        {0x7Fu, 0x08u, 0x14u, 0x22u, 0x41u},
        {0x7Fu, 0x40u, 0x40u, 0x40u, 0x40u},
        {0x7Fu, 0x02u, 0x0Cu, 0x02u, 0x7Fu},
        {0x7Fu, 0x04u, 0x08u, 0x10u, 0x7Fu},
        {0x3Eu, 0x41u, 0x41u, 0x41u, 0x3Eu},
        {0x7Fu, 0x09u, 0x09u, 0x09u, 0x06u},
        {0x3Eu, 0x41u, 0x51u, 0x21u, 0x5Eu},
        {0x7Fu, 0x09u, 0x19u, 0x29u, 0x46u},
        {0x46u, 0x49u, 0x49u, 0x49u, 0x31u},
        {0x01u, 0x01u, 0x7Fu, 0x01u, 0x01u},
        {0x3Fu, 0x40u, 0x40u, 0x40u, 0x3Fu},
        {0x1Fu, 0x20u, 0x40u, 0x20u, 0x1Fu},
        {0x7Fu, 0x20u, 0x18u, 0x20u, 0x7Fu},
        {0x63u, 0x14u, 0x08u, 0x14u, 0x63u},
        {0x07u, 0x08u, 0x70u, 0x08u, 0x07u},
        {0x61u, 0x51u, 0x49u, 0x45u, 0x43u}
    };
    uint8_t i;

    if ((character >= 'a') && (character <= 'z')) {
        character = (char)(character - 'a' + 'A');
    }
    if ((character >= '0') && (character <= '9')) {
        source = digits[character - '0'];
    } else if ((character >= 'A') && (character <= 'Z')) {
        source = letters[character - 'A'];
    }

    if (source != NULL) {
        for (i = 0u; i < 5u; i++) {
            glyph[i] = source[i];
        }
        return;
    }

    switch (character) {
    case '.':
        glyph[0] = 0x00u; glyph[1] = 0x60u; glyph[2] = 0x60u;
        glyph[3] = 0x00u; glyph[4] = 0x00u;
        break;
    case ':':
        glyph[0] = 0x00u; glyph[1] = 0x36u; glyph[2] = 0x36u;
        glyph[3] = 0x00u; glyph[4] = 0x00u;
        break;
    case '-':
        glyph[0] = 0x08u; glyph[1] = 0x08u; glyph[2] = 0x08u;
        glyph[3] = 0x08u; glyph[4] = 0x08u;
        break;
    case '+':
        glyph[0] = 0x08u; glyph[1] = 0x08u; glyph[2] = 0x3Eu;
        glyph[3] = 0x08u; glyph[4] = 0x08u;
        break;
    case '/':
        glyph[0] = 0x20u; glyph[1] = 0x10u; glyph[2] = 0x08u;
        glyph[3] = 0x04u; glyph[4] = 0x02u;
        break;
    case '%':
        glyph[0] = 0x23u; glyph[1] = 0x13u; glyph[2] = 0x08u;
        glyph[3] = 0x64u; glyph[4] = 0x62u;
        break;
    case '_':
        glyph[0] = 0x40u; glyph[1] = 0x40u; glyph[2] = 0x40u;
        glyph[3] = 0x40u; glyph[4] = 0x40u;
        break;
    case ' ':
    default:
        glyph[0] = 0x00u; glyph[1] = 0x00u; glyph[2] = 0x00u;
        glyph[3] = 0x00u; glyph[4] = 0x00u;
        break;
    }
}

void OLED_WriteLine(uint8_t page, const char *text)
{
    uint8_t glyph[5];
    uint8_t blank = 0u;
    uint8_t count = 0u;

    if ((page >= 8u) || (text == NULL)) {
        return;
    }
    OLED_SetCursor(page, 0u);
    OLED_DataMode(1u);
    OLED_Select(1u);
    while (count < 21u) {
        oled_glyph((*text != '\0') ? *text : ' ', glyph);
        OLED_WriteBytes(glyph, sizeof(glyph));
        OLED_WriteBytes(&blank, 1u);
        if (*text != '\0') {
            text++;
        }
        count++;
    }
    OLED_Select(0u);
}
