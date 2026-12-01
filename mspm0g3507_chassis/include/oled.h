#ifndef MSPM0_OLED_H
#define MSPM0_OLED_H

#include "main.h"

void OLED_Init(void);
void OLED_Select(uint8_t selected);
void OLED_DataMode(uint8_t data_mode);
void OLED_WriteBytes(const uint8_t *data, uint16_t length);
void OLED_Command(uint8_t command);
void OLED_Clear(void);
void OLED_SetCursor(uint8_t page, uint8_t column);
void OLED_WriteLine(uint8_t page, const char *text);

#endif
