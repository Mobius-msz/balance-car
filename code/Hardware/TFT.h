#ifndef __TFT_H
#define __TFT_H

#include <stdint.h>

/*常用颜色（RGB565）*/
#define TFT_BLACK		0x0000
#define TFT_WHITE		0xFFFF
#define TFT_RED			0xF800
#define TFT_GREEN		0x07E0
#define TFT_BLUE		0x001F
#define TFT_YELLOW		0xFFE0
#define TFT_CYAN		0x07FF
#define TFT_MAGENTA		0xF81F
#define TFT_GRAY		0x7BEF
#define TFT_ORANGE		0xFD20

void TFT_Init(void);
void TFT_Clear(uint16_t Color);
void TFT_ShowString(uint16_t x, uint16_t y, char *String, uint16_t Color, uint8_t Size);
void TFT_ShowNum(uint16_t x, uint16_t y, int32_t Number, uint8_t Len, uint16_t Color, uint8_t Size);
void TFT_ShowFloatNum(uint16_t x, uint16_t y, float Number, uint8_t IntLen, uint8_t DecLen, uint16_t Color, uint8_t Size);

#endif

