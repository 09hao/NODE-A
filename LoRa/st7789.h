#ifndef __ST7789_H__
#define __ST7789_H__

#include "stm32f1xx_hal.h"

// Kích thước màn
#define ST7789_WIDTH   240
#define ST7789_HEIGHT  240

// Map chân theo CubeMX: CS = PB5, DC = PB4, RST = PB3
#define ST7789_CS_GPIO_Port   GPIOB
#define ST7789_CS_Pin         GPIO_PIN_5

#define ST7789_DC_GPIO_Port   GPIOB
#define ST7789_DC_Pin         GPIO_PIN_6

#define ST7789_RST_GPIO_Port  GPIOB
#define ST7789_RST_Pin        GPIO_PIN_7

// Một số màu RGB565
#define COLOR_BLACK   0x0000
#define COLOR_BLUE    0x001F
#define COLOR_RED     0xF800
#define COLOR_GREEN   0x07E0
#define COLOR_CYAN    0x07FF
#define COLOR_MAGENTA 0xF81F
#define COLOR_YELLOW  0xFFE0
#define COLOR_WHITE   0xFFFF

void ST7789_Init(void);
void ST7789_FillScreen(uint16_t color);
void ST7789_FillRect(uint16_t x, uint16_t y,
                     uint16_t w, uint16_t h,
                     uint16_t color);
void ST7789_DrawPixel(uint16_t x, uint16_t y, uint16_t color);

// Hàm vẽ text 5x7 (scale >=1)
void ST7789_DrawChar(uint16_t x, uint16_t y, char ch,
                     uint16_t fg, uint16_t bg,
                     uint8_t scale);
void ST7789_DrawString(uint16_t x, uint16_t y, const char *str,
                       uint16_t fg, uint16_t bg,
                       uint8_t scale);

#endif
