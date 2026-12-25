#ifndef LCD_ST7789_H
#define LCD_ST7789_H

#include <stdint.h>
#include <stdbool.h>

// Waveshare Pico-LCD-1.3 (240x240 IPS, ST7789VW, SPI1)
#define LCD_WIDTH        240
#define LCD_HEIGHT       240

#define LCD_SPI_PORT     spi1
#define LCD_SPI_BAUDRATE (31250 * 1000)

#define LCD_PIN_DC       8
#define LCD_PIN_CS       9
#define LCD_PIN_CLK      10
#define LCD_PIN_DIN      11
#define LCD_PIN_RST      12
#define LCD_PIN_BL       13

// Onboard buttons & 5-way joystick (active LOW, internal pull-up)
#define LCD_KEY_A        15
#define LCD_KEY_B        17
#define LCD_KEY_X        19
#define LCD_KEY_Y        21

#define LCD_JOY_UP       2
#define LCD_JOY_DOWN     18
#define LCD_JOY_LEFT     16
#define LCD_JOY_RIGHT    20
#define LCD_JOY_CTRL     3

// RGB565 helper & palette
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((b) & 0xF8) >> 3)))

#define LCD_COL_BG       RGB565(12, 16, 24)
#define LCD_COL_HEADER   RGB565(22, 32, 48)
#define LCD_COL_CARD     RGB565(20, 27, 40)
#define LCD_COL_BORDER   RGB565(56, 74, 102)
#define LCD_COL_TEXT     RGB565(235, 240, 248)
#define LCD_COL_MUTED    RGB565(140, 156, 180)
#define LCD_COL_GREEN    RGB565(46, 213, 115)
#define LCD_COL_AMBER    RGB565(255, 190, 60)
#define LCD_COL_CYAN     RGB565(72, 202, 228)
#define LCD_COL_RED      RGB565(255, 88, 88)
#define LCD_COL_BLACK    0x0000

void lcd_ui_init(void);
void lcd_ui_task(bool usb_mounted);

#endif // LCD_ST7789_H
