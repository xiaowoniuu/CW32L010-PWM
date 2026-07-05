// st7567.h
#ifndef __ST7567_H
#define __ST7567_H

#include "cw32l010.h"
#include "cw32l010_gpio.h"
#include "cw32l010_spi.h"
#include "system_cw32l010.h"
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdio.h>

// 屏幕尺寸定义 - 根据图片信息
#define LCD_WIDTH   128
#define LCD_HEIGHT  64
#define LCD_PAGES   (LCD_HEIGHT / 8)

// 颜色定义
#define COLOR_BLACK 1
#define COLOR_WHITE 0

// 引脚分配（硬件SPI，CW32L010）
// PB00 = SCK  (SPI1硬件SCK，AF3复用)
// PB01 = D/C  (GPIO软件控制)
// PB02 = RST  (GPIO软件控制)
// PB03 = MOSI (SPI1硬件MOSI，AF3复用)
// PA06 = CS   (GPIO软件控制)
#define LCD_CS_PORT    CW_GPIOA
#define LCD_CS_PIN     GPIO_PIN_6    // CS引脚 (PA06)

#define LCD_RST_PORT   CW_GPIOB
#define LCD_RST_PIN    GPIO_PIN_2    // RST引脚 (PB02)

#define LCD_DC_PORT    CW_GPIOB      // D/C引脚
#define LCD_DC_PIN     GPIO_PIN_1

#define LCD_SCK_PORT   CW_GPIOB      // SCK引脚 (PB00，硬件SPI复用)
#define LCD_SCK_PIN    GPIO_PIN_0

#define LCD_MOSI_PORT  CW_GPIOB      // MOSI引脚 (PB03，硬件SPI复用)
#define LCD_MOSI_PIN   GPIO_PIN_3

// 添加调试支持
#define LCD_DEBUG      0
#if LCD_DEBUG
    #define LCD_DEBUG_MSG(...) printf(__VA_ARGS__)
#else
    #define LCD_DEBUG_MSG(...)
#endif

// 函数宏定义 - CS/RST/DC 由GPIO软件控制
#define LCD_CS_LOW()     GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_Pin_RESET)
#define LCD_CS_HIGH()    GPIO_WritePin(LCD_CS_PORT, LCD_CS_PIN, GPIO_Pin_SET)
#define LCD_RST_LOW()    GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_Pin_RESET)
#define LCD_RST_HIGH()   GPIO_WritePin(LCD_RST_PORT, LCD_RST_PIN, GPIO_Pin_SET)
#define LCD_DC_LOW()     GPIO_WritePin(LCD_DC_PORT, LCD_DC_PIN, GPIO_Pin_RESET)
#define LCD_DC_HIGH()    GPIO_WritePin(LCD_DC_PORT, LCD_DC_PIN, GPIO_Pin_SET)
// SCK(PB00) 和 MOSI(PB03) 由硬件SPI控制，无需GPIO宏

// 基本驱动函数
void LCD_Init(void);
void LCD_Reset(void);
void LCD_Clear(void);
void LCD_Update(void);
void LCD_UpdateRegion(uint8_t page, uint8_t col, uint8_t pages, uint8_t cols);
void LCD_SetContrast(uint8_t contrast);
void LCD_DrawPixel(int16_t x, int16_t y, uint8_t color);
void LCD_InvertDisplay(bool invert);
void LCD_SetPower(bool on);
void LCD_SetDisplayStartLine(uint8_t line);
void LCD_SetDisplayReverse(bool reverse);

// 绘图函数
void LCD_DrawHLine(uint8_t x, uint8_t y, uint8_t w, uint8_t color);
void LCD_DrawVLine(uint8_t x, uint8_t y, uint8_t h, uint8_t color);
void LCD_DrawLine(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t color);
void LCD_DrawRectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color);
void LCD_FillRectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color);
void LCD_DrawCircle(uint8_t x0, uint8_t y0, uint8_t r, uint8_t color);
void LCD_FillCircle(uint8_t x0, uint8_t y0, uint8_t r, uint8_t color);

// 文本显示函数
void LCD_DrawChar5x7(uint8_t x, uint8_t y, char ch, uint8_t color);
void LCD_DrawString5x7(uint8_t x, uint8_t y, const char *str, uint8_t color);
void LCD_DrawChar8x16(uint8_t x, uint8_t y, char ch, uint8_t color);
void LCD_DrawString8x16(uint8_t x, uint8_t y, const char *str, uint8_t color);

// 汉字显示函数
void LCD_DrawChinese(uint8_t x, uint8_t y, const uint8_t *font,
                     uint8_t width, uint8_t height, uint8_t color);
void LCD_DrawChineseString(uint8_t x, uint8_t y, const char *str,
                          const uint8_t *font_lib, uint8_t width,
                          uint8_t height, uint8_t char_count, uint8_t color);

// 图形函数
void LCD_DrawBitmap(uint8_t x, uint8_t y, uint8_t width, uint8_t height,
                   const uint8_t *bitmap, uint8_t color);

// 缓冲区操作
uint8_t* LCD_GetBuffer(void);
uint32_t LCD_GetBufferSize(void);

// 测试函数
void LCD_TestPattern(void);
void LCD_TestAll(void);

#endif /* __ST7567_H */
