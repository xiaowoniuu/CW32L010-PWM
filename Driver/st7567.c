#include "st7567.h"
#include <stdlib.h>   // abs()

// 简单毫秒延时 (基于 FirmwareDelay，@48MHz 需校准)
static void delay1ms(uint32_t ms)
{
    while (ms--) {
        FirmwareDelay(12000);   // ~1ms @ 48MHz，根据实际主频校准
    }
}

// 显示缓冲区
static uint8_t framebuffer[LCD_PAGES][LCD_WIDTH];

// 5x7 ASCII字模（完整ASCII 32-127）
static const uint8_t font_5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00},   // 32: 空格
    {0x00, 0x00, 0x5F, 0x00, 0x00},   // 33: !
    {0x00, 0x07, 0x00, 0x07, 0x00},   // 34: "
    {0x14, 0x7F, 0x14, 0x7F, 0x14},   // 35: #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12},   // 36: $
    {0x23, 0x13, 0x08, 0x64, 0x62},   // 37: %
    {0x36, 0x49, 0x55, 0x22, 0x50},   // 38: &
    {0x00, 0x05, 0x03, 0x00, 0x00},   // 39: '
    {0x00, 0x1C, 0x22, 0x41, 0x00},   // 40: (
    {0x00, 0x41, 0x22, 0x1C, 0x00},   // 41: )
    {0x14, 0x08, 0x3E, 0x08, 0x14},   // 42: *
    {0x08, 0x08, 0x3E, 0x08, 0x08},   // 43: +
    {0x00, 0x50, 0x30, 0x00, 0x00},   // 44: ,
    {0x08, 0x08, 0x08, 0x08, 0x08},   // 45: -
    {0x00, 0x60, 0x60, 0x00, 0x00},   // 46: .
    {0x20, 0x10, 0x08, 0x04, 0x02},   // 47: /
    {0x3E, 0x51, 0x49, 0x45, 0x3E},   // 48: 0
    {0x00, 0x42, 0x7F, 0x40, 0x00},   // 49: 1
    {0x42, 0x61, 0x51, 0x49, 0x46},   // 50: 2
    {0x21, 0x41, 0x45, 0x4B, 0x31},   // 51: 3
    {0x18, 0x14, 0x12, 0x7F, 0x10},   // 52: 4
    {0x27, 0x45, 0x45, 0x45, 0x39},   // 53: 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30},   // 54: 6
    {0x01, 0x71, 0x09, 0x05, 0x03},   // 55: 7
    {0x36, 0x49, 0x49, 0x49, 0x36},   // 56: 8
    {0x06, 0x49, 0x49, 0x29, 0x1E},   // 57: 9
    {0x00, 0x36, 0x36, 0x00, 0x00},   // 58: :
    {0x00, 0x56, 0x36, 0x00, 0x00},   // 59: ;
    {0x08, 0x14, 0x22, 0x41, 0x00},   // 60: <
    {0x14, 0x14, 0x14, 0x14, 0x14},   // 61: =
    {0x00, 0x41, 0x22, 0x14, 0x08},   // 62: >
    {0x02, 0x01, 0x51, 0x09, 0x06},   // 63: ?
    {0x32, 0x49, 0x79, 0x41, 0x3E},   // 64: @
    {0x7E, 0x11, 0x11, 0x11, 0x7E},   // 65: A
    {0x7F, 0x49, 0x49, 0x49, 0x36},   // 66: B
    {0x3E, 0x41, 0x41, 0x41, 0x22},   // 67: C
    {0x7F, 0x41, 0x41, 0x22, 0x1C},   // 68: D
    {0x7F, 0x49, 0x49, 0x49, 0x41},   // 69: E
    {0x7F, 0x09, 0x09, 0x09, 0x01},   // 70: F
    {0x3E, 0x41, 0x49, 0x49, 0x7A},   // 71: G
    {0x7F, 0x08, 0x08, 0x08, 0x7F},   // 72: H
    {0x00, 0x41, 0x7F, 0x41, 0x00},   // 73: I
    {0x20, 0x40, 0x41, 0x3F, 0x01},   // 74: J
    {0x7F, 0x08, 0x14, 0x22, 0x41},   // 75: K
    {0x7F, 0x40, 0x40, 0x40, 0x40},   // 76: L
    {0x7F, 0x02, 0x0C, 0x02, 0x7F},   // 77: M
    {0x7F, 0x04, 0x08, 0x10, 0x7F},   // 78: N
    {0x3E, 0x41, 0x41, 0x41, 0x3E},   // 79: O
    {0x7F, 0x09, 0x09, 0x09, 0x06},   // 80: P
    {0x3E, 0x41, 0x51, 0x21, 0x5E},   // 81: Q
    {0x7F, 0x09, 0x19, 0x29, 0x46},   // 82: R
    {0x46, 0x49, 0x49, 0x49, 0x31},   // 83: S
    {0x01, 0x01, 0x7F, 0x01, 0x01},   // 84: T
    {0x3F, 0x40, 0x40, 0x40, 0x3F},   // 85: U
    {0x1F, 0x20, 0x40, 0x20, 0x1F},   // 86: V
    {0x3F, 0x40, 0x38, 0x40, 0x3F},   // 87: W
    {0x63, 0x14, 0x08, 0x14, 0x63},   // 88: X
    {0x07, 0x08, 0x70, 0x08, 0x07},   // 89: Y
    {0x61, 0x51, 0x49, 0x45, 0x43},   // 90: Z
    {0x00, 0x7F, 0x41, 0x41, 0x00},   // 91: [
    {0x02, 0x04, 0x08, 0x10, 0x20},   // 92: backslash
    {0x00, 0x41, 0x41, 0x7F, 0x00},   // 93: ]
    {0x04, 0x02, 0x01, 0x02, 0x04},   // 94: ^
    {0x40, 0x40, 0x40, 0x40, 0x40},   // 95: _
    {0x00, 0x01, 0x02, 0x04, 0x00},   // 96: `
    {0x20, 0x54, 0x54, 0x54, 0x78},   // 97: a
    {0x7F, 0x48, 0x44, 0x44, 0x38},   // 98: b
    {0x38, 0x44, 0x44, 0x44, 0x20},   // 99: c
    {0x38, 0x44, 0x44, 0x48, 0x7F},   // 100: d
    {0x38, 0x54, 0x54, 0x54, 0x18},   // 101: e
    {0x08, 0x7E, 0x09, 0x01, 0x02},   // 102: f
    {0x0C, 0x52, 0x52, 0x52, 0x3E},   // 103: g
    {0x7F, 0x08, 0x04, 0x04, 0x78},   // 104: h
    {0x00, 0x44, 0x7D, 0x40, 0x00},   // 105: i
    {0x20, 0x40, 0x44, 0x3D, 0x00},   // 106: j
    {0x7F, 0x10, 0x28, 0x44, 0x00},   // 107: k
    {0x00, 0x41, 0x7F, 0x40, 0x00},   // 108: l
    {0x7C, 0x04, 0x18, 0x04, 0x78},   // 109: m
    {0x7C, 0x08, 0x04, 0x04, 0x78},   // 110: n
    {0x38, 0x44, 0x44, 0x44, 0x38},   // 111: o
    {0x7C, 0x14, 0x14, 0x14, 0x08},   // 112: p
    {0x08, 0x14, 0x14, 0x18, 0x7C},   // 113: q
    {0x7C, 0x08, 0x04, 0x04, 0x08},   // 114: r
    {0x48, 0x54, 0x54, 0x54, 0x20},   // 115: s
    {0x04, 0x3F, 0x44, 0x40, 0x20},   // 116: t
    {0x3C, 0x40, 0x40, 0x20, 0x7C},   // 117: u
    {0x1C, 0x20, 0x40, 0x20, 0x1C},   // 118: v
    {0x3C, 0x40, 0x30, 0x40, 0x3C},   // 119: w
    {0x44, 0x28, 0x10, 0x28, 0x44},   // 120: x
    {0x0C, 0x50, 0x50, 0x50, 0x3C},   // 121: y
    {0x44, 0x64, 0x54, 0x4C, 0x44},   // 122: z
    {0x00, 0x08, 0x36, 0x41, 0x00},   // 123: {
    {0x00, 0x00, 0x7F, 0x00, 0x00},   // 124: |
    {0x00, 0x41, 0x36, 0x08, 0x00},   // 125: }
    {0x10, 0x08, 0x08, 0x10, 0x08},   // 126: ~
};

//// 8x16 ASCII字模（部分字符）
//static const uint8_t font_8x16[][16] = {
//    // 这里添加8x16字模...
//};

// 私有函数声明
static void LCD_SPI_Init(void);
static void LCD_WriteByte(uint8_t byte);
static void LCD_SetPage(uint8_t page);
static void LCD_SetColumn(uint8_t col);

// 通过硬件SPI发送一个字节
static void LCD_WriteByte(uint8_t byte)
{
    while (SPI_GetFlagStatus(CW_SPI, SPI_FLAG_TXE) == RESET);  // 等待发送缓冲区空
    SPI_SendData(CW_SPI, byte);
    while (SPI_GetFlagStatus(CW_SPI, SPI_FLAG_BUSY) == SET);   // 等待移位完成
}

// 写入命令
void LCD_WriteCommand(uint8_t cmd)
{
    LCD_CS_LOW();
    LCD_DC_LOW();  // 命令模式
    LCD_WriteByte(cmd);
    LCD_CS_HIGH();
}

// 写入数据
void LCD_WriteData(uint8_t data)
{
    LCD_CS_LOW();
    LCD_DC_HIGH();  // 数据模式
    LCD_WriteByte(data);
    LCD_CS_HIGH();
}

// 初始化SPI + GPIO（CS/RST/DC为普通GPIO，SCK/MOSI为SPI复用）
static void LCD_SPI_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 使能 GPIOA、GPIOB 和 SPI 时钟 (CW32L010 需先写KEY再修改寄存器)
    CW_SYSCTRL->AHBEN  = (0x5A5A << 16) | (CW_SYSCTRL->AHBEN & 0xFFFF) | (1 << 4) | (1 << 5);
    CW_SYSCTRL->APBEN1 = (0x5A5A << 16) | (CW_SYSCTRL->APBEN1 & 0xFFFF) | (1 << 2);

    // ---- 配置 CS(PA06) 为普通推挽输出 (GPIOA) ----
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.IT    = GPIO_IT_NONE;
    GPIO_InitStruct.Pins  = LCD_CS_PIN;   // PA06 = GPIO_PIN_6
    GPIO_Init(CW_GPIOA, &GPIO_InitStruct);

    // ---- 配置 RST(PB02)、DC(PB01) 为普通推挽输出 (GPIOB) ----
    GPIO_InitStruct.Pins  = LCD_RST_PIN | LCD_DC_PIN;   // PB02 | PB01
    GPIO_Init(CW_GPIOB, &GPIO_InitStruct);

    // 初始状态
    LCD_CS_HIGH();
    LCD_RST_HIGH();
    LCD_DC_LOW();

    // ---- 配置 PB00(SPI1_SCK)、PB03(SPI1_MOSI) 为推挽输出 + 复用功能 ----
    GPIO_InitStruct.Pins = GPIO_PIN_0 | GPIO_PIN_3;   // PB00 = SCK, PB03 = MOSI
    GPIO_Init(CW_GPIOB, &GPIO_InitStruct);
    PB00_AFx_SPI1SCK();     // PB00 复用为 SPI1_SCK (AF=3)
    PB03_AFx_SPI1MOSI();    // PB03 复用为 SPI1_MOSI (AF=3)

    // ---- 配置 SPI 外设 ----
    SPI_InitTypeDef SPI_InitStruct = {0};
    SPI_InitStruct.SPI_Direction          = SPI_Direction_1Line_TxOnly;  // 单工单发（LCD只写）
    SPI_InitStruct.SPI_Mode               = SPI_Mode_Master;              // 主机模式
    SPI_InitStruct.SPI_DataSize           = SPI_DataSize_8b;             // 8位帧
    SPI_InitStruct.SPI_CPOL               = SPI_CPOL_Low;                // 空闲低电平
    SPI_InitStruct.SPI_CPHA               = SPI_CPHA_1Edge;              // 第一边沿采样 (Mode 0)
    SPI_InitStruct.SPI_NSS                = SPI_NSS_Soft;                // 软件控制CS
    SPI_InitStruct.SPI_BaudRatePrescaler  = SPI_BaudRatePrescaler_4;     // 8MHz/4 = 2MHz
    SPI_InitStruct.SPI_FirstBit           = SPI_FirstBit_MSB;            // 高位先发
    SPI_InitStruct.SPI_Speed              = SPI_Speed_Low;               // 低速模式
    SPI_Init(CW_SPI, &SPI_InitStruct);
    SPI_Cmd(CW_SPI, ENABLE);
}

// 复位LCD
void LCD_Reset(void)
{
    LCD_DEBUG_MSG("LCD Reset...\r\n");
    
    LCD_RST_LOW();
    delay1ms(100);  // 保持低电平至少10ms
    LCD_RST_HIGH();
    delay1ms(100);  // 等待复位完成
}

// 初始化LCD
void LCD_Init(void)
{
    LCD_DEBUG_MSG("LCD Initializing...\r\n");
    
    // 初始化SPI1和GPIO
    LCD_SPI_Init();
    
    // 复位LCD
    LCD_Reset();
    
    LCD_DEBUG_MSG("Sending init commands...\r\n");
    
    // 根据ST7567数据手册的初始化序列
    LCD_WriteCommand(0xE2);  // 系统复位
    delay1ms(10);
    
    LCD_WriteCommand(0xA2);  // 偏置设置 1/9 bias
    LCD_WriteCommand(0xA0);  // 段方向：正常方向 (A1:反向)
    LCD_WriteCommand(0xC8);  // 公共方向：反向 (C0:正常)
    LCD_WriteCommand(0x40);  // 显示起始行 = 0
    
    // 电源控制（每步需等待电压稳定，ST7567数据手册建议≥50ms）
    LCD_WriteCommand(0x2C);  // 升压电路开
    delay1ms(50);
    LCD_WriteCommand(0x2E);  // 电压调节器开
    delay1ms(50);
    LCD_WriteCommand(0x2F);  // 电压跟随器开
    delay1ms(50);
    
    // 对比度设置
    LCD_WriteCommand(0x81);  // 设置电子音量模式
    LCD_WriteCommand(0x0C);  // 对比度值 (0-63)
    
    // 内部电阻比例设置
    LCD_WriteCommand(0x20 | 0x5);  // 内部电阻比率 Rb/Ra = 5.0
    
    // 显示设置
    LCD_WriteCommand(0xA4);  // 正常显示 (A5:全亮)
    LCD_WriteCommand(0xA6);  // 正常显示 (A7:反显)
    
    LCD_WriteCommand(0xAF);  // 开启显示
    
    // 设置列地址偏移
    LCD_WriteCommand(0x00 | 0x00);  // 列地址低位
    LCD_WriteCommand(0x10 | 0x00);  // 列地址高位
    
    delay1ms(100);

    // 清屏
    LCD_Clear();
    LCD_Update();
    
    LCD_DEBUG_MSG("LCD Initialized.\r\n");
}

// 设置页地址 (0-7)
static void LCD_SetPage(uint8_t page)
{
    if(page > 7) page = 7;
    LCD_WriteCommand(0xB0 | page);
}

// 设置列地址 (0-131)
static void LCD_SetColumn(uint8_t col)
{
    if(col > 131) col = 131;
    LCD_WriteCommand(0x10 | (col >> 4));  // 高4位
    LCD_WriteCommand(0x00 | (col & 0x0F));  // 低4位
}

// 清屏
void LCD_Clear(void)
{
    memset(framebuffer, 0, sizeof(framebuffer));
}

// 更新整个显示
void LCD_Update(void)
{
    for(uint8_t page = 0; page < LCD_PAGES; page++)
    {
        LCD_SetPage(page);
        LCD_SetColumn(0);
        
        for(uint8_t col = 0; col < LCD_WIDTH; col++)
        {
            LCD_WriteData(framebuffer[page][col]);
        }
    }
}

// 更新指定区域
void LCD_UpdateRegion(uint8_t page, uint8_t col, uint8_t pages, uint8_t cols)
{
    if(page >= LCD_PAGES || col >= LCD_WIDTH) return;
    
    uint8_t end_page = page + pages;
    uint8_t end_col = col + cols;
    
    if(end_page > LCD_PAGES) end_page = LCD_PAGES;
    if(end_col > LCD_WIDTH) end_col = LCD_WIDTH;
    
    for(uint8_t p = page; p < end_page; p++)
    {
        LCD_SetPage(p);
        LCD_SetColumn(col);
        
        for(uint8_t c = col; c < end_col; c++)
        {
            LCD_WriteData(framebuffer[p][c]);
        }
    }
}

// 设置对比度
void LCD_SetContrast(uint8_t contrast)
{
    if(contrast > 0x3F) contrast = 0x3F;
    
    LCD_WriteCommand(0x81);
    LCD_WriteCommand(contrast);
    LCD_DEBUG_MSG("Set contrast: 0x%02X\r\n", contrast);
}

// 反显显示
void LCD_InvertDisplay(bool invert)
{
    LCD_WriteCommand(invert ? 0xA7 : 0xA6);
}

// 开关显示
void LCD_SetPower(bool on)
{
    LCD_WriteCommand(on ? 0xAF : 0xAE);
}

// 设置显示起始行
void LCD_SetDisplayStartLine(uint8_t line)
{
    LCD_WriteCommand(0x40 | (line & 0x3F));
}

// 设置显示方向
void LCD_SetDisplayReverse(bool reverse)
{
    // 段方向
    LCD_WriteCommand(reverse ? 0xA1 : 0xA0);
    // 公共方向
    LCD_WriteCommand(reverse ? 0xC0 : 0xC8);
}

// 绘制像素点
void LCD_DrawPixel(int16_t x, int16_t y, uint8_t color)
{
    if(x < 0 || x >= LCD_WIDTH || y < 0 || y >= LCD_HEIGHT) return;
    
    uint8_t page = y / 8;
    uint8_t bit = y % 8;
    
    if(color)
        framebuffer[page][x] |= (1 << bit);
    else
        framebuffer[page][x] &= ~(1 << bit);
}

// 绘制水平线
void LCD_DrawHLine(uint8_t x, uint8_t y, uint8_t w, uint8_t color)
{
    for(uint8_t i = 0; i < w; i++)
    {
        LCD_DrawPixel(x + i, y, color);
    }
}

// 绘制垂直线
void LCD_DrawVLine(uint8_t x, uint8_t y, uint8_t h, uint8_t color)
{
    for(uint8_t i = 0; i < h; i++)
    {
        LCD_DrawPixel(x, y + i, color);
    }
}

// 绘制直线
void LCD_DrawLine(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1, uint8_t color)
{
    int16_t dx = abs(x1 - x0);
    int16_t dy = abs(y1 - y0);
    int16_t sx = (x0 < x1) ? 1 : -1;
    int16_t sy = (y0 < y1) ? 1 : -1;
    int16_t err = dx - dy;
    
    while(1)
    {
        LCD_DrawPixel(x0, y0, color);
        
        if(x0 == x1 && y0 == y1) break;
        
        int16_t e2 = 2 * err;
        if(e2 > -dy)
        {
            err -= dy;
            x0 += sx;
        }
        if(e2 < dx)
        {
            err += dx;
            y0 += sy;
        }
    }
}

// 绘制矩形
void LCD_DrawRectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color)
{
    LCD_DrawHLine(x, y, w, color);
    LCD_DrawHLine(x, y + h - 1, w, color);
    LCD_DrawVLine(x, y, h, color);
    LCD_DrawVLine(x + w - 1, y, h, color);
}

// 填充矩形
void LCD_FillRectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, uint8_t color)
{
    for(uint8_t i = 0; i < h; i++)
    {
        LCD_DrawHLine(x, y + i, w, color);
    }
}

// 绘制圆形
void LCD_DrawCircle(uint8_t x0, uint8_t y0, uint8_t r, uint8_t color)
{
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x = 0;
    int16_t y = r;
    
    LCD_DrawPixel(x0, y0 + r, color);
    LCD_DrawPixel(x0, y0 - r, color);
    LCD_DrawPixel(x0 + r, y0, color);
    LCD_DrawPixel(x0 - r, y0, color);
    
    while(x < y)
    {
        if(f >= 0)
        {
            y--;
            ddF_y += 2;
            f += ddF_y;
        }
        x++;
        ddF_x += 2;
        f += ddF_x;
        
        LCD_DrawPixel(x0 + x, y0 + y, color);
        LCD_DrawPixel(x0 - x, y0 + y, color);
        LCD_DrawPixel(x0 + x, y0 - y, color);
        LCD_DrawPixel(x0 - x, y0 - y, color);
        LCD_DrawPixel(x0 + y, y0 + x, color);
        LCD_DrawPixel(x0 - y, y0 + x, color);
        LCD_DrawPixel(x0 + y, y0 - x, color);
        LCD_DrawPixel(x0 - y, y0 - x, color);
    }
}

// 填充圆形
void LCD_FillCircle(uint8_t x0, uint8_t y0, uint8_t r, uint8_t color)
{
    for(int16_t y = -r; y <= r; y++)
    {
        for(int16_t x = -r; x <= r; x++)
        {
            if(x*x + y*y <= r*r)
            {
                LCD_DrawPixel(x0 + x, y0 + y, color);
            }
        }
    }
}

// 绘制5x7字符
void LCD_DrawChar5x7(uint8_t x, uint8_t y, char ch, uint8_t color)
{
    if(ch < 32 || ch > 127) return;
    
    const uint8_t *font = font_5x7[ch - 32];
    
    for(uint8_t i = 0; i < 5; i++)
    {
        uint8_t line = font[i];
        for(uint8_t j = 0; j < 7; j++)
        {
            if(line & 0x01)
                LCD_DrawPixel(x + i, y + j, color);
            line >>= 1;
        }
    }
}

// 绘制5x7字符串
void LCD_DrawString5x7(uint8_t x, uint8_t y, const char *str, uint8_t color)
{
    uint8_t pos_x = x;
    
    while(*str && pos_x < LCD_WIDTH)
    {
        LCD_DrawChar5x7(pos_x, y, *str, color);
        pos_x += 6;  // 5像素宽度 + 1像素间距
        str++;
    }
}

// 绘制8x16字符
void LCD_DrawChar8x16(uint8_t x, uint8_t y, char ch, uint8_t color)
{
    if(ch < 32 || ch > 127) return;
    
    // 这里需要实现8x16字模
    // 暂时用5x7放大显示
    LCD_DrawChar5x7(x, y, ch, color);
    LCD_DrawChar5x7(x, y + 8, ch, color);
}

// 绘制8x16字符串
void LCD_DrawString8x16(uint8_t x, uint8_t y, const char *str, uint8_t color)
{
    uint8_t pos_x = x;
    
    while(*str && pos_x < LCD_WIDTH)
    {
        LCD_DrawChar8x16(pos_x, y, *str, color);
        pos_x += 9;  // 8像素宽度 + 1像素间距
        str++;
    }
}

/* ======================= 汉字显示功能 ======================= */

// 显示单个汉字
void LCD_DrawChinese(uint8_t x, uint8_t y, const uint8_t *font, 
                     uint8_t width, uint8_t height, uint8_t color)
{
    if(font == NULL) return;
    
    uint8_t bytes_per_line = (width + 7) / 8;  // 每行需要的字节数
    
    for(uint8_t row = 0; row < height; row++)
    {
        for(uint8_t col = 0; col < width; col++)
        {
            uint8_t byte_index = row * bytes_per_line + col / 8;
            uint8_t bit_index = 7 - (col % 8);  // 高位在前
            
            if(font[byte_index] & (1 << bit_index))
            {
                LCD_DrawPixel(x + col, y + row, color);
            }
        }
    }
}

// 显示汉字字符串
void LCD_DrawChineseString(uint8_t x, uint8_t y, const char *str, 
                          const uint8_t *font_lib, uint8_t width, 
                          uint8_t height, uint8_t char_count, uint8_t color)
{
    if(str == NULL || font_lib == NULL) return;
    
    uint8_t pos_x = x;
    uint8_t bytes_per_char = ((width + 7) / 8) * height;
    
    for(uint8_t i = 0; str[i] && i < char_count; i++)
    {
        const uint8_t *char_font = font_lib + (i * bytes_per_char);
        LCD_DrawChinese(pos_x, y, char_font, width, height, color);
        pos_x += width + 1;  // 字间距
        
        if(pos_x + width > LCD_WIDTH) break;
    }
}

// 显示位图
void LCD_DrawBitmap(uint8_t x, uint8_t y, uint8_t width, uint8_t height, 
                   const uint8_t *bitmap, uint8_t color)
{
    if(bitmap == NULL) return;
    
    uint8_t bytes_per_line = (width + 7) / 8;
    
    for(uint8_t row = 0; row < height; row++)
    {
        for(uint8_t col = 0; col < width; col++)
        {
            uint8_t byte_index = row * bytes_per_line + col / 8;
            uint8_t bit_index = 7 - (col % 8);
            
            if(bitmap[byte_index] & (1 << bit_index))
            {
                LCD_DrawPixel(x + col, y + row, color);
            }
        }
    }
}

// 获取缓冲区指针
uint8_t* LCD_GetBuffer(void)
{
    return (uint8_t*)framebuffer;
}

// 获取缓冲区大小
uint32_t LCD_GetBufferSize(void)
{
    return sizeof(framebuffer);
}

// 测试图案
void LCD_TestPattern(void)
{
    LCD_DEBUG_MSG("Displaying test pattern...\r\n");
    
    // 清屏
    LCD_Clear();
    
    // 绘制网格
    for(uint8_t i = 0; i < LCD_WIDTH; i += 10)
    {
        for(uint8_t j = 0; j < LCD_HEIGHT; j += 2)
        {
            LCD_DrawPixel(i, j, COLOR_BLACK);
        }
    }
    
    for(uint8_t j = 0; j < LCD_HEIGHT; j += 10)
    {
        for(uint8_t i = 0; i < LCD_WIDTH; i += 2)
        {
            LCD_DrawPixel(i, j, COLOR_BLACK);
        }
    }
    
    // 绘制边框
    LCD_DrawRectangle(0, 0, LCD_WIDTH, LCD_HEIGHT, COLOR_BLACK);
    
    // 绘制对角线
    LCD_DrawLine(0, 0, LCD_WIDTH-1, LCD_HEIGHT-1, COLOR_BLACK);
    LCD_DrawLine(0, LCD_HEIGHT-1, LCD_WIDTH-1, 0, COLOR_BLACK);
    
    // 绘制一些形状
    LCD_DrawCircle(LCD_WIDTH/2, LCD_HEIGHT/2, 20, COLOR_BLACK);
    LCD_DrawRectangle(20, 20, 30, 20, COLOR_BLACK);
    LCD_FillRectangle(80, 20, 30, 20, COLOR_BLACK);
    
    // 更新显示
    LCD_Update();
}

// 完整测试
void LCD_TestAll(void)
{
    LCD_DEBUG_MSG("Starting LCD test...\r\n");
    
    // 测试1: 全屏填充测试
    LCD_DEBUG_MSG("Test 1: Fill test...\r\n");
    for(uint8_t i = 0; i < 2; i++)
    {
        uint8_t color = i % 2;
        LCD_Clear();
        LCD_FillRectangle(0, 0, LCD_WIDTH, LCD_HEIGHT, color);
        LCD_Update();
        delay1ms(500);
    }
    
    // 测试2: 反显测试
    LCD_DEBUG_MSG("Test 2: Invert test...\r\n");
    for(uint8_t i = 0; i < 4; i++)
    {
        LCD_InvertDisplay(i % 2);
        LCD_Update();
        delay1ms(300);
    }
    LCD_InvertDisplay(false);
    
    // 测试3: 对比度测试
    LCD_DEBUG_MSG("Test 3: Contrast test...\r\n");
    for(uint8_t i = 0; i < 3; i++)
    {
        LCD_SetContrast(0x10 + i * 0x10);
        LCD_Update();
        delay1ms(300);
    }
    LCD_SetContrast(0x1F);
    
    // 测试4: 显示测试图案
    LCD_DEBUG_MSG("Test 4: Test pattern...\r\n");
    LCD_TestPattern();
    delay1ms(1000);
    
    // 测试5: 文本显示测试
    LCD_DEBUG_MSG("Test 5: Text test...\r\n");
    LCD_Clear();
    LCD_DrawString5x7(0, 0, "ST7567 LCD Test", COLOR_BLACK);
    LCD_DrawString5x7(0, 10, "Resolution: 128x64", COLOR_BLACK);
    LCD_DrawString5x7(0, 20, "Driver: ST7567", COLOR_BLACK);
    LCD_DrawString5x7(0, 30, "Color: Monochrome", COLOR_BLACK);
    LCD_DrawString5x7(0, 40, "Test OK!", COLOR_BLACK);
    LCD_Update();
    delay1ms(2000);
    
    // 测试6: 滚动测试
    LCD_DEBUG_MSG("Test 6: Scroll test...\r\n");
    for(uint8_t i = 0; i < 64; i++)
    {
        LCD_SetDisplayStartLine(i);
        delay1ms(50);
    }
    LCD_SetDisplayStartLine(0);
    
    LCD_DEBUG_MSG("LCD test completed.\r\n");
}
