/**
 * @file driver_board.c
 * @brief CW32L010 板级任务：按键扫描、按键事件处理、LCD刷新、PWM联动
 *
 * 任务时间基准：OnTask() 每 10ms 被 BTIM2 ISR 调用一次
 * 任务 time 单位：tick = 10ms（return N 表示 N×10ms 后再次执行）
 */

#include "driver_board.h"
#include "Key.h"
#include "st7567.h"
#include "kernel.h"
#include "adc_sample.h"
#include <stdlib.h>     // abs()
#include <stdio.h>      // snprintf

/* ========== 全局状态（任务间共享） ========== */
uint8_t  g_page     = 0;       // 当前页面 0~2
int8_t   g_value    = 0;       // INC/DEC 调节值（-10 ~ +10）
uint8_t  g_run_flag = 0;       // RUN 键状态
uint8_t  g_lcd_dirty = 1;      // 屏幕脏标志，1=需要刷新

/* ========== ADC 采样结果（全局共享） ========== */
uint16_t g_adc_voltage_raw = 0;   // 电压 ADC 原始值
uint16_t g_adc_current_raw = 0;   // 电流 ADC 原始值

/* ========== 按键 GPIO 读取函数 ========== */
void Key_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    CW_SYSCTRL->AHBEN_f.GPIOA = 1;
    CW_SYSCTRL->AHBEN_f.GPIOB = 1;

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT_PULLUP;
    GPIO_InitStruct.IT   = GPIO_IT_NONE;

    GPIO_InitStruct.Pins = GPIO_PIN_0 | GPIO_PIN_1;   // PA00=KEY_MODE, PA01=KEY_INC
    GPIO_Init(CW_GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pins = GPIO_PIN_5 | GPIO_PIN_6;   // PB05=KEY_RUN, PB06=KEY_DEC
    GPIO_Init(CW_GPIOB, &GPIO_InitStruct);
}

uint8_t Read_KEY_MODE(void) { return GPIO_ReadPin(CW_GPIOA, GPIO_PIN_1); }
uint8_t Read_KEY_RUN(void)  { return GPIO_ReadPin(CW_GPIOB, GPIO_PIN_5); }
uint8_t Read_KEY_DEC(void)  { return GPIO_ReadPin(CW_GPIOB, GPIO_PIN_6); }
uint8_t Read_KEY_INC(void)  { return GPIO_ReadPin(CW_GPIOA, GPIO_PIN_0); }

/* ========== 显示函数 ========== */
static void Show_Page0(void)
{
    char buf[20];
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "Motor PWM Ctrl", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    /* ---- 电压显示 ---- */
    {
        float v = g_adc_voltage_raw * 3.3f / 4096.0f * 115.0f / 15.0f;
        snprintf(buf, sizeof(buf), "Volt: %5.2fV", v);
        LCD_DrawString5x7(4, 18, buf, COLOR_BLACK);
    }

    /* ---- 电流显示 ---- */
    {
        float i_ma = g_adc_current_raw * 3.3f / 4096.0f / 0.8f * 1000.0f;
        snprintf(buf, sizeof(buf), "Curr: %5.1fmA", i_ma);
        LCD_DrawString5x7(4, 27, buf, COLOR_BLACK);
    }

    /* ---- PWM 占空比显示 ---- */
    {
        uint16_t duty = (uint16_t)(abs(g_value) * 100);
        snprintf(buf, sizeof(buf), "Duty:%4d/1000", duty);
        LCD_DrawString5x7(4, 36, buf, COLOR_BLACK);
    }

    /* ---- 进度条：按 abs(g_value) 比例显示（0~10 → 0~116px） ---- */
    {
        uint8_t bar_len = (uint8_t)(abs(g_value) * 116 / 10);
        LCD_DrawRectangle(4, 46, 120, 8, COLOR_BLACK);
        if (bar_len > 0)
            LCD_FillRectangle(6, 48, bar_len, 4, COLOR_BLACK);
    }

    /* ---- RUN 状态 ---- */
    if (g_run_flag && Motor_Power_GetState())
        LCD_DrawString5x7(4, 56, "RUN: ON ", COLOR_BLACK);
    else
        LCD_DrawString5x7(4, 56, "RUN: OFF", COLOR_BLACK);

    LCD_Update();
}

static void Show_Page1(void)
{
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "TEXT DISPLAY", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    LCD_DrawString8x16(0, 18, "8x16 Font Test", COLOR_BLACK);
    LCD_DrawString5x7(0, 36, "5x7 Font - CW32L010", COLOR_BLACK);
    LCD_DrawString5x7(0, 45, "Kernel 10ms Tick", COLOR_BLACK);

    if (g_run_flag)
        LCD_DrawString8x16(0, 54, "RUN: ON ", COLOR_BLACK);
    else
        LCD_DrawString8x16(0, 54, "RUN: OFF", COLOR_BLACK);

    LCD_Update();
}

static void Show_Page2(void)
{
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "KEY TEST", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    const char *key_names[4] = {"MODE", "RUN ", "DEC ", "INC "};
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t y = 20 + i * 9;
        if (Key_CheckEvent(i, KEY_EVENT_CLICK)) {
            LCD_FillRectangle(0, y, 60, 8, COLOR_BLACK);
            LCD_DrawString5x7(4, y + 1, key_names[i], COLOR_WHITE);
            LCD_DrawString5x7(44, y + 1, "CLICK", COLOR_WHITE);
        } else if (Key_CheckEvent(i, KEY_EVENT_LONG)) {
            LCD_FillRectangle(0, y, 60, 8, COLOR_BLACK);
            LCD_DrawString5x7(4, y + 1, key_names[i], COLOR_WHITE);
            LCD_DrawString5x7(44, y + 1, " LONG", COLOR_WHITE);
        } else if (Key_CheckEvent(i, KEY_EVENT_DOUBLE)) {
            LCD_FillRectangle(0, y, 60, 8, COLOR_BLACK);
            LCD_DrawString5x7(4, y + 1, key_names[i], COLOR_WHITE);
            LCD_DrawString5x7(44, y + 1, " DBL ", COLOR_WHITE);
        } else {
            LCD_DrawString5x7(4, y + 1, key_names[i], COLOR_BLACK);
            LCD_DrawString5x7(44, y + 1, " ---  ", COLOR_BLACK);
        }
        if (Key_GetEvent(i) != KEY_EVENT_NONE)
            Key_ClearEvent(i);
    }

    LCD_DrawString5x7(4, 56, "MODE:page RUN:toggle +/-:val", COLOR_BLACK);
    LCD_Update();
}

void Show_Current_Page(void)
{
    switch (g_page) {
    case 0:  Show_Page0(); break;
    case 1:  Show_Page1(); break;
    case 2:  Show_Page2(); break;
    default: g_page = 0; Show_Page0(); break;
    }
}

/* ========== 按键事件处理 + PWM 联动 ========== */
static void Handle_Keys(void)
{
    if (Key_CheckEvent(0, KEY_EVENT_CLICK)) {
        g_page = (g_page + 1) % 3;
        Key_ClearEvent(0);
        g_lcd_dirty = 1;
    }
    if (Key_CheckEvent(1, KEY_EVENT_CLICK)) {
        g_run_flag = !g_run_flag;
        if (g_run_flag) {
            Motor_Power_On();               /* RUN: 先上电 */
            Set_PWM_Duty((uint16_t)(abs(g_value) * 100));
        } else {
            Set_PWM_Duty(0);                /* STOP: 先关 PWM */
            Motor_Power_Off();              /* 再断电 */
        }
        Key_ClearEvent(1);
        g_lcd_dirty = 1;
    }

    /* INC：数值 +1，长按连发 */
    if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
        if (g_value < 10) g_value++;
        Key_ClearEvent(3);
        g_lcd_dirty = 1;
    }
    /* DEC：数值 -1，长按连发 */
    if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
        if (g_value > -10) g_value--;
        Key_ClearEvent(2);
        g_lcd_dirty = 1;
    }

    /* ---- PWM 占空比联动 ----
     * g_value: -10 ~ +10
     * 正转：g_value > 0，占空比 = g_value × 100（0~1000）
     * 反转：g_value < 0，占空比 = |g_value| × 100（0~1000）
     *       （如需方向控制，可增加方向 GPIO）
     */
    if (g_run_flag) {
        Set_PWM_Duty((uint16_t)(abs(g_value) * 100));
    }
}

/* ============================================================================
 * 任务函数 — 注册到 kernel 任务管理器
 *
 * 时间基准：OnTask() 每 10ms 被 BTIM2 ISR 调用一次
 * 返回值 N 表示 N 个 tick（N×10ms）后再次执行
 * ============================================================================ */

/* Task 1：按键扫描 — 每 10ms 执行一次（return 1 = 1 tick = 10ms） */
int Task_KeyScan(void *param)
{
    (void)param;
    Key_Scan_Task();
    return 1;            /* 10ms 后再次执行 */
}

/* Task 2：按键事件处理 — 每 20ms 执行一次（return 2 = 2 tick = 20ms） */
int Task_KeyEvent(void *param)
{
    (void)param;

    for (uint8_t i = 0; i < KEY_NUM; i++) {
        const char *event_str = NULL;
        char buf[16];

        if (Key_CheckEvent(i, KEY_EVENT_REPEAT)) {
            Key_ClearEvent(i);
            event_str = "REPEAT";
        } else if (Key_CheckEvent(i, KEY_EVENT_MULTI)) {
            Key_ClearEvent(i);
            uint8_t thr = Key_GetMultiClickThr(i);
            if (thr) {
                buf[0] = 'K'; buf[1] = '0' + (i + 1); buf[2] = ' ';
                buf[3] = 'M'; buf[4] = '\0';
                LCD_FillRectangle(0, 50, 128, 8, COLOR_WHITE);
                LCD_DrawString5x7(0, 50, buf, COLOR_BLACK);
            }
            LCD_Update();
            continue;
        } else if (Key_CheckEvent(i, KEY_EVENT_LONG)) {
            Key_ClearEvent(i);
            event_str = "LONG";
        } else if (Key_CheckEvent(i, KEY_EVENT_DOUBLE)) {
            Key_ClearEvent(i);
            event_str = "DOUBLE";
        } else if (Key_CheckEvent(i, KEY_EVENT_CLICK)) {
            Key_ClearEvent(i);
            event_str = "CLICK";
        }

        if (event_str) {
            buf[0] = 'K'; buf[1] = '0' + (i + 1); buf[2] = ' ';
            uint8_t j = 3;
            for (uint8_t k = 0; event_str[k] && j < 15; k++)
                buf[j++] = event_str[k];
            buf[j] = '\0';
            LCD_FillRectangle(0, 50, 128, 8, COLOR_WHITE);
            LCD_DrawString5x7(0, 50, buf, COLOR_BLACK);
            LCD_Update();
        }
    }

    return 2;            /* 20ms 后再次执行 */
}

/* Task 3：屏幕刷新 — 每 100ms 执行一次（return 10 = 10 tick = 100ms） */
int Task_LCD_Update(void *param)
{
    if (g_lcd_dirty) {
        Show_Current_Page();
        g_lcd_dirty = 0;
    }
    Handle_Keys();         /* 同步处理按键事件 + PWM 联动 */
    return 10;           /* 100ms 后再次执行 */
}

/* Task 4：电流采样（PA04） — 每 10ms 采样一次（return 1 = 1 tick = 10ms） */
int Task_ADC_Current(void *param)
{
    (void)param;
    g_adc_current_raw = ADC_GetCurrentRaw();    /* 读取电流 ADC 原始值 */
    return 1;                                   /* 10ms 后再次执行 */
}

/* Task 5：电压采样（PA03） — 每 100ms 采样一次（return 10 = 10 tick = 100ms） */
int Task_ADC_Voltage(void *param)
{
    (void)param;
    g_adc_voltage_raw = ADC_GetVoltageRaw();    /* 读取电压 ADC 原始值 */
    return 10;                                  /* 100ms 后再次执行 */
}
