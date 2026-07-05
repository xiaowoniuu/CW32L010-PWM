/**
 * @file main.c
 * @brief CW32L010 主程序
 *
 * 定时器分工：
 *   BTIM2 → 10ms 系统节拍，ISR 中直接调用 OnTask()
 *   GTIM1 → CH3(PB04) PWM 输出，用于电机控制
 *
 * 任务调度：
 *   OnTask() 在 BTIM2 ISR 中周期性调用（每 10ms）
 *   main loop 中调用 RunTask()（关中断保护链表）
 */

#include "cw32l010.h"
#include "cw32l010_gpio.h"
#include "cw32l010_btim.h"
#include "cw32l010_gtim.h"
#include "cw32l010_sysctrl.h"
#include "system_cw32l010.h"

#include "st7567.h"
#include "Key.h"
#include "kernel.h"
#include "driver_board.h"
#include "adc_sample.h"

/* ============================================================================
 * GTIM1 PWM（PB04 = GTIM1CH3）
 * 配置：48MHz PCLK → 分频48 → 1MHz → 周期1000 → 1kHz PWM
 * ============================================================================ */

static void GTIM1_PWM_Init(void)
{
    GTIM_InitTypeDef     GTIM_InitStruct = {0};
    GTIM_OCModeCfgTypeDef OCConfig = {0};

    /* 1. 使能 GTIM1 时钟（APBEN1，先写 KEY=0x5A5A） */
    CW_SYSCTRL->APBEN1  = 0x5A5A;
    CW_SYSCTRL->APBEN1_f.GTIM1 = 1;
    CW_SYSCTRL->APBEN1 |= (1UL << 16);

    /* 2. PB04 复用为 GTIM1CH3（AF6） */
    CW_SYSCTRL->AHBEN_f.GPIOB = 1;
    PB04_AFx_GTIM1CH3();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pins  = GPIO_PIN_4;
    GPIO_InitStruct.IT    = GPIO_IT_NONE;
    GPIO_Init(CW_GPIOB, &GPIO_InitStruct);

    /* 3. GTIM1 时基配置：1kHz PWM */
    GTIM_InitStruct.ARRBuffState = GTIM_ARR_BUFF_DIS;
    GTIM_InitStruct.AlignMode    = GTIM_ALIGN_MODE_EDGE;
    GTIM_InitStruct.Direction    = GTIM_DIRECTION_UP;
    GTIM_InitStruct.PulseMode    = GTIM_PULSE_MODE_DIS;   /* 连续计数 */
    GTIM_InitStruct.EventOption  = GTIM_EVENT_NORMAL;
    GTIM_InitStruct.UpdateOption = GTIM_UPDATE_EN;
    GTIM_InitStruct.Prescaler   = 48 - 1;               /* 48MHz/48 = 1MHz */
    GTIM_InitStruct.ReloadValue = 1000 - 1;              /* 1MHz/1000 = 1kHz */
    GTIM_TimeBaseInit(CW_GTIM1, &GTIM_InitStruct);

    /* 4. CH3 输出比较配置：PWM1 模式 */
    OCConfig.FastMode     = DISABLE;
    OCConfig.PreloadState = ENABLE;
    OCConfig.OCMode       = GTIM_OC_MODE_PWM1;
    OCConfig.OCPolarity   = GTIM_OC_POLAR_NONINVERT;
    GTIM_OC3ModeCfg(CW_GTIM1, &OCConfig);

    GTIM_SetCompare3(CW_GTIM1, 0);       /* 初始占空比 0% */
    GTIM_OC3Cmd(CW_GTIM1, ENABLE);
    GTIM_Cmd(CW_GTIM1, ENABLE);
}

/**
 * @brief 设置 PWM 占空比
 * @param duty 占空比（0~1000，对应 0%~100%）
 */
void Set_PWM_Duty(uint16_t duty)
{
    if (duty > 1000) duty = 1000;
    GTIM_SetCompare3(CW_GTIM1, duty);
}

/* ============================================================================
 * BTIM2 10ms 系统节拍 → ISR 中直接调用 OnTask()
 * ============================================================================ */

/* 使能 BTIM123 时钟（BTIM1/2/3 共享一个使能位） */
static void BTIM123_Clock_Enable(void)
{
    CW_SYSCTRL->APBEN2  = 0x5A5A;
    CW_SYSCTRL->APBEN2_f.BTIM123 = 1;
    CW_SYSCTRL->APBEN2 |= (1UL << 16);
}

static void BTIM2_Init(void)
{
    BTIM_TimeBaseInitTypeDef BTIM_InitStruct = {0};

    BTIM123_Clock_Enable();

    /* 48MHz PCLK → 分频 4800 → 10kHz，周期 100 → 10ms */
    BTIM_InitStruct.BTIM_Mode      = BTIM_MODE_TIMER;
    BTIM_InitStruct.BTIM_Prescaler = 4800 - 1;   /* 48MHz/4800 = 10kHz */
    BTIM_InitStruct.BTIM_Period    = 100 - 1;     /* 10kHz/100 = 100Hz → 10ms */
    BTIM_InitStruct.BTIM_CountMode = BTIM_COUNT_MODE_REPETITIVE;
    BTIM_TimeBaseInit(CW_BTIM2, &BTIM_InitStruct);

    BTIM_ITConfig(CW_BTIM2, BTIM_IT_UPDATE, ENABLE);
    NVIC_EnableIRQ(BTIM2_IRQn);
    NVIC_SetPriority(BTIM2_IRQn, 1);
    BTIM_Cmd(CW_BTIM2, ENABLE);
}

/* BTIM2 中断：每 10ms 调用一次 OnTask() */
void BTIM2_IRQHandler(void)
{
    if (BTIM_GetITStatus(CW_BTIM2, BTIM_IT_UPDATE) == SET) {
        BTIM_ClearITPendingBit(CW_BTIM2, BTIM_IT_UPDATE);
        OnTask();      /* 在 ISR 中直接调用，给任务管理器提供节拍 */
    }
}

/* ============================================================================
 * 主函数
 * ============================================================================ */
int main(void)
{
    SystemInit();
    SystemCoreClockUpdate();

    /* 上电延时（LCD 需稳定时间） */
    for (volatile uint32_t i = 0; i < 480000; i++);

    /* ---- 按键 GPIO 初始化 ---- */
    Key_GPIO_Init();

    /* ---- 按键驱动初始化 ---- */
    Key_Init();
    Key_Config(0, Read_KEY_MODE, 0);   /* 低电平有效 */
    Key_Config(1, Read_KEY_RUN,  0);
    Key_Config(2, Read_KEY_DEC,  0);
    Key_Config(3, Read_KEY_INC,  0);

    /* ---- LCD 初始化 ---- */
    LCD_Init();
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "CW32L010 PWM", COLOR_BLACK);
    LCD_DrawString8x16(0, 18, "Initializing...", COLOR_BLACK);
    LCD_Update();

    for (volatile uint32_t i = 0; i < 480000; i++);

    /* ---- GTIM1 PWM 初始化（PB04） ---- */
    GTIM1_PWM_Init();

    /* ---- 电机电源控制初始化（PA02） ---- */
    Motor_Power_Init();

    /* ---- ADC 采样初始化（PA03 电压 + PA04 电流） ---- */
    ADC_Sample_Init();

    /* ---- BTIM2 10ms 系统节拍 ---- */
    BTIM2_Init();

    /* ---- 任务管理器初始化 ---- */
    InitTask();

    /* ---- 注册任务 ----
     * CreateTask(id, fun, time)
     *   time 单位 = 10ms（见 kernel.h 注释）
     *   返回值 N 也表示 N * 10ms 后再次执行
     */
    CreateTask(1, Task_KeyScan,     1);   /* 10ms  后开始，周期 10ms   */
    CreateTask(2, Task_KeyEvent,    2);   /* 20ms  后开始，周期 20ms   */
    CreateTask(3, Task_LCD_Update,  5);   /* 50ms  后首次刷新          */
    CreateTask(4, Task_ADC_Current, 1);   /* 10ms  后开始，周期 10ms   */
    CreateTask(5, Task_ADC_Voltage, 10);  /* 100ms 后开始，周期 100ms  */

    /* ---- 主循环：只执行任务，不调用 OnTask() ---- */
    while (1) {
        DI_INTERRUPT;
        RunTask();       /* 执行所有到期任务（关中断保护链表） */
        EN_INTERRUPT;

        __WFI();       /* 等待中断，低功耗 */
    }
}
