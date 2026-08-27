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
#include "cw32l010_flash.h"
#include "cw32l010_i2c.h"
#include "system_cw32l010.h"

#include "st7567.h"
#include "Key.h"
#include "kernel.h"
#include "driver_board.h"
#include "pwm.h"
#include "adc_sample.h"
#include "ir_remote.h"
#include "ch224a.h"

/* ============================================================================
 * GTIM1 PWM（PB04 = GTIM1CH3，20kHz 电机控制）
 * 硬件初始化 GTIM1_PWM_Init() 与占空比设置 Set_PWM_Duty() 已独立为
 * Driver/pwm.c 模块（见 pwm.h），main 仅负责在启动时调用初始化
 * ============================================================================ */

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

/* BTIM2 中断：每 10ms 触发一次
 *   - Key_Process()：按键扫描 + 事件处理（精确 10ms 硬节拍，不受任务队列/LCD 阻塞影响）
 *   - OnTask()     ：给任务管理器提供节拍
 */
void BTIM2_IRQHandler(void)
{
    if (BTIM_GetITStatus(CW_BTIM2, BTIM_IT_UPDATE) == SET) {
        BTIM_ClearITPendingBit(CW_BTIM2, BTIM_IT_UPDATE);
        Key_Process();  /* 按键扫描+处理，独立于任务队列，保证 10ms 精确节拍 */
        OnTask();       /* 任务管理器节拍 */
    }
}

/* ============================================================================
 * 主函数
 * ============================================================================ */
int main(void)
{
    SystemInit();
    SystemCoreClockUpdate();

    /* 使能 Flash 控制器 AHB 时钟（SYSCTRL_AHBEN.FLASH）并配置 48MHz 读等待周期。
     * 不配置则 CW_FLASH 寄存器写无效 → 页保持写保护 → 擦写被拒 → 掉电保存失败(显示 SAVE FAIL)。 */
    FLASH_SetLatency(FLASH_Latency_2);

    /* 切换系统时钟 4MHz → 48MHz（HSI 不分频）。
     * 之前 SystemInit 只加载 Trim，未切 HSI 分频，导致实际主频仅 4MHz，
     * 所有基于 48MHz 假设的时间/频率都慢了 12 倍（PWM 83Hz、BTIM2 节拍 120ms）。 */
    SYSCTRL_HSI_Enable(SYSCTRL_HSIOSC_DIV1);


    /* 上电延时（LCD 需稳定时间） */
    for (volatile uint32_t i = 0; i < 480000; i++);

    /* ---- 按键 GPIO 初始化 ---- */
    Key_GPIO_Init();

    /* ---- 按键驱动初始化 ---- */
    Key_Init();
    Key_Config(0, Read_KEY_MODE, 0);   /* 低电平有效 */
    Key_SetTime(0, LONG_PRESS_MS, 10, REPEAT_TIME_MS);  /* MODE 键：双击窗口设很小→CLICK 即时产生，由 Handle_Keys 自行做 1/2/3/5 击计数 */
    /* key1 保留为虚拟按键槽位（供红外解码等模块注入事件） */
    Key_Config(2, Read_KEY_DEC,  0);
    Key_Config(3, Read_KEY_INC,  0);

    /* ---- I2C1 + CH224A PD 诱骗初始化（PA05=SDA, PA06=SCL） ---- */
    CH224A_Init();

    /* ---- 红外接收初始化（PB05 = EXTI 双边沿 + BTIM1 计数） ---- */
    IR_Init();
    IR_SetCallback(IR_DefaultCallback);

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

    /* ---- 电流零点校准：此时电机已断电(PA02=低)，采 256 次作为零偏移 ---- */
    ADC_Current_Calibrate();

    /* ---- 读取掉电保存的设定值（电流上限、电压模式等） ---- */
    Settings_Load();

    /* ---- 上电后把已保存的电压设置应用到 CH224A ---- */
    Volt_Apply();

    /* ---- 任务管理器初始化 ---- */
    InitTask();

    /* ---- 注册任务 ----
     * CreateTask(id, fun, time)
     *   time 单位 = 10ms（见 kernel.h 注释）
     *   返回值 N 也表示 N * 10ms 后再次执行
     */
    /* 注意：按键扫描+处理已移入 BTIM2 10ms 中断（Key_Process），不再占用任务队列 */
    CreateTask(3, Task_LCD_Update,  5);   /* 50ms  后首次刷新，周期 50ms */
    CreateTask(4, Task_ADC_Current, 1);   /* 10ms  后开始，周期 10ms   */
    CreateTask(5, Task_ADC_Voltage, 10);  /* 100ms 后开始，周期 100ms  */
    CreateTask(6, Task_Protect,      1);   /* 10ms  后开始，周期 10ms，超限保护 */
    CreateTask(8, Task_Timer,       100); /* 1s 后开始，周期 1s，定时开启/关闭计时 */
    CreateTask(9, Task_PWM_Mode,   100); /* 1s 后开始，周期 1s，PWM 模式步进计算 */
    CreateTask(10, Task_SoftRamp,    5); /* 50ms 后开始，周期 50ms，缓启动/缓关断 */

    /* ---- 上电消抖：先不启动按键扫描，等启动毛刺期过后再开，避免误触进入设置页 ---- */
    for (volatile uint32_t i = 0; i < 480000; i++);
    for (uint8_t k = 0; k < KEY_NUM; k++) Key_ClearEvent(k);
    g_page = 0;                       /* 强制开机停在主界面 */
    g_ir_nav_cmd = IR_NAV_NONE;       /* 清除开机期间可能产生的红外噪声命令 */

    /* ---- BTIM2 10ms 系统节拍（按键扫描在中断内）：消抖完成、g_page 锁定为 0 后才启动 ---- */
    BTIM2_Init();

    Task_LCD_Update(NULL);            /* 立即绘制主页，避免开机短暂空白 */

    /* ---- 系统就绪：允许按键和红外事件处理 ---- */
    g_sys_ready = 1;

    /* ---- 主循环：只执行任务，不调用 OnTask() ---- */
    while (1) {
        DI_INTERRUPT;
        RunTask();       /* 执行所有到期任务（关中断保护链表） */
        EN_INTERRUPT;

        __WFI();       /* 等待中断，低功耗 */
    }
}
