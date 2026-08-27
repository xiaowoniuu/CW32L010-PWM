/**
 * @file pwm.c
 * @brief CW32L010 GTIM1 PWM 模块（PB04 = GTIM1CH3，电机控制）
 *
 * 配置：48MHz PCLK → 分频24 → 2MHz → 周期100 → 20kHz PWM
 * 极性：硬件 GTIM_OC_POLAR_INVERT，配合软件 g_pwm_invert 两种有效电平映射
 */

#include "pwm.h"
#include "cw32l010.h"
#include "cw32l010_gpio.h"
#include "cw32l010_gtim.h"
#include "cw32l010_sysctrl.h"

/* PWM 极性：0=高电平有效(默认, HIGH占比=duty), 1=低电平有效(LOW占比=duty)
 * 掉电保存于 Flash，由 Settings_Load() 在启动时加载，运行时可被设置页修改 */
uint8_t g_pwm_invert = 0;

void GTIM1_PWM_Init(void)
{
    GTIM_InitTypeDef     GTIM_InitStruct = {0};
    GTIM_OCModeCfgTypeDef OCConfig = {0};

    /* 1. 使能 GTIM1 时钟（APBEN1：高 16 位写 0x5A5A 解锁，低 16 位写使能位，单次写入） */
    CW_SYSCTRL->APBEN1 = (0x5A5A << 16) | (CW_SYSCTRL->APBEN1 & 0xFFFF) | SYSCTRL_APB1_PERIPH_GTIM1;

    /* 2. PB04 复用为 GTIM1CH3（AF6） */
    CW_SYSCTRL->AHBEN_f.GPIOB = 1;
    PB04_AFx_GTIM1CH3();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pins  = GPIO_PIN_4;
    GPIO_InitStruct.IT    = GPIO_IT_NONE;
    GPIO_Init(CW_GPIOB, &GPIO_InitStruct);

    /* 3. GTIM1 时基配置：20kHz PWM（48MHz 系统时钟下） */
    GTIM_InitStruct.ARRBuffState = GTIM_ARR_BUFF_DIS;
    GTIM_InitStruct.AlignMode    = GTIM_ALIGN_MODE_EDGE;
    GTIM_InitStruct.Direction    = GTIM_DIRECTION_UP;
    GTIM_InitStruct.PulseMode    = GTIM_PULSE_MODE_DIS;   /* 连续计数 */
    GTIM_InitStruct.EventOption  = GTIM_EVENT_NORMAL;
    GTIM_InitStruct.UpdateOption = GTIM_UPDATE_EN;
    GTIM_InitStruct.Prescaler   = 24 - 1;               /* 48MHz/24 = 2MHz */
    GTIM_InitStruct.ReloadValue = 100 - 1;              /* 2MHz/100 = 20kHz */
    GTIM_TimeBaseInit(CW_GTIM1, &GTIM_InitStruct);

    /* 4. CH3 输出比较配置：PWM1 模式 */
    OCConfig.FastMode     = DISABLE;
    OCConfig.PreloadState = ENABLE;
    OCConfig.OCMode       = GTIM_OC_MODE_PWM1;
    OCConfig.OCPolarity   = GTIM_OC_POLAR_INVERT;     /* 占空比与输出反向：0%=全开，增大占空比=电流减小 */
    GTIM_OC3ModeCfg(CW_GTIM1, &OCConfig);

    GTIM_SetCompare3(CW_GTIM1, 99);      /* 初始 duty=0%：硬件 INVERT 下 cmp=99 → HIGH≈0%，接近关断 */
    GTIM_OC3Cmd(CW_GTIM1, ENABLE);
    GTIM_Cmd(CW_GTIM1, ENABLE);
}

/**
 * @brief 设置 PWM 占空比
 * @param duty 占空比（0~1000，对应 0%~100%）
 * @note  ARR = 99（ReloadValue=100-1），故把 0~1000 线性映射到 0~99
 *       硬件 GTIM_OC_POLAR_INVERT：pin 上 HIGH 占比 = (99-CCR)/99
 *       g_pwm_invert=0(高电平有效/默认)：HIGH占比=duty → cmp = (1000-duty)*99/1000
 *       g_pwm_invert=1(低电平有效)：      LOW占比=duty  → cmp = duty*99/1000
 */
void Set_PWM_Duty(uint16_t duty)
{
    if (duty > 1000) duty = 1000;
    uint16_t cmp;
    if (g_pwm_invert) {
        cmp = (uint32_t)duty * 99 / 1000;            /* 低电平有效：LOW 占比 = duty */
    } else {
        cmp = (uint32_t)(1000 - duty) * 99 / 1000;   /* 高电平有效：HIGH 占比 = duty */
    }
    GTIM_SetCompare3(CW_GTIM1, cmp);
}
