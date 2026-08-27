/**
 * @file adc_sample.c
 * @brief CW32L010 ADC 采样 + 电机电源控制 实现
 *
 * 硬件参数：
 *   电流通道：20mΩ 采样电阻 → INA180A2(50x) → PA04
 *     Vout = I × 0.02 × 50 = I × 1.0
 *   电压通道：100kΩ + 20kΩ + 13.3kΩ分压 → PA03
 *     Vout = Vin × 33.3/133.3
 */

#include "adc_sample.h"
#include "cw32l010.h"
#include "cw32l010_adc.h"
#include "cw32l010_gpio.h"
#include "cw32l010_sysctrl.h"

/* ============================================================================
 * 电机电源控制（PA02 — PMOS 高端控制）
 *   高电平 → 电机通电
 *   低电平 → 电机断电
 * ============================================================================ */

static uint8_t motor_power_state = 0;   // 0=关断, 1=启动

void Motor_Power_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 使能 GPIOA 时钟 */
    CW_SYSCTRL->AHBEN_f.GPIOA = 1;

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pins = GPIO_PIN_2;              // PA02
    GPIO_InitStruct.IT   = GPIO_IT_NONE;
    GPIO_Init(CW_GPIOA, &GPIO_InitStruct);

    /* 初始状态：低电平 → NPN截止 → PMOS关断 → 电机断电（安全） */
    GPIO_WritePin(CW_GPIOA, GPIO_PIN_2, GPIO_Pin_RESET);
    motor_power_state = 0;
}

void Motor_Power_On(void)
{
    GPIO_WritePin(CW_GPIOA, GPIO_PIN_2, GPIO_Pin_SET);    /* HIGH → NPN导通 → PMOS导通 → 电机通电 */
    motor_power_state = 1;
}

void Motor_Power_Off(void)
{
    GPIO_WritePin(CW_GPIOA, GPIO_PIN_2, GPIO_Pin_RESET);  /* LOW  → NPN截止 → PMOS关断 → 电机断电 */
    motor_power_state = 0;
}

uint8_t Motor_Power_GetState(void)
{
    return motor_power_state;
}

/* ============================================================================
 * ADC 初始化
 *
 * 配置：
 *   时钟 = PCLK(48MHz) / 4 = 12MHz
 *   模式 = 连续转换（Continuous）
 *   序列 = 2 通道（SQRCH0 → SQRCH1 → 循环）
 *
 *   SQRCH0 = CH3（PA03, 电压）：SampTime = 42 个 ADC 时钟
 *           42/12MHz = 3.5μs，适应 15kΩ 高阻抗分压
 *   SQRCH1 = CH4（PA04, 电流）：SampTime = 12 个 ADC 时钟
 *           12/12MHz = 1.0μs，运放低阻抗输出，快速采样
 *
 *   总转换时间：
 *     电压：42+12=54clk → 4.5μs
 *     电流：12+12=24clk → 2.0μs
 *     一轮双通道：~6.5μs → 最大采样率 ~153kHz
 * ============================================================================ */

void ADC_Sample_Init(void)
{
    ADC_InitTypeDef ADC_InitStruct = {0};

    /* 使能 ADC 时钟 */
    __SYSCTRL_ADC_CLK_ENABLE();

    /* ---- 配置 PA03、PA04 为模拟输入 ---- */
    CW_SYSCTRL->AHBEN_f.GPIOA = 1;

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;          /* 模拟输入模式 */
    GPIO_InitStruct.Pins = GPIO_PIN_3 | GPIO_PIN_4;  /* PA03 + PA04 */
    GPIO_InitStruct.IT   = GPIO_IT_NONE;
    GPIO_Init(CW_GPIOA, &GPIO_InitStruct);

    /* ---- ADC 通用配置 ---- */
    ADC_InitStruct.ADC_ClkDiv      = ADC_Clk_Div4;              /* 48M/4 = 12MHz */
    ADC_InitStruct.ADC_ConvertMode = ADC_ConvertMode_Continuous; /* 连续转换 */
    ADC_InitStruct.ADC_SQREns      = ADC_SqrEns0to1;            /* 2 个通道 */

    /* SQRCH0 → CH3（PA03, 电压），42个时钟采样 */
    ADC_InitStruct.ADC_IN0.ADC_InputChannel = ADC_InputCH3;
    ADC_InitStruct.ADC_IN0.ADC_SampTime     = ADC_SampTime42Clk;

    /* SQRCH1 → CH4（PA04, 电流），12个时钟采样 */
    ADC_InitStruct.ADC_IN1.ADC_InputChannel = ADC_InputCH4;
    ADC_InitStruct.ADC_IN1.ADC_SampTime     = ADC_SampTime12Clk;

    /* 其余未使用通道填 0 */
    ADC_InitStruct.ADC_IN2.ADC_InputChannel = 0;
    ADC_InitStruct.ADC_IN3.ADC_InputChannel = 0;
    ADC_InitStruct.ADC_IN4.ADC_InputChannel = 0;
    ADC_InitStruct.ADC_IN5.ADC_InputChannel = 0;
    ADC_InitStruct.ADC_IN6.ADC_InputChannel = 0;
    ADC_InitStruct.ADC_IN7.ADC_InputChannel = 0;

    ADC_Init(&ADC_InitStruct);

    /* 使能 ADC */
    ADC_Enable();

    /* 软件启动连续转换 */
    ADC_SoftwareStartConvCmd(ENABLE);
}

/* ============================================================================
 * 读取 ADC 原始值
 * ============================================================================ */

/**
 * @brief 读取电压通道（PA03, SQRCH0）原始值
 */
uint16_t ADC_GetVoltageRaw(void)
{
    uint16_t value;
    ADC_GetSqr0Result(&value);    /* SQRCH0 → RESULT0 */
    return value;
}

/**
 * @brief 读取电流通道（PA04, SQRCH1）原始值（单点瞬时值）
 *
 * 连续转换模式下单点读到的是任意相位瞬时电流；
 * 显示/保护建议用 ADC_GetCurrentRawAvg() 做多次平均以消除噪声。
 */
uint16_t ADC_GetCurrentRaw(void)
{
    uint16_t value;
    ADC_GetSqr1Result(&value);    /* SQRCH1 → RESULT1 */
    return value;
}

/* 零点偏移（电机断电时的电流 ADC 原始值），开机校准得到，换算时扣除 */
static uint16_t g_curr_zero_raw = 0;

/**
 * @brief 连读 n 次电流通道原始值并求平均
 *
 * 连续转换模式下 ADC 以 ~153kHz 自由连转，逐次采样落在不同 PWM 相位；
 *   每次循环：先清 EOS 标志 → 等下一轮双通道序列(电压+电流)完成 → 读电流结果。
 *   连读 n=128 ≈ 0.83ms，覆盖多个 PWM 周期，时间平均可平滑掉斩波相位方差与噪声。
 *
 * 返回值已扣除开机零点偏移 g_curr_zero_raw（负数钳为 0）。
 */
uint16_t ADC_GetCurrentRawAvg(uint16_t n)
{
    if (n == 0) n = 1;
    uint32_t sum = 0;
    for (uint16_t k = 0; k < n; k++) {
        CW_ADC->ICR = ADC_IT_EOS;                     /* 清上次 EOS，准备等本次 */
        while ((CW_ADC->ISR & ADC_IT_EOS) == 0);      /* 等本轮双通道序列完成 */
        uint16_t v;
        ADC_GetSqr1Result(&v);                        /* 读电流通道最新结果 */
        sum += v;
    }
    uint16_t avg = (uint16_t)(sum / n);
    if (avg > g_curr_zero_raw)
        return avg - g_curr_zero_raw;
    return 0;
}

/**
 * @brief 开机零点校准（电机必须处于断电状态调用）
 * 连读 256 次求平均作为零点偏移，消除 INA180 失调 / 偏置带来的恒定误差。
 */
void ADC_Current_Calibrate(void)
{
    g_curr_zero_raw = ADC_GetCurrentRawAvg(256);
}

/**
 * @brief 运行时零点跟踪（电机断电时周期性调用）
 *
 * 使用与 ADC_GetCurrentRawAvg 相同的忙等采样流程，但不扣除 g_curr_zero_raw，
 * 而是直接把平均值写入 g_curr_zero_raw，用于补偿温漂 / 共模漂移导致的零点偏移。
 * 连读 128 次，约 0.83ms。
 */
void ADC_TrackZero(void)
{
    uint16_t n = 128;
    uint32_t sum = 0;
    for (uint16_t k = 0; k < n; k++) {
        CW_ADC->ICR = ADC_IT_EOS;
        while ((CW_ADC->ISR & ADC_IT_EOS) == 0);
        uint16_t v;
        ADC_GetSqr1Result(&v);
        sum += v;
    }
    g_curr_zero_raw = (uint16_t)(sum / n);
}

/* ============================================================================
 * 物理量换算
 * ============================================================================ */

/**
 * @brief 获取输入电压 (V)
 *
 * 分压比：Vin ×34.8/(100.0+34.8) = Vin × 0.2582
 * Vin = Vpin / 0.2582 = Vpin × 134.8/34.8
 */
float ADC_GetVoltage_V(void)
{
    uint16_t raw = ADC_GetVoltageRaw();
    float vpin = raw * 3.3f / 4096.0f;
    return vpin * 133.7f / 34.8f;
}

/**
 * @brief 获取负载电流 (mA)
 *
 * Vout = I × 0.02Ω × 50 = I × 1.0
 * I = Vout / 1.0
 * I(mA) = Vout / 1.0 × 1000
 */
float ADC_GetCurrent_mA(void)
{
    uint16_t raw = ADC_GetCurrentRaw();
    float vpin = raw * 3.3f / 4096.0f;
    float ma = vpin / CURR_V_PER_A * 1000.0f - CURR_OFFSET_MA;
    return (ma > 0) ? ma : 0;
}
