/**
 * @file ch224a.c
 * @brief CH224A PD/QC 诱骗驱动实现
 *
 * I2C1 主机模式：
 *   - PCLK = 48MHz
 *   - SCL 频率 = 50kHz（内部上拉 ~40kΩ，低速率更稳）
 *   - PA05 = SDA (AF4), PA06 = SCL (AF4)
 *   - GPIO 配置为 OUTPUT_OD + 手动 PUR 内部上拉（PCB 无外部上拉电阻）
 */
#include "ch224a.h"
#include "cw32l010.h"
#include "cw32l010_gpio.h"
#include "cw32l010_i2c.h"
#include "cw32l010_sysctrl.h"
#include "system_cw32l010.h"

/* ============================================================================
 * I2C1 主机初始化（PA05=SDA, PA06=SCL, AF4）
 * ============================================================================ */
void CH224A_Init(void)
{
    GPIO_InitTypeDef gi = {0};
    I2C_InitTypeDef   ii = {0};

    /* 使能 GPIOA 和 I2C1 时钟（用官方宏，带正确密钥 0x5A5A0000） */
    __SYSCTRL_GPIOA_CLK_ENABLE();
    __SYSCTRL_I2C_CLK_ENABLE();

    /* ---- PA05 = I2C1_SDA (开漏输出 + AF4) ---- */
    gi.Pins = GPIO_PIN_5;
    gi.Mode = GPIO_MODE_OUTPUT_OD;      /* I2C 要求开漏，DIR=0 让 AF 能驱动输出 */
    gi.IT   = GPIO_IT_NONE;
    GPIO_Init(CW_GPIOA, &gi);
    PA05_AFx_I2C1SDA();                 /* AF4 */

    /* ---- PA06 = I2C1_SCL (开漏输出 + AF4) ---- */
    gi.Pins = GPIO_PIN_6;
    GPIO_Init(CW_GPIOA, &gi);
    PA06_AFx_I2C1SCL();                 /* AF4 */

    /* ---- 启用内部上拉（PCB 无外部上拉电阻）---- */
    CW_GPIOA->PUR |= (GPIO_PIN_5 | GPIO_PIN_6);   /* GPIO_Init 在输出模式下不碰 PUR，手动设置 */

    /* ---- I2C1 主模式配置（50kHz，配合内部上拉 ~40kΩ） ---- */
    ii.PCLK_Freq        = 48000000UL;
    ii.I2C_SCL_Freq     = 50000UL;      /* 50kHz：内部上拉弱，降低速率更稳 */
    ii.I2C_SDA_Source   = I2C_SDA_SRC_GPIO;
    ii.I2C_SCL_Source   = I2C_SCL_SRC_GPIO;
    ii.I2C_OwnSlaveAddr0 = 0x00;        /* 主机无需从机地址 */
    ii.I2C_OwnSlaveAddr1 = 0x00;
    ii.I2C_OwnSlaveAddr2 = 0x00;
    ii.I2C_OwnGc        = DISABLE;
    I2C_Master_Init(CW_I2C1, &ii);

    /* 手动设置 BRR：48MHz / (8 * 50kHz) - 1 = 119 */
    I2C_SetBaud(CW_I2C1, 119);

    I2C_Cmd(CW_I2C1, ENABLE);
}

/* ============================================================================
 * 固定档：写 0x0A = 索引 0~4 → 5/9/12/15/20V
 *   I2C 写入格式：[寄存器偏移, 值]
 * ============================================================================ */
uint8_t CH224A_SetLevel(uint8_t level)
{
    uint8_t buf[2];
    I2C_ErrorDef err;

    if (level > 4) level = 4;
    buf[0] = CH224A_REG_VOLTAGE;    /* 0x0A */
    buf[1] = level;                 /* 0~4 */

    err = I2C_MasterSendDataToSlave(CW_I2C1, CH224A_I2C_ADDR, buf, 2);
    return (err == I2C_NO_ERROR) ? 1 : 0;
}

/* ============================================================================
 * 读状态寄存器 0x09：先发寄存器地址，再读 1 字节
 *   返回值：0xFF = 写失败, 0xFE = 读失败, 其他 = 协议状态码
 * ============================================================================ */
uint8_t CH224A_GetStatus(void)
{
    uint8_t reg = CH224A_REG_STATUS;    /* 0x09 */
    uint8_t data = 0;
    I2C_ErrorDef err;

    /* 步骤1：写寄存器地址 0x09 */
    err = I2C_MasterSendDataToSlave(CW_I2C1, CH224A_I2C_ADDR, &reg, 1);
    if (err != I2C_NO_ERROR) return 0xFF;

    /* 步骤2：读 1 字节 */
    err = I2C_MasterRecDataFromSlave(CW_I2C1, CH224A_I2C_ADDR, &data, 1);
    if (err != I2C_NO_ERROR) return 0xFE;

    return data;
}

/* ============================================================================
 * PPS 连续电压设置
 *   步骤1：写 0x53 = 目标电压(uint8, 单位0.1V)     → 设定目标
 *   步骤2：写 0x0A = 0x06                           → 进入 PPS 模式
 * ============================================================================ */
uint8_t CH224A_SetPPS(float volt)
{
    uint8_t val;
    uint8_t buf[2];
    I2C_ErrorDef err;

    /* 钳位到 CH224A PPS 有效范围 */
    if (volt < 3.3f) volt = 3.3f;
    if (volt > 25.5f) volt = 25.5f;

    val = (uint8_t)(volt * 10.0f + 0.5f);   /* 四舍五入到 0.1V */

    /* 步骤1：写 0x53 = 目标电压 */
    buf[0] = CH224A_REG_PPS;        /* 0x53 */
    buf[1] = val;
    err = I2C_MasterSendDataToSlave(CW_I2C1, CH224A_I2C_ADDR, buf, 2);
    if (err != I2C_NO_ERROR) return 0;

    /* 步骤2：写 0x0A = 0x06 进入 PPS 模式 */
    buf[0] = CH224A_REG_VOLTAGE;    /* 0x0A */
    buf[1] = CH224A_PPS_MODE;       /* 0x06 */
    err = I2C_MasterSendDataToSlave(CW_I2C1, CH224A_I2C_ADDR, buf, 2);
    return (err == I2C_NO_ERROR) ? 1 : 0;
}
