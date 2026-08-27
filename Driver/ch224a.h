/**
 * @file ch224a.h
 * @brief CH224A PD/QC 诱骗芯片驱动（通过 I2C1 调节输出电压）
 *
 * 引脚分配：
 *   PA05 = I2C1_SDA (AF4) → CFG3
 *   PA06 = I2C1_SCL (AF4) → CFG2
 *
 * 电压设置：
 *   - 固定档 (reg 0x0A)：写 0~4 对应 5/9/12/15/20V
 *   - PPS 连续 (reg 0x53 + reg 0x0A=0x06)：写目标电压(0.1V)后进入 PPS 模式
 */
#ifndef __CH224A_H__
#define __CH224A_H__

#include <stdint.h>

/* CH224A I2C 7 位地址 0x23，左移 1 位后 = 0x46（CW32 库不自动左移）
 * 注：数据手册标注 0x22(0x44)，但实际焊接的这颗响应地址为 0x23(0x46) */
#define CH224A_I2C_ADDR     0x46

/* 离散档位选择寄存器：写 0~4 对应 5/9/12/15/20V，写 0x06 进入 PPS 模式 */
#define CH224A_REG_VOLTAGE  0x0A

/* PPS 连续电压寄存器：写入 (电压 × 10)，单位 0.1V，范围 33~255 (3.3V~25.5V) */
#define CH224A_REG_PPS      0x53

/* 电压档位索引 */
#define CH224A_VOLT_IDX_5V  0
#define CH224A_VOLT_IDX_9V  1
#define CH224A_VOLT_IDX_12V 2
#define CH224A_VOLT_IDX_15V 3
#define CH224A_VOLT_IDX_20V 4

/* PPS 模式标记：写入 CH224A_REG_VOLTAGE 以进入 PPS 模式 */
#define CH224A_PPS_MODE     0x06

/* I2C 状态寄存器：读回当前协议状态 */
#define CH224A_REG_STATUS   0x09

/* ===== 公开接口 ===== */
void CH224A_Init(void);                     /* 初始化 I2C1 主机 */
uint8_t CH224A_SetLevel(uint8_t level);     /* 固定档 0~4 → 5/9/12/15/20V */
uint8_t CH224A_SetPPS(float volt);          /* PPS 连续电压设置 (3.3~25.5V) */
uint8_t CH224A_GetStatus(void);             /* 读 0x09 寄存器，返回协议状态；0xFF=写失败, 0xFE=读失败 */

#endif /* __CH224A_H__ */
