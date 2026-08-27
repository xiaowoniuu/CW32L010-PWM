#ifndef __PWM_H__
#define __PWM_H__

#include <stdint.h>

/* ===== GTIM1 PWM 模块（PB04 = GTIM1CH3，电机控制） ===== */

void GTIM1_PWM_Init(void);        /* GTIM1 PWM 硬件初始化：48MHz/24=2MHz，周期100 → 20kHz */

void Set_PWM_Duty(uint16_t duty); /* 设置 PWM 占空比（0~1000 对应 0%~100%） */

extern uint8_t g_pwm_invert;      /* PWM 极性：0=高电平有效(默认, HIGH占比=duty), 1=低电平有效(LOW占比=duty) */

#endif /* __PWM_H__ */
