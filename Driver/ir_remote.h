/**
 * @file ir_remote.h
 * @brief NEC 红外遥控解码模块（PB05 = IR 接收引脚）
 *
 * 硬件方案：
 *   PB05 → EXTI 双边沿中断（GPIOB_IRQHandler）
 *   BTIM1 → 自由计数 750kHz（1 tick ≈ 1.33µs），用于测量脉冲宽度
 *
 * NEC 协议时序（VS1838B 输出取反）：
 *   引导码：9ms mark + 4.5ms space
 *   逻辑 0：562.5µs mark + 562.5µs space
 *   逻辑 1：562.5µs mark + 1.6875ms space
 *   重复码：9ms mark + 2.25ms space + 562.5µs mark
 */
#ifndef __IR_REMOTE_H__
#define __IR_REMOTE_H__

#include <stdint.h>

/* ===== IR 事件类型 ===== */
typedef enum {
    IR_EVT_CLICK  = 0,      /* 单击（完整帧） */
    IR_EVT_DOUBLE = 1,      /* 双击（250ms 内同码连续两帧） */
    IR_EVT_REPEAT = 2       /* 长按连发（NEC 重复码） */
} IR_EventType;

/* ===== IR 回调函数类型 ===== */
typedef void (*IR_Callback_t)(uint8_t addr, uint8_t cmd, uint8_t evt);

/* ===== 初始化与处理 ===== */
void IR_Init(void);                         /* 初始化 PB05 中断 + BTIM1 */
void IR_SetCallback(IR_Callback_t cb);       /* 注册解码完成回调 */
void GPIOB_IRQHandler(void);                 /* PB05 外部中断 ISR（由 startup 调用） */

/* ===== 默认 IR→按键映射回调（注入 Key_InjectEvent） ===== */
void IR_DefaultCallback(uint8_t addr, uint8_t cmd, uint8_t evt);

/* ===== 红外学习功能 ===== */
#define IR_FUNC_MODE    0
#define IR_FUNC_INC     1
#define IR_FUNC_DEC     2
#define IR_FUNC_RUN     3
#define IR_FUNC_NUM     9           /* 红外功能键数量（0~3: MODE/INC/DEC/RUN 物理键；4~8: 导航快捷键） */

/* 红外导航快捷键命令（ir_remote.c 匹配到槽4~7 时写入，driver_board.c 在 Handle_Keys 消费） */
#define IR_NAV_NONE       0         /* 无命令 */
#define IR_NAV_RETURN     1         /* 返回主界面 */
#define IR_NAV_VOLT_CURR  2         /* 直接进入电压/电流设置 */
#define IR_NAV_PWM_LIMIT  3         /* 直接进入 PWM 限值设置 */
#define IR_NAV_IR_LEARN   4         /* 直接进入 IR 学习设置 */
#define IR_NAV_MODE_NEXT  5         /* IR MODE 键：仅单击=下一主循环页（不参与 key0 多击计数） */
#define IR_NAV_MODE_SWITCH  6       /* 模式切换快捷键：循环切换 FIXED/RAMP/UP/DOWN/UPDN */

extern volatile uint8_t g_ir_nav_cmd;

void    IR_LearnStart(uint8_t func);        /* 开始学习指定功能 */
void    IR_LearnCancel(void);               /* 取消当前学习 */
uint8_t IR_IsLearning(void);                /* 返回正在学的功能 (0xFF=无) */
uint8_t IR_TakeLearnDone(void);             /* 消费学完标志，返回 1=刚学完 */
uint8_t IR_GetLearnedCode(uint8_t func, uint8_t *addr, uint8_t *cmd); /* 读已学码值，返回 1=有效 */
void    IR_SetLearnedCode(uint8_t func, uint8_t addr, uint8_t cmd);   /* 写已学码值（Flash 加载用） */
void    IR_ClearLearned(uint8_t func);      /* 清除指定功能的学习映射 */
void    IR_Tick(void);                      /* 每 10ms 调用一次（处理学习超时） */

#endif /* __IR_REMOTE_H__ */
