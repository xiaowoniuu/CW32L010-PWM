#ifndef __DRIVER_BOARD_H__
#define __DRIVER_BOARD_H__

#include <stdint.h>

/* ===== 全局状态（task 间共享，在 driver_board.c 中定义） ===== */
extern uint8_t  g_page;
extern int8_t   g_value;
extern uint8_t  g_run_flag;
extern uint8_t  g_lcd_dirty;

/* ===== ADC 采样结果（全局共享，ISR 安全读取） ===== */
extern uint16_t g_adc_voltage_raw;     /* 电压 ADC 原始值 */
extern uint16_t g_adc_current_raw;     /* 电流 ADC 原始值 */

/* ===== 按键 GPIO ===== */
void Key_GPIO_Init(void);
uint8_t Read_KEY_MODE(void);
uint8_t Read_KEY_RUN(void);
uint8_t Read_KEY_DEC(void);
uint8_t Read_KEY_INC(void);

/* ===== 显示 ===== */
void Show_Current_Page(void);

/* ===== PWM 占空比设置（0~1000 对应 0%~100%） ===== */
void Set_PWM_Duty(uint16_t duty);

/* ===== 注册到调度器的板级任务函数 ===== */
int Task_KeyScan(void    *param);   /* 按键扫描：10ms  周期 */
int Task_KeyEvent(void   *param);   /* 按键事件：20ms  周期 */
int Task_LCD_Update(void *param);   /* 屏幕刷新：100ms 周期 */
int Task_ADC_Current(void *param);  /* 电流采样：10ms  周期 */
int Task_ADC_Voltage(void *param);  /* 电压采样：100ms 周期 */

#endif
