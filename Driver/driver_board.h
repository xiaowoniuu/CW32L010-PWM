#ifndef __DRIVER_BOARD_H__
#define __DRIVER_BOARD_H__

#include <stdint.h>

/* ===== 全局状态（task 间共享，在 driver_board.c 中定义） ===== */
extern uint8_t  g_page;
extern uint8_t  g_value;
extern uint8_t  g_run_flag;
extern uint8_t  g_over_flag;           /* 超限停机标志 */
extern float    g_volt_protect;        /* 过压保护上限 (V) — 独立于诱骗电压，可单独调节（电压设置页） */
extern uint8_t  g_volt_sub;            /* 电压区子页: 0=诱骗协议设置, 1=最大电压设置, 2=最大电流设置 */
extern float    g_curr_max;            /* 电流上限 (mA) */

/* 电压选择模式 */
#define VOLT_MODE_FIXED 0              /* 固定档 5/9/12/15/20V */
#define VOLT_MODE_PPS   1              /* PPS 连续可调 3.3~25.5V */

extern uint8_t  g_volt_mode;           /* 电压模式：0=固定档, 1=PPS */
extern uint8_t  g_volt_fixed;          /* 固定档索引 0~4 → 5/9/12/15/20V */
extern float    g_volt_pps;            /* PPS 目标电压 (V) */

/* 应用当前电压设置到 CH224A（诱骗/输出协商电压）；过压保护上限 g_volt_protect 独立，不随诱骗电压绑定，返回 1=成功 */
uint8_t Volt_Apply(void);
extern uint8_t  g_pwm_min;             /* PWM 最低占空比 (%)，掉电保存 */
extern uint8_t  g_pwm_max;             /* PWM 最高占空比 (%)，掉电保存 */

/* ===== PWM 运行模式 ===== */
#define PWM_MODE_FIXED      0   // 固定占空比
#define PWM_MODE_RAMP       1   // 渐变模式（爬升+保持+下降）
#define PWM_MODE_INCREASE   2   // 渐变增大（从 min 到 max 步进）
#define PWM_MODE_DECREASE   3   // 渐变减小（从 max 到 min 步进）
#define PWM_MODE_UPDOWN     4   // 渐变增大变小（min→max→min 循环）
#define PWM_MODE_RANDOM     5   // 随机三角波（峰谷在 [min,max] 内随机漂移，斜率固定 1%/s）

extern uint8_t  g_pwm_mode;           // 当前模式 (0~5)
extern uint8_t  g_mode_base_pwm;      // 基础/最小占空比 (%)
extern uint8_t  g_mode_target_pwm;    // 目标/最大占空比 (%)
extern uint8_t  g_mode_hold_time;     // RAMP 保持时间 (秒)
extern uint16_t g_mode_ramp_time;     // RAMP 爬升/下降时间 (秒)
extern uint16_t g_mode_step_interval; // 步进间隔时间 (秒)，所有模式共用
extern uint16_t g_mode_up_hold;       // UPDOWN 顶部平台时间 (秒)
extern uint16_t g_mode_down_hold;     // UPDOWN 底部平台时间 (秒)
extern uint8_t  g_fixed_default_pwm;  /* FIXED 模式下次启动默认占空比（关停时记住当前运行值） */

/* ===== 定时开启/关闭设置 ===== */
extern uint8_t  g_timer_on_hours;       /* 定时开启：小时 (0~99) */
extern uint8_t  g_timer_on_minutes;     /* 定时开启：分钟 (0~59) */
extern uint8_t  g_timer_on_pwm;         /* 定时开启：目标占空比 (% 0~100) */
extern uint8_t  g_timer_on_dur_hours;   /* 定时开启：运行持续时间 小时 (0~99) */
extern uint8_t  g_timer_on_dur_minutes; /* 定时开启：运行持续时间 分钟 (0~59) */
extern uint8_t  g_timer_on_cycles;      /* 定时开启：循环次数 (0~99) */
extern uint8_t  g_timer_off_hours;      /* 定时关闭：小时 (0~99) */
extern uint8_t  g_timer_off_minutes;    /* 定时关闭：分钟 (0~59) */
extern uint8_t  g_timer_off_dur_hours;  /* 定时关闭：停止持续时间 小时 (0~99) */
extern uint8_t  g_timer_off_dur_minutes;/* 定时关闭：停止持续时间 分钟 (0~59) */
extern uint8_t  g_timer_off_cycles;     /* 定时关闭：循环次数 (0~99) */
extern uint8_t  g_timer_cycle_cur;      /* 当前已完成周期数 */
extern uint8_t  g_timer_subsel;         /* 时间字段子选中：0=编辑小时, 1=编辑分钟 */
extern uint8_t  g_timer_state;          /* 定时状态 0=空闲 1=ON阶段(运行) 2=OFF阶段(停止) */
extern uint32_t g_timer_remain;         /* 当前阶段剩余 tick (1 tick=10ms) */

/* ===== 缓启动/缓关断 ===== */
uint8_t Motor_IsRamping(void);         /* 返回 1 表示正在缓启/缓关中 */

/* ===== ADC 采样结果（全局共享，ISR 安全读取） ===== */
extern uint16_t g_adc_voltage_raw;     /* 电压 ADC 原始值 */
extern uint16_t g_adc_current_raw;     /* 电流 ADC 原始值 */

/* ===== 设定值掉电保存 ===== */
void Settings_Load(void);              /* 上电从 Flash 读取设定值（无效则用默认） */
uint8_t Settings_Save(void);           /* 保存设定值到 Flash，返回 1=成功（IR 学习后自动调用） */

/* ===== 按键 GPIO ===== */
void Key_GPIO_Init(void);
uint8_t Read_KEY_MODE(void);
uint8_t Read_KEY_DEC(void);
uint8_t Read_KEY_INC(void);

/* ===== 显示 ===== */
void Show_Current_Page(void);

/* ===== PWM 占空比设置与极性 =====
 * 已独立为 PWM 模块：Set_PWM_Duty() / g_pwm_invert 声明见 pwm.h
 * ============================================================ */

/* ===== 按键处理入口（在 BTIM2 10ms 定时中断中调用，脱离任务队列） ===== */
void Key_Process(void);             /* 按键扫描 + 事件处理 + PWM 联动 */

/* ===== 开机就绪标志：为 0 时 Key_Process 完全跳过，杜绝上电噪声误入设置页 ===== */
extern uint8_t g_sys_ready;

/* ===== 注册到调度器的板级任务函数 ===== */
int Task_LCD_Update(void *param);   /* 屏幕刷新：50ms  周期 */
int Task_ADC_Current(void *param);  /* 电流采样：10ms  周期 */
int Task_ADC_Voltage(void *param);  /* 电压采样：100ms 周期 */
int Task_Protect(void *param);      /* 超限保护：10ms  周期 */
int Task_Timer(void *param);         /* 定时开启/关闭计时：1s 周期 */
int Task_PWM_Mode(void *param);      /* 模式 PWM 步进计算：1s 周期 */
int Task_SoftRamp(void *param);      /* 缓启动/缓关断：50ms 周期 */

#endif
