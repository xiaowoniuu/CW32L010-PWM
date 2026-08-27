/**
 * @file driver_board.c
 * @brief CW32L010 板级任务：按键扫描、按键事件处理、LCD刷新、PWM联动
 *
 * 任务时间基准：OnTask() 每 10ms 被 BTIM2 ISR 调用一次
 * 任务 time 单位：tick = 10ms（return N 表示 N×10ms 后再次执行）
 */

#include "driver_board.h"
#include "pwm.h"
#include "Key.h"
#include "st7567.h"
#include "kernel.h"
#include "adc_sample.h"
#include "ch224a.h"
#include "ir_remote.h"
#include "cw32l010_flash.h"
#include <stdlib.h>     // abs()
#include <stdio.h>      // snprintf

/* ========== 全局状态（任务间共享） ========== */
#define  PAGE_TOTAL  8          // 0=控制页,1=电压区(诱骗协议/Vmax),2=电压区(电流),3=PWM限值,4=定时开启,5=定时关闭,6=PWM模式,7=IR学习
uint8_t  g_page     = 0;       // 当前页面
uint8_t  g_sys_ready = 0;       // 开机就绪标志：0=忽略所有按键，1=正常（main.c 末尾置位）
uint8_t  g_value    = 0;       // 占空比百分比（0 ~ 100）
uint8_t  g_run_flag = 0;       // RUN 键状态
uint8_t  g_over_flag = 0;      // 超限停机标志
float    g_volt_protect = 14.0f; // 过压保护上限 (V) — 独立于诱骗电压，默认 12V+2V 裕量；电压设置页可调
float    g_curr_max = 1000.0f; // 电流上限 (mA)，满量程 3.3A
uint8_t  g_pwm_min  = 0;       // PWM 最低占空比 (%)
uint8_t  g_pwm_max  = 100;     // PWM 最高占空比 (%)
uint8_t  g_settings_sel = 0;   // 设定页选中项：页1=0/1, 页2=0, 页3=0/1, 页4=0~3(4项), 页5=0~2(3项), 页6=0~4
uint8_t  g_ir_learn_page = 0;  // IR 学习子页：0=物理键映射 1=导航快捷键
volatile uint8_t g_ir_nav_cmd = 0;  // 红外导航快捷键命令（IR_NAV_*，由 ir_remote.c 写入，Handle_Keys 消费）

/* ========== 电压选择模式 ========== */
uint8_t  g_volt_mode  = VOLT_MODE_FIXED;   /* 0=固定档, 1=PPS */
uint8_t  g_volt_fixed = CH224A_VOLT_IDX_12V; /* 默认 12V */
float    g_volt_pps   = 9.0f;              /* PPS 默认 9.0V */
uint8_t  g_volt_sub   = 0;                 /* 电压区子页: 0=诱骗协议设置, 1=最大电压设置, 2=最大电流设置 */

/* 固定档位电压映射 */
static const float s_fixed_volt[3] = {5.0f, 9.0f, 12.0f};

/* 过压保护上限（Vmax）范围/步进 —— 与诱骗电压解耦，可单独调节 */
#define VMAX_MIN     0.0f
#define VMAX_MAX    30.0f
#define VMAX_STEP    0.1f
#define VPROT_MARGIN 2.0f   /* 默认/自动兜底时，保护上限 = 诱骗电压 + 此裕量(V) */

/* ========== 缓启动/缓关断（5 秒匀速升降） ========== */
#define SOFT_RAMP_TIME_MS  5000            /* 缓动总时间 5 秒 */
#define SOFT_RAMP_INTERVAL 50              /* 每步间隔 50ms */
#define SOFT_RAMP_STEPS    (SOFT_RAMP_TIME_MS / SOFT_RAMP_INTERVAL)  /* 100 步 */

static uint8_t  g_soft_ramp  = 0;         /* 0=空闲, 1=缓启中, 2=缓关中 */
static uint16_t g_ramp_duty  = 0;         /* 当前缓动占空比 (0~1000) */
static uint16_t g_ramp_step  = 0;         /* 每步增量 */
static uint16_t g_ramp_target= 0;         /* 目标占空比 (0~1000) */

uint8_t Motor_IsRamping(void) { return g_soft_ramp != 0; }

/* ========== 定时开启/关闭设置 ========== */
uint8_t  g_timer_on_hours   = 0;   // 定时开启：小时 (0~99)
uint8_t  g_timer_on_minutes = 0;   // 定时开启：分钟 (0~59)
uint8_t  g_timer_on_pwm     = 50;  // 定时开启：目标占空比 (% 0~100)
uint8_t  g_timer_off_hours     = 0;   // 定时关闭：小时 (0~99)
uint8_t  g_timer_off_minutes   = 0;   // 定时关闭：分钟 (0~59)
uint8_t  g_timer_on_dur_hours  = 0;   // 定时开启：运行持续时间 小时 (0~99)
uint8_t  g_timer_on_dur_minutes= 0;   // 定时开启：运行持续时间 分钟 (0~59)
uint8_t  g_timer_on_cycles     = 1;   // 定时开启：循环次数 (默认1)
uint8_t  g_timer_off_dur_hours = 0;   // 定时关闭：停止持续时间 小时 (0~99)
uint8_t  g_timer_off_dur_minutes=0;   // 定时关闭：停止持续时间 分钟 (0~59)
uint8_t  g_timer_off_cycles    = 1;   // 定时关闭：循环次数 (默认1)
uint8_t  g_timer_cycle_cur     = 0;   // 当前剩余循环次数（倒计数）
uint8_t  g_timer_subsel        = 0;   // 时间字段子选中：0=编辑小时 1=编辑分钟
uint8_t  g_timer_state         = 0;   // 0=空闲 1=ON阶段(电机运行) 2=OFF阶段(电机停止)
uint32_t g_timer_remain        = 0;   // 当前阶段剩余 tick (1 tick=10ms)
static uint8_t g_timer_off_mode = 0;  // 0=定时开启模式(原停止) 1=定时关闭模式(原运行)

/* ========== PWM 运行模式全局变量 ========== */
uint8_t  g_pwm_mode        = PWM_MODE_FIXED;  // 当前模式，默认固定
uint8_t  g_fixed_default_pwm = 0;             // FIXED 模式下次启动默认占空比（关停时记住当前运行值）
uint8_t  g_mode_base_pwm   = 20;              // 基础/最小占空比 (%)
uint8_t  g_mode_target_pwm = 80;              // 目标/最大占空比 (%)
uint8_t  g_mode_hold_time  = 30;              // RAMP 保持时间 (秒)
uint16_t g_mode_ramp_time  = 10;              // RAMP 爬升/下降时间 (秒)
uint16_t g_mode_step_interval = 1;            // 步进间隔时间 (秒)，默认 1s
uint16_t g_mode_up_hold       = 10;           // UPDOWN 顶部平台时间 (秒)
uint16_t g_mode_down_hold     = 10;           // UPDOWN 底部平台时间 (秒)

/* ========== 设定值量程与默认 ========== */
#define  VMAX_MIN   0.0f
#define  VMAX_MAX   30.0f
#define  VMAX_STEP  0.1f
#define  IMAX_MIN   0.0f
#define  IMAX_MAX   3300.0f
#define  IMAX_STEP  10.0f

/* ========== 值掉电保存（Flash 最后一页） ========== */
#define  FLASH_SETTINGS_PAGE  127
#define  FLASH_SETTINGS_ADDR  (FLASH_SETTINGS_PAGE * FLASH_PAGE_SIZE)
#define  SETTINGS_MAGIC_OLD   0x55AA55DFu   /* 旧版：pwm_invert 极性语义与硬件相反（旧1=正常正向=新版0） */
#define  SETTINGS_MAGIC       0x55AA55E0u   /* bump: 修正 pwm_invert 极性语义 */

typedef struct {
    uint32_t magic;     // 校验魔数
    float    volt_max;  // 保留兼容（旧版存储的诱骗电压，不再使用）
    float    curr_max;  // 电流上限
    uint8_t  pwm_min;   // PWM 最低占空比 (%)
    uint8_t  pwm_max;   // PWM 最高占空比 (%)
    uint8_t  pwm_invert;// PWM 极性：0=高电平有效(默认, HIGH占比=duty), 1=低电平有效(LOW占比=duty)
    uint8_t  volt_mode; // 电压模式：0=固定档, 1=PPS
    uint8_t  volt_fixed;// 固定档索引 0~4
    float    volt_pps;  // PPS 电压值 (V)
    uint8_t  ir_addr[9];// 红外学习：地址（0~3 物理键 / 4~7 导航快捷键 / 8 模式切换）
    uint8_t  ir_cmd[9]; // 红外学习：命令码
    uint16_t ir_valid;  // 有效位掩码 (bit0~8)
    float    volt_protect; // 过压保护上限(V)，独立于诱骗电压，可单独调节（置于末尾，不破坏旧版字段偏移）
} Settings_t;

static uint8_t  g_save_msg   = 0;       // 保存提示：0=无, 1=成功, 2=失败
static uint16_t g_save_msg_t = 0;       // 提示显示倒计时（Task_LCD 每 50ms 减 1）

/* 上电读取设定值；校验失败则用默认值 */
void Settings_Load(void)
{
    const Settings_t *p = (const Settings_t *)FLASH_SETTINGS_ADDR;
    uint8_t old_fmt = (p->magic == SETTINGS_MAGIC_OLD);   /* 旧版存储：极性语义与新版相反 */
    if ((p->magic == SETTINGS_MAGIC || old_fmt) &&
        p->curr_max >= IMAX_MIN && p->curr_max <= IMAX_MAX) {
        g_curr_max = p->curr_max;
        g_pwm_min  = (p->pwm_min == 0xFF) ? 0   : p->pwm_min;
        g_pwm_max  = (p->pwm_max == 0xFF) ? 100 : p->pwm_max;
        if (old_fmt) {
            /* 旧版：1=低电平有效但实际=正常正向 → 等价于新版 0=高电平有效，取反迁移 */
            g_pwm_invert = (p->pwm_invert <= 1) ? (uint8_t)(p->pwm_invert ^ 1) : 0;
        } else {
            g_pwm_invert = (p->pwm_invert <= 1) ? p->pwm_invert : 0;
        }
        g_volt_mode  = (p->volt_mode <= 1) ? p->volt_mode : VOLT_MODE_FIXED;
        g_volt_fixed = (p->volt_fixed <= 2) ? p->volt_fixed : CH224A_VOLT_IDX_12V;
        g_volt_pps   = p->volt_pps;
        /* 过压保护上限 Vmax：独立于诱骗电压，校验合法后加载，否则按诱骗电压+裕量兜底 */
        {
            float decoy = (g_volt_mode == VOLT_MODE_FIXED) ? s_fixed_volt[g_volt_fixed] : g_volt_pps;
            if (p->volt_protect >= VMAX_MIN && p->volt_protect <= VMAX_MAX)
                g_volt_protect = p->volt_protect;
            else
                g_volt_protect = decoy + VPROT_MARGIN;
            if (g_volt_protect < decoy)    g_volt_protect = decoy;
            if (g_volt_protect > VMAX_MAX) g_volt_protect = VMAX_MAX;
        }
        /* 加载红外学习映射 */
        for (uint8_t i = 0; i < IR_FUNC_NUM; i++) {
            if (p->ir_valid & ((uint16_t)1 << i)) {
                IR_SetLearnedCode(i, p->ir_addr[i], p->ir_cmd[i]);
            } else {
                IR_ClearLearned(i);
            }
        }
    } else {
        /* Magic 不匹配 → 清空所有红外学习映射 */
        for (uint8_t i = 0; i < IR_FUNC_NUM; i++) {
            IR_ClearLearned(i);
        }
    }
    /* 定时开启 PWM 默认以最小 PWM 值为准（不管 Flash 是否有效都执行） */
    g_timer_on_pwm = g_pwm_min;
}

/* ============================================================================
 * 真正写入 Flash（擦除+编程最后一页）
 *
 * 【必须放在 RAM 执行 —— 这是"断电重启后设定值丢失"的根因修复】
 *   CW32L010 在 Flash 擦除/编程期间，CPU 不能从 Flash 取指（会 HardFault 死机）。
 *   原函数及调用的库函数都在 Flash 上执行，擦写时 CPU 仍在 Flash 取指 → 死机，
 *   0xFE00 页从未被真正写入，于是每次上电 Settings_Load() 都读到 0xFF → 回默认值。
 *   本函数改为直接操作 FLASH 寄存器，并用 __attribute__((section(".ramfunc"))) 置于
 *   RAM（由链接脚本在上电时从 Flash 复制到 RAM），擦写时执行流在 RAM，问题消除。
 * ========================================================================== */
/* 写入 Flash 最后一页（擦除+编程+回读校验），返回 1=成功 0=失败。
 * 必须放 RAM：CW32L010 擦写 Flash 期间不能从 Flash 取指，否则 HardFault。 */
__attribute__((section(".ramfunc"), noinline, used))
static uint8_t Flash_SaveSettings(void)
{
    Settings_t s;
    uint32_t  addr     = FLASH_SETTINGS_ADDR;
    uint32_t  blk_mask = (uint32_t)1u << (FLASH_SETTINGS_PAGE / 8); /* 该页所在锁定位 */
    uint16_t  n;
    uint8_t   ok = 0;

    s.magic    = SETTINGS_MAGIC;
    s.volt_max     = 0.0f;            // 兼容保留字段（旧版诱骗电压，不再使用）
    s.volt_protect = g_volt_protect;  // 过压保护上限（独立设置）
    s.curr_max = g_curr_max;
    s.pwm_min    = g_pwm_min;
    s.pwm_max    = g_pwm_max;
    s.pwm_invert = g_pwm_invert;
    s.volt_mode  = g_volt_mode;
    s.volt_fixed = g_volt_fixed;
    s.volt_pps   = g_volt_pps;
    /* 写入红外学习映射 */
    s.ir_valid = 0;
    for (uint16_t fi = 0; fi < IR_FUNC_NUM; fi++) {
        uint8_t a, c;
        if (IR_GetLearnedCode((uint8_t)fi, &a, &c)) {
            s.ir_addr[fi] = a;
            s.ir_cmd[fi]  = c;
            s.ir_valid   |= ((uint16_t)1 << fi);
        } else {
            s.ir_addr[fi] = 0;
            s.ir_cmd[fi]  = 0;
        }
    }
    /* 解锁目标页所在区块（PAGELOCK 的 bit=1 表示解锁可写） */
    CW_FLASH->PAGELOCK = 0x5A5A0000UL | CW_FLASH->PAGELOCK | blk_mask;

    /* ---- 擦除整页（写任意值到页内地址触发整页擦除） ---- */
    while (CW_FLASH->ISR_f.BUSY);
    CW_FLASH->ICR = 0x00;
    uint32_t cr1bak = CW_FLASH->CR1;
    CW_FLASH->CR1 = 0x5A5A0000UL | (cr1bak | 0x02u);   /* 0x02 = 页擦模式 */
    *((volatile uint8_t *)(FLASH_SETTINGS_PAGE * FLASH_PAGE_SIZE)) = 0x00;
    while (CW_FLASH->ISR_f.BUSY);
    CW_FLASH->CR1 = 0x5A5A0000UL | cr1bak;

    /* ---- 编程：逐字节写入结构体（magic + volt_max + curr_max） ---- */
    while (CW_FLASH->ISR_f.BUSY);
    CW_FLASH->ICR = 0x00;
    cr1bak = CW_FLASH->CR1;
    CW_FLASH->CR1 = 0x5A5A0000UL | (cr1bak | 0x01u);   /* 0x01 = 页写模式 */
    for (n = 0; n < (uint16_t)sizeof(Settings_t); n++) {
        *((volatile uint8_t *)addr) = ((uint8_t *)&s)[n];
        while (CW_FLASH->ISR_f.BUSY);
        addr++;
    }
    CW_FLASH->CR1 = 0x5A5A0000UL | cr1bak;

    /* 重新锁定该区块 */
    CW_FLASH->PAGELOCK = (0x5A5A0000UL | CW_FLASH->PAGELOCK) & (~blk_mask);

    /* ---- 回读校验：确认写入成功 ---- */
    const Settings_t *p = (const Settings_t *)FLASH_SETTINGS_ADDR;
    if (p->magic == SETTINGS_MAGIC &&
        p->curr_max == s.curr_max &&
        p->pwm_min  == s.pwm_min &&
        p->pwm_max  == s.pwm_max &&
        p->volt_mode  == s.volt_mode &&
        p->volt_fixed == s.volt_fixed &&
        p->volt_pps   == s.volt_pps &&
        p->volt_protect == s.volt_protect &&
        p->ir_valid   == s.ir_valid) {
        ok = 1;
    }
    return ok;
}

/* 公开包装：供外部模块（如 IR 学习）触发保存 */
uint8_t Settings_Save(void)
{
    return Flash_SaveSettings();
}

/* ============================================================================
 * 应用当前电压设置到 CH224A（诱骗/输出协商电压）。
 * 过压保护上限 g_volt_protect 独立于诱骗电压，仅在其低于当前诱骗电压时
 * 自动抬到诱骗电压（保证能正常开机）；用户可在电压设置页单独调高，以应对
 * 诱骗电压不准（实测偏高）的场景。返回 1=成功，0=失败
 * ============================================================================ */
uint8_t Volt_Apply(void)
{
    /* 保护上限与诱骗电压解耦：仅在低于诱骗电压时自动抬升，避免无法开机 */
    float decoy = (g_volt_mode == VOLT_MODE_FIXED) ? s_fixed_volt[g_volt_fixed] : g_volt_pps;
    if (g_volt_protect < decoy)    g_volt_protect = decoy;
    if (g_volt_protect > VMAX_MAX) g_volt_protect = VMAX_MAX;

    if (g_volt_mode == VOLT_MODE_FIXED) {
        return CH224A_SetLevel(g_volt_fixed);
    } else {
        return CH224A_SetPPS(g_volt_pps);
    }
}

/* ============================================================================
 * 缓启动/缓关断辅助 + Task_SoftRamp
 *
 * 软启动：先接通 PA02 电源，再从 0 匀速升到目标占空比（默认 5 秒）
 * 软关断：先从当前占空比匀速降到 0，再切断 PA02 电源
 *
 * 注意：
 *   - 缓启/缓关期间不接受按键调占空比（INC/DEC 被忽略）
 *   - 保护停机 = 立即切断（过压/过流必须快切，防冲击）
 *   - 缓启中被停机 → 转为缓关（从当前位置匀降，不骤停）
 *   - 其它停止（手动启停、取消定时、定时到点）均走缓关断
 * ============================================================================ */

/* 取消任何正在进行的缓动，立即关断（用于保护、取消定时、中途停机） */
static void SoftRamp_Cancel(void)
{
    g_soft_ramp = 0;
}

/* 发起软启动：先通电，再从 0 匀升至目标占空比 */
static void SoftStart_Motor(uint16_t duty_0_1000)
{
    g_soft_ramp = 0;                    /* 先取消任何旧的缓动 */
    Motor_Power_On();
    g_ramp_duty   = 0;
    g_ramp_target = duty_0_1000;
    g_ramp_step   = (duty_0_1000 >= (uint16_t)SOFT_RAMP_STEPS)
                    ? (duty_0_1000 / SOFT_RAMP_STEPS) : 1;
    g_soft_ramp   = 1;                  /* 开始缓启 */
    Set_PWM_Duty(0);                    /* 从零开始 */
}

/* 发起软关断：先匀降至 0，途中不断电；到 0 后由 Task_SoftRamp 关断 */
static void SoftStop_Motor(void)
{
    if (g_soft_ramp == 1) {
        /* 缓启中被停机 → 从当前位置立即转为缓关，不继续加速也不骤停 */
        if (g_pwm_mode == PWM_MODE_FIXED) {
            g_fixed_default_pwm = (uint8_t)g_value;   /* 记住停前运行值 */
        }
        g_ramp_target = 0;
        g_ramp_step   = (g_ramp_duty >= (uint16_t)SOFT_RAMP_STEPS)
                        ? (g_ramp_duty / SOFT_RAMP_STEPS) : 1;
        g_soft_ramp   = 2;                  /* 转为缓关 */
        return;
    }
    if (!Motor_Power_GetState()) return;  /* 已经断电，无需操作 */

    if (g_pwm_mode == PWM_MODE_FIXED) {
        g_fixed_default_pwm = (uint8_t)g_value;   /* 记住关停时的运行占空比 */
    }

    /* 从 g_value 同步当前真实占空比，避免 g_ramp_duty 是旧缓存导致第一拍突跳 */
    g_ramp_duty   = (uint16_t)(g_value * 10);
    g_ramp_target = 0;
    g_ramp_step   = (g_ramp_duty >= (uint16_t)SOFT_RAMP_STEPS)
                    ? (g_ramp_duty / SOFT_RAMP_STEPS) : 1;
    g_soft_ramp   = 2;                  /* 开始缓关 */
}

/* 立即关断（仅限保护停机，必须快切） */
static void ImmediateStop_Motor(void)
{
    SoftRamp_Cancel();
    Motor_Power_Off();
    Set_PWM_Duty(0);
}

/* 返回当前模式"开启时缓启动要达到的目标占空比"：
 *   RAMP / UP / UPDN：起始点 = 基础(最小)占空比
 *   DOWN：            起始点 = 目标(最大)占空比
 *   FIXED：           返回 0（由调用处取 g_fixed_default_pwm 或定时器设定） */
static uint8_t Mode_StartPWM(void)
{
    switch (g_pwm_mode) {
    case PWM_MODE_RAMP:
    case PWM_MODE_INCREASE:
    case PWM_MODE_UPDOWN:
    case PWM_MODE_RANDOM:
        return g_mode_base_pwm;
    case PWM_MODE_DECREASE:
        return g_mode_target_pwm;
    default:                            /* FIXED */
        return 0;
    }
}

/* Task: 缓启动/缓关断 每 50ms 执行一次（return 5 = 5 tick = 50ms） */
int Task_SoftRamp(void *param)
{
    (void)param;
    if (g_soft_ramp == 0) return 5;

    if (g_soft_ramp == 1) {                     /* 缓启中 */
        g_ramp_duty += g_ramp_step;
        if (g_ramp_duty >= g_ramp_target) {
            g_ramp_duty  = g_ramp_target;
            g_soft_ramp  = 0;
        }
        g_value = (uint8_t)(g_ramp_duty / 10);  /* 更新显示值 */
        Set_PWM_Duty(g_ramp_duty);
    } else if (g_soft_ramp == 2) {              /* 缓关中：每 50ms 走一步，100 步匀速到 0 */
        if (g_ramp_duty > g_ramp_step) {
            g_ramp_duty -= g_ramp_step;
        } else {
            g_ramp_duty = 0;
            Set_PWM_Duty(0);
            Motor_Power_Off();
            g_soft_ramp = 0;
            if (g_pwm_mode != PWM_MODE_FIXED) {
                g_value = g_pwm_min;   /* 非 FIXED：缓停完成后再复位到最小，下次启动从 min 起 */
            }
            return 5;
        }
        g_value = (uint8_t)(g_ramp_duty / 10);  /* 更新显示值 */
        Set_PWM_Duty(g_ramp_duty);
    }
    return 5;                                   /* 50ms 后再执行 */
}

/* ========== ADC 采样结果（全局共享） ========== */
uint16_t g_adc_voltage_raw = 0;   // 电压 ADC 原始值
uint16_t g_adc_current_raw = 0;   // 电流 ADC 原始值

/* ========== 按键 GPIO 读取函数 ========== */
void Key_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    CW_SYSCTRL->AHBEN_f.GPIOA = 1;
    CW_SYSCTRL->AHBEN_f.GPIOB = 1;

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT_PULLUP;
    GPIO_InitStruct.IT   = GPIO_IT_NONE;

    GPIO_InitStruct.Pins = GPIO_PIN_0 | GPIO_PIN_1;   // PA00=KEY_MODE, PA01=KEY_INC
    GPIO_Init(CW_GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pins = GPIO_PIN_6;                // PB06=KEY_DEC（PB05已改为IR接收）
    GPIO_Init(CW_GPIOB, &GPIO_InitStruct);
}

uint8_t Read_KEY_MODE(void) { return GPIO_ReadPin(CW_GPIOA, GPIO_PIN_1); }
uint8_t Read_KEY_DEC(void)  { return GPIO_ReadPin(CW_GPIOB, GPIO_PIN_6); }
uint8_t Read_KEY_INC(void)  { return GPIO_ReadPin(CW_GPIOA, GPIO_PIN_0); }

/* ========== 显示函数 ========== */

/* 控制页：顶部两行显示设定上限，下方实时电压/电流/占空比/进度条/RUN */
static void Show_Page0(void)
{
    char buf[20];
    LCD_Clear();

    /* ---- 顶部两行：设定上限 ---- */
    snprintf(buf, sizeof(buf), "Vmax:%.1fV%c", g_volt_protect,
             (g_volt_mode == VOLT_MODE_PPS) ? 'P' : 'F');
    LCD_DrawString5x7(4, 0, buf, COLOR_BLACK);
    snprintf(buf, sizeof(buf), "Imax:%.0fmA", g_curr_max);
    LCD_DrawString5x7(4, 8, buf, COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    /* ---- 实时电压显示 ---- */
    {
        float v = g_adc_voltage_raw * 3.3f / 4096.0f * 133.7f / 34.8f;
        snprintf(buf, sizeof(buf), "Volt: %5.2fV", v);
        LCD_DrawString5x7(4, 18, buf, COLOR_BLACK);
    }

    /* ---- 实时电流显示 ---- */
    {
        float i_ma = g_adc_current_raw * 3.3f / 4096.0f / CURR_V_PER_A * 1000.0f - CURR_OFFSET_MA;
        if (i_ma < 0) i_ma = 0;
        snprintf(buf, sizeof(buf), "Curr: %5.1fmA", i_ma);
        LCD_DrawString5x7(4, 27, buf, COLOR_BLACK);
    }

    /* ---- PWM 占空比显示（0~100%，到限值显示 MAX/MIN 标识，右侧显示模式名） ---- */
    {
        const char *mode_name[] = {"FIXED", "RAMP", "UP", "DOWN", "UPDN", "RND"};
        if (g_value >= g_pwm_max)
            snprintf(buf, sizeof(buf), "Duty:%3d%% MAX", (int)g_value);
        else if (g_value <= g_pwm_min)
            snprintf(buf, sizeof(buf), "Duty:%3d%% MIN", (int)g_value);
        else
            snprintf(buf, sizeof(buf), "Duty:%3d%%", (int)g_value);
        LCD_DrawString5x7(4, 36, buf, COLOR_BLACK);
        /* 右侧显示当前模式名（缓启/缓关中显示 SOFT） */
        if (g_soft_ramp)
            LCD_DrawString5x7(80, 36, "SOFT", COLOR_BLACK);
        else if (g_pwm_mode <= PWM_MODE_RANDOM)
            LCD_DrawString5x7(80, 36, mode_name[g_pwm_mode], COLOR_BLACK);
    }

    /* ---- 定时状态/进度条 行 (y=46) ---- */
    if (g_timer_state == 1) {
        uint32_t tt = g_timer_remain / 100;       /* 剩余秒数 */
        uint8_t hh = (uint8_t)(tt / 3600);
        uint8_t mm = (uint8_t)((tt % 3600) / 60);
        uint8_t ss = (uint8_t)(tt % 60);
        uint8_t max_c = g_timer_off_mode ? g_timer_off_cycles : g_timer_on_cycles;
        if (g_timer_cycle_cur <= 1) {
            /* DUR=0 或最后一次循环 */
            snprintf(buf, sizeof(buf), "T-ON:%02d:%02d:%02dC:N/A", hh, mm, ss);
        } else {
            snprintf(buf, sizeof(buf), "T-ON:%02d:%02d:%02dC:%d/%d",
                     hh, mm, ss, (int)g_timer_cycle_cur, (int)max_c);
        }
        LCD_DrawString5x7(4, 46, buf, COLOR_BLACK);
    } else if (g_timer_state == 2) {
        uint32_t tt = g_timer_remain / 100;
        uint8_t hh = (uint8_t)(tt / 3600);
        uint8_t mm = (uint8_t)((tt % 3600) / 60);
        uint8_t ss = (uint8_t)(tt % 60);
        uint8_t max_c = g_timer_off_mode ? g_timer_off_cycles : g_timer_on_cycles;
        if (g_timer_cycle_cur <= 1) {
            snprintf(buf, sizeof(buf), "T-OFF:%02d:%02d:%02dC:N/A", hh, mm, ss);
        } else {
            snprintf(buf, sizeof(buf), "T-OFF:%02d:%02d:%02dC:%d/%d",
                     hh, mm, ss, (int)g_timer_cycle_cur, (int)max_c);
        }
        LCD_DrawString5x7(4, 46, buf, COLOR_BLACK);
    } else if (g_timer_cycle_cur > 0) {
        /* 所有周期已完成 */
        LCD_DrawString5x7(4, 46, "TMR DONE", COLOR_BLACK);
    } else {
        /* 进度条：按 g_value 比例显示（0~100 → 0~116px） */
        uint8_t bar_len = (uint8_t)(g_value * 116 / 100);
        LCD_DrawRectangle(4, 46, 120, 8, COLOR_BLACK);
        if (bar_len > 0)
            LCD_FillRectangle(6, 48, bar_len, 4, COLOR_BLACK);
    }

    /* ---- RUN 状态 / 超限提示 ---- */
    if (g_timer_state == 1) {
        LCD_DrawString5x7(4, 56, "RUN: TIMER ON", COLOR_BLACK);
    } else if (g_timer_state == 2) {
        LCD_DrawString5x7(4, 56, "RUN: TIMER OFF", COLOR_BLACK);
    } else if (g_run_flag && Motor_Power_GetState()) {
        LCD_DrawString5x7(4, 56, "RUN: ON ", COLOR_BLACK);
    } else {
        LCD_DrawString5x7(4, 56, "RUN: OFF", COLOR_BLACK);
    }
    if (g_over_flag)
        LCD_DrawString5x7(52, 56, "OVER", COLOR_BLACK);

    /* 保存结果提示（约 1.5s 后自动消失） */
    if (g_save_msg) {
        LCD_DrawString5x7(4, 40,
            g_save_msg == 1 ? ">> SAVED OK <<" : ">> SAVE FAIL <<", COLOR_BLACK);
    }

    LCD_Update();
}

/* 设定页：反白选中项，用 INC/DEC 调节电流上限 */
static void Show_Page1(void)
{
    char buf[20];
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "IMAX SET", COLOR_BLACK);
    LCD_DrawString5x7(104, 2, "3/3", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    snprintf(buf, sizeof(buf), "Imax:%.0fmA", g_curr_max);
    if (g_settings_sel == 0) {
        LCD_FillRectangle(0, 18, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 19, buf, COLOR_WHITE);
    } else {
        LCD_DrawString5x7(4, 19, buf, COLOR_BLACK);
    }

    LCD_DrawString5x7(4, 48, "MODE:next LONG:save", COLOR_BLACK);
    LCD_DrawString5x7(4, 56, "+/- :adjust", COLOR_BLACK);

    /* 保存结果提示（约 1.5s 后自动消失） */
    if (g_save_msg) {
        LCD_DrawString5x7(4, 40,
            g_save_msg == 1 ? ">> SAVED OK <<" : ">> SAVE FAIL <<", COLOR_BLACK);
    }

    LCD_Update();
}

/* 设定页 2：设置 PWM 最低 / 最高占空比 / 极性（接在电压/电流设定页之后） */
static void Show_Page2(void)
{
    char buf[20];
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "SET PWM LIMIT", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    /* 第1行：Pmin */
    snprintf(buf, sizeof(buf), "Pmin:%3d%%", (int)g_pwm_min);
    if (g_settings_sel == 0) {
        LCD_FillRectangle(0, 18, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 19, buf, COLOR_WHITE);
    } else {
        LCD_DrawString5x7(4, 19, buf, COLOR_BLACK);
    }

    /* 第2行：Pmax */
    snprintf(buf, sizeof(buf), "Pmax:%3d%%", (int)g_pwm_max);
    if (g_settings_sel == 1) {
        LCD_FillRectangle(0, 27, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 28, buf, COLOR_WHITE);
    } else {
        LCD_DrawString5x7(4, 28, buf, COLOR_BLACK);
    }

    /* 第3行：Polarity */
    snprintf(buf, sizeof(buf), "Polar:%s", g_pwm_invert ? "LOW " : "HIGH");
    if (g_settings_sel == 2) {
        LCD_FillRectangle(0, 36, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 37, buf, COLOR_WHITE);
    } else {
        LCD_DrawString5x7(4, 37, buf, COLOR_BLACK);
    }

    /* 保存提示 */
    if (g_save_msg) {
        LCD_DrawString5x7(4, 46,
            g_save_msg == 1 ? ">> SAVED OK <<" : ">> SAVE FAIL <<", COLOR_BLACK);
    }

    LCD_DrawString5x7(4, 55, "MODE:exit LONG:save", COLOR_BLACK);
    LCD_DrawString5x7(4, 62, "+/- :adjust", COLOR_BLACK);
    LCD_Update();
}

static void Show_Page3(void);   /* forward declaration */
static void Show_Page4(void);   /* forward declaration */
static void Show_Page5(void);   /* forward declaration */
static void Show_Page6(void);   /* forward declaration */
static void Show_Page7(void);   /* IR 学习页 */
void Show_Current_Page(void)
{
    if (g_page == 0)
        Show_Page0();
    else if (g_page == 1)
        Show_Page6();   /* 电压选择 (原 page6 移到第二位) */
    else if (g_page == 2)
        Show_Page1();   /* 设定电流 */
    else if (g_page == 3)
        Show_Page2();   /* PWM 限值 */
    else if (g_page == 4)
        Show_Page3();   /* 定时开启 */
    else if (g_page == 5)
        Show_Page4();   /* 定时关闭 */
    else if (g_page == 6)
        Show_Page5();   /* PWM 模式 */
    else
        Show_Page7();   /* IR 学习页 */
}

/* 设定页 3：定时开启设置（电机停止时可用）— 4 项，反白时/分数字 */
static void Show_Page3(void)
{
    char buf[16];
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "TIMER ON SET", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    /* sel=0: OFF 延迟时间 HH:MM  y=18 */
    snprintf(buf, sizeof(buf), "OFF:%02d:%02d",
             (int)g_timer_on_hours, (int)g_timer_on_minutes);
    LCD_DrawString5x7(4, 18, buf, COLOR_BLACK);
    if (g_settings_sel == 0) {
        uint8_t ux = g_timer_subsel ? 46 : 28;
        LCD_FillRectangle(ux, 18, 12, 7, COLOR_BLACK);
        snprintf(buf, sizeof(buf), "%02d", g_timer_subsel ?
                 (int)g_timer_on_minutes : (int)g_timer_on_hours);
        LCD_DrawString5x7(ux, 18, buf, COLOR_WHITE);
    }

    /* sel=1: DUR 持续时间 HH:MM  y=27 */
    snprintf(buf, sizeof(buf), "DUR:%02d:%02d",
             (int)g_timer_on_dur_hours, (int)g_timer_on_dur_minutes);
    LCD_DrawString5x7(4, 27, buf, COLOR_BLACK);
    if (g_settings_sel == 1) {
        uint8_t ux = g_timer_subsel ? 46 : 28;
        LCD_FillRectangle(ux, 27, 12, 7, COLOR_BLACK);
        snprintf(buf, sizeof(buf), "%02d", g_timer_subsel ?
                 (int)g_timer_on_dur_minutes : (int)g_timer_on_dur_hours);
        LCD_DrawString5x7(ux, 27, buf, COLOR_WHITE);
    }

    /* sel=2: PWM  y=36 */
    snprintf(buf, sizeof(buf), "PWM:%3d%%", (int)g_timer_on_pwm);
    LCD_DrawString5x7(4, 36, buf, COLOR_BLACK);
    if (g_settings_sel == 2) {
        LCD_FillRectangle(4, 36, 80, 7, COLOR_BLACK);
        LCD_DrawString5x7(4, 36, buf, COLOR_WHITE);
    }

    /* sel=3: Cycles  y=45 */
    snprintf(buf, sizeof(buf), "Cycles:%02d", (int)g_timer_on_cycles);
    LCD_DrawString5x7(4, 45, buf, COLOR_BLACK);
    if (g_settings_sel == 3) {
        LCD_FillRectangle(4, 45, 80, 7, COLOR_BLACK);
        LCD_DrawString5x7(4, 45, buf, COLOR_WHITE);
    }

    LCD_DrawString5x7(4, 56, "MODE:exit", COLOR_BLACK);
    LCD_Update();
}

/* 设定页 4：定时关闭设置（电机运行时可用）— 3 项，反白时/分数字 */
static void Show_Page4(void)
{
    char buf[16];
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "TIMER OFF SET", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    /* sel=0: RUN 时间 HH:MM  y=18 */
    snprintf(buf, sizeof(buf), "RUN:%02d:%02d",
             (int)g_timer_off_hours, (int)g_timer_off_minutes);
    LCD_DrawString5x7(4, 18, buf, COLOR_BLACK);
    if (g_settings_sel == 0) {
        uint8_t ux = g_timer_subsel ? 46 : 28;
        LCD_FillRectangle(ux, 18, 12, 7, COLOR_BLACK);
        snprintf(buf, sizeof(buf), "%02d", g_timer_subsel ?
                 (int)g_timer_off_minutes : (int)g_timer_off_hours);
        LCD_DrawString5x7(ux, 18, buf, COLOR_WHITE);
    }

    /* sel=1: STOP 持续时间 HH:MM  y=27 */
    snprintf(buf, sizeof(buf), "STOP:%02d:%02d",
             (int)g_timer_off_dur_hours, (int)g_timer_off_dur_minutes);
    LCD_DrawString5x7(4, 27, buf, COLOR_BLACK);
    if (g_settings_sel == 1) {
        uint8_t ux = g_timer_subsel ? 52 : 34;
        LCD_FillRectangle(ux, 27, 12, 7, COLOR_BLACK);
        snprintf(buf, sizeof(buf), "%02d", g_timer_subsel ?
                 (int)g_timer_off_dur_minutes : (int)g_timer_off_dur_hours);
        LCD_DrawString5x7(ux, 27, buf, COLOR_WHITE);
    }

    /* sel=2: Cycles  y=36 */
    snprintf(buf, sizeof(buf), "Cycles:%02d", (int)g_timer_off_cycles);
    LCD_DrawString5x7(4, 36, buf, COLOR_BLACK);
    if (g_settings_sel == 2) {
        LCD_FillRectangle(4, 36, 80, 7, COLOR_BLACK);
        LCD_DrawString5x7(4, 36, buf, COLOR_WHITE);
    }

    LCD_DrawString5x7(4, 48, "MODE:exit", COLOR_BLACK);
    LCD_Update();
}

/* 设定页 5：PWM 模式选择与参数设置 */
static uint8_t Get_Page5_MaxSel(void)
{
    switch (g_pwm_mode) {
    case PWM_MODE_FIXED:    return 0;
    case PWM_MODE_RAMP:     return 4;
    case PWM_MODE_INCREASE: return 3;
    case PWM_MODE_DECREASE: return 3;
    case PWM_MODE_UPDOWN:   return 4;
    case PWM_MODE_RANDOM:   return 0;   /* 随机三角波：无参数，仅用全局 [min,max] 约束 */
    default:                return 0;
    }
}
static void Show_Page5(void)
{
    char buf[20];
    uint8_t i, y;
    const char *mode_name[] = {"Fixed", "Ramp", "Up", "Down", "UpDn", "Rnd"};
    uint8_t max_sel = Get_Page5_MaxSel();

    LCD_Clear();
    LCD_DrawString5x7(0, 0, "PWM MODE SET", COLOR_BLACK);
    LCD_DrawHLine(0, 8, LCD_WIDTH, COLOR_BLACK);

    /* sel=0: 模式名称行，INC/DEC 切换模式 */
    if (g_settings_sel == 0 && g_pwm_mode <= PWM_MODE_RANDOM) {
        snprintf(buf, sizeof(buf), "Mode:%s", mode_name[g_pwm_mode]);
        LCD_FillRectangle(0, 10, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 11, buf, COLOR_WHITE);
    } else {
        snprintf(buf, sizeof(buf), "Mode:%s", mode_name[g_pwm_mode]);
        LCD_DrawString5x7(4, 11, buf, COLOR_BLACK);
    }

    /* 动态参数行（从 y=20 开始，每行 9 像素） */
    i = 0;
    switch (g_pwm_mode) {
    case PWM_MODE_RAMP:
        snprintf(buf, sizeof(buf), "Base:%3d%%", (int)g_mode_base_pwm);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 1) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Targ:%3d%%", (int)g_mode_target_pwm);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 2) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Ramp:%03ds", (int)g_mode_ramp_time);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 3) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Hold:%03ds", (int)g_mode_hold_time);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 4) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }
        break;

    case PWM_MODE_INCREASE:
    case PWM_MODE_DECREASE:
        snprintf(buf, sizeof(buf), "Min :%3d%%", (int)g_mode_base_pwm);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 1) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Max :%3d%%", (int)g_mode_target_pwm);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 2) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Intv:%03ds", (int)g_mode_step_interval);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 3) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }
        break;

    case PWM_MODE_UPDOWN:
        snprintf(buf, sizeof(buf), "Min :%3d%%", (int)g_mode_base_pwm);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 1) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Max :%3d%%", (int)g_mode_target_pwm);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 2) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        snprintf(buf, sizeof(buf), "Intv:%03ds", (int)g_mode_step_interval);
        y = 20 + (i++) * 9;
        if (g_settings_sel == 3) { LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK); LCD_DrawString5x7(4, y+1, buf, COLOR_WHITE); }
        else                     { LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK); }

        /* sel=4: 顶部/底部平台时间，子选中切换编辑哪个 */
        y = 20 + (i++) * 9;
        snprintf(buf, sizeof(buf), "T/B:%03d/%03ds", (int)g_mode_up_hold, (int)g_mode_down_hold);
        LCD_DrawString5x7(4, y+1, buf, COLOR_BLACK);
        if (g_settings_sel == 4) {
            uint8_t ux = g_timer_subsel ? 52 : 28;  /* Top at x=28, Btm at x=52 */
            LCD_FillRectangle(ux, y, 18, 7, COLOR_BLACK);
            snprintf(buf, sizeof(buf), "%03d", g_timer_subsel ?
                     (int)g_mode_down_hold : (int)g_mode_up_hold);
            LCD_DrawString5x7(ux, y+1, buf, COLOR_WHITE);
        }
        break;

    default:  /* PWM_MODE_FIXED 无参数 */
        break;
    }

    LCD_DrawString5x7(4, 56, "MODE:exit", COLOR_BLACK);
    LCD_Update();
}

/* 设定页 6：电压区（2 个子页，由 g_volt_sub 选择）
 *   g_volt_sub==0 → 诱骗协议设置（Mode + 诱骗电压）
 *   g_volt_sub==1 → 最大电压设置（Vmax 过压保护上限） */
static void Show_Page6(void)
{
    char buf[20];

    if (g_volt_sub == 1) {
        /* ---------- 子页 2/3：最大电压设置 ---------- */
        LCD_Clear();
        LCD_DrawString8x16(0, 0, "VMAX SET", COLOR_BLACK);
        LCD_DrawString5x7(104, 2, "2/3", COLOR_BLACK);
        LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

        snprintf(buf, sizeof(buf), "Vmax:%5.1fV", g_volt_protect);
        LCD_FillRectangle(0, 18, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 19, buf, COLOR_WHITE);

        LCD_DrawString5x7(4, 48, "MODE:next LONG:save", COLOR_BLACK);
        LCD_DrawString5x7(4, 56, "+/- :adjust", COLOR_BLACK);

        if (g_save_msg) {
            LCD_FillRectangle(0, 56, LCD_WIDTH, 9, COLOR_BLACK);
            LCD_DrawString5x7(4, 57,
                g_save_msg == 1 ? ">> SAVED OK <<" : ">> SAVE FAIL <<", COLOR_WHITE);
        }
        LCD_Update();
        return;
    }

    /* ---------- 子页 1/3：诱骗协议设置 ---------- */
    LCD_Clear();
    LCD_DrawString8x16(0, 0, "DECOY PROTO", COLOR_BLACK);
    LCD_DrawString5x7(104, 2, "1/3", COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    /* sel=0: 模式选择 y=18 */
    snprintf(buf, sizeof(buf), "Mode:%s", g_volt_mode ? "PPS   " : "Fixed ");
    if (g_settings_sel == 0) {
        LCD_FillRectangle(0, 18, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 19, buf, COLOR_WHITE);
    } else {
        LCD_DrawString5x7(4, 19, buf, COLOR_BLACK);
    }

    /* sel=1: 电压值 y=28 */
    if (g_volt_mode == VOLT_MODE_FIXED) {
        snprintf(buf, sizeof(buf), "Volt:%3.0fV", s_fixed_volt[g_volt_fixed]);
    } else {
        snprintf(buf, sizeof(buf), "Volt:%5.1fV%s", g_volt_pps,
                 g_timer_subsel ? " *1" : "");
    }
    if (g_settings_sel == 1) {
        LCD_FillRectangle(0, 28, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 29, buf, COLOR_WHITE);
    } else {
        LCD_DrawString5x7(4, 29, buf, COLOR_BLACK);
    }

    LCD_DrawString5x7(4, 48, "MODE:next LONG:save", COLOR_BLACK);
    if (g_volt_mode == VOLT_MODE_PPS)
        LCD_DrawString5x7(4, 56, "MODE:fine/coarse", COLOR_BLACK);
    else
        LCD_DrawString5x7(4, 56, "+/-: switch", COLOR_BLACK);

    if (g_save_msg) {
        LCD_FillRectangle(0, 56, LCD_WIDTH, 9, COLOR_BLACK);
        LCD_DrawString5x7(4, 57,
            g_save_msg == 1 ? ">> SAVED OK <<" : ">> SAVE FAIL <<", COLOR_WHITE);
    }
    LCD_Update();
}

/* IR 红外学习设置页 — 显示 4 个功能映射，选中行反白 */
static void Show_Page7(void)
{
    char buf[20];
    /* 子页0: MODE/INC/DEC/RUN；子页1: BACK/V-I/PLIM/IRLN；子页2: MSW */
    const char *func_name[9] = {
        "MODE", "INC ", "DEC ", "RUN ",
        "BACK", "V-I ", "PLIM", "IRLN",
        "MSW "
    };
    LCD_Clear();
    snprintf(buf, sizeof(buf), "IR LEARN %d/3", g_ir_learn_page + 1);
    LCD_DrawString8x16(0, 0, buf, COLOR_BLACK);
    LCD_DrawHLine(0, 16, LCD_WIDTH, COLOR_BLACK);

    for (uint8_t i = 0; i < 4; i++) {
        uint8_t a, c;
        uint8_t slot = (uint8_t)(g_ir_learn_page * 4 + i);
        if (slot >= IR_FUNC_NUM) break;  /* 最后一页可能不足 4 项 */
        uint8_t y = 18 + i * 9;
        if (IR_GetLearnedCode(slot, &a, &c)) {
            snprintf(buf, sizeof(buf), "%s:0x%02X", func_name[slot], c);
        } else {
            snprintf(buf, sizeof(buf), "%s:----", func_name[slot]);
        }
        if (g_settings_sel == i) {
            LCD_FillRectangle(0, y, LCD_WIDTH, 9, COLOR_BLACK);
            LCD_DrawString5x7(4, y + 1, buf, COLOR_WHITE);
        } else {
            LCD_DrawString5x7(4, y + 1, buf, COLOR_BLACK);
        }
    }

    /* 学习状态提示 */
    if (IR_IsLearning() != 0xFF) {
        LCD_DrawString5x7(4, 48, ">>> PRESS RC KEY <<<", COLOR_BLACK);
    }

    LCD_DrawString5x7(4, 56, "INC:learn DEC:clear", COLOR_BLACK);
    LCD_Update();
}

/* 从定时设定页切回主页面时，根据当前电机状态自动开始定时 */
static void Timer_ApplyNow(void)
{
    if (g_run_flag && Motor_Power_GetState()) {
        /* 电机运行中 → 定时关闭模式（state=1 ON阶段） */
        if (g_timer_off_hours > 0 || g_timer_off_minutes > 0) {
            g_timer_off_mode = 1;
            g_timer_state = 1;
            /* DUR=0 不循环(cycle_cur=0)，DUR>0 用设定周期数 */
            g_timer_cycle_cur = (g_timer_off_dur_hours > 0 || g_timer_off_dur_minutes > 0)
                                ? g_timer_off_cycles : 0;
            g_timer_remain = (uint32_t)(g_timer_off_hours * 3600UL +
                                        g_timer_off_minutes * 60UL) * 100UL;
        }
    } else {
        /* 电机停止中 → 定时开启模式（state=2 OFF阶段） */
        if (g_timer_on_hours > 0 || g_timer_on_minutes > 0) {
            g_timer_off_mode = 0;
            g_timer_state = 2;
            g_timer_cycle_cur = (g_timer_on_dur_hours > 0 || g_timer_on_dur_minutes > 0)
                                ? g_timer_on_cycles : 0;
            g_timer_remain = (uint32_t)(g_timer_on_hours * 3600UL +
                                        g_timer_on_minutes * 60UL) * 100UL;
        }
    }
}

/* ========== 启停切换（抽出供 IR RUN 键和 MODE 长按共用） ========== */
static void Toggle_Run(void)
{
    if (g_timer_state != 0) {
        g_timer_state = 0;
        g_timer_remain = 0;
        g_timer_cycle_cur = 0;
        g_timer_on_hours = 0;
        g_timer_on_minutes = 0;
        g_timer_on_dur_hours = 0;
        g_timer_on_dur_minutes = 0;
        g_timer_on_cycles = 1;
        g_timer_on_pwm = g_pwm_min;
        g_timer_off_hours = 0;
        g_timer_off_minutes = 0;
        g_timer_off_dur_hours = 0;
        g_timer_off_dur_minutes = 0;
        g_timer_off_cycles = 1;
        g_run_flag = 0;
        if (g_pwm_mode != PWM_MODE_FIXED) {
            g_value = g_pwm_min;
        } else {
            g_fixed_default_pwm = g_value;   /* 记住取消前运行占空比 */
        }
        SoftStop_Motor();                  /* 取消定时/中途停机 → 缓关断 5 秒（与手动停机一致，避免电流冲击） */
    } else {
        g_run_flag = !g_run_flag;
    if (g_run_flag) {
        g_over_flag = 0;
        if (g_pwm_mode == PWM_MODE_FIXED) {
            g_value = g_fixed_default_pwm;   /* FIXED 用记忆值 */
        } else {
            g_value = Mode_StartPWM();       /* 非 FIXED：用模式起始占空比 */
        }
        if (g_value < g_pwm_min) g_value = g_pwm_min;
        if (g_value > g_pwm_max) g_value = g_pwm_max;
        SoftStart_Motor((uint16_t)(g_value * 10));  /* 软启动 5 秒 */
        } else {
            SoftStop_Motor();               /* 软关断 5 秒（从当前占空比匀降，无突变） */
        }
    }
}

/* ========== MODE 多击导航辅助 ========== */
#define MODE_CLICK_WIN  35      /* 多击计数窗口（tick，1 tick=10ms ≈ 350ms） */

/* 主循环页顺序（电压/电流/PWM限/IR学习 已分离，由多击进入） */
static uint8_t Next_MainPage(uint8_t cur)
{
    static const uint8_t s_order[4] = {0, 4, 5, 6};
    uint8_t motor_run = (g_run_flag && Motor_Power_GetState());
    for (uint8_t k = 0; k < 4; k++) {
        if (s_order[k] != cur) continue;
        for (uint8_t j = 1; j <= 4; j++) {
            uint8_t np = s_order[(k + j) % 4];
            if (motor_run && np == 4) continue;   /* 运行中跳过"定时开启" */
            if (!motor_run && np == 5) continue;  /* 停止中跳过"定时关闭" */
            return np;
        }
    }
    return 0;
}

/* 设定页内：MODE 单击循环切换选中项（分离页不跨页，末项组内回绕） */
static void Mode_CycleSel(void)
{
    uint8_t prev_page = g_page;
    uint8_t max_sel = 0;
    if (g_page == 1) {
        if (g_volt_sub == 0) max_sel = 1;   /* 诱骗协议子页: Mode, Volt 两项 */
        else                 max_sel = 0;   /* Vmax 子页: 单字段 */
    }
    else if (g_page == 2) max_sel = 0;       /* Imax 子页: 单字段 */
    else if (g_page == 3) max_sel = 2;
    else if (g_page == 4) max_sel = 3;
    else if (g_page == 5) max_sel = 2;
    else if (g_page == 6) max_sel = Get_Page5_MaxSel();
    else if (g_page == 7) max_sel = 3;
    else return;

    if ((g_page == 4 || g_page == 5) && g_settings_sel <= 1 && g_timer_subsel == 0) {
        g_timer_subsel = 1;
    } else if (g_page == 6 && g_pwm_mode == PWM_MODE_UPDOWN && g_settings_sel == 4 && g_timer_subsel == 0) {
        g_timer_subsel = 1;
    } else if (g_page == 1 && g_volt_mode == VOLT_MODE_PPS && g_settings_sel == 1 && g_timer_subsel == 0) {
        g_timer_subsel = 1;  /* PPS 下 sel=1 → 先切换粗/微调，再按一次退出 */
    } else if (g_settings_sel < max_sel) {
        g_settings_sel++;
        g_timer_subsel = 0;
    } else {
        uint8_t separated = (g_page == 1 || g_page == 2 || g_page == 3 || g_page == 7);
        if (!separated) {
            /* 主循环页：末项 → 退出到下一页（旧行为） */
            if (prev_page == 1) Volt_Apply(); /* 电压页退出前再下发一次 CH224A */
            g_page = (prev_page + 1) % PAGE_TOTAL;
            {
                uint8_t motor_run = (g_run_flag && Motor_Power_GetState());
                while ((motor_run && g_page == 4) || (!motor_run && g_page == 5))
                    g_page = (g_page + 1) % PAGE_TOTAL;
            }
            while (g_page == 1 || g_page == 2 || g_page == 3 || g_page == 7)
                g_page = (g_page + 1) % PAGE_TOTAL;  /* 跳过分离页 */
            g_settings_sel = 0;
            g_timer_subsel = 0;
            if (prev_page == 4 || prev_page == 5) {
                Timer_ApplyNow();
            }
        } else {
            /* 分离页：组内回绕，不跨页（双击 MODE 或"返回"键才退出） */
            if (g_page == 1 && g_volt_sub == 0) {
                /* 诱骗协议子页末项(Mode→Volt) → 进入 Vmax 子页（仍在 page1） */
                g_volt_sub = 1; g_settings_sel = 0; g_timer_subsel = 0;
                Volt_Apply();   /* 进入 Vmax 前下发最新诱骗设置 */
            }
            else if (g_page == 1 && g_volt_sub == 1) {
                /* Vmax 子页 → 进入 Imax 子页（page2） */
                g_volt_sub = 2; g_page = 2; g_settings_sel = 0; g_timer_subsel = 0;
            }
            else if (g_page == 2) {
                /* Imax 子页 → 回到诱骗协议子页（page1, g_volt_sub=0） */
                g_volt_sub = 0; g_page = 1; g_settings_sel = 0; g_timer_subsel = 0;
                Volt_Apply();
            }
            else if (g_page == 3) { g_settings_sel = 0; g_timer_subsel = 0; }
            else if (g_page == 7) { g_settings_sel = 0; g_timer_subsel = 0; g_ir_learn_page = (g_ir_learn_page + 1) % 3; }
        }
    }
}

/* 从任意设定页返回主界面（不写 Flash，仅应用当前页即时生效部分） */
static void Exit_To_Main(void)
{
    if (g_page == 1) Volt_Apply();
    if (g_page == 4 || g_page == 5) Timer_ApplyNow();
    g_page = 0;
    g_volt_sub = 0;
    g_settings_sel = 0;
    g_timer_subsel = 0;
}

/* MODE 多击动作分发 */
static void Mode_MultiAction(uint8_t clicks)
{
    if (g_page == 0) {
        switch (clicks) {
        case 1: g_page = Next_MainPage(0); break;                 /* 下一主循环页 */
        case 2: g_page = 1; g_volt_sub = 0; g_settings_sel = 0; g_timer_subsel = 0; break; /* 电压区: 诱骗协议子页 */
        case 3: g_page = 3; g_settings_sel = 0; g_timer_subsel = 0; break; /* PWM 限值 */
        case 5: g_page = 7; g_settings_sel = 0; g_timer_subsel = 0; g_ir_learn_page = 0; break; /* IR 学习 */
        default: break;                                           /* 4 击忽略 */
        }
    } else {
        if (clicks >= 2) {
            Exit_To_Main();        /* 双/三/五击 → 返回主界面 */
        } else {
            Mode_CycleSel();       /* 单击 → 组内循环切换 */
        }
    }
}

/* ========== 按键事件处理 + PWM 联动 ========== */
static void Handle_Keys(void)
{
    IR_Tick();  /* 红外学习超时处理 */

    /* 红外学习刚完成 → 自动保存到 Flash（不用等长按 MODE） */
    if (IR_TakeLearnDone()) {
        uint8_t ok = Settings_Save();
        g_save_msg   = ok ? 1 : 2;
        g_save_msg_t = 4;   /* 4 tick × 500ms = 2s */
    }

    /* key1: RUN 事件（由红外学习映射注入 Key_InjectEvent(1,...)） */
    if (Key_CheckEvent(1, KEY_EVENT_CLICK)) {
        Toggle_Run();
        Key_ClearEvent(1);
    }

    /* MODE(key0) 多击导航：
     *   控制页短按=下一主循环页(0/4/5/6)；双击=电压/电流(page1)；三击=PWM限值(page3)；五击=IR学习(page7)
     *   设定页短按=组内循环切换；双/三/五击=返回主界面；长按=保存
     *   红外 MODE 键已取消双击返回（仅单按导航，见 ir_remote.c） */
    static uint8_t  s_mode_cnt = 0;     /* 多击计数 */
    static uint16_t s_mode_win = 0;     /* 计数窗口剩余 tick */

    /* 红外导航命令（返回/电压电流/PWM限值/IR学习）优先处理 */
    if (g_ir_nav_cmd != IR_NAV_NONE) {
        uint8_t cmd = g_ir_nav_cmd;
        g_ir_nav_cmd = IR_NAV_NONE;
        switch (cmd) {
        case IR_NAV_RETURN:    Exit_To_Main(); break;
        case IR_NAV_VOLT_CURR: g_page = 1; g_volt_sub = 0; g_settings_sel = 0; g_timer_subsel = 0; break;
        case IR_NAV_PWM_LIMIT: g_page = 3; g_settings_sel = 0; g_timer_subsel = 0; break;
        case IR_NAV_IR_LEARN:  g_page = 7; g_settings_sel = 0; g_timer_subsel = 0; g_ir_learn_page = 0; break;
        case IR_NAV_MODE_NEXT:
            /* IR MODE：仅单击功能，与物理 MODE 键单击行为完全一致
             *   控制页(0)        → 下一主循环页（Next_MainPage）
             *   设置页(1~7, 含 TIMER ON/OFF SET、PWM MODE SET)
             *                    → 组内循环切换选中项 / 时分子字段（Mode_CycleSel）
             * 这样在 TIMER ON/OFF SET、PWM MODE SET 内也能用红外 MODE 选中字段，
             * 再用已学习的 INC/DEC 调整参数；退出用 IR_NAV_RETURN(槽4) 或物理双/三击。
             * 直接调用，绕过 key0 多击计数器，杜绝被误判为双击/三击 */
            if (g_page == 0) {
                g_page = Next_MainPage(g_page);
                g_settings_sel = 0;
                g_timer_subsel = 0;
            } else {
                Mode_CycleSel();
            }
            break;
        case IR_NAV_MODE_SWITCH:
            /* 模式切换快捷键：循环切换 FIXED → RAMP → UP → DOWN → UPDN → FIXED ...
             * 不论电机运行还是停止，只修改 g_pwm_mode，由 Task_PWM_Mode 在下次周期生效 */
            g_pwm_mode++;
            if (g_pwm_mode > PWM_MODE_RANDOM) {
                g_pwm_mode = PWM_MODE_FIXED;
            }
            break;
        default: break;
        }
    }

    /* 多击计数：基于 key0 的 CLICK 事件（双击窗口已设很小，CLICK 即时产生） */
    if (Key_CheckEvent(0, KEY_EVENT_CLICK)) {
        s_mode_cnt++;
        s_mode_win = MODE_CLICK_WIN;
        if (s_mode_cnt >= 5) {           /* 五击立即触发，不等窗口 */
            Mode_MultiAction(5);
            s_mode_cnt = 0;
            s_mode_win = 0;
        }
        Key_ClearEvent(0);
    }
    /* 窗口到期 → 判定次数 */
    if (s_mode_win > 0) {
        if (--s_mode_win == 0) {
            uint8_t c = s_mode_cnt;
            s_mode_cnt = 0;
            Mode_MultiAction(c);
        }
    }

    /* MODE(key0) 长按：控制页=启停；设定页=保存（下方原逻辑保留） */
    if (Key_CheckEvent(0, KEY_EVENT_LONG)) {
        if (g_page == 0) {
            Toggle_Run();
        } else if (g_page == 1 || g_page == 2 || g_page == 3 || g_page == 7) {
            uint8_t ok = Flash_SaveSettings();
            g_save_msg   = ok ? 1 : 2;
            g_save_msg_t = 4;   /* 4 tick × 500ms = 2s */
        }
        Key_ClearEvent(0);
    } else if (Key_CheckEvent(0, KEY_EVENT_CLICK) && 0) { /* 旧 CLICK 分支废弃：导航改由下方多击计数块处理 */
        if (g_page == 0) {
            /* 控制页：MODE 短按 → 下一页（原行为） [placeholder] */
            g_page = (g_page + 1) % PAGE_TOTAL;
            {
                uint8_t motor_run = (g_run_flag && Motor_Power_GetState());
                while ((motor_run && g_page == 4) || (!motor_run && g_page == 5))
                    g_page = (g_page + 1) % PAGE_TOTAL;
            }
            g_settings_sel = 0;
            g_timer_subsel = 0;
        } else {
            /* 设定页(1~6)：MODE 短按 → 循环切换选中项，末项时退出到下一页 */
            uint8_t max_sel = 0;
            uint8_t prev_page = g_page;

            if (g_page == 1) max_sel = 1;     /* 诱骗协议子页: Mode, Voltage */
            else if (g_page == 2) max_sel = 0;     /* 仅 Imax */
            else if (g_page == 3) max_sel = 2;     /* Pmin, Pmax, Polarity */
            else if (g_page == 4) max_sel = 3;     /* OFF, DUR, PWM, Cycles */
            else if (g_page == 5) max_sel = 2;     /* RUN, STOP, Cycles */
            else if (g_page == 6) max_sel = Get_Page5_MaxSel();
            else if (g_page == 7) max_sel = 3;     /* MODE, INC, DEC, RUN */

            /* 子字段优先切换（时间字段的时/分切换、UPDOWN的顶部/底部切换、PPS的粗/微调切换） */
            if ((g_page == 4 || g_page == 5) && g_settings_sel <= 1 && g_timer_subsel == 0) {
                g_timer_subsel = 1;
            } else if (g_page == 6 && g_pwm_mode == PWM_MODE_UPDOWN && g_settings_sel == 4 && g_timer_subsel == 0) {
                g_timer_subsel = 1;
            } else if (g_page == 1 && g_volt_mode == VOLT_MODE_PPS && g_settings_sel == 1 && g_timer_subsel == 0) {
                g_timer_subsel = 1;  /* PPS 下 sel=1 → 先切换粗/微调，再按一次退出 */
            } else if (g_settings_sel < max_sel) {
                g_settings_sel++;
                g_timer_subsel = 0;
            } else {
                /* 末项 → 退出设定页到下一页（保存仅由长按 MODE 触发，此处不再自动落盘） */
                if (prev_page == 1) Volt_Apply(); /* 电压页退出前再下发一次 CH224A */
                g_page = (prev_page + 1) % PAGE_TOTAL;
                {
                    uint8_t motor_run = (g_run_flag && Motor_Power_GetState());
                    while ((motor_run && g_page == 4) || (!motor_run && g_page == 5))
                        g_page = (g_page + 1) % PAGE_TOTAL;
                }
                g_settings_sel = 0;
                g_timer_subsel = 0;
                if (prev_page == 4 || prev_page == 5) {
                    Timer_ApplyNow();
                }
            }
        }
        Key_ClearEvent(0);
    }

    if (g_page == 0) {
        /* ---------- 控制页：INC/DEC 调占空比（启停由 MODE 长按执行） ---------- */
        /* INC：占空比 +1%，长按连发，上限钳位到 g_pwm_max（缓启/缓关中禁用） */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (!g_soft_ramp && g_value < g_pwm_max) g_value++;
            if (!g_soft_ramp && g_pwm_mode == PWM_MODE_FIXED) g_fixed_default_pwm = g_value;  /* 用户调整即更新下次启动默认 */
            Key_ClearEvent(3);
        }
        /* DEC：占空比 -1%，长按连发，下限钳位到 g_pwm_min（缓启/缓关中禁用） */
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (!g_soft_ramp && g_value > g_pwm_min) g_value--;
            if (!g_soft_ramp && g_pwm_mode == PWM_MODE_FIXED) g_fixed_default_pwm = g_value;  /* 用户调整即更新下次启动默认 */
            Key_ClearEvent(2);
        }
        /* 运行期间钳位 g_value（缓启/缓关中跳过，由 Task_SoftRamp 接管 PWM 写入） */
        if (g_run_flag && !g_soft_ramp) {
            if (g_value < g_pwm_min) g_value = g_pwm_min;
            if (g_value > g_pwm_max) g_value = g_pwm_max;
            /* Fixed 模式：按键调整立即写入 PWM，不等 Task_PWM_Mode 的 1s 周期，避免电机跳变 */
            if (g_pwm_mode == PWM_MODE_FIXED) {
                Set_PWM_Duty((uint16_t)(g_value * 10));
            }
        }

    } else if (g_page == 2) {
        /* ---------- 设定页 2：INC/DEC 调整电流上限（仅 Imax 一项） ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            g_curr_max += IMAX_STEP;
            if (g_curr_max > IMAX_MAX) g_curr_max = IMAX_MAX;
            Key_ClearEvent(3);

        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            g_curr_max -= IMAX_STEP;
            if (g_curr_max < IMAX_MIN) g_curr_max = IMAX_MIN;
            Key_ClearEvent(2);

        }

    } else if (g_page == 3) {
        /* ---------- 设定页 3：INC/DEC 调整 PWM 最低/最高/极性（MODE 短按切换选中项） ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                if (g_pwm_min < g_pwm_max)   /* 不能超过 Pmax */
                    g_pwm_min++;
            } else if (g_settings_sel == 1) {
                if (g_pwm_max < 100)
                    g_pwm_max++;
            } else {
                g_pwm_invert = 0;            /* INC → 高电平有效 */
            }
            /* 钳位模式参数到新限值 */
            if (g_mode_base_pwm < g_pwm_min) g_mode_base_pwm = g_pwm_min;
            if (g_mode_base_pwm > g_pwm_max) g_mode_base_pwm = g_pwm_max;
            if (g_mode_target_pwm < g_pwm_min) g_mode_target_pwm = g_pwm_min;
            if (g_mode_target_pwm > g_pwm_max) g_mode_target_pwm = g_pwm_max;
            Key_ClearEvent(3);

        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                if (g_pwm_min > 0)
                    g_pwm_min--;
            } else if (g_settings_sel == 1) {
                if (g_pwm_max > g_pwm_min)   /* 不能低于 Pmin */
                    g_pwm_max--;
            } else {
                g_pwm_invert = 1;            /* DEC → 低电平有效 */
            }
            /* 钳位模式参数到新限值 */
            if (g_mode_base_pwm < g_pwm_min) g_mode_base_pwm = g_pwm_min;
            if (g_mode_base_pwm > g_pwm_max) g_mode_base_pwm = g_pwm_max;
            if (g_mode_target_pwm < g_pwm_min) g_mode_target_pwm = g_pwm_min;
            if (g_mode_target_pwm > g_pwm_max) g_mode_target_pwm = g_pwm_max;
            Key_ClearEvent(2);

        }
    } else if (g_page == 4) {
        /* ---------- 设定页 4：4项(OFF时:分, DUR时:分, PWM, Cycles) MODE短按切换 ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                if (g_timer_subsel == 0) { if (g_timer_on_hours < 99) g_timer_on_hours++; }
                else                    { if (g_timer_on_minutes < 59) g_timer_on_minutes++; }
            } else if (g_settings_sel == 1) {
                if (g_timer_subsel == 0) { if (g_timer_on_dur_hours < 99) g_timer_on_dur_hours++; }
                else                    { if (g_timer_on_dur_minutes < 59) g_timer_on_dur_minutes++; }
            } else if (g_settings_sel == 2) {
                if (g_timer_on_pwm < 100) g_timer_on_pwm++;
            } else {
                if (g_timer_on_cycles < 99) g_timer_on_cycles++;
            }
            Key_ClearEvent(3);
        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                if (g_timer_subsel == 0) { if (g_timer_on_hours > 0) g_timer_on_hours--; }
                else                    { if (g_timer_on_minutes > 0) g_timer_on_minutes--; }
            } else if (g_settings_sel == 1) {
                if (g_timer_subsel == 0) { if (g_timer_on_dur_hours > 0) g_timer_on_dur_hours--; }
                else                    { if (g_timer_on_dur_minutes > 0) g_timer_on_dur_minutes--; }
            } else if (g_settings_sel == 2) {
                if (g_timer_on_pwm > 0) g_timer_on_pwm--;
            } else {
                if (g_timer_on_cycles > 1) g_timer_on_cycles--;
            }
            Key_ClearEvent(2);
        }
    } else if (g_page == 5) {
        /* ---------- 设定页 5：3项(RUN时:分, STOP时:分, Cycles) MODE短按切换 ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                if (g_timer_subsel == 0) { if (g_timer_off_hours < 99) g_timer_off_hours++; }
                else                    { if (g_timer_off_minutes < 59) g_timer_off_minutes++; }
            } else if (g_settings_sel == 1) {
                if (g_timer_subsel == 0) { if (g_timer_off_dur_hours < 99) g_timer_off_dur_hours++; }
                else                    { if (g_timer_off_dur_minutes < 59) g_timer_off_dur_minutes++; }
            } else {
                if (g_timer_off_cycles < 99) g_timer_off_cycles++;
            }
            Key_ClearEvent(3);
        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                if (g_timer_subsel == 0) { if (g_timer_off_hours > 0) g_timer_off_hours--; }
                else                    { if (g_timer_off_minutes > 0) g_timer_off_minutes--; }
            } else if (g_settings_sel == 1) {
                if (g_timer_subsel == 0) { if (g_timer_off_dur_hours > 0) g_timer_off_dur_hours--; }
                else                    { if (g_timer_off_dur_minutes > 0) g_timer_off_dur_minutes--; }
            } else {
                if (g_timer_off_cycles > 1) g_timer_off_cycles--;
            }
            Key_ClearEvent(2);
        }
    } else if (g_page == 6) {
        /* ---------- 设定页 6：PWM 模式与参数（MODE短按切换选中项） ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                /* 选中模式名：INC → 下一个模式 */
                if (g_pwm_mode < PWM_MODE_RANDOM) g_pwm_mode++;
            } else {
                /* 选中某参数：INC → 增大 */
                switch (g_pwm_mode) {
                case PWM_MODE_RAMP:
                    if (g_settings_sel == 1) { if (g_mode_base_pwm < g_pwm_max) g_mode_base_pwm++; }
                    else if (g_settings_sel == 2) { if (g_mode_target_pwm < g_pwm_max) g_mode_target_pwm++; }
                    else if (g_settings_sel == 3) { if (g_mode_ramp_time < 999) g_mode_ramp_time++; }
                    else if (g_settings_sel == 4) { if (g_mode_hold_time < 255) g_mode_hold_time++; }
                    break;
                case PWM_MODE_INCREASE:
                case PWM_MODE_DECREASE:
                    if (g_settings_sel == 1) { if (g_mode_base_pwm < g_pwm_max) g_mode_base_pwm++; }
                    else if (g_settings_sel == 2) { if (g_mode_target_pwm < g_pwm_max) g_mode_target_pwm++; }
                    else if (g_settings_sel == 3) { if (g_mode_step_interval < 999) g_mode_step_interval++; }
                    break;
                case PWM_MODE_UPDOWN:
                    if (g_settings_sel == 1) { if (g_mode_base_pwm < g_pwm_max) g_mode_base_pwm++; }
                    else if (g_settings_sel == 2) { if (g_mode_target_pwm < g_pwm_max) g_mode_target_pwm++; }
                    else if (g_settings_sel == 3) { if (g_mode_step_interval < 999) g_mode_step_interval++; }
                    else if (g_settings_sel == 4) {
                        if (g_timer_subsel == 0) { if (g_mode_up_hold < 999) g_mode_up_hold++; }
                        else                     { if (g_mode_down_hold < 999) g_mode_down_hold++; }
                    }
                    break;
                }
            }
            Key_ClearEvent(3);
        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (g_settings_sel == 0) {
                /* 选中模式名：DEC → 上一个模式 */
                if (g_pwm_mode > PWM_MODE_FIXED) g_pwm_mode--;
            } else {
                /* 选中某参数：DEC → 减小 */
                switch (g_pwm_mode) {
                case PWM_MODE_RAMP:
                    if (g_settings_sel == 1) { if (g_mode_base_pwm > g_pwm_min) g_mode_base_pwm--; }
                    else if (g_settings_sel == 2) { if (g_mode_target_pwm > g_pwm_min) g_mode_target_pwm--; }
                    else if (g_settings_sel == 3) { if (g_mode_ramp_time > 1) g_mode_ramp_time--; }
                    else if (g_settings_sel == 4) { if (g_mode_hold_time > 1) g_mode_hold_time--; }
                    break;
                case PWM_MODE_INCREASE:
                case PWM_MODE_DECREASE:
                    if (g_settings_sel == 1) { if (g_mode_base_pwm > g_pwm_min) g_mode_base_pwm--; }
                    else if (g_settings_sel == 2) { if (g_mode_target_pwm > g_pwm_min) g_mode_target_pwm--; }
                    else if (g_settings_sel == 3) { if (g_mode_step_interval > 1) g_mode_step_interval--; }
                    break;
                case PWM_MODE_UPDOWN:
                    if (g_settings_sel == 1) { if (g_mode_base_pwm > g_pwm_min) g_mode_base_pwm--; }
                    else if (g_settings_sel == 2) { if (g_mode_target_pwm > g_pwm_min) g_mode_target_pwm--; }
                    else if (g_settings_sel == 3) { if (g_mode_step_interval > 1) g_mode_step_interval--; }
                    else if (g_settings_sel == 4) {
                        if (g_timer_subsel == 0) { if (g_mode_up_hold > 0) g_mode_up_hold--; }
                        else                     { if (g_mode_down_hold > 0) g_mode_down_hold--; }
                    }
                    break;
                }
            }
            Key_ClearEvent(2);
        }
    } else if (g_page == 7) {
        /* ---------- IR 学习页：INC=开始学习，DEC=清除/取消 ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (IR_IsLearning() == 0xFF) {
                IR_LearnStart((uint8_t)(g_ir_learn_page * 4 + g_settings_sel));
            }
            Key_ClearEvent(3);
        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (IR_IsLearning() == 0xFF) {
                IR_ClearLearned((uint8_t)(g_ir_learn_page * 4 + g_settings_sel));
            } else {
                IR_LearnCancel();
            }
            Key_ClearEvent(2);
        }
    } else if (g_page == 1) {
        /* ---------- 设定页 1：电压选择 ---------- */
        if (Key_CheckEvent(3, KEY_EVENT_CLICK) || Key_CheckEvent(3, KEY_EVENT_REPEAT)) {
            if (g_volt_sub == 0) {
                /* 诱骗协议子页：sel=0 切模式, sel=1 调电压值 */
                if (g_settings_sel == 0) {
                    g_volt_mode = !g_volt_mode;
                    Volt_Apply();
                } else {
                    if (g_volt_mode == VOLT_MODE_FIXED) {
                        if (g_volt_fixed < 2) g_volt_fixed++;
                    } else {
                        float step = (g_timer_subsel) ? 1.0f : 0.1f;
                        g_volt_pps += step;
                        if (g_volt_pps > 25.5f) g_volt_pps = 25.5f;
                    }
                    Volt_Apply();
                }
            } else {
                /* Vmax 子页：调过压保护上限（不影响诱骗电压，保护阈值实时生效） */
                float decoy = (g_volt_mode == VOLT_MODE_FIXED) ? s_fixed_volt[g_volt_fixed] : g_volt_pps;
                g_volt_protect += VMAX_STEP;
                if (g_volt_protect > VMAX_MAX) g_volt_protect = VMAX_MAX;
                if (g_volt_protect < decoy)    g_volt_protect = decoy;
            }
            Key_ClearEvent(3);

        }
        if (Key_CheckEvent(2, KEY_EVENT_CLICK) || Key_CheckEvent(2, KEY_EVENT_REPEAT)) {
            if (g_volt_sub == 0) {
                if (g_settings_sel == 0) {
                    g_volt_mode = !g_volt_mode;
                    Volt_Apply();
                } else {
                    if (g_volt_mode == VOLT_MODE_FIXED) {
                        if (g_volt_fixed > 0) g_volt_fixed--;
                    } else {
                        float step = (g_timer_subsel) ? 1.0f : 0.1f;
                        g_volt_pps -= step;
                        if (g_volt_pps < 3.3f) g_volt_pps = 3.3f;
                    }
                    Volt_Apply();
                }
            } else {
                float decoy = (g_volt_mode == VOLT_MODE_FIXED) ? s_fixed_volt[g_volt_fixed] : g_volt_pps;
                g_volt_protect -= VMAX_STEP;
                if (g_volt_protect < decoy)    g_volt_protect = decoy;
                if (g_volt_protect > VMAX_MAX) g_volt_protect = VMAX_MAX;
            }
            Key_ClearEvent(2);

        }
    }
}

/* ============================================================================
 * 任务函数 — 注册到 kernel 任务管理器
 *
 * 时间基准：OnTask() 每 10ms 被 BTIM2 ISR 调用一次
 * 返回值 N 表示 N 个 tick（N×10ms）后再次执行
 * ============================================================================ */

/* ============================================================================
 * 按键处理入口 — 由 BTIM2 的 10ms 定时中断（main.c 的 BTIM2_IRQHandler）直接调用
 *
 * 【为什么放进中断而不是任务队列】
 *   按键库的长按/单击/连发计时都是"按调用次数"换算的
 *   （long_press_time = 1000ms/10ms = 100 次），必须保证严格 10ms 调用一次。
 *   若放在主循环任务队列里，会被 LCD 整屏刷新（关中断十几 ms）拖慢节拍，
 *   导致计时被成倍放大 → 按键严重迟滞。
 *   放进 10ms 硬中断后，按键拥有精确节拍，完全不受 LCD/其他任务阻塞影响。
 *
 * 【ISR 内耗时】仅 4 个按键状态机 + 事件处理（纯寄存器/变量操作，无 SPI/LCD），
 *   耗时微秒级，可安全在中断中执行。
 * ============================================================================ */
void Key_Process(void)
{
    /* 开机保护：系统未就绪时忽略所有按键扫描和事件处理，
     * 杜绝上电瞬间 GPIO 毛刺/红外噪声触发多击进入设置页。 */
    if (!g_sys_ready) return;

    Key_Scan_Task();     /* 1) 扫描 + 消抖 + 状态机（精确 10ms 节拍） */
    Handle_Keys();       /* 2) 事件唯一消费者：切页/启停/加减值 + PWM 联动 + 清除事件 */
}

/* Task 3：屏幕刷新 — 每 500ms 执行一次（return 50 = 50 tick = 500ms）
 * 无条件整屏重绘：电压/电流由 ADC 任务实时写入全局变量，
 * 这里每 500ms 重绘一次即可看清显示，无需等按键触发。 */
int Task_LCD_Update(void *param)
{
    /* 保存提示倒计时：归零后清除提示（下次重绘即生效） */
    if (g_save_msg_t) {
        if (--g_save_msg_t == 0) {
            g_save_msg = 0;
        }
    }
    Show_Current_Page();   /* 实时重绘当前页（含最新电压/电流） */
    return 50;             /* 500ms 后再次执行 */
}

/* Task 4：电流采样（PA04） — 每 500ms 采样一次（return 50 = 50 tick = 500ms）
 *
 * 去抖策略（方案 A — 纯软件）：
 *   1. 电机运行时 n=96 次平均（~624μs ≈ 12.5 个 PWM 周期），覆盖更多周期降低
 *      异步采样相位方差；
 *   2. 叠加 IIR 数字低通滤波（α = 0.25，时间常数 ≈ 4 次更新 ≈ 2s），压制随机噪声；
 *   3. 电机断电时电流恒为 0，并每 10s 跟踪一次零点偏移，抵消运放温漂 / 共模漂移。
 *
 * （之前用 n=64 + 无 IIR，导致电流读数持续跳动。） */
int Task_ADC_Current(void *param)
{
    (void)param;
    static uint16_t s_curr_filt = 0;          /* IIR 滤波状态 */
    static uint8_t  s_filt_inited = 0;        /* 首次上电初始化标记 */
    static uint8_t  s_zero_track_cnt = 0;     /* 零点跟踪分频计数器 */

    if (g_run_flag && Motor_Power_GetState()) {
        /* ---- 电机运行：多采样 + IIR 低通 ---- */
        uint16_t raw = ADC_GetCurrentRawAvg(96);
        if (!s_filt_inited) {
            s_curr_filt = raw;
            s_filt_inited = 1;
        } else {
            s_curr_filt = (s_curr_filt * 3 + raw) / 4;  /* IIR, α = 0.25 */
        }
        g_adc_current_raw = s_curr_filt;
        s_zero_track_cnt = 0;
    } else {
        /* ---- 电机断电：电流恒 0，跟踪零点漂移 ---- */
        g_adc_current_raw = 0;
        s_filt_inited = 0;                    /* 断电复位，下次上电重新捕获 */
        s_zero_track_cnt++;
        if (s_zero_track_cnt >= 20) {         /* 20 × 500ms = 10s */
            s_zero_track_cnt = 0;
            ADC_TrackZero();
        }
    }
    return 50;                                /* 500ms 后再次执行 */
}

/* Task 5：电压采样（PA03） — 每 100ms 采样一次（return 10 = 10 tick = 100ms） */
int Task_ADC_Voltage(void *param)
{
    (void)param;
    g_adc_voltage_raw = ADC_GetVoltageRaw();    /* 读取电压 ADC 原始值 */
    return 10;                                   /* 100ms 后再次执行 */
}

/* Task 6：超限保护 — 每 10ms 检查一次（return 1 = 1 tick = 10ms）
 * 电机运行时，若实时电压 > Vmax 或实时电流 > Imax，立即停机并置超限标志 */
int Task_Protect(void *param)
{
    (void)param;
    if (g_run_flag) {
        float v = ADC_GetVoltage_V();
        /* 用已平均的电流原始值换算，避免某次瞬时峰值误触发停机 */
        float i = g_adc_current_raw * 3.3f / 4096.0f / CURR_V_PER_A * 1000.0f - CURR_OFFSET_MA;
        if (i < 0) i = 0;
        if (v > g_volt_protect || i > g_curr_max) {
            g_run_flag = 0;
            if (g_pwm_mode != PWM_MODE_FIXED) {
                g_value = g_pwm_min;
            } else {
                g_fixed_default_pwm = g_value;   /* 记住超限前运行占空比 */
            }
            ImmediateStop_Motor();                          /* 超限保护 → 立即切断 */
            g_over_flag = 1;
            g_timer_state = 0;       /* 超限停机同时取消定时 */
            g_timer_remain = 0;
        }
    }
    return 1;            /* 10ms 后再次执行 */
}

/* Task 8：定时循环计时 — 每 1s 执行一次（return 100 = 100 tick = 1000ms）
 * 状态机：
 *   DUR=0 → 不循环，执行一次 ON/OFF 后停在目标状态
 *   DUR>0 → 循环模式，cycle_cur 倒计数到 1 即最后一次，完成后停止
 *  g_timer_off_mode: 1=定时关闭(原运行) 0=定时开启(原停止) */
int Task_Timer(void *param)
{
    (void)param;
    if (g_timer_state == 1) {
        /* ON 阶段：电机运行中倒计时 */
        if (g_timer_remain >= 100) {
            g_timer_remain -= 100;
        } else {
            g_timer_remain = 0;
            /* 时间到：停止电机 */
            g_run_flag = 0;
            SoftStop_Motor();                               /* 定时关断 → 缓关 5 秒（从当前占空比匀降，无突变） */
            g_timer_state = 2;

            if (g_timer_off_mode) {
                /* ── 定时关闭模式：RUN结束 ── */
                if (g_timer_off_dur_hours > 0 || g_timer_off_dur_minutes > 0) {
                    /* DUR>0：进入 OFF 阶段 */
                    g_timer_remain = (uint32_t)(g_timer_off_dur_hours * 3600UL +
                                                g_timer_off_dur_minutes * 60UL) * 100UL;
                } else {
                    /* DUR=0：不循环，直接结束 */
                    g_timer_state = 0;
                }
            } else {
                /* ── 定时开启模式：RUN结束 → 一个周期完成 ── */
                if (g_timer_cycle_cur > 1) {
                    g_timer_cycle_cur--;
                    /* 进入下一个等待周期 */
                    g_timer_remain = (uint32_t)(g_timer_on_hours * 3600UL +
                                                g_timer_on_minutes * 60UL) * 100UL;
                } else {
                    /* cycle_cur==1：最后一个周期完成 */
                    g_timer_state = 0;
                }
            }
        }
    } else if (g_timer_state == 2) {
        /* OFF 阶段：电机停止中倒计时 */
        if (g_timer_remain >= 100) {
            g_timer_remain -= 100;
        } else {
            g_timer_remain = 0;

            if (g_timer_off_mode) {
                /* ── 定时关闭模式：OFF结束 → 一个周期完成 ── */
                if (g_timer_cycle_cur > 1) {
                    g_timer_cycle_cur--;
                    /* 进入下一个运行周期 */
                    g_run_flag = 1;
                    g_over_flag = 0;
                    if (g_pwm_mode == PWM_MODE_FIXED) {
                        g_value = g_fixed_default_pwm;        /* FIXED 恢复上次运行占空比 */
                    } else {
                        g_value = Mode_StartPWM();            /* 非 FIXED：模式起始占空比 */
                    }
                    if (g_value < g_pwm_min) g_value = g_pwm_min;
                    if (g_value > g_pwm_max) g_value = g_pwm_max;
                    SoftStart_Motor((uint16_t)(g_value * 10));
                    g_timer_state = 1;
                    g_timer_remain = (uint32_t)(g_timer_off_hours * 3600UL +
                                                g_timer_off_minutes * 60UL) * 100UL;
                } else {
                    /* cycle_cur==1：最后一个周期完成 */
                    g_timer_state = 0;
                }
            } else {
                /* ── 定时开启模式：WAIT结束 → ON阶段 ── */
                uint8_t pwm;
                if (g_pwm_mode == PWM_MODE_FIXED) {
                    pwm = g_timer_on_pwm;        /* FIXED：使用定时器设定的 PWM */
                } else {
                    pwm = Mode_StartPWM();       /* 非 FIXED：忽略定时器 PWM，用模式起始值 */
                }
                if (pwm < g_pwm_min) pwm = g_pwm_min;
                if (pwm > g_pwm_max) pwm = g_pwm_max;
                g_value = pwm;
                g_run_flag = 1;
                g_over_flag = 0;
                SoftStart_Motor((uint16_t)(g_value * 10));
                if (g_pwm_mode == PWM_MODE_FIXED) {
                    g_fixed_default_pwm = g_value;   /* FIXED：定时器设定值成为下次恢复默认 */
                }
                if (g_timer_on_dur_hours > 0 || g_timer_on_dur_minutes > 0) {
                    /* DUR>0：进入 ON 阶段（后续可循环） */
                    g_timer_state = 1;
                    g_timer_remain = (uint32_t)(g_timer_on_dur_hours * 3600UL +
                                                g_timer_on_dur_minutes * 60UL) * 100UL;
                } else {
                    /* DUR=0：不循环，电机保持运行 */
                    g_timer_state = 0;
                }
            }
        }
    }
    return 100;           /* 1s 后再次执行 */
}

/* Task 9：PWM 模式实时计算 — 每 1s 执行一次（return 100 = 100 tick = 1000ms）
 *
 * 所有模式共用"步进器"：每次变化 ±1%，永不跳变。
 * 各模式计算"目标值"，步进器向目标值逼近。
 * 仅在 g_run_flag=1 时工作，最终输出钳位到 [g_pwm_min, g_pwm_max]。 */
int Task_PWM_Mode(void *param)
{
    (void)param;
    static uint32_t pwm_tick = 0;      /* 1s 累计 tick */
    static uint8_t  prev_run = 0;      /* 检测 g_run_flag 上升沿 */
    static int16_t  current_pwm = 0;   /* 当前实际占空比（步进累积） */
    static uint16_t last_pwm = 0xFFFF; /* 去重，避免冗余 SPI 写入 */

    /* 缓启/缓关中：跳过模式计算，交给 Task_SoftRamp 接管 PWM */
    if (g_soft_ramp) return 100;

    /* 检测 g_run_flag 上升沿 → 复位 tick，让模式从头开始 */
    if (g_run_flag && !prev_run) {
        pwm_tick = 0;
        current_pwm = (int16_t)g_value;
        last_pwm = 0xFFFF;
    }
    prev_run = g_run_flag;

    /* 电机未运行时不作任何计算 */
    if (!g_run_flag) {
        return 100;                    /* 1s 后再检查 */
    }

    pwm_tick++;

    /* ========== 步骤1：计算当前目标值 ========== */
    int16_t target;  /* 目标占空比 (0~100) */

    switch (g_pwm_mode) {
    case PWM_MODE_FIXED:
        target = (int16_t)g_value;
        break;

    case PWM_MODE_RAMP: {
        /* ── RAMP 渐变 ──
         *   Phase 1(ramp_time秒): 目标=最大
         *   Phase 2(hold_time秒): 目标=最大
         *   Phase 3(ramp_time秒): 目标=基础 */
        uint32_t ramp_s = (uint32_t)g_mode_ramp_time;
        uint32_t hold_s = (uint32_t)g_mode_hold_time;
        if (ramp_s < 1) ramp_s = 1;
        uint32_t cycle = ramp_s + hold_s + ramp_s;
        uint32_t pos   = (pwm_tick - 1) % cycle;
        if (pos < ramp_s + hold_s) {
            target = (int16_t)g_mode_target_pwm;
        } else {
            target = (int16_t)g_mode_base_pwm;
        }
        break;
    }

    case PWM_MODE_INCREASE:
        /* ── 渐变增大 ── 到达 max 后跟随用户按键设定 */
        if (current_pwm >= (int16_t)g_mode_target_pwm) {
            target = (int16_t)g_value;           /* 到达目标后，跟随用户调节 */
        } else {
            target = (int16_t)g_mode_target_pwm;
        }
        break;

    case PWM_MODE_DECREASE:
        /* ── 渐变减小 ── 到达 min 后跟随用户按键设定 */
        if (current_pwm <= (int16_t)g_mode_base_pwm) {
            target = (int16_t)g_value;           /* 到达目标后，跟随用户调节 */
        } else {
            target = (int16_t)g_mode_base_pwm;
        }
        break;

    case PWM_MODE_UPDOWN: {
        /* ── 渐变增大变小 ── min→max(平台)→min(平台) 循环
         *   上行期 = range × interval 秒
         *   顶平台 = up_hold 秒
         *   下行期 = range × interval 秒
         *   底平台 = down_hold 秒 */
        uint32_t range  = (uint32_t)(g_mode_target_pwm - g_mode_base_pwm);
        if (range < 1) range = 1;
        uint32_t ramp_t = range * (uint32_t)g_mode_step_interval;
        uint32_t up_t   = g_mode_up_hold;
        uint32_t dn_t   = g_mode_down_hold;
        uint32_t cycle  = ramp_t + up_t + ramp_t + dn_t;
        uint32_t pos    = (pwm_tick - 1) % cycle;
        if (pos < ramp_t + up_t) {
            target = (int16_t)g_mode_target_pwm;  /* 上行 + 顶平台 */
        } else {
            target = (int16_t)g_mode_base_pwm;    /* 下行 + 底平台 */
        }
        break;
    }

    case PWM_MODE_RANDOM: {
        /* ── 随机三角波 ──
         *  峰/谷在全局 [g_pwm_min, g_pwm_max] 内随机漂移；
         *  升到峰 → 随机新谷并下降；降到谷 → 随机新峰并上升；
         *  每个周期（升→降 或 降→升）结束后重新随机一组峰谷；
         *  每次变化固定 ±1%（1%/s），无参数可调。
         *  注意：current_pwm 直接作为步进结果写入 target，天然兼容公共步进器。 */
        static uint16_t rnd_state = 0xABCD;  /* LFSR 种子 */
        static uint16_t rnd_min = 0, rnd_max = 0;  /* 当前谷/峰 */
        static int8_t   rnd_dir = 1;         /* +1=升 -1=降 */

        uint16_t lo = (uint16_t)g_pwm_min;
        uint16_t hi = (uint16_t)g_pwm_max;
        if (hi <= lo) hi = lo + 1;

        /* 用真实 ADC 电流与 tick 扰动种子，避免每次上电序列完全一致 */
        rnd_state ^= (uint16_t)g_adc_current_raw;
        rnd_state ^= (uint16_t)pwm_tick;
#define RND_NEXT() (rnd_state ^= (rnd_state << 13), rnd_state ^= (rnd_state >> 7), \
                    rnd_state ^= (rnd_state << 17), (uint32_t)rnd_state)

        if (rnd_min == 0 && rnd_max == 0) {  /* 首次运行：初始化一对峰谷 */
            rnd_min = lo + (uint16_t)(RND_NEXT() % ((hi - lo) / 2 + 1));
            rnd_max = hi - (uint16_t)(RND_NEXT() % ((hi - lo) / 2 + 1));
            if (rnd_max <= rnd_min) rnd_max = rnd_min + 1;
            current_pwm = (int16_t)rnd_min;
        }

        if (rnd_dir == 1 && current_pwm >= (int16_t)rnd_max) {
            /* 到峰 → 反向 + 随机新谷 */
            current_pwm = (int16_t)rnd_max;
            rnd_dir = -1;
            rnd_min = (rnd_max > lo + 1)
                      ? lo + (uint16_t)(RND_NEXT() % (rnd_max - lo))
                      : lo;
        } else if (rnd_dir == -1 && current_pwm <= (int16_t)rnd_min) {
            /* 到谷 → 反向 + 随机新峰 */
            current_pwm = (int16_t)rnd_min;
            rnd_dir = 1;
            rnd_max = (rnd_min < hi - 1)
                      ? rnd_min + 1 + (uint16_t)(RND_NEXT() % (hi - rnd_min))
                      : hi;
        }

        current_pwm += rnd_dir;              /* 固定 ±1%/s */
        if (current_pwm < (int16_t)lo) current_pwm = (int16_t)lo;
        if (current_pwm > (int16_t)hi) current_pwm = (int16_t)hi;
        target = current_pwm;
        break;
    }

    default:
        target = (int16_t)g_value;
        break;
    }

    /* 钳位目标到全局 PWM 限值 */
    if (target < (int16_t)g_pwm_min) target = (int16_t)g_pwm_min;
    if (target > (int16_t)g_pwm_max) target = (int16_t)g_pwm_max;

    /* ========== 步骤2：FIXED 模式 → 直接输出，不做步进 ========== */
    if (g_pwm_mode == PWM_MODE_FIXED) {
        if ((uint16_t)target != last_pwm) {
            current_pwm = target;
            g_value = (uint8_t)target;
            Set_PWM_Duty((uint16_t)(target * 10));
            last_pwm = (uint16_t)target;
        }
        return 100;
    }

    /* ========== 步骤2：其他模式 → 步进器，按间隔时间每次 ±1% 向目标逼近 ========== */
    {
        uint32_t interval = (uint32_t)g_mode_step_interval;
        if (interval < 1) interval = 1;
        /* 基于 pwm_tick 计算是否需要步进，pwm_tick 在 g_run_flag 上升沿时自动复零 */
        if (((pwm_tick - 1) % interval) == 0) {
            if (current_pwm < target) {
                current_pwm++;
            } else if (current_pwm > target) {
                current_pwm--;
            }
        }
    }

    /* ========== 步骤3：更新 g_value 和 PWM 输出（仅非 FIXED 模式到达此处） ========== */
    if ((uint16_t)current_pwm != last_pwm) {
        g_value = (uint8_t)current_pwm;
        Set_PWM_Duty((uint16_t)(current_pwm * 10));
        last_pwm = (uint16_t)current_pwm;
    }

    return 100;                     /* 1s 后再次执行 */
}


