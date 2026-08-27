/**
 * @file ir_remote.c
 * @brief NEC 红外遥控解码实现
 *
 * 解码方式：EXTI 双边沿中断 + BTIM1 自由计数（750kHz），
 * 在 ISR 内测量相邻边沿间隔，驱动 NEC 状态机。
 */
#include "ir_remote.h"
#include "cw32l010.h"
#include "cw32l010_gpio.h"
#include "cw32l010_btim.h"
#include "system_cw32l010.h"
#include "Key.h"

extern volatile uint8_t g_ir_nav_cmd;   /* 红外导航快捷键命令（回调中写入，UI 任务消费） */
extern uint8_t g_page;                  /* 当前页面（0=控制页，其余为设置页），用于红外 INC/DEC 连发策略 */

/* ============================================================================
 * BTIM1 自由计数配置（750kHz，1 tick ≈ 1.33µs）
 * ============================================================================ */
#define IR_TIM_PRESCALER    63          /* 48MHz / (63+1) = 750kHz */
#define IR_TICK_US          1.33f       /* µs per tick */

/* ============================================================================
 * NEC 协议时序（单位：tick @ 750kHz）
 *   562.5µs ≈ 422 ticks, 容差 ±30%
 * ============================================================================ */
#define TICKS_562US     422         /* 基准 562.5µs */
#define TICKS_1688US    1266        /* 1.6875ms = 3 × 562.5µs */
#define TICKS_4500US    3375        /* 4.5ms */
#define TICKS_9000US    6750        /* 9ms */
#define TICKS_2250US    1688        /* 2.25ms（重复码） */

#define TICK_TOLERANCE  30          /* 容差 ±30% */

#define IN_RANGE(val, ref)  ((val) >= (uint32_t)(ref)*(100-TICK_TOLERANCE)/100 && \
                             (val) <= (uint32_t)(ref)*(100+TICK_TOLERANCE)/100)

/* ============================================================================
 * NEC 状态机
 * ============================================================================ */
typedef enum {
    IR_STATE_IDLE,          /* 等待引导码 */
    IR_STATE_LEADER,        /* 收到 9ms mark 起始，等待其结束（上升沿） */
    IR_STATE_SPACE,         /* 9ms mark 结束，等待 4.5ms space 或 2.25ms repeat 结束 */
    IR_STATE_REPEAT,        /* 收到重复码 */
    IR_STATE_DATA           /* 接收 32 bit 数据 */
} IR_State;

static volatile struct {
    IR_State    state;          /* 解码状态机 */
    uint32_t    last_tick;      /* 上次边沿的 BTIM1 计数值 */
    uint32_t    bits;           /* 已接收的 bit 数 */
    uint32_t    data;           /* 已接收的 32 位数据（高位在前） */
    uint8_t     repeat;         /* 重复码标志 */
} g_ir = {IR_STATE_IDLE, 0, 0, 0, 0};

static IR_Callback_t g_ir_callback = NULL;

/* ===== 连发缓存（红外已取消双击，仅保留重复码转发基准） ===== */
static uint8_t  g_ir_last_addr = 0;             /* 最近一次完整帧 addr（供重复码转发） */
static uint8_t  g_ir_last_cmd  = 0;             /* 最近一次完整帧 cmd */
static uint16_t g_ir_tick      = 0;             /* 10ms 软件时间基准（学习超时等共用） */

/* ===== 同码防抖：抑制单次按键连发的重复帧 =====
 * 很多 NEC 遥控器每次按下会连续发送两帧相同码，导致一次物理按键被误判为
 * 双击/多击。同码在窗口内再次出现则直接丢弃，合并成一次单击。
 * （长按时的 REPEAT 重复码走另一条路径，不受本防抖影响。） */
#define IR_DEBOUNCE_TICKS   30                  /* 防抖窗口：30 × 10ms = 300ms */
static uint8_t  g_ir_deb_addr = 0;              /* 防抖基准 addr */
static uint8_t  g_ir_deb_cmd  = 0;              /* 防抖基准 cmd */
static uint16_t g_ir_deb_tick = 0;              /* 防抖倒计时（tick） */

/* ===== 学习映射表 ===== */
#define IR_LEARN_TIMEOUT    1000    /* 学习超时：1000 ticks × 10ms = 10s */
static struct {
    uint8_t addr;
    uint8_t cmd;
    uint8_t valid;
} g_ir_learn_map[IR_FUNC_NUM] = {{0,0,0},{0,0,0},{0,0,0},{0,0,0}};

static uint8_t  g_learn_target = 0xFF;  /* 正在学习的功能 (0~3)，0xFF=无 */
static uint16_t g_learn_timeout = 0;    /* 学习超时计数 */
static uint8_t  g_learn_done   = 0;     /* 刚学完标志 */

/* ============================================================================
 * 读 BTIM1 当前计数值（考虑溢出，得到相对 delta）
 * ============================================================================ */
static uint32_t IR_GetDelta(void)
{
    uint16_t now = BTIM_GetCounter(CW_BTIM1);
    uint32_t delta;
    if (now >= g_ir.last_tick) {
        delta = now - g_ir.last_tick;
    } else {
        delta = (uint32_t)now + 0x10000UL - g_ir.last_tick;
    }
    g_ir.last_tick = now;
    return delta;
}

/* ============================================================================
 * NEC 状态机 — 每个边沿调用一次
 * ============================================================================ */
static void IR_DecodeEdge(void)
{
    uint32_t dt = IR_GetDelta();

    switch (g_ir.state) {

    case IR_STATE_IDLE:
        /* 等待引导码 mark（长低电平，> 7ms 可认为引导码开始） */
        if (dt > (uint32_t)(TICKS_9000US * 70 / 100)) {
            g_ir.state    = IR_STATE_LEADER;
            g_ir.bits     = 0;
            g_ir.data     = 0;
            g_ir.repeat   = 0;
        }
        break;

    case IR_STATE_LEADER:
        /* 9ms 低电平结束（上升沿到达），检测宽度应为 ~9ms */
        if (IN_RANGE(dt, TICKS_9000US)) {
            g_ir.state = IR_STATE_SPACE;  /* 等待 4.5ms 高结束 */
        } else {
            g_ir.state = IR_STATE_IDLE;   /* 噪声，复位 */
        }
        break;

    case IR_STATE_SPACE:
        /* 4.5ms 高电平结束（下降沿到达），检测宽度 */
        if (IN_RANGE(dt, TICKS_4500US)) {
            g_ir.state = IR_STATE_DATA;   /* 正常帧，开始收数据 */
        } else if (IN_RANGE(dt, TICKS_2250US)) {
            /* NEC 重复码 → 转发 REPEAT（长按连发） */
            if (g_ir_callback) {
                g_ir_callback(g_ir_last_addr, g_ir_last_cmd, IR_EVT_REPEAT);
            }
            g_ir.state = IR_STATE_IDLE;
        } else {
            g_ir.state = IR_STATE_IDLE;   /* 噪声 */
        }
        break;

    case IR_STATE_DATA:
    {
        /* NEC 每个 bit = mark(562.5µs 固定) + space(562.5/1688µs 决定 0/1)。
         * 双边沿中断每个 bit 触发两次：上升沿=mark 结束，下降沿=space 结束。
         * **只在下降沿（引脚为低 = space 结束）解码 bit 值**，否则每 bit 被
         * 解码两次导致 32 位错位，不同按键高位字节全落在固定 562µs slot 上
         * 而全部显示为同一个值（如 0x54）。 */
        uint8_t pin_low = (uint8_t)((CW_GPIOB->IDR & GPIO_PIN_5) ? 0 : 1);

        if (pin_low) {                       /* 下降沿 = space 结束，dt 才是 bit 宽度 */
            if (IN_RANGE(dt, TICKS_562US)) {
                /* Bit 0：data 位默认为 0，无需置位 */
            } else if (IN_RANGE(dt, TICKS_1688US)) {
                /* Bit 1 */
                g_ir.data |= (1UL << (31 - g_ir.bits));
            } else {
                g_ir.state = IR_STATE_IDLE;  /* 时序异常 */
                return;
            }

            g_ir.bits++;

            if (g_ir.bits >= 32) {
                /* 32 位收完 → 防抖过滤后回调（红外已取消双击，统一上报单击） */
                uint8_t addr  = (uint8_t)(g_ir.data >> 24);
                uint8_t cmd   = (uint8_t)(g_ir.data >> 8);

                /* 防抖：同码在窗口内重复出现（单次按键连发两帧）→ 直接丢弃，
                 * 避免一次物理按键产生多余单击 */
                if (g_ir_deb_tick > 0 && g_ir_deb_addr == addr && g_ir_deb_cmd == cmd) {
                    g_ir.state = IR_STATE_IDLE;
                    return;
                }
                g_ir_deb_addr = addr;
                g_ir_deb_cmd  = cmd;
                g_ir_deb_tick = IR_DEBOUNCE_TICKS;

                /* 缓存最新完整帧，供重复码转发 */
                g_ir_last_addr = addr;
                g_ir_last_cmd  = cmd;

                /* 红外统一上报单击（双击功能已取消） */
                if (g_ir_callback) {
                    g_ir_callback(addr, cmd, IR_EVT_CLICK);
                }
                g_ir.state = IR_STATE_IDLE;
            }
        }
        /* 上升沿（mark 结束，引脚高）→ 跳过，仅更新 last_tick（已在 IR_GetDelta 中完成） */
        break;
    }

    default:
        g_ir.state = IR_STATE_IDLE;
        break;
    }
}

/* ============================================================================
 * BTIM1 初始化 — 自由计数 750kHz（不分频，用预分频 /64）
 * ============================================================================ */
static void IR_BTIM1_Init(void)
{
    BTIM_TimeBaseInitTypeDef bt = {0};

    CW_SYSCTRL->APBEN2_f.BTIM123 = 1;  /* BTIM1/2/3 时钟使能 */

    bt.BTIM_Mode      = BTIM_MODE_TIMER;
    bt.BTIM_Prescaler = IR_TIM_PRESCALER;       /* /64 → 750kHz */
    bt.BTIM_Period    = 0xFFFF;                 /* 最大周期，自由计数 */
    bt.BTIM_CountMode = BTIM_COUNT_MODE_REPETITIVE;
    BTIM_TimeBaseInit(CW_BTIM1, &bt);
    BTIM_Cmd(CW_BTIM1, ENABLE);
}

/* ============================================================================
 * PB05 EXTI 初始化 — 双边沿中断
 * ============================================================================ */
static void IR_GPIO_Init(void)
{
    GPIO_InitTypeDef gi = {0};

    CW_SYSCTRL->AHBEN_f.GPIOB = 1;

    gi.Pins = GPIO_PIN_5;
    gi.Mode = GPIO_MODE_INPUT_PULLUP;   /* 红外头开漏输出，内部上拉保证空闲高电平 */
    gi.IT   = GPIO_IT_RISING;           /* 先用上升沿中断，下降沿用 polling */
    GPIO_Init(CW_GPIOB, &gi);

    /* 手动再开下降沿中断（GPIO_Init 只支持单边） */
    CW_GPIOB->FALLIE_f.PIN5 = 1;

    NVIC_EnableIRQ(GPIOB_IRQn);
    NVIC_SetPriority(GPIOB_IRQn, 2);    /* 低于 BTIM2(pri=1) */
}

/* ============================================================================
 * 公开接口
 * ============================================================================ */
void IR_Init(void)
{
    IR_BTIM1_Init();
    IR_GPIO_Init();
}

void IR_SetCallback(IR_Callback_t cb)
{
    g_ir_callback = cb;
}

/* ============================================================================
 * GPIOB_IRQHandler — PB05 双边沿中断，驱动 NEC 状态机
 * ============================================================================ */
void GPIOB_IRQHandler(void)
{
    if (CW_GPIOB->ISR_f.PIN5) {
        /* 清除中断标志 (ICR 写 0 清除对应位) */
        CW_GPIOB->ICR = ~((uint32_t)GPIO_PIN_5);
        IR_DecodeEdge();
    }
    /* 其他 PB 引脚的中断可在此扩展 */
}

/* ============================================================================
 * 默认 IR → 按键映射回调
 *
 * 基于学习映射表转发：收到遥控码后，在已学习的 4 个槽位中查找匹配项，
 * 匹配成功则注入对应虚拟按键事件。
 * ============================================================================ */
void IR_DefaultCallback(uint8_t addr, uint8_t cmd, uint8_t evt)
{
    if (g_learn_target != 0xFF) {
        /* 学习模式：仅对 CLICK / DOUBLE 响应（忽略 REPEAT，避免按住时重复捕获） */
        if (evt == IR_EVT_REPEAT) return;
        g_ir_learn_map[g_learn_target].addr  = addr;
        g_ir_learn_map[g_learn_target].cmd   = cmd;
        g_ir_learn_map[g_learn_target].valid = 1;
        g_learn_target  = 0xFF;
        g_learn_timeout = 0;
        g_learn_done    = 1;
        return;
    }

    /* 正常模式：查询学习表，按 evt 注入对应按键事件或导航命令
     * （红外已取消双击，仅 CLICK / REPEAT 两种事件）
     *
     * 方案B（抗连按）：
     *  - MODE(0)/RUN(3)/导航快捷键(4~7)：严格单发，丢弃所有 REPEAT（按住不连发）
     *  - INC(1)/DEC(2)：保留长按连发，但跳过首个 REPEAT，
     *    需真正按住 >~220ms 才连续加减，避免轻点即多步。
     *
     * s_rep_armed：INC/DEC 连发"首跳"标志。CLICK 时置位，
     * 首个 REPEAT 跳过并清位，之后所有 REPEAT 正常连发，直到下次 CLICK 重新置位。 */
    static uint8_t s_rep_armed = 0;

    for (uint8_t i = 0; i < IR_FUNC_NUM; i++) {
        if (g_ir_learn_map[i].valid &&
            g_ir_learn_map[i].addr == addr &&
            g_ir_learn_map[i].cmd == cmd) {

            if (evt == IR_EVT_REPEAT) {
                if (i == 1 || i == 2) {
									   /* INC / DEC 连发策略：
                     *  - 设置页(g_page!=0)：只单步调整，严格禁连发，便于精确设值
                     *  - 控制页(g_page==0)：跳过首跳后正常连发，便于快速调占空比 */
                    if (g_page != 0) {
                        return;                       /* 设置页：丢弃所有 REPEAT */
                    }
                    /* INC / DEC：仅跳过首个重复码，后续连发正常 */
                    if (s_rep_armed) {
                        s_rep_armed = 0;   /* 首跳已过，本轮后续 REPEAT 正常连发 */                  
                        return;            /* 首个 REPEAT，丢弃 */
                    }
                } else {
                    /* MODE / RUN / 导航快捷键：严格单发，丢弃所有重复码 */
                    return;
                }
            } else {
                /* CLICK：重置连发标志，确保下一轮按住重新计数 */
                s_rep_armed = 1;
            }

            KEY_EVENT key_evt = (evt == IR_EVT_REPEAT) ? KEY_EVENT_REPEAT : KEY_EVENT_CLICK;

            if (i < 4) {
                if (i == 0) {
                    /* MODE：仅单击功能 → 写入专属导航命令，由 driver_board 直接执行
                     * "下一主循环页"，不经过 key0 多击计数器，避免被误判为双击/三击 */
                    g_ir_nav_cmd = IR_NAV_MODE_NEXT;
                } else {
                    uint8_t key = (i == 1) ? 3 : (i == 2) ? 2 : 1;  /* 1→INC 2→DEC 3→RUN */
                    Key_InjectEvent(key, key_evt);
                }
            } else {
                /* 槽4~7：导航快捷键（返回/电压电流/PWM限值/IR学习） */
                switch (i) {
                case 4: g_ir_nav_cmd = IR_NAV_RETURN;    break;
                case 5: g_ir_nav_cmd = IR_NAV_VOLT_CURR; break;
                case 6: g_ir_nav_cmd = IR_NAV_PWM_LIMIT; break;
                case 7: g_ir_nav_cmd = IR_NAV_IR_LEARN;  break;
                case 8: g_ir_nav_cmd = IR_NAV_MODE_SWITCH; break;
                }
            }
            break;
        }
    }
}

/* ============================================================================
 * 学习功能 API
 * ============================================================================ */
void IR_LearnStart(uint8_t func)
{
    if (func >= IR_FUNC_NUM) return;
    g_learn_target  = func;
    g_learn_timeout = IR_LEARN_TIMEOUT;
    g_learn_done    = 0;
}

void IR_LearnCancel(void)
{
    g_learn_target  = 0xFF;
    g_learn_timeout = 0;
    g_learn_done    = 0;
}

uint8_t IR_IsLearning(void)
{
    return g_learn_target;  /* 0xFF = 没在学习 */
}

uint8_t IR_TakeLearnDone(void)
{
    uint8_t done = g_learn_done;
    g_learn_done = 0;
    return done;
}

uint8_t IR_GetLearnedCode(uint8_t func, uint8_t *addr, uint8_t *cmd)
{
    if (func >= IR_FUNC_NUM) return 0;
    if (!g_ir_learn_map[func].valid) return 0;
    if (addr) *addr = g_ir_learn_map[func].addr;
    if (cmd)  *cmd  = g_ir_learn_map[func].cmd;
    return 1;
}

void IR_SetLearnedCode(uint8_t func, uint8_t addr, uint8_t cmd)
{
    if (func >= IR_FUNC_NUM) return;
    g_ir_learn_map[func].addr  = addr;
    g_ir_learn_map[func].cmd   = cmd;
    g_ir_learn_map[func].valid = 1;
}

void IR_ClearLearned(uint8_t func)
{
    if (func >= IR_FUNC_NUM) return;
    g_ir_learn_map[func].valid = 0;
    g_ir_learn_map[func].addr  = 0;
    g_ir_learn_map[func].cmd   = 0;
}

void IR_Tick(void)
{
    g_ir_tick++;  /* 10ms 时间基准（双击窗口、超时等共用） */

    if (g_ir_deb_tick > 0) g_ir_deb_tick--;  /* 防抖倒计时 */
    if (g_learn_target != 0xFF) {
        if (g_learn_timeout > 0) {
            g_learn_timeout--;
            if (g_learn_timeout == 0) {
                IR_LearnCancel();  /* 超时自动取消 */
            }
        }
    }
}
