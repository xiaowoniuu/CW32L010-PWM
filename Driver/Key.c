#include "key.h"
#include <stddef.h>  // 定义 NULL 宏
#include "cw32l010_gpio.h"  // CW32L010 GPIO 头文件
// 全局按键数组
static Key_TypeDef s_keys[KEY_NUM];

// 按键状态定义
typedef enum {
    STATE_IDLE = 0,           // S0: 空闲状态
    STATE_PRESSED,            // S1: 按键已按下
    STATE_RELEASED,           // S2: 按键已松开
    STATE_DOUBLE,             // S3: 按键已双击
    STATE_LONG_PRESS          // S4: 按键已长按
} Key_State;

/**
 * @brief 按键模块初始化
 * 
 * @param key_ids 需要初始化的按键ID数组
 * @param read_funcs 对应的读取函数数组
 * @param active_levels 对应的有效电平数组
 * @param num 按键数量
 */
void Key_Init(void) {
    for (uint8_t i = 0; i < KEY_NUM; i++) {
        s_keys[i].state = STATE_IDLE;
        s_keys[i].event = KEY_EVENT_NONE;
        s_keys[i].long_timer = 0;
        s_keys[i].double_timer = 0;
        s_keys[i].repeat_timer = 0;
        
        // 默认参数（10ms扫描周期）
        s_keys[i].long_press_time = LONG_PRESS_MS / KEY_SCAN_PERIOD;
        s_keys[i].double_click_time = DOUBLE_CLICK_MS / KEY_SCAN_PERIOD;
        s_keys[i].repeat_time = REPEAT_TIME_MS / KEY_SCAN_PERIOD;

        // N次按键：默认禁用（0=保持原双击行为）
        s_keys[i].multi_click_thr = 0;
        s_keys[i].multi_click_cnt = 0;
        s_keys[i].multi_click_time = MULTI_CLICK_MS / KEY_SCAN_PERIOD;

        // 注意：这里需要你根据实际硬件配置读取函数和有效电平
        // 示例：s_keys[i].read_pin = &Read_Key1_GPIO;
        // s_keys[i].active_level = 0; // 低电平有效
    }
}

/**
 * @brief 设置单个按键的IO读取函数
 * 
 * @param key_id 按键ID (0 ~ KEY_NUM-1)
 * @param read_func 读取IO的函数指针
 * @param active_level 有效电平
 */
void Key_Config(uint8_t key_id, uint8_t (*read_func)(void), uint8_t active_level) {
    if (key_id >= KEY_NUM) return;
    
    s_keys[key_id].read_pin = read_func;
    s_keys[key_id].active_level = active_level;
}

/**
 * @brief 设置按键时间参数
 * 
 * @param key_id 按键ID
 * @param long_ms 长按时间(ms)
 * @param double_ms 双击间隔(ms)
 * @param repeat_ms 重复触发间隔(ms)
 */
void Key_SetTime(uint8_t key_id, uint16_t long_ms, uint16_t double_ms, uint16_t repeat_ms) {
    if (key_id >= KEY_NUM) return;
    
    s_keys[key_id].long_press_time = long_ms / KEY_SCAN_PERIOD;
    s_keys[key_id].double_click_time = double_ms / KEY_SCAN_PERIOD;
    s_keys[key_id].repeat_time = repeat_ms / KEY_SCAN_PERIOD;
}

/**
 * @brief 设置N次按键参数（泛化双击）
 * 
 * @param key_id 按键ID
 * @param thr 阈值：2=双击, 7=七连击...（0=禁用，恢复原双击行为）
 * @param timeout_ms 连击间隔超时(ms)，超过此时间没按满 thr 次则放弃
 * 
 * @note thr=2 时仍产生 KEY_EVENT_DOUBLE 事件（向后兼容）
 *       thr>=3 时产生 KEY_EVENT_MULTI 事件
 *       未配置时(默认)保留原有的双击检测逻辑不变
 */
void Key_SetMultiClick(uint8_t key_id, uint8_t thr, uint16_t timeout_ms)
{
    if (key_id >= KEY_NUM) return;
    s_keys[key_id].multi_click_thr = thr;
    s_keys[key_id].multi_click_cnt = 0;
    s_keys[key_id].multi_click_time = timeout_ms / KEY_SCAN_PERIOD;
    if (s_keys[key_id].multi_click_time == 0) s_keys[key_id].multi_click_time = 1;
}

/**
 * @brief 获取按键的 N 次阈值
 * @return thr（0=未启用N次模式）
 */
uint8_t Key_GetMultiClickThr(uint8_t key_id)
{
    if (key_id >= KEY_NUM) return 0;
    return s_keys[key_id].multi_click_thr;
}

/**
 * @brief 获取按键电平（带消抖）
 * 
 * @param key 按键指针
 * @return uint8_t 稳定后的按键状态
 */
static uint8_t Key_GetStableState(Key_TypeDef *key) {
    static uint8_t key_buf[KEY_NUM] = {0};
    static uint8_t key_counts[KEY_NUM] = {0};
    static uint8_t s_seeded[KEY_NUM] = {0}; // 每键首次采样标记
    
    if (key->read_pin == NULL) return !key->active_level; // 默认释放
    
    // 简单的软件消抖
    uint8_t current = key->read_pin();
    uint8_t key_id = key - s_keys; // 计算按键ID
    
    /* 首次采样直接以当前真实电平为稳定基准，避免 key_buf 上电默认值(0)
     * 被误判为一次"按下→释放"而产生伪单击（低电平有效键尤为明显，
     * 会导致开机误入设置页） */
    if (!s_seeded[key_id]) {
        key_buf[key_id] = current;
        key_counts[key_id] = 0;
        s_seeded[key_id] = 1;
        return current;
    }
    
    if (current == key_buf[key_id]) {
        key_counts[key_id] = 0;
    } else {
        key_counts[key_id]++;
        if (key_counts[key_id] >= 2) { // 连续2次相同认为稳定
            key_buf[key_id] = current;
            key_counts[key_id] = 0;
        }
    }
    
    return key_buf[key_id];
}

/**
 * @brief 单个按键状态机处理
 * 
 * @param key 按键指针
 */
static void Key_StateMachine(Key_TypeDef *key) {
    uint8_t key_level = Key_GetStableState(key);
    uint8_t is_pressed = (key_level == key->active_level);
    
    switch (key->state) {
        case STATE_IDLE: // S0: 空闲状态
            if (is_pressed) { // 按键按下
                key->state = STATE_PRESSED;
                key->long_timer = key->long_press_time; // 启动长按计时
            }
            break;
            
        case STATE_PRESSED: // S1: 按键已按下
            if (!is_pressed) { // 按键松开
                if (key->multi_click_thr > 0) {
                    // ★ N次模式：每次释放计一次数
                    key->multi_click_cnt++;

                    // 达到完整阈值 → MULTI（或 thr=2 时的 DOUBLE），立即触发
                    if (key->multi_click_cnt >= key->multi_click_thr) {
                        if (key->multi_click_thr == 2)
                            key->event |= KEY_EVENT_DOUBLE;
                        else
                            key->event |= KEY_EVENT_MULTI;
                        key->multi_click_cnt = 0;
                        key->state = STATE_DOUBLE;
                        break;
                    }
                    // 没到阈值 → 不触发任何事件，耐心等继续按
                }
                key->state = STATE_RELEASED;
                if (key->multi_click_thr > 0)
                    key->double_timer = key->multi_click_time; // N次超时
                else
                    key->double_timer = key->double_click_time; // 原双击超时
            } 
            else if (key->long_timer > 0) { // 等待长按时间
                key->long_timer--;
                if (key->long_timer == 0) { // 长按时间到
                    key->event |= KEY_EVENT_LONG; // 触发长按事件
                    key->state = STATE_LONG_PRESS;
                    key->repeat_timer = key->repeat_time; // 启动重复计时
                }
            }
            break;

        case STATE_RELEASED: // S2: 按键已松开
            if (is_pressed) { // 再次按下
                if (key->multi_click_thr > 0) {
                    // ★ N次模式：回PRESSED等下一次释放，这里不计数（已在PRESSED的释放分支计）
                    key->state = STATE_PRESSED;
                } else {
                    // 原双击模式
                    key->event |= KEY_EVENT_DOUBLE;
                    key->state = STATE_DOUBLE;
                }
            } 
            else if (key->double_timer > 0) { // 等待连击/双击超时
                key->double_timer--;
                if (key->double_timer == 0) {
                    if (key->multi_click_thr > 0) {
                        // N次超时：1次=CLICK, 2次=DOUBLE, 3~thr-1次=忽略
                        if (key->multi_click_cnt == 1)
                            key->event |= KEY_EVENT_CLICK;
                        else if (key->multi_click_cnt == 2)
                            key->event |= KEY_EVENT_DOUBLE;
                        key->multi_click_cnt = 0;
                    } else {
                        key->event |= KEY_EVENT_CLICK;
                    }
                    key->state = STATE_IDLE;
                }
            }
            break;
            
        case STATE_DOUBLE: // S3: 按键已双击
            if (!is_pressed) { // 等待松开
                key->state = STATE_IDLE;
            }
            break;
            
        case STATE_LONG_PRESS: // S4: 按键已长按
            if (!is_pressed) { // 松开按键
                key->state = STATE_IDLE;
            } else { // 长按保持期间持续产生 REPEAT
                if (key->repeat_timer > 0)
                    key->repeat_timer--;
                if (key->repeat_timer == 0) {          // 计时到 → 触发并重置
                    key->event |= KEY_EVENT_REPEAT;
                    key->repeat_timer = key->repeat_time;
                }
            }
            break;
            
        default:
            key->state = STATE_IDLE;
            break;
    }
}

/**
 * @brief 按键扫描任务（需要在定时中断中调用，周期建议10ms）
 * @note 本函数应在 10ms 定时中断中调用
 */
void Key_Scan_Task(void) {
    for (uint8_t i = 0; i < KEY_NUM; i++) {
        Key_StateMachine(&s_keys[i]);
    }
}
//void Key_Scan_Task(void) {
//    for (uint8_t i = 0; i < KEY_NUM; i++) {
//        Key_StateMachine(&s_keys[i]);
//    }
//}

/**
 * @brief 获取按键事件
 * 
 * @param key_id 按键ID
 * @return uint8_t 按键事件（KEY_EVENT_XXX）
 */
uint8_t Key_GetEvent(uint8_t key_id) {
    if (key_id >= KEY_NUM) return KEY_EVENT_NONE;
    return s_keys[key_id].event;
}

/**
 * @brief 注入虚拟按键事件（供红外解码等模块使用）
 * @param key_id 按键ID
 * @param ev 要注入的事件（位或）
 */
void Key_InjectEvent(uint8_t key_id, uint8_t ev)
{
    if (key_id >= KEY_NUM) return;
    s_keys[key_id].event |= ev;
}

/**
 * @brief 清除按键事件
 * 
 * @param key_id 按键ID
 */
void Key_ClearEvent(uint8_t key_id) {
    if (key_id >= KEY_NUM) return;
    s_keys[key_id].event = KEY_EVENT_NONE;
}

/**
 * @brief 检查是否有特定事件
 * 
 * @param key_id 按键ID
 * @param event 要检查的事件
 * @return uint8_t 1:有该事件 0:无
 */
uint8_t Key_CheckEvent(uint8_t key_id, KEY_EVENT event) {
    if (key_id >= KEY_NUM) return 0;
    return (s_keys[key_id].event & event) ? 1 : 0;
}
