#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

// 按键数量配置（根据实际需要修改）
#define KEY_NUM 4     // 假设有4个按键

// 按键事件定义
typedef enum {
    KEY_EVENT_NONE = 0x00,     // 无事件
    KEY_EVENT_CLICK = 0x01,    // 单击
    KEY_EVENT_DOUBLE = 0x02,   // 双击
    KEY_EVENT_LONG = 0x04,     // 长按
    KEY_EVENT_REPEAT = 0x08,   // 长按重复触发
    KEY_EVENT_MULTI = 0x10,    // N次按键（阈值≥3时触发，由 Key_SetMultiClick 配置）
} KEY_EVENT;

// 按键结构体定义
typedef struct {
    // 状态机相关
    uint8_t state;            // 当前状态 (S0-S4)
    
    // 定时器相关
    uint16_t long_timer;      // 长按计时器
    uint16_t double_timer;    // 双击间隔计时器
    uint16_t repeat_timer;    // 长按重复计时器
    
    // 事件标志
    uint8_t event;            // 按键事件
    
    // 按键IO相关
    uint8_t (*read_pin)(void); // 读取按键电平的函数指针
    uint8_t active_level;     // 有效电平 (0:低电平有效, 1:高电平有效)
    
    // 配置参数
    uint16_t long_press_time;   // 长按判定时间 (单位: 扫描周期)
    uint16_t double_click_time; // 双击间隔时间（当 multi_click_thr=0 时生效）
    uint16_t repeat_time;       // 长按重复触发时间

    // N次按键相关（泛化双击，支持 2~255 次连击）
    uint8_t  multi_click_thr;   // 阈值：0=禁用（使用原有双击）, 2=双击, 7=七连击...
    uint8_t  multi_click_cnt;   // 当前已按计数
    uint16_t multi_click_time;  // 连击间隔超时 (单位: 扫描周期)
} Key_TypeDef;

// 按键配置宏
#define KEY_SCAN_PERIOD    10    // 扫描周期10ms
#define LONG_PRESS_MS      400   // 按住 0.4s 即进入连发
#define DOUBLE_CLICK_MS    30    // 单击确认延时30ms（本项目不用双击，缩短提升响应）
#define REPEAT_TIME_MS     80    // 连发间隔80ms（配合步进1更跟手）
#define MULTI_CLICK_MS     250   // N次连击间隔超时（默认）

// 外部接口函数
void Key_Init(void);
void Key_Scan_Task(void);  // 10ms 定时扫描任务
uint8_t Key_GetEvent(uint8_t key_id);
void Key_ClearEvent(uint8_t key_id);
void Key_Config(uint8_t key_id, uint8_t (*read_func)(void), uint8_t active_level);
uint8_t Key_CheckEvent(uint8_t key_id, KEY_EVENT event);
void Key_SetTime(uint8_t key_id, uint16_t long_ms, uint16_t double_ms, uint16_t repeat_ms);
void Key_SetMultiClick(uint8_t key_id, uint8_t thr, uint16_t timeout_ms);
uint8_t Key_GetMultiClickThr(uint8_t key_id);

/**
 * @brief 注入虚拟按键事件（供红外解码等模块使用）
 * @param key_id 按键ID
 * @param ev 要注入的事件（位或，如 KEY_EVENT_CLICK | KEY_EVENT_LONG）
 */
void Key_InjectEvent(uint8_t key_id, uint8_t ev);

/**
 * @brief 按键配置示例（在 main.c 中实现）
 * @note 以下为示例函数，需根据实际硬件修改 GPIO 端口和引脚
 * 
 * // 按键1 读取函数（假设 PA0 为按键1，低电平有效）
 * uint8_t Read_Key1_GPIO(void) {
 *     return GPIO_ReadPin(CW_GPIOA, GPIO_PIN_0);
 * }
 * 
 * // 在 main() 中调用：
 * Key_Config(0, Read_Key1_GPIO, 0);  // 按键ID=0，低电平有效
 */
#endif
