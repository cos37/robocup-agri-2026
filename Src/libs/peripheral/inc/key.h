#ifndef KEY_H
#define KEY_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define KEY_LONG_PRESS_TIME  500  // 长按阈值 ms
#define KEY_DEBOUNCE_TIME    20   // 消抖时间 ms

typedef struct {
    GPIO_TypeDef* port;
    uint16_t pin;
} Key_Base_t;

// 内部状态（不暴露给外部）
typedef enum {
    KEY_ST_RELEASED = 0,
    KEY_ST_DEBOUNCE_PRESS,   // 消抖中（按下）
    KEY_ST_PRESSED_SHORT,    // 确认按下，检测短按/长按
    KEY_ST_PRESSED_LONG,     // 已触发长按
    KEY_ST_DEBOUNCE_RELEASE  // 消抖中（释放）
} KeyInternalState_t;

// 返回给外部的事件
typedef enum {
    KEY_EVENT_NONE = 0,
    KEY_EVENT_SHORT,
    KEY_EVENT_LONG,
    KEY_EVENT_RELEASE        // 释放事件（可选）
} KeyEvent_t;

typedef struct {
    uint32_t last_tick;
    KeyInternalState_t state;
    KeyEvent_t last_even;
} key_private_t;

typedef struct Key {
    Key_Base_t base;
    void (*init)(struct Key* this);
    KeyEvent_t (*read)(struct Key* this);
    key_private_t private_data;  // ✅ 内嵌结构体，不是指针
} Key_t;

Key_t* Key_New(GPIO_TypeDef* port, uint16_t pin);
void Key_Delete(Key_t* key);

#endif
