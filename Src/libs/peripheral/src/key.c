#include "key.h"
#include <string.h>

#define MAX_KEY_COUNT 5

static Key_t Key_Private_Pool[MAX_KEY_COUNT];
static uint8_t Key_Pool_Used[MAX_KEY_COUNT] = {0};

void Key_Init(Key_t* this)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = this->base.pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(this->base.port, &GPIO_InitStruct);
}

KeyEvent_t Key_Read(Key_t* this)
{
    GPIO_PinState pin_state = HAL_GPIO_ReadPin(this->base.port, this->base.pin);
    uint32_t current_time = HAL_GetTick();
    key_private_t* prv = &this->private_data;  // ✅ 取内嵌结构地址
    KeyEvent_t event = KEY_EVENT_NONE;

    switch (prv->state) {
        case KEY_ST_RELEASED:
            if (pin_state == GPIO_PIN_RESET) {
                prv->last_tick = current_time;
                prv->state = KEY_ST_DEBOUNCE_PRESS;
            }
            break;

        case KEY_ST_DEBOUNCE_PRESS:
            if (pin_state == GPIO_PIN_SET) {
                prv->state = KEY_ST_RELEASED;  // 抖动，回到释放
            } else if (current_time - prv->last_tick >= KEY_DEBOUNCE_TIME) {
                prv->state = KEY_ST_PRESSED_SHORT;
                prv->last_tick = current_time;  // 重置计时，开始计算长按
            }
            break;

        case KEY_ST_PRESSED_SHORT:
            if (pin_state == GPIO_PIN_SET) {
                prv->last_tick = current_time;
                prv->state = KEY_ST_DEBOUNCE_RELEASE;
            } else if (current_time - prv->last_tick >= KEY_LONG_PRESS_TIME) {
                prv->state = KEY_ST_PRESSED_LONG;
                event = KEY_EVENT_LONG;  // ✅ 仅返回一次长按事件
            }
            break;

        case KEY_ST_PRESSED_LONG:
            if (pin_state == GPIO_PIN_SET) {
                prv->last_tick = current_time;
                prv->state = KEY_ST_DEBOUNCE_RELEASE;
            }
            // 长按期间不再重复上报，如需重复可另加标志位
            break;

        case KEY_ST_DEBOUNCE_RELEASE:
            if (pin_state == GPIO_PIN_RESET) {
                prv->state = KEY_ST_PRESSED_SHORT;  // 释放抖动，回到按下
            } else if (current_time - prv->last_tick >= KEY_DEBOUNCE_TIME) {
                // 根据上一个状态判断是短按释放还是长按释放
                prv->state = KEY_ST_RELEASED;
                // 如果需要区分，可在状态转换时记录前一个状态
                // 这里简单返回 RELEASE，或根据需求返回 SHORT
                event = KEY_EVENT_RELEASE;
            }
            break;

        default:
            prv->state = KEY_ST_RELEASED;
            break;
    }

    return event;
}

Key_t* Key_New(GPIO_TypeDef* port, uint16_t pin)
{
    for (uint8_t i = 0; i < MAX_KEY_COUNT; i++) {
        if (Key_Pool_Used[i] == 0) {
            Key_Pool_Used[i] = 1;
            Key_t* new_key = &Key_Private_Pool[i];

            // 清零（静态数组原本就是0，这里显式清零更保险）
            memset(new_key, 0, sizeof(Key_t));

            new_key->base.port = port;
            new_key->base.pin = pin;
            new_key->init = Key_Init;
            new_key->read = Key_Read;

            // ✅ 直接访问内嵌结构体成员
            new_key->private_data.state = KEY_ST_RELEASED;
            new_key->private_data.last_tick = 0;

            // 自动初始化 GPIO
            new_key->init(new_key);

            return new_key;
        }
    }
    return NULL;
}

void Key_Delete(Key_t* key)
{
    if (key == NULL) return;

    int idx = key - Key_Private_Pool;
    if (idx < 0 || idx >= MAX_KEY_COUNT) return;
    if (!Key_Pool_Used[idx]) return;

    Key_Pool_Used[idx] = 0;
    key->private_data.state = KEY_ST_RELEASED;
    key->private_data.last_tick = 0;
}
