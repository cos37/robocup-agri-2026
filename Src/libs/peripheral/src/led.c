#include "led.h"
#include "stm32f4xx_hal.h"
#include "stm32f407xx.h"
#include "stm32f4xx_hal_gpio.h"
#include <string.h>
#define MAX_LED_COUNT 5

static Led_t Led_Private_Pool[MAX_LED_COUNT];     // LED 对象池
static uint8_t Led_Pool_Used[MAX_LED_COUNT] = {0}; // 0 表示未使用，1 表示已使用

void LED_ERROR_HANDLER(void) {
    while(1) {
        /* Infinite loop */
    }
}

void LED_Init(Led_t* led) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // 使能 GPIO 时钟
    if (led->base.port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (led->base.port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (led->base.port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    }

    // 配置 GPIO 引脚为输出模式
    GPIO_InitStruct.Pin = led->base.pin;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(led->base.port, &GPIO_InitStruct);
}

void LED_On(Led_t* led) {
    HAL_GPIO_WritePin(led->base.port, led->base.pin, GPIO_PIN_SET);
}

void LED_Off(Led_t* led) {
    HAL_GPIO_WritePin(led->base.port, led->base.pin, GPIO_PIN_RESET);
}

void LED_Toggle(Led_t* led) {
    HAL_GPIO_TogglePin(led->base.port, led->base.pin);
}

Led_t* LED_New(GPIO_TypeDef* port, uint16_t pin) {

    for(uint8_t i = 0; i < MAX_LED_COUNT; i++) {
        if (Led_Pool_Used[i] == 0) {
            Led_Pool_Used[i] = 1; // 标记为已使用
            Led_t* new_led = &Led_Private_Pool[i]; // 从对象池中获取一个 LED 对象
            new_led->base.port = port;
            new_led->base.pin = pin;
            new_led->init = LED_Init;
            new_led->on = LED_On;
            new_led->off = LED_Off;
            new_led->toggle = LED_Toggle;
            return new_led;
        }
    }
    
    LED_ERROR_HANDLER(); // 没有可用的 LED 对象，进入错误处理
    return NULL;
}

void LED_Delete(Led_t* led) {
    if (led == NULL) {
        return;
    }
    
    // 1. 验证指针确实落在池的地址范围内
    int idx = led - Led_Private_Pool;
    if (idx < 0 || idx >= MAX_LED_COUNT) {
        return;  // 野指针，忽略或报错
    }
    
    // 2. 验证这个槽位确实被占用（防止重复释放）
    if (!Led_Pool_Used[idx]) {
        return;
    }
    
    // 3. 标记释放
    Led_Pool_Used[idx] = 0;
    
    // 4. 可选：清零数据（防止悬停指针读到旧值）
    memset(led, 0, sizeof(Led_t));
}

