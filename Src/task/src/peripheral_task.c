#include "peripheral_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "led.h"
#include "key.h"

void LED_Task(void* parameters);
void Key_Task(void* parameters);

static Led_t* led1;
static Key_t* key1;

//创建队列
QueueHandle_t keyStateQueue;

// 创建外设任务

void Peripheral_Task_Create(void) {
    // 创建 LED 任务
    led1 = LED_New(GPIOA, GPIO_PIN_8);
    xTaskCreate(LED_Task, "LED Task", 128, &led1, tskIDLE_PRIORITY + 1, NULL);
    
    // 创建按键任务
    __HAL_RCC_GPIOC_CLK_ENABLE(); // 确保 GPIOC 时钟已启用
    key1 = Key_New(GPIOC, GPIO_PIN_1); // 假设按键连接在 GPIOC 的第 13 个引脚
    
    xTaskCreate(Key_Task, "Key Task", 128, &key1, tskIDLE_PRIORITY + 1, NULL);

    keyStateQueue = xQueueCreate(16, sizeof(KeyEvent_t)); // 创建一个队列用于传递按键状态，队列长度为16
}


void LED_Task(void* parameters) {
    (void)parameters; // 避免未使用参数的编译警告
    led1->init(led1);

    while (1) {
        KeyEvent_t keyEvent;
        if(xQueueReceive(keyStateQueue, &keyEvent, portMAX_DELAY) == pdPASS) {
            if(keyEvent != KEY_EVENT_NONE) {
                led1->on(led1);
            } else {
                led1->off(led1);
            }
        }
    }
}

void Key_Task(void* parameters) {
    (void)parameters; // 避免未使用参数的编译警告
    key1->init(key1);

    while (1) {
        KeyEvent_t keyEvent = key1->read(key1); // 读取按键状态
        xQueueSend(keyStateQueue, &keyEvent, portMAX_DELAY); // 将按键状态发送到队列
        vTaskDelay(pdMS_TO_TICKS(100)); // 每 100ms 读取一次按键状态
    }
}

