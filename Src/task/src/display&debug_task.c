/**
 * @file   display&debug_task.c
 * @brief  OLED 128x64 调试信息显示 + 传感器数据采集
 */

#include "display&debug_task.h"
#include "stm32f4xx_hal.h"
#include "stm32f407xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "chass.h"
#include "app_date.h"
#include <stdio.h>



SensorData_t g_sensor_data = {0};

/* ================================================================
 * 传感器数据采集任务
 * ================================================================ */

void Date_Collector(void *parm)
{
    (void)parm;

    for (;;) {

        vTaskDelay(pdMS_TO_TICKS(10)); // 每 10ms 采集一次数据
    }
}

/* ================================================================
 * OLED 显示任务 — 调试信息主界面
 * ================================================================ */

void DisplayDebugTask(void *parameters)
{
    // (void)parameters;

    // OLED_u8g2_Init();

    // char buf[32];

    // for (;;) {

    // }
}

/* ================================================================
 * 对外接口
 * ================================================================ */

void DisplayDebugTaskCreate(void)
{
    // xTaskCreate(DisplayDebugTask, "DisplayDebug", 1024, NULL,
    //             tskIDLE_PRIORITY + 9, NULL);
    // xTaskCreate(Date_Collector, "Date", 256, NULL,
    //             tskIDLE_PRIORITY + 1, NULL);
}
