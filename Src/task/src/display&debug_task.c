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
#include "oledhardware.h"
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
    (void)parameters;

    ssd1309_handle_t *oled = OledHW_GetHandle();

    /* 全亮：整屏所有像素点亮（128x64） */
    for (;;) {
        ssd1309_gram_fill_rect(oled, 0, 0, 127, 63, 1);
        OledHW_Refresh();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ================================================================
 * 对外接口
 * ================================================================ */

void DisplayDebugTaskCreate(void)
{
    xTaskCreate(DisplayDebugTask, "DisplayDebug", 512, NULL,
                tskIDLE_PRIORITY + 9, NULL);
}
