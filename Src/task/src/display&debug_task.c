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
#include "tof.h"
#include <stdio.h>
#include <string.h>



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
    char line[24];
    uint16_t tof;

    /* 每 100ms 刷新一帧：清屏 + 画里程计/TOF 数据 + 整帧送出 */
    for (;;) {
        ssd1309_gram_fill_rect(oled, 0, 0, 127, 63, 0);   /* 清帧缓冲（写黑） */

        snprintf(line, sizeof(line), "X:%+.3f", g_robot_pos.x);
        ssd1309_gram_write_string(oled, 0, 12, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12);

        snprintf(line, sizeof(line), "Y:%+.3f", g_robot_pos.y);
        ssd1309_gram_write_string(oled, 0, 24, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12);

        snprintf(line, sizeof(line), "Yaw:%+.1f", g_robot_pos.yaw * 57.29578f);
        ssd1309_gram_write_string(oled, 0, 36, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12);

        /* TOF 自动测距：0 = 尚无应答，0xFFFF = 超量程/无目标 */
        tof = TofGetAutoDistance();
        if (tof == 0 || tof == TOF_DISTANCE_INVALID) {
            snprintf(line, sizeof(line), "TOF:--");
        } else {
            snprintf(line, sizeof(line), "TOF:%umm", (unsigned)tof);
        }
        ssd1309_gram_write_string(oled, 0, 48, line, (uint16_t)strlen(line), 1, SSD1309_FONT_12);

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
