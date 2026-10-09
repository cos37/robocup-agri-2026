#ifndef _OLED_HARDWARE_H_
#define _OLED_HARDWARE_H_

#include <stdint.h>
#include "driver_ssd1309.h"

/**
 * @brief 初始化 SPI1 + 引脚 + SSD1309，并清屏。使用前调用一次（调度器启动前）。
 */
void OledHW_Init(void);

/**
 * @brief 把 handle->gram 里的整帧刷到屏幕。
 */
void OledHW_Refresh(void);

/**
 * @brief 清屏（全黑）。
 */
void OledHW_Clear(void);

/**
 * @brief 获取 SSD1309 驱动句柄，供上层直接调用 driver_ssd1309 的绘图接口。
 */
ssd1309_handle_t *OledHW_GetHandle(void);

#endif
