#ifndef _OLED_HARDWARE_H_
#define _OLED_HARDWARE_H_

#include "oledmarco.h"
#include <stdint.h>

/**
 * @brief 初始化 SPI1 + 引脚 + SSD1309，并清屏。使用前调用一次。
 */
void OledHW_Init(void);

/**
 * @brief 把一帧 128*64/8 = 1024 字节的帧缓冲刷到屏幕。
 *        缓冲布局为 page-column：buffer[page*128 + x]，每字节是竖排 8 像素。
 */
void OledHW_Refresh(const PIXEL_TYPE* buffer);

/**
 * @brief 清屏（全黑）。
 */
void OledHW_Clear(void);

#endif
