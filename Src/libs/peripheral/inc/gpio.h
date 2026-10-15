#ifndef GPIO_H
#define GPIO_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>

/* 启动按键：PC1，按下接地（上拉，低电平有效） */
void Button_Init(void);          /* 配置 PC1 为上拉输入，初始化去抖状态 */
bool Button_IsPressed(void);     /* 去抖后的稳定电平：true=按下 */
bool Button_GetPressEvent(void); /* 按下沿检测：每次按下稳定后返回一次 true */

#endif
