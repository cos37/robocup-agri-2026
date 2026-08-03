#ifndef _PERIPHERAL_TIM_H_
#define _PERIPHERAL_TIM_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

HAL_StatusTypeDef HAL_TIM3_Init(void);
void set_servo_angle(uint8_t angle);
HAL_StatusTypeDef UsTickInit(void);
uint32_t UsGetTick(void);
void GrabOpen(void);
void GrabClose(void);
#endif
