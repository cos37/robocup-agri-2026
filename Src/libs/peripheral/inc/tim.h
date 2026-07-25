#ifndef _PERIPHERAL_TIM_H_
#define _PERIPHERAL_TIM_H_

#include "stm32f4xx_hal.h"
HAL_StatusTypeDef HAL_TIM3_Init(void);
void set_servo_angle(uint8_t angle);

#endif
