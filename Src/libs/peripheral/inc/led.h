#ifndef LED_H
#define LED_H

#include "stm32f4xx_hal.h"

typedef struct {
    GPIO_TypeDef* port;
    uint16_t pin;
} LED_Base_t;

typedef struct Led
{
    LED_Base_t base;

    void (*init)(struct Led* this);
    void (*on)(struct Led* this);
    void (*off)(struct Led* this);
    void (*toggle)(struct Led* this);

}Led_t;

Led_t* LED_New(GPIO_TypeDef* port, uint16_t pin);
void LED_Delete(Led_t* led);

    
#endif
