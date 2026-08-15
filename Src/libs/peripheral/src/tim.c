#include "tim.h"
#include "stm32f4xx_hal_tim.h"
#include <stdint.h>
#include "stm32f407xx.h"

TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim2;

/* 二号车夹爪舵机实测标定（2026-08-16） */
#define GRAB_SERVO_OPEN_ANGLE       60U
#define GRAB_SERVO_CONTACT_ANGLE    95U  /* 刚接触水果，仅作标定记录 */
#define GRAB_SERVO_CLOSE_ANGLE      98U

/* 覆盖 HAL 的弱函数，让 HAL 用 TIM6 而不是 SysTick */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 8399;        // 84MHz / 8400 = 10kHz
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 9;              // 10kHz / 10 = 1kHz (1ms)
    htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&htim6);

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, TickPriority, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    HAL_TIM_Base_Start_IT(&htim6);

    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM3_Init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Pin = GPIO_PIN_1;
    gpio_init.Mode = GPIO_MODE_AF_PP;
    gpio_init.Pull = GPIO_NOPULL;
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio_init.Alternate = GPIO_AF2_TIM3;   // TIM3 的 AF 映射为 2
    HAL_GPIO_Init(GPIOB, &gpio_init);

    
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 839;           // 84MHz / (839+1) = 100kHz
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 1999;             // 100kHz / (1999+1) = 50Hz
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim3);

    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 150;                // 初始值 1.5ms（90°中位）
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

}

/**
 * @brief 微秒级时钟初始化,使用定时器2
 * 
 * @return HAL_StatusTypeDef 
 */
HAL_StatusTypeDef UsTickInit(void)
{
    // 1. 使能 TIM2 时钟
    __HAL_RCC_TIM2_CLK_ENABLE();

    // 2. 配置 TIM2 句柄
    htim2.Instance = TIM2;
    htim2.Init.Prescaler = 83;                 // 84MHz / (83+1) = 1MHz，每计数一次 = 1us
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = 0xFFFFFFFF;            // 32位定时器最大值，避免溢出频繁
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; // 时钟不分频
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    // 3. 调用 HAL 初始化函数
    HAL_StatusTypeDef status = HAL_TIM_Base_Init(&htim2);
    if (status != HAL_OK) {
        return status;
    }

    // 4. 启动定时器（开始计数）
    status = HAL_TIM_Base_Start(&htim2);
    return status;
}

/**
 * @brief 返回微秒级tick
 * 
 * @return uint32_t 
 */
uint32_t UsGetTick(void)
{
    return TIM2->CNT;
}

void set_servo_angle(uint8_t angle) {
    uint16_t ccr = 50 + (uint16_t)((float)angle / 180.0f * 200.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, ccr);
}


/* TIM6 中断服务函数 */
void TIM6_DAC_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim6);
}

/* HAL 的 1ms 回调 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        HAL_IncTick();
    }
}

void GrabOpen(void)
{
    set_servo_angle(GRAB_SERVO_OPEN_ANGLE);
}

void GrabClose(void)
{
    set_servo_angle(GRAB_SERVO_CLOSE_ANGLE);
}
