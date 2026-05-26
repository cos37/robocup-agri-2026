#include "tim.h"
#include "stm32f4xx_hal_tim.h"
#include <stdint.h>
#include "stm32f407xx.h"
#include "lvgl.h"

TIM_HandleTypeDef htim6;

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
        lv_tick_inc(1); // 通知 LVGL 增加 1ms
    }
}
