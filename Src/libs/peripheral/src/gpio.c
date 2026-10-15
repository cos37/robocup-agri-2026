#include "gpio.h"
#include "stm32f4xx_hal.h"

/* 启动按键：PC1，按下接地（上拉，低电平有效）。
 * 去抖 20ms，并在按下沿（松开->按下）产生一次事件，供上层在 IDLE 状态轮询启动 app。 */

#define BUTTON_PORT     GPIOC
#define BUTTON_PIN      GPIO_PIN_1
#define BUTTON_DEBOUNCE 20U    /* ms */

static uint32_t s_last_change = 0;   /* 电平最近一次变化的时刻 */
static uint8_t  s_stable      = 0;   /* 去抖后的稳定电平（1=按下） */
static uint8_t  s_last_stable = 0;   /* 上一次稳定电平（用于边沿） */
static uint8_t  s_inited      = 0;

void Button_Init(void)
{
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef init = {0};
    init.Pin   = BUTTON_PIN;
    init.Mode  = GPIO_MODE_INPUT;
    init.Pull  = GPIO_PULLUP;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUTTON_PORT, &init);

    s_stable      = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET);
    s_last_stable = s_stable;
    s_last_change = HAL_GetTick();
    s_inited      = 1;
}

bool Button_IsPressed(void)
{
    return s_inited && (s_stable != 0);
}

/* 按下沿检测：去抖稳定后，每次从"松开->按下"返回一次 true，其余返回 false。 */
bool Button_GetPressEvent(void)
{
    if (!s_inited) {
        return false;
    }

    uint8_t  raw = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) == GPIO_PIN_RESET);
    uint32_t now = HAL_GetTick();

    if (raw != s_stable) {
        s_stable      = raw;   /* 电平变化，重新计时去抖 */
        s_last_change = now;
    }

    bool press = false;
    if ((now - s_last_change) >= BUTTON_DEBOUNCE) {
        if (s_stable && !s_last_stable) {
            press = true;      /* 检测到按下沿 */
        }
        s_last_stable = s_stable;
    }
    return press;
}
