// #include "st7735.h"
// #include "stm32f4xx_hal.h"
// #include "stm32f407xx.h"
// #include "stm32f4xx_hal_spi.h"
// #include "stm32f4xx_hal_gpio.h"
// #include "FreeRTOS.h"
// #include "task.h"

// SPI_HandleTypeDef hspi1; // 需要在其他地方定义并初始化这个 SPI 句柄

// #define LCD_CS_GPIO_Port GPIOA
// #define LCD_CS_Pin GPIO_PIN_4
// #define LCD_DC_GPIO_Port GPIOD
// #define LCD_DC_Pin GPIO_PIN_3
// #define LCD_RST_GPIO_Port GPIOD
// #define LCD_RST_Pin GPIO_PIN_4

// void ST7735_Port_Error_Handler(void) {
//     while(1) {
//         /* Infinite loop */
//     }
// }

// void ST7735_PortInit(void) {
//     __HAL_RCC_SPI1_CLK_ENABLE();
//     hspi1.Instance = SPI1;
//     hspi1.Init.Mode = SPI_MODE_MASTER;
//     hspi1.Init.Direction = SPI_DIRECTION_2LINES;
//     hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
//     hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
//     hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
//     hspi1.Init.NSS = SPI_NSS_SOFT;
//     if (HAL_SPI_Init(&hspi1) != HAL_OK) {
//         ST7735_Port_Error_Handler();
//     }
//     __HAL_RCC_GPIOA_CLK_ENABLE();
//     GPIO_InitTypeDef GPIO_InitStructSPI = {0};
//     GPIO_InitStructSPI.Pin       = GPIO_PIN_5 | GPIO_PIN_7;
//     GPIO_InitStructSPI.Mode      = GPIO_MODE_AF_PP;
//     GPIO_InitStructSPI.Pull      = GPIO_NOPULL;
//     GPIO_InitStructSPI.Speed     = GPIO_SPEED_FREQ_HIGH;
//     GPIO_InitStructSPI.Alternate = GPIO_AF5_SPI1;
//     HAL_GPIO_Init(GPIOA, &GPIO_InitStructSPI);

    
//     __HAL_RCC_GPIOD_CLK_ENABLE();
//     GPIO_InitTypeDef GPIO_InitStruct = {0};
//     GPIO_InitStruct.Pin = LCD_CS_Pin;
//     GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
//     GPIO_InitStruct.Pull = GPIO_NOPULL;
//     GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
//     HAL_GPIO_Init(LCD_CS_GPIO_Port, &GPIO_InitStruct);

//     GPIO_InitStruct.Pin = LCD_DC_Pin;
//     HAL_GPIO_Init(LCD_DC_GPIO_Port, &GPIO_InitStruct);  

//     GPIO_InitStruct.Pin = LCD_RST_Pin;
//     HAL_GPIO_Init(LCD_RST_GPIO_Port, &GPIO_InitStruct);  
// }

// void ST7735_Delay(uint32_t delay)
// {
//     /* 裸机版本：HAL_Delay(delay); */

//     /* RTOS 版本：只阻塞当前任务，不饿死其他任务 */
//     #if defined(USE_FREERTOS)
//         /* 中断里不能调用 vTaskDelay，但 ST7735 初始化不会在中断里执行 */
//         vTaskDelay(pdMS_TO_TICKS(delay));
//     #else
//         HAL_Delay(delay);
//     #endif
// }


// void ST7735_Select(void)
// {
//     HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_RESET);
// }

// void ST7735_Unselect(void)
// {
//     HAL_GPIO_WritePin(LCD_CS_GPIO_Port, LCD_CS_Pin, GPIO_PIN_SET);
// }

// /* ---------- 复位 ---------- */
// void ST7735_Reset(void)
// {
//     HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_RESET);
//     ST7735_Delay(10);
//     HAL_GPIO_WritePin(LCD_RST_GPIO_Port, LCD_RST_Pin, GPIO_PIN_SET);
//     ST7735_Delay(10);
// }

// /* ---------- 命令/数据传输 ---------- */
// void ST7735_WriteCommand(uint8_t cmd)
// {
//     HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_RESET);
//     if (HAL_SPI_Transmit(&hspi1, &cmd, sizeof(cmd), HAL_MAX_DELAY) != HAL_OK) {
//         ST7735_Port_Error_Handler();
//     }
// }

// void ST7735_WriteData(uint8_t* buff, uint16_t buff_size)
// {
//     HAL_GPIO_WritePin(LCD_DC_GPIO_Port, LCD_DC_Pin, GPIO_PIN_SET);
//     if (HAL_SPI_Transmit(&hspi1, buff, buff_size, HAL_MAX_DELAY) != HAL_OK) {
//         ST7735_Port_Error_Handler();
//     }
// }


