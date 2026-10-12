#include "stm32f407xx.h"
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "peripheral_task.h"
#include "display&debug_task.h"
#include "oledhardware.h"
#include "usart.h"
#include "imu.h"
#include "can.h"
#include "tim.h"
#include "contor_task.h"
#include "myshell.h"
#include "application.h"
#include "k230.h"
#include "voice.h"
#include "grabservice.h"
#include "tof.h"
#include "chass_map.h"
#include "nav_smipefy_c.h"

void Error_Handler(void)
{
  while(1)
  {
    /* Infinite loop */
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_8); // 错误时闪烁 LED
    vTaskDelay(pdMS_TO_TICKS(200)); // 每 200ms 切换一次状态
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

}

int main(void) {
    HAL_Init();                 // 初始化 HAL
    SystemClock_Config();       // 配系统时钟（72MHz/168MHz）

    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_8;       
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_UART4_Init();
    MX_UART5_Init();             // PC12 -> JQ8x00 RX, 9600 bps
    MX_USART6_UART_Init();
    MX_CAN1_Init();
    MX_CAN2_Init();
    HAL_TIM3_Init();
    Sys_CAN_Filter_Config();
    UsTickInit();
    IMU_Init();
    
    Voice_StartTask(5, 256);     // asynchronous JQ8x00 playback service
    // Peripheral_Task_Create();     // 创建外设任务
    OledHW_Init();               // 初始化 SSD1309 OLED（调度器启动前，HAL_Delay 可用）
    DisplayDebugTaskCreate();     // 创建显示调试任务
    xTaskCreate(vShellTask, "Shell", 512, NULL, 5, NULL);
    Create_ControrTask();
    CreateApplicationTask();
    CreateGrabACTask(8, 512);
    CreateGrabBTask(8, 512);
    NavCorrectCreateTask(8, 512);   // 坐标修正任务（shell `correct` / 应用流程触发）
    K230CreateLSTask(5, 1024);
    K230CreateSendTask(5, 512); //提高优先级，以免拿不到CPU
    Voice_CreateAnnounceTask(6,256);
    Voice_EnablePolling();
    TofCreateTask(5, 256);      // TOF200F 激光测距服务 (USART2)
    MapInit();
    vTaskStartScheduler();      // 启动 FreeRTOS 调度器
  
    // 如果调度器启动成功，代码不会执行到这里
    Error_Handler();
    while (1) { 
    }
}
