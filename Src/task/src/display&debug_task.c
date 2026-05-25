#include "display&debug_task.h"
#include "stm32f4xx_hal.h"
#include "stm32f407xx.h"
#include "st7735.h"
#include "FreeRTOS.h"
#include "task.h"
#include "fonts.h"
#include "image.h"

void DisplayDebugTask(void* parameters);

void DisplayDebugTaskCreate(void) {
    xTaskCreate(DisplayDebugTask, "DisplayDebug", 256, NULL, tskIDLE_PRIORITY + 1, NULL);
}

void DisplayDebugTask(void* parameters) {
    ST7735_PortInit();
    ST7735_Init();
    while(1) {
        
        ST7735_FillScreen(0x0000);
        vTaskDelay(pdMS_TO_TICKS(1000)); // 每秒更新一次显示
        // ST7735_WriteString(10, 10, "Hello, World!", Font_7x10, 0x0000,0xFFFF);
        ST7735_DrawImage(0, 0, ST7735_WIDTH, ST7735_HEIGHT, (const uint16_t*)gImage_akuya_128x128_high_in_first);
        vTaskDelay(pdMS_TO_TICKS(1000)); // 每秒更新一次显示
        
        ST7735_DrawImage(0, 0, 100, 100, (const uint16_t*)gImage_PIC);
        vTaskDelay(pdMS_TO_TICKS(1000)); // 每秒更新一次显示
    }
}
