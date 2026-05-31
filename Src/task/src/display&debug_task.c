#include "display&debug_task.h"
#include "stm32f4xx_hal.h"
#include "stm32f407xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "lvgl.h"
#include "lv_port_disp.h"  
#include "gui.h"
#include "app_date.h"
#include "hwt101.h"
#include "imu.h"



SensorData_t g_sensor_data = {0} ;

void DisplayDebugTask(void* parameters);
void Date_Collector(void* parm);


void DisplayDebugTaskCreate(void) {

    xTaskCreate(DisplayDebugTask, "DisplayDebug", 2048, NULL, tskIDLE_PRIORITY + 1 , NULL);
    xTaskCreate(Date_Collector, "Date", 256, NULL, tskIDLE_PRIORITY + 1, NULL);
}

void Date_Collector(void* parm)
{

    HWT101_Receive_IT_Start();
    IMU_Recev_Start();
    g_sensor_data.yaw = 0.0f;
    g_sensor_data.accX = 0.0f;
    g_sensor_data.accY = 0.0f;
    g_sensor_data.odem_X = 1.0f;
    g_sensor_data.odem_Y = 1.0f;
    g_sensor_data.odem_Z = 1.0f;
    g_sensor_data.tick = 0;
    float accz = 0;
    while (1)
    {
        
        
        IMU_GetAccValue(&g_sensor_data.accX,&g_sensor_data.accY,&accz);
        g_sensor_data.yaw = get_yaw_float();

        vTaskDelay(pdMS_TO_TICKS(100));   
    }
    
}

void DisplayDebugTask(void* parameters) {
    lv_init();
    lv_port_disp_init();
    GUI_KeyInit();
    GUI_Create();
    

    // ===========================================
    
    /* 主循环 */
    for(;;) {
        lv_timer_handler();  
        vTaskDelay(pdMS_TO_TICKS(100));   
    }
}


