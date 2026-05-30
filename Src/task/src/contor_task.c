#include "contor_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "can.h"
#include "emm42_motor.h"
#include "app_date.h"

void Test_MotorTask(void* parameters);

void Create_ControrTask(void)
{
    xTaskCreate(Test_MotorTask,"test_motor_task",512,NULL,tskIDLE_PRIORITY + 1, NULL);
}


void Test_MotorTask(void* parameters)
{

    Emm42_Motor_t test1;
    Emm42_Motor_Init(&test1,&hcan1,1);
    Emm42_Motor_SetEnable(&test1,1);

    
    while (1)
    {
        Emm42_Motor_ControlSpeed(&test1,1,100,0);
        Emm42_Motor_QueryPosition(&test1);
        g_sensor_data.tick = test1.real_position;
        g_sensor_data.odem_X=test1.real_position/65536.f;
        vTaskDelay(pdMS_TO_TICKS(30));
        /* code */
    }
    
}
