#include "contor_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "can.h"
#include "emm42_motor.h"
#include "app_date.h"
#include "chass.h"
#include "imu.h"
#include "hwt101.h"
#include <stdio.h>

void Sensor_CollectTask(void* parameters);
void Chass_NavigationTask(void* parameters);
void vCanTxTask(void *pvParameters);

void Create_ControrTask(void)
{
    xTaskCreate(Sensor_CollectTask,"Sensor_collect",1024,NULL,tskIDLE_PRIORITY + 11, NULL);
    xTaskCreate(Chass_NavigationTask,"Navigation",1024,NULL,tskIDLE_PRIORITY + 9, NULL);
    xTaskCreate(vCanTxTask, "CanTx", 256, NULL, tskIDLE_PRIORITY + 12, NULL);
}


void Sensor_CollectTask(void* parameters)
{
    Chass_BaseInit();
    float accx =0.f;
    float accy =0.f;
    float accz =0.f;
    while (1)
    {
        // Emm42_Motor_ControlSpeed(&test1,1,100,0);
        // Emm42_Motor_QueryPosition(&test1);
        // g_sensor_data.tick = test1.real_position;
        // g_sensor_data.odem_X=test1.real_position/65536.f;
        Chass_SensorQuery();
        IMU_GetAccValue(&accx,&accy,&accz);
        float yaw = get_yaw_float()/180*PI;
        
        Robot_Pos_Fusion_Update(&g_robot_pos,Chass_LeftPulse(),-Chass_RightPulse(),yaw,accx,accy,accz);
        g_sensor_data.odem_X=g_robot_pos.x;
        g_sensor_data.odem_Y=g_robot_pos.y;
        g_sensor_data.odem_Z=g_robot_pos.yaw;
        printf("left = %ld ,right = %ld \n",Chass_LeftPulse(),-Chass_RightPulse());
        printf("x = %.3f , y=%.3f \n",g_robot_pos.x,g_robot_pos.y);
        vTaskDelay(pdMS_TO_TICKS(20));
        /* code */
    }
    
}

void Chass_NavigationTask(void* parameters)
{
    // 1. 刚上电，稳稳等待 2 秒钟，让你有时间把小车摆正、手放开
    vTaskDelay(pdMS_TO_TICKS(5000));
    
    uint16_t speed = 100; // 你的测试转速
    uint32_t start_tick = HAL_GetTick();
    printf("run \n");
    // 2. 刚性让小车往前冲 1 秒钟
    while (HAL_GetTick() - start_tick < 5000)
    {
        Chass_SetSpeed(speed, 0, 50, 0);
        Chass_SetSpeed(speed, 0, 50, 1);
        
        // 🌟 必须加个微小的延时，防止while死循环把CPU占满(导致Sensor采集任务饿死)
        vTaskDelay(pdMS_TO_TICKS(20)); 
        
    }
    start_tick = HAL_GetTick();
    // 3. 1秒时间到，立刻下发强制刹车指令
    while (1)
    {
        Chass_SetSpeed(0, 0, 50, 0);
        Chass_SetSpeed(0, 0, 50, 1);
        vTaskDelay(pdMS_TO_TICKS(20)); 
    }

    
    // 🌟 为了防止 Emm42 闭环惯性前冲，调用你底盘的刚性关断/刹车函数
    // Chassis_Stop_All_Motors(); 

    // 4. 终极一招：任务自杀/挂起
    // 这样小车绝对不会再动一下，你可以安安静静地拿卷尺量距离、看屏幕上的坐标了
    vTaskSuspend(NULL); 
}

void vCanTxTask(void *pvParameters)
{
    for (;;)
    {
        // 每 1ms 检查一次两个通道
        vTaskDelay(pdMS_TO_TICKS(1));

        // 只要硬件有空位，就持续从队列取数据发送
        CAN_TxProcessQueue(&hcan1);
        CAN_TxProcessQueue(&hcan2);
    }
}

