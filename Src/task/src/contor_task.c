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
#include "upbroad.h"
#include "arm.h"
#include "tim.h"


void Sensor_CollectTask(void* parameters);
void Chass_NavigationTask(void* parameters);
void vCanTxTask(void *pvParameters);
void vTaskControlSpeed(void*pvparmeters);
void vArmSensorCollect(void*pvparmeters);

void Create_ControrTask(void)
{
    xTaskCreate(Sensor_CollectTask,"Sensor_collect",1024,NULL,tskIDLE_PRIORITY + 13, NULL);
    xTaskCreate(Chass_NavigationTask,"Navigation",1024,NULL,tskIDLE_PRIORITY + 9, NULL);
    xTaskCreate(vCanTxTask, "CanTx", 512, NULL, tskIDLE_PRIORITY + 12, NULL);
    xTaskCreate(vArmSensorCollect, "ArmControl", 1024, NULL, tskIDLE_PRIORITY + 11, NULL);
}



void Sensor_CollectTask(void* parameters)
{
    HWT101_Receive_IT_Start();
    Chass_BaseInit();
    Robot_OdometryInit();
    ArmInit();

    /* 上电后稍等，把手腕关节 J4 转回 0°（其编码器零点对应 -90°） */
    vTaskDelay(pdMS_TO_TICKS(1000));
    GetJoint(3)->write_angle(0.0f);

    for (;;)
    {
        Chass_SensorQuery();
        ARMMotorAngleReq();

        /* 等左右驱动轮都收到最新位置回传，避免只到一侧导致里程计解算偏斜 */
        uint32_t wait_start = UsGetTick();
        while (!Chass_PosFresh()) {
            if (UsGetTick() - wait_start > 5000) { // 超时 5ms 兜底
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(1));
        }

        float yaw = -get_yaw_float()/180*PI;
        Robot_OdometryUpdate(&g_robot_pos,Chass_LeftPulse(),-Chass_RightPulse(),yaw);
        vTaskDelay(pdMS_TO_TICKS(10));
        /* code */
    }
}



void Chass_NavigationTask(void* parameters)
{
    ChassNavigationInit();
    
    for (;;)
    {
        Chass_NavigationControl();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    
}

void vCanTxTask(void *pvParameters)
{
    for (;;)
    {
        

        // 只要硬件有空位，就持续从队列取数据发送
        CAN_TxProcessQueue(&hcan1);
        CAN_TxProcessQueue(&hcan2);
        // 每 1ms 检查一次两个通道
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void vArmSensorCollect(void*pvparmeters)
{
    
    for (;;)
    {
        ArmMatrixUpdate();
        ArmHandle();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    
}
