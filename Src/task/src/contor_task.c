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


void Sensor_CollectTask(void* parameters);
void Chass_NavigationTask(void* parameters);
void vCanTxTask(void *pvParameters);
void vTaskControlSpeed(void*pvparmeters);

void Create_ControrTask(void)
{
    xTaskCreate(Sensor_CollectTask,"Sensor_collect",1024,NULL,tskIDLE_PRIORITY + 13, NULL);
    // xTaskCreate(Chass_NavigationTask,"Navigation",1024,NULL,tskIDLE_PRIORITY + 9, NULL);
    xTaskCreate(vCanTxTask, "CanTx", 256, NULL, tskIDLE_PRIORITY + 12, NULL);
    xTaskCreate(vTaskControlSpeed, "ControlSpeed", 512, NULL, tskIDLE_PRIORITY + 11, NULL);
}


void Sensor_CollectTask(void* parameters)
{
    HWT101_Receive_IT_Start();
    Chass_BaseInit();
    // float accx =0.f;
    // float accy =0.f;
    // float accz =0.f;
    while (1)
    {
        // Emm42_Motor_ControlSpeed(&test1,1,100,0);
        // Emm42_Motor_QueryPosition(&test1);
        // g_sensor_data.tick = test1.real_position;
        // g_sensor_data.odem_X=test1.real_position/65536.f;
        Chass_SensorQuery();
        float yaw = get_yaw_float()/180*PI;
        
        // Robot_Pos_Fusion_Update(&g_robot_pos,Chass_LeftPulse(),-Chass_RightPulse(),yaw,accx,accy,accz);
        g_sensor_data.odem_X=g_robot_pos.x;
        g_sensor_data.odem_Y=g_robot_pos.y;
        g_sensor_data.odem_Z=g_robot_pos.yaw;
        // printf("left = %ld ,right = %ld \n",Chass_LeftSpeed(),-Chass_RightSpeed());
        // printf("x = %.3f , y=%.3f \n",g_robot_pos.x,g_robot_pos.y);
        // printf("yaw = %.3f \n",get_yaw_float());
        Chass_Send(Chass_LeftPulse(),-Chass_RightPulse(),yaw,get_omega_float(),Chass_LeftSpeed(),-Chass_RightSpeed());
        vTaskDelay(pdMS_TO_TICKS(10));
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
        Chass_SetSpeed(speed, 0, 10, 0);
        Chass_SetSpeed(speed, 0, 10, 1);
        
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

/**
 * 接收上位机指令,对轮速做插值,发送角度给机械臂
 */
typedef struct {
    int32_t start_left_rpm;   // 左轮转速 (rpm)
    int32_t start_right_rpm;  // 右轮转速
    uint32_t duration;         // 插值总时长 (秒)
    uint32_t elapsed;          // 已经过时间
    bool active;            // 是否正在插值
} Interpolator;

int8_t sign_to_binary(int32_t x) {
    return x > 0 ? 1 : 0;
}

uint16_t absolute_value(int32_t x) {
    return x >= 0 ? x : -x;
}

void vTaskControlSpeed(void*pvparmeters)
{
    motor_cmd_t cmd;
    cmd.frame_received = false;
    cmd.left_wheel_rpm = 0;
    cmd.right_wheel_rpm = 0;
    Chass_Receive_IT_Start();
    Interpolator interpolator = {0};
    uint32_t start_tick = 0;
    while(1)
    {
        if(get_motor_command(&cmd)) {
            // 收到新指令，启动插值
            interpolator.start_left_rpm = cmd.left_wheel_rpm;
            interpolator.start_right_rpm = cmd.right_wheel_rpm;
            interpolator.duration = 50; // 50ms插值
            interpolator.elapsed = 0;
            interpolator.active = true;
            start_tick = HAL_GetTick(); // 记录开始时间

        }else{//准备插值
            int32_t left_speed = 0;
            int32_t right_speed =0;
            // printf("cmd.left_wheel_rpm = %ld ,cmd.right_wheel_rpm = %ld \n",cmd.left_wheel_rpm,-cmd.right_wheel_rpm);
            if(interpolator.active) {
                uint32_t now = HAL_GetTick();
                interpolator.elapsed = now - start_tick;
                if(interpolator.elapsed >= interpolator.duration) {
                    // 插值完成
                    left_speed = cmd.left_wheel_rpm;
                    right_speed = cmd.right_wheel_rpm;
                    interpolator.active = false;
                } else {
                    // 线性插值计算当前速度
                    float t = (float)interpolator.elapsed / interpolator.duration;
                    left_speed = (int32_t)(interpolator.start_left_rpm + t * (cmd.left_wheel_rpm - interpolator.start_left_rpm));
                    right_speed = (int32_t)(interpolator.start_right_rpm + t * (cmd.right_wheel_rpm - interpolator.start_right_rpm));
                }
            } else {
                // 没有新指令，保持当前速度
                left_speed = cmd.left_wheel_rpm;
                right_speed = cmd.right_wheel_rpm;
                            
            }
            uint8_t left_sign = sign_to_binary(left_speed);
            uint8_t right_sign = sign_to_binary(right_speed);
            Chass_SetSpeed(absolute_value(left_speed), left_sign, 0, 1);
            Chass_SetSpeed(absolute_value(right_speed), -right_sign, 0, 0);  //发送速度

        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
