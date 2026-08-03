#include "grabservice.h"
#include <stdio.h>
#include "arm.h"
#include "arm_port.h"
#include "tim.h"
#include <math.h>
#include "myqueuepack.h"

enum GrabACState_e{
    AC_IDLE = 0,
    AC_DETECT = 1, //客户端发送一个大概点,detect到达点后使用视觉观察
    AC_GRAB = 2, //抓取
    AC_RELEASE = 3, //释放
};

static enum GrabACState_e grab_ac_state = AC_IDLE;
QueueHandle_t grab_ac_req;
static float grab_ac_aim[2] = {0};  //x,y
static joint_t *j1 = NULL;
static float l_xy = 0.0f; //机械臂末端投影到xy平面的长度
#define DETECT_HEGHT -0.1f //检测高度,单位米
#define GRAB_HEIGHT -0.1f //抓取高度,单位米
#define RELEASE_HEIGHT 0.1f //释放高度,单位米
#define GRAB_PITCH 0.0f //抓取姿态,单位弧度

void GrabACDetect(void)
{
    static uint8_t detect_state = 0;
    static struct ObjPositionMessage_t position;
    
    switch (detect_state)
    {
    case 0:
        if(fabs(sqrt(grab_ac_aim[0]*grab_ac_aim[0]+grab_ac_aim[1]*grab_ac_aim[1])) > 0.5f)
        {
            printf("Grab AC Aim Too Far!\n");
            detect_state = 0;
            grab_ac_state = AC_IDLE;
            return;
        }else if(fabs(sqrt(grab_ac_aim[0]*grab_ac_aim[0]+grab_ac_aim[1]*grab_ac_aim[1])) < 0.2f)
        {
            grab_ac_aim[0] = 0.2f * grab_ac_aim[0]/sqrt(grab_ac_aim[0]*grab_ac_aim[0]+grab_ac_aim[1]*grab_ac_aim[1]);
            grab_ac_aim[1] = 0.2f * grab_ac_aim[1]/sqrt(grab_ac_aim[0]*grab_ac_aim[0]+grab_ac_aim[1]*grab_ac_aim[1]);
            //限制最小距离为0.2米
        }
        ArmReq(grab_ac_aim[0], grab_ac_aim[1], DETECT_HEGHT, GRAB_PITCH, STRATEGY_NONE_STRATEGY);
        l_xy = sqrt(grab_ac_aim[0]*grab_ac_aim[0]+grab_ac_aim[1]*grab_ac_aim[1]);
        while(IsArmFree())
        {
            vTaskDelay(pdMS_TO_TICKS(500)); //等待机械臂到达目标点
            printf("Waiting for arm to reach detect position...\n");
        }
        detect_state = 1;
        break;
    case 1:
        uint8_t k230_cmd = K230_GET_DXDY; //发送请求到视觉检测队列
        xQueueSend(k230_cmd_tx_queue, &k230_cmd, 0); 
        if(xQueueReceive(k230_message_rx_queue, &position, pdMS_TO_TICKS(1000)) == pdTRUE)
        {
            int gap_x = position.pixel[0];
            int gap_y = position.pixel[1];
            if(abs(gap_x)<50)
            {
                printf("Object detected!\n");
                grab_ac_state = AC_GRAB;
                detect_state = 0;
                return;
            }
            float next_aim = j1->aim - gap_x/50.0f*0.2618f;
            j1->write_angle(next_aim);
            

        }else //超时
        {
            printf("K230 response timeout!\n");
            detect_state = 0; //重置状态
        }
        break;
    default:
        break;
    }

}

void GrabACGrab(void)
{
    //由于在detect阶段，已经和目标对其好了，直接前进抓取即可
    //l_xy延长到0.3m
    float temp_x = l_xy * cosf(j1->read_angle());
    float temp_y = l_xy * sinf(j1->read_angle());

    float grab_x = 0.3f * cosf(j1->read_angle());
    float grab_y = 0.3f * sinf(j1->read_angle());

    ArmReq(temp_x, temp_y, GRAB_HEIGHT, GRAB_PITCH, STRATEGY_NONE_STRATEGY);
    while(IsArmFree())
    {
        vTaskDelay(pdMS_TO_TICKS(500)); //等待机械臂到达目标点
    }
    GrabOpen();
    vTaskDelay(pdMS_TO_TICKS(500));
    ArmReq(grab_x, grab_y, GRAB_HEIGHT, GRAB_PITCH, STRATEGY_NONE_STRATEGY);
    while(IsArmFree())
    {
        vTaskDelay(pdMS_TO_TICKS(500)); //等待机械臂到达目标点
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    GrabClose();
    vTaskDelay(pdMS_TO_TICKS(500));

    grab_ac_state = AC_RELEASE;

}

void GrabACRelease(void)
{
    float temp_x = l_xy * cosf(j1->read_angle());
    float temp_y = l_xy * sinf(j1->read_angle());
    ArmReq(temp_x, temp_y, RELEASE_HEIGHT, GRAB_PITCH, STRATEGY_NONE_STRATEGY);
    while(IsArmFree())
    {
        vTaskDelay(pdMS_TO_TICKS(500)); //等待机械臂到达目标点
    }
    ArmReq(-0.2f, 0.0f, RELEASE_HEIGHT, GRAB_PITCH, STRATEGY_NONE_STRATEGY);
    while(IsArmFree())
    {
        vTaskDelay(pdMS_TO_TICKS(500)); //等待机械臂到达目标点
    }
    GrabOpen();
    vTaskDelay(pdMS_TO_TICKS(500));
    ArmReq(0.2f, 0.0f, 0.1f, GRAB_PITCH, STRATEGY_NONE_STRATEGY);
    while(IsArmFree())
    {
        vTaskDelay(pdMS_TO_TICKS(500)); //等待机械臂到达目标点
    }
    GrabClose();
    vTaskDelay(pdMS_TO_TICKS(500));
    grab_ac_state = AC_IDLE;
    
}

void GrabACTask(void* param)
{
    grab_ac_req = xQueueCreate(1,sizeof(float[2])); //创建一个队列用于接收请求
    if(grab_ac_req == NULL)
    {
        //队列创建失败,处理错误
        while(1){
            printf("Grab AC Queue Create Failed!\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    j1 = GetJoint(0);
    for(;;)
    {
        switch(grab_ac_state)
        {
            case AC_IDLE:
                if(xQueueReceive(grab_ac_req, &grab_ac_aim[0], portMAX_DELAY) == pdTRUE)
                {
                    grab_ac_state = AC_DETECT;
                }
                break;
            case AC_DETECT:
                GrabACDetect();
                break;
            case AC_GRAB:
                // 处理抓取状态
                GrabACGrab();
                break;
            case AC_RELEASE:
                // 处理释放状态
                GrabACRelease();
                break;
        }
    }
    vTaskDelay(pdMS_TO_TICKS(20)); //避免任务过度占用CPU
}

void CreateGrabACTask(UBaseType_t priority,UBaseType_t stack_size)
{
    xTaskCreate(GrabACTask, "GrabAC", stack_size, NULL, priority, NULL);
}
