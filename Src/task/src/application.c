#include "application.h"
#include "FreeRTOS.h"
#include "task.h"
#include "chass.h"
#include "tim.h"
#include "arm.h"
#include <stdio.h>
#include "grabservice.h"
#include "voice.h"
#include "k230.h"
// 类型定义放在最前面
enum AppState {
    APPSTATE_IDLE = 0,
    APPSTATE_A = 1,
    APPSTATE_B = 2,
    APPSTATE_C = 3,
};

struct Position {
    float x;
    float y;
    float yaw;
};



#define FRUIT_OFFENCE 0.38f



void GrabALeftRight(struct Position p,int l_r)
{
    // struct Position aim = POSITION(p.x,p.y+FRUIT_OFFENCE*l_r,p.yaw);

    float aim_x = p.x - g_robot_pos.x;
    float aim_y = p.y + FRUIT_OFFENCE*l_r - g_robot_pos.y;
    float aim_z = -0.16f;

    printf("x = %.3f , y = %.3f , z = %.3f",aim_x,aim_y,aim_z);
    ArmReq(aim_x,aim_y,0.0f,0,2);
    GrabOpen();
    while (!IsArmFree()){
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    ArmReq(aim_x,aim_y,aim_z,0.0f,2);
    printf("aimz = %.3f",aim_z);
    while (!IsArmFree()){
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    GrabClose();
    vTaskDelay(pdMS_TO_TICKS(500));
    ArmReq(aim_x,aim_y,0.0f,0.0f,2);
    while (!IsArmFree()){
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    GrabOpen();
    ArmReq(0.25f,0.0f,0.0f,0.0f,2);
    while (!IsArmFree()){
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}


// 宏定义
#define POSITION(x, y, yaw) ((struct Position){x, y, yaw})

// 全局变量
enum AppState AppS = APPSTATE_IDLE;
struct Position pA[5];
// struct Position pA2B;
struct Position pC[12];

// 函数声明（若需要）
void AppHandler(void* parameters);
void AppIDLEFunc(void);
void AppA(void);
void AppB(void);
void AppC(void);

// 创建任务
void CreateApplicationTask(void)
{
    // 创建 AppHandler 任务，堆栈大小根据实际调整
    xTaskCreate(AppHandler, "AppHandler", 256, NULL, tskIDLE_PRIORITY + 8, NULL);
}

void AppStart(void)
{
    AppS = APPSTATE_A;
}
// 应用初始化
void AppInit(void)
{
    pA[0] = POSITION(0.75f, 0.0f, 0.0f);
    pA[1] = POSITION(1.25f, 0.0f, 0.0f);
    pA[2] = POSITION(1.75f, 0.0f, 0.0f);
    pA[3] = POSITION(2.25f, 0.0f, 0.0f);
    pA[4] = POSITION(0.0f, 0.0f, -1.57);

    pC[0] = POSITION(0.0f, -1.90f, 0.0f);
    pC[1] = POSITION(0.45f, -1.90f,  0.0f);
    pC[2] = POSITION(0.95f, -1.90f,  0.0f);
    pC[3] = POSITION(1.45f, -1.90f, 0.0f);
    pC[4] = POSITION(1.95f, -1.90f,  0.0f);
    pC[5] = POSITION(2.45f, -1.90f,  0.0f);
    pC[6] = POSITION(2.45f, -2.61f,  -3.14f);
    pC[7] = POSITION(1.95f, -2.61f,  -3.14f);
    pC[8] = POSITION(1.45f, -2.61f,  -3.14f);
    pC[9] = POSITION(0.95f, -2.61f,  -3.14f);
    pC[10] = POSITION(0.45f, -2.61f, -3.14f);
    pC[11] = POSITION(0.00f, -2.61f, -3.14f);
}

// 主任务循环
void AppHandler(void* parameters)
{
    AppInit();
    for (;;) {
        switch (AppS) {
            case APPSTATE_IDLE:
                AppIDLEFunc();
                break;
            case APPSTATE_A:
                AppA();
                break;
            case APPSTATE_B:
                AppB();
                break;
            case APPSTATE_C:
                AppC();
            default:
                break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));   // 修正延时
    }
}

void AppIDLEFunc(void)
{
    // 空闲状态处理
}

void AppA(void)
{

    // while (!IsArmFree()) {
    //     vTaskDelay(pdMS_TO_TICKS(5000));
    // }
    Voice_Play(VOICE_CLIP_TEAMINFOR);
    for (int i = 0; i < 4; i++) {
        Navigation_Req(pA[i].x, pA[i].y, pA[i].yaw);
        NavigationWaitDone(portMAX_DELAY);  // 阻塞等导航完成

        float aim[2] = {0.0f, 0.32f};
        xQueueSend(grab_ac_req, &aim, pdMS_TO_TICKS(1));
        GrabNotifyWait(portMAX_DELAY);   // 阻塞等待抓取完成通知

        aim[1] = -0.3f;
        xQueueSend(grab_ac_req, &aim, pdMS_TO_TICKS(1));
        GrabNotifyWait(portMAX_DELAY);   // 阻塞等待抓取完成通知
    }
    AppS = APPSTATE_B;
}

void AppB(void)
{
    Navigation_Req(pA[4].x, pA[4].y, pA[4].yaw);
    NavigationWaitDone(portMAX_DELAY);
    Navigation_Req(pC[0].x, pC[0].y, pC[0].yaw);
    NavigationWaitDone(portMAX_DELAY);
    AppS = APPSTATE_C;
}

void AppC(void)
{
    static uint8_t appCState = 0;
    static uint8_t nav_group[8] = {0};
    switch (appCState)
    {
    case 0:
        //跑到二维码观测点
        Navigation_Req(pC[11].x, pC[11].y, -PI/2);
        NavigationWaitDone(portMAX_DELAY);
        appCState = 1;
        break;
    case 1:
        //拍二维码，把机械臂移动到对应位置
        ArmReq(0.25f,0.0f,0.25f,0.0f,STRATEGY_NONE_STRATEGY);
        while(!IsArmFree())
        {
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        uint8_t cmd = K230_GET_QR;
        xQueueSend(k230_cmd_tx_queue,cmd,0);

        if(xQueueReceive())
        break;
    
    case 2:

        break;
    default:
        break;
    }
    for (int i = 1; i < 12; i++) {
        Navigation_Req(pC[i].x, pC[i].y, pC[i].yaw);
        NavigationWaitDone(portMAX_DELAY);
        // GrabALeftRight(pC[i],1);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // GrabALeftRight(pC[i],-1);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        float aim[2] = {0.0f, 0.3f};
        // xQueueSend(grab_c_req_queue, &aim, pdMS_TO_TICKS(1));
        // GrabCNotifyWait(portMAX_DELAY);   // C区: K230决策→抓取→完成

        aim[1] = -0.28f;
        xQueueSend(grab_c_req_queue, &aim, pdMS_TO_TICKS(1));
        GrabCNotifyWait(portMAX_DELAY);
        if(i != 5 && i!=6)
        {
            float aim[2] = {0.0f, 0.3f};
            xQueueSend(grab_ac_req, &aim, pdMS_TO_TICKS(1));
            GrabNotifyWait(portMAX_DELAY);   // 阻塞等待抓取完成通知

            aim[1] = -0.28f;
            xQueueSend(grab_ac_req, &aim, pdMS_TO_TICKS(1));
            GrabNotifyWait(portMAX_DELAY);   // 阻塞等待抓取完成通知
        }
    }
    AppS = APPSTATE_IDLE;
}
