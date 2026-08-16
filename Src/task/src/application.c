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
#include "nav_smipefy_c.h"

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

/* 导航/抓取的等待超时（防卡死护栏）：超时则中止本次运行，回 IDLE */
#define NAV_TIMEOUT_MS   20000
#define GRAB_TIMEOUT_MS  30000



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
    pA[0] = POSITION(0.98f, -0.5f, 0.0f);
    pA[1] = POSITION(1.48f, -0.5f, 0.0f);
    pA[2] = POSITION(1.98f, -0.5f, 0.0f);
    pA[3] = POSITION(2.48f, -0.5f, 0.0f);
    pA[4] = POSITION(0.35f, -0.5f, -PI/2);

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
    pC[11] = POSITION(0.35f, -3.1f, -PI);

    NavSimpefyInit();   // 初始化 C 区导航链表（环形链表 + 当前节点）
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



    Voice_Play(VOICE_CLIP_TEAMINFOR);
    /* 起始区（车头朝 +x、车尾贴死 x=0 墙）：用整体定位，不走按轴距离护栏。
     * 因为上电里程计在 (0,0) 墙角，y=0 正好落 cy=53 越界，按轴校准会把
     * 左传感器解出的 y=-0.52 误判成"跳变过大"而拒，导致 y 停在 0。 */
    ChassCalibrateStartArea();
    vTaskDelay(pdMS_TO_TICKS(100));

    /* 复位可能残留的完成信号（上次运行超时中止后遗留） */
    NavigationResetNotify();
    GrabResetNotify();

    for (int i = 0; i < 4; i++) {
        Navigation_Req(pA[i].x, pA[i].y, pA[i].yaw);
        if (!NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
            printf("[APP] A nav timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            return;
        }

        struct GrabReq_t req = {0.0f, 0.32f, 0, 0};   // 直接抓（A区，fruit_type 不用）
        xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
        if (!GrabNotifyWait(GRAB_TIMEOUT_MS)) {   // 阻塞等待抓取完成通知
            printf("[APP] A grab timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            return;
        }

        req.y = -0.3f;
        xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
        if (!GrabNotifyWait(GRAB_TIMEOUT_MS)) {   // 阻塞等待抓取完成通知
            printf("[APP] A grab timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            return;
        }
    }
    AppS = APPSTATE_B;
}

void AppB(void)
{
    Navigation_Req(pA[4].x, pA[4].y, pA[4].yaw);
    if (!NavigationWaitDone(NAV_TIMEOUT_MS)) {
        printf("[APP] B nav timeout, abort\r\n");
        AppS = APPSTATE_IDLE;
        return;
    }
    AppS = APPSTATE_C;
}

void AppC(void)
{
    static uint8_t appCState = 0;
    static uint8_t nav_group[8] = {0};
    static uint8_t nav_group_len = 0;
    static uint8_t fruit_types[8] = {0};  // 与 nav_group 一一对应的水果种类
    static struct QRPositionMessage_t qr_msg;
    static TickType_t qr_start_tick = 0;
    static int8_t base_dir = 1;
    static uint32_t last_move_ms = 0;
    static float base_ref_angle = 0.0f;

    switch (appCState)
    {
        
    case 0:
        // 跑到二维码观测点
        NavigationResetNotify();
        GrabResetNotify();
        Navigation_Req(pC[11].x, pC[11].y, -PI / 2);
        if (!NavigationWaitDone(NAV_TIMEOUT_MS)) {
            printf("[APP] C nav timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }
        NavSetCurrent(NavGetQRPoint());   // 到达 QR 点，记为当前节点
        appCState = 1;
        break;

    case 1:
        // 机械臂让开相机视野（只做一次）
        ArmReq(0.25f, 0.0f, 0.25f, 0.0f, STRATEGY_NONE_STRATEGY);
        while (!IsArmFree()) {
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        // 记录底座关节参考角与起始时间
        base_ref_angle = GetJoint(0)->read_angle();
        qr_start_tick = xTaskGetTickCount();
        base_dir = 1;
        last_move_ms = 0;
        appCState = 2;
        break;

    case 2:
    {
        // 发 K230_GET_QR 命令
        uint8_t cmd = K230_GET_QR;
        xQueueSend(k230_cmd_tx_queue, &cmd, pdMS_TO_TICKS(20));

        uint32_t elapsed_ms = (uint32_t)((xTaskGetTickCount() - qr_start_tick) * portTICK_PERIOD_MS);

        // 收二维码：20ms 超时，count>0 才算成功
        if (xQueueReceive(qr_position_queue, &qr_msg, pdMS_TO_TICKS(20)) == pdTRUE && qr_msg.count > 0) {
            appCState = 3;
            break;
        }

        // 累计 10s 仍扫不到，放弃这次行为
        if (elapsed_ms >= 10000) {
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }

        // 超时累计到 1s 后，每 1s 顺/逆时针转一下底座关节重新找角度
        if (elapsed_ms >= 1000 && (elapsed_ms - last_move_ms) >= 1000) {
            last_move_ms = elapsed_ms;
            base_dir = (base_dir > 0) ? -1 : 1;

            joint_t* base = GetJoint(0);
            float new_j1 = base_ref_angle + 0.15f * base_dir;
            if (new_j1 < base->joint_min) new_j1 = base->joint_min;
            if (new_j1 > base->joint_max) new_j1 = base->joint_max;
            base->write_angle(new_j1);
        }
        // 留在本状态，下一拍重发
        break;
    }

    case 3:
        // 把二维码位置 + 种类数据存进 nav_group / fruit_types
        nav_group_len = (qr_msg.count < 8) ? qr_msg.count : 8;
        for (uint8_t i = 0; i < nav_group_len; i++) {
            nav_group[i] = qr_msg.positions[i];
            fruit_types[i] = qr_msg.types[i];
        }
        printf("[APP] C QR: %d fruits:", nav_group_len);
        for (uint8_t i = 0; i < nav_group_len; i++) {
            printf(" %d(t=%d)", nav_group[i], fruit_types[i]);
        }
        printf("\r\n");
        appCState = 4;
        break;

    case 4:
    {
        // 逐个水果：选最近导航点 → 规划路径 → 导航 → 抓取
        bool aborted = false;
        for (uint8_t k = 0; k < nav_group_len && !aborted; k++) {
            uint8_t fruit_id = nav_group[k];

            // 取该水果可达、且沿链表步数最近的路点
            struct NavListItem* w = FuritSelectNearest(fruit_id);
            if (w == NULL) continue;

            // 规划从当前节点到目标路点的最短路径，逐点导航
            NavPlanPath(NavGetHead(), NavGetCurrent(), w);
            NavWaypoint_t wp;
            while (NavPathQueuePop(&wp)) {
                Navigation_Req(wp.x, wp.y, wp.yaw);
                if (!NavigationWaitDone(NAV_TIMEOUT_MS)) {
                    printf("[APP] C path nav timeout, abort\r\n");
                    aborted = true;
                    break;
                }
            }
            if (aborted) break;
            NavSetCurrent(w);   // 到达后更新当前节点

            // 抓取（C区：先查 decision_queue 决策，能抓才抓）
            // 左右方向：
            //   1~4 在 LeftGruop 左侧  → 往左抓 (+)
            //   9~12 在 rightGruop 右边 → 往右抓 (-)
            //   5~8 在中间：LeftGruop 往右抓 (-)，rightGruop 往左抓 (+)
            float grab_y;
            if (fruit_id <= 4) {
                grab_y = 0.32f;                     // 往左
            } else if (fruit_id >= 9) {
                grab_y = -0.32f;                    // 往右
            } else {
                // 中间：w 在 rightGruop(y=-2.61)→往左(+)，在 LeftGruop(y=-1.90)→往右(-)
                grab_y = (w->y < -2.0f) ? 0.32f : -0.32f;
            }
            struct GrabReq_t req = {0.0f, grab_y, 1, fruit_types[k]};
            xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
            if (!GrabNotifyWait(GRAB_TIMEOUT_MS)) {
                printf("[APP] C grab timeout, abort\r\n");
                aborted = true;
                break;
            }
        }
        NavPathQueueClear();   // 清空可能残留的路点
        AppS = APPSTATE_IDLE;
        appCState = 0;
    }
    break;

    default:
        break;
    }
}
