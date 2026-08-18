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

/*
 * A 区返回点由“名义地图坐标 + 实物自转误差补偿”组成。
 * 补偿只用于本段导航；到达后从里程计坐标中扣除，后续仍以名义起点为基准。
 */
#define A_RETURN_NOMINAL_X_M       0.00f
#define A_RETURN_NOMINAL_Y_M       0.00f
#define A_RETURN_COMPENSATION_X_M  0.10f
#define A_RETURN_COMPENSATION_Y_M  0.00f

/*
 * 去二维码点的途中保留 10 cm 实物偏移以避开障碍；安全到达二维码点后，
 * 将逻辑 X 坐标向前校正 8 cm，使后续 C 区抓取路线只保留约 2 cm 偏移。
 * 这里只校正里程计坐标，不驱动车辆产生额外移动。
 */
#define C_QR_OFFSET_RELEASE_X_M     0.08f
#define C_QR_OFFSET_RELEASE_Y_M     0.00f

/* 二号车收集更换区：C 区右下转角 (2.40, -2.66)。到点后按场地
 * 方向逆时针转 90°；若实车方向相反，只需改成 -PI / 2.0f。 */
#define C_COLLECTION_YAW             (PI / 2.0f)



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
    GrabResetCount();

    /* 进场时先发送队伍信息语音（/00017），再启动比赛状态机。
     * 语音播放由独立任务异步完成；这里短暂让出 CPU，确保播放命令
     * 在高优先级比赛任务开始运行前已经通过 UART5 发给语音模块。 */
    if (Voice_Play(VOICE_CLIP_TEAMINFOR)) {
        printf("[APP] team voice queued\r\n");
        vTaskDelay(pdMS_TO_TICKS(200));
    } else {
        printf("[APP] team voice queue failed\r\n");
    }

    AppS = APPSTATE_A;
}
// 应用初始化
void AppInit(void)
{
    pA[0] = POSITION(0.75f, 0.0f, 0.0f);
    pA[1] = POSITION(1.25f, 0.0f, 0.0f);
    pA[2] = POSITION(1.75f, 0.0f, 0.0f);
    pA[3] = POSITION(2.25f, 0.0f, 0.0f);
    /* 导航命令包含 +10 cm 补偿，但它不是后续地图中的永久坐标偏移。 */
    pA[4] = POSITION(A_RETURN_NOMINAL_X_M + A_RETURN_COMPENSATION_X_M,
                     A_RETURN_NOMINAL_Y_M + A_RETURN_COMPENSATION_Y_M,
                     -1.57f);

    pC[0] = POSITION(0.0f, -1.95f, 0.0f);
    pC[1] = POSITION(0.45f, -1.95f,  0.0f);
    pC[2] = POSITION(0.95f, -1.95f,  0.0f);
    pC[3] = POSITION(1.45f, -1.95f, 0.0f);
    pC[4] = POSITION(1.95f, -1.95f,  0.0f);
    pC[5] = POSITION(2.40f, -1.95f,  0.0f);
    pC[6] = POSITION(2.40f, -2.66f,  -3.14f);
    pC[7] = POSITION(1.95f, -2.66f,  -3.14f);
    pC[8] = POSITION(1.45f, -2.66f,  -3.14f);
    pC[9] = POSITION(0.95f, -2.66f,  -3.14f);
    pC[10] = POSITION(0.45f, -2.66f, -3.14f);
    pC[11] = POSITION(0.00f, -2.66f, -3.14f);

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

    // while (!IsArmFree()) {
    //     vTaskDelay(pdMS_TO_TICKS(5000));
    // }
    for (int i = 0; i < 4; i++) {
        Navigation_Req(pA[i].x, pA[i].y, pA[i].yaw);
        NavigationWaitDone(portMAX_DELAY);  // 阻塞等导航完成

        struct GrabReq_t req = {0.0f, 0.32f, 0, 0};   // 直接抓（A区）
        xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
        GrabNotifyWait(portMAX_DELAY);   // 阻塞等待抓取完成通知

        req.y = -0.3f;
        xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
        GrabNotifyWait(portMAX_DELAY);   // 阻塞等待抓取完成通知
    }
    AppS = APPSTATE_B;
}

void AppB(void)
{
    Navigation_Req(pA[4].x, pA[4].y, pA[4].yaw);
    NavigationWaitDone(portMAX_DELAY);

    /*
     * 实物此时已回到名义起点；扣除动作补偿，使去二维码点的下一段
     * 从逻辑 (0,0) 出发，不会把 10 cm 当成永久地图位移。
     */
    Robot_ApplyPositionCorrection(-A_RETURN_COMPENSATION_X_M,
                                  -A_RETURN_COMPENSATION_Y_M);
    printf("[APP] A return compensation removed; pose x=%.3f y=%.3f yaw=%.3f\r\n",
           g_robot_pos.x, g_robot_pos.y, g_robot_pos.yaw);
    AppS = APPSTATE_C;
}

void AppC(void)
{
    static uint8_t appCState = 0;
    static uint8_t nav_group[8] = {0};
    static uint8_t fruit_types[8] = {0};
    static uint8_t nav_group_len = 0;
    static struct QRPositionMessage_t qr_msg;
    static TickType_t qr_start_tick = 0;
    static int8_t base_dir = 1;
    static uint32_t last_move_ms = 0;
    static float base_ref_angle = 0.0f;

    switch (appCState)
    {

    case 0:
        // 跑到二维码观测点
        Navigation_Req(pC[11].x, pC[11].y, -PI / 2);
        NavigationWaitDone(portMAX_DELAY);

        Robot_ApplyPositionCorrection(C_QR_OFFSET_RELEASE_X_M,
                                      C_QR_OFFSET_RELEASE_Y_M);
        printf("[APP] QR reached; released 8cm route offset, pose x=%.3f y=%.3f yaw=%.3f\r\n",
               g_robot_pos.x, g_robot_pos.y, g_robot_pos.yaw);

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
            /*
             * 扫描摆动可能让车体产生小角度偏移。先让机械臂底座回到扫描中心，
             * 等待机械振动停止，再单独用陀螺仪把车体回正到二维码朝向。
             */
            Chass_SetSpeed(0.0f, 0.0f);
            GetJoint(0)->write_angle(base_ref_angle);
            vTaskDelay(pdMS_TO_TICKS(500));

            if (Navigation_AlignYaw(-PI / 2.0f) == 0) {
                NavigationWaitDone(portMAX_DELAY);
            } else {
                printf("[APP] QR yaw realign request failed\r\n");
            }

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
        // 保存二维码中对应的 8 个位置和水果种类
        nav_group_len = (qr_msg.count < 8) ? qr_msg.count : 8;
        for (uint8_t i = 0; i < nav_group_len; i++) {
            nav_group[i] = qr_msg.positions[i];
            fruit_types[i] = qr_msg.types[i];
        }
        printf("[APP] C QR: %u fruits:", nav_group_len);
        for (uint8_t i = 0; i < nav_group_len; i++) {
            printf(" %u(t=%u)", nav_group[i], fruit_types[i]);
        }
        printf("\r\n");

        /* 比赛规则要求先播报完整采收顺序。逐项播报“点位号 + 目标
         * 蔬菜名称”，并等待全部播完后再开始 C 区导航。 */
        if (Voice_AnnounceCOrder(nav_group, fruit_types, nav_group_len)) {
            printf("[APP] C harvest order announced\r\n");
        } else {
            printf("[APP] C harvest order announce failed\r\n");
        }
        appCState = 4;
        break;

    case 4:
        // 逐个水果：选最近导航点 → 规划路径 → 导航 → 抓取
        for (uint8_t k = 0; k < nav_group_len; k++) {
            uint8_t fruit_id = nav_group[k];

            // 取该水果可达、且沿链表步数最近的路点
            struct NavListItem* w = FuritSelectNearest(fruit_id);
            if (w == NULL) continue;

            // 规划从当前节点到目标路点的最短路径，逐点导航
            NavPlanPath(NavGetHead(), NavGetCurrent(), w);
            NavWaypoint_t wp;
            while (NavPathQueuePop(&wp)) {
                Navigation_Req(wp.x, wp.y, wp.yaw);
                NavigationWaitDone(portMAX_DELAY);
            }
            NavSetCurrent(w);   // 到达后更新当前节点

            // 抓取（C区：将二维码期望的水果种类交给抓取任务比对）
            // 左右方向：
            //   1~4 在 LeftGruop 左侧  → 往左抓 (+)
            //   9~12 在 rightGruop 右边 → 往右抓 (-)
            //   5~8 在中间：LeftGruop 往右抓 (-)，rightGruop 往左抓 (+)
            float grab_y;
            if (fruit_id <= 4) {
                grab_y = 0.28f;                     // 往左
            } else if (fruit_id >= 9) {
                grab_y = -0.28f;                    // 往右
            } else {
                // 中间：w 在 rightGruop(y=-2.66)→往左(+)，在 LeftGruop(y=-1.95)→往右(-)
                grab_y = (w->y < -2.0f) ? 0.28f : -0.28f;
            }
            struct GrabReq_t req = {0.0f, grab_y, 1, fruit_types[k]};
            xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
            GrabNotifyWait(portMAX_DELAY);
        }

        /* 完成 C 区后沿现有链表回到右下转角（收集更换区）。 */
        {
            struct NavListItem *collection = NavGetRightLowerTurnPoint();
            struct NavListItem *current = NavGetCurrent();
            bool collection_reached = (current == collection);
            NavPathQueueClear();
            if (!collection_reached) {
                int waypoint_count =
                    NavPlanPath(NavGetHead(), current, collection);
                printf("[APP] collection path has %d waypoint(s)\r\n",
                       waypoint_count);

                if (waypoint_count > 0) {
                    NavWaypoint_t wp;
                    while (NavPathQueuePop(&wp)) {
                        Navigation_Req(wp.x, wp.y, wp.yaw);
                        NavigationWaitDone(portMAX_DELAY);
                    }
                    NavSetCurrent(collection);
                    collection_reached = true;
                } else {
                    printf("[APP] collection path plan failed; no direct fallback\r\n");
                }
            }

            if (collection_reached) {
                /* 到点后原地逆时针转 90°并稳定停车。 */
                if (Navigation_AlignYaw(C_COLLECTION_YAW) == 0) {
                    NavigationWaitDone(portMAX_DELAY);
                } else {
                    printf("[APP] collection yaw align request failed\r\n");
                }

                /* 00001~00010 已包含“个”，逐项播报“名称 + 数量”。 */
                uint8_t harvest_counts[GRAB_HARVEST_KIND_COUNT] = {0};
                GrabGetHarvestCounts(harvest_counts);
                if (Voice_AnnounceHarvestSummary(harvest_counts,
                                                 GRAB_HARVEST_KIND_COUNT)) {
                    printf("[APP] harvest summary announced\r\n");
                } else {
                    printf("[APP] harvest summary announce failed\r\n");
                }
            }
        }
        AppS = APPSTATE_IDLE;
        appCState = 0;
        break;

    default:
        break;
    }
}
