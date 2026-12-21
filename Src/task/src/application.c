#include "application.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "chass.h"
#include "tim.h"
#include "arm.h"
#include <stdio.h>
#include "grabservice.h"
#include "voice.h"
#include "k230.h"
#include "nav_smipefy_c.h"
#include "arm_port.h"
#include "gpio.h"
// 类型定义放在最前面
enum AppState {
    APPSTATE_IDLE = 0,
    APPSTATE_A = 1,
    APPSTATE_B = 2,
    APPSTATE_C = 3,
    APPSTATE_CAMEBACK = 4,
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

/* C区调试：=1 时扫到二维码后不加载二维码数据，改用写死的点位/种类（跳过视觉，方便调导航+抓取）。
 * 点位 {4,3,1,10,8,9,2,11}，种类 {辣椒,西红柿,南瓜,洋葱,辣椒,南瓜,洋葱,西红柿}。 */
#define _DEBUG_APP_C_1_ 0

/* 只跑点+校准、不抓取：=1 时 A/C 区只导航到点位并做校准，跳过抓取（调轨迹用） */
#define APP_RUN_POINT_NO_GRAB 0

/* B区抓取：
 * 0 = 正常抓取：底盘前后微调 dx、机械臂高度对 dy，面积反解抓取半径后前伸。
 * 1 = 只识别+播报、不伸爪（树干脆弱或只调识别时用）。 */
#define _B_RECOG_ONLY 0

/* 单步调试：=1 时把导航/校准/抓取拆成一个个 step，shell 发 'step' 才推进下一步 */
#define _DEBUG_STEP_ 0

/* 跳过 A 区：=1 时开机直接从 C 区开始（不跑 A 区点位），调 C 区用。
 * 跳过时会在 C 区入口补上 A 区的初始化（设初始坐标 / 复位抓取计数）。 */
#define _NORUN_A 0

/* 跳过 B 区：=1 时跳过 B 区点位，调 A/C 区时用。 */
#define _NORUN_B 0

#if _DEBUG_STEP_
static SemaphoreHandle_t g_step_sem = NULL;

/* 单步门：每个导航/校准/抓取动作前调用，阻塞直到 shell 发 'step' */
static inline void DebugStepWait(const char *tag)
{
    if (g_step_sem == NULL) return;
    printf("[STEP] %s -> wait 'step'\r\n", tag);
    xSemaphoreTake(g_step_sem, portMAX_DELAY);
}

/* shell 'step' 命令调用：放行下一步 */
void DebugStepSignal(void)
{
    if (g_step_sem != NULL) {
        xSemaphoreGive(g_step_sem);
    }
}
#else
static inline void DebugStepWait(const char *tag) { (void)tag; }
void DebugStepSignal(void) {}
#endif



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
struct Position pB[8];
struct Position pBLeft[4];
struct Position pBRight[4];
struct Position pBT;
struct Position pBQR;
// struct Position pA2B;
struct Position pC[12];

static uint32_t run_start_tick = 0;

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
#if _NORUN_A
    AppS = APPSTATE_C;   // 跳过 A 区，直接进 C
#else
    AppS = APPSTATE_A;
#endif
    run_start_tick = HAL_GetTick();
}
// 应用初始化
void AppInit(void)
{
    pA[0] = POSITION(0.98f, -0.52f, 0.0f);
    pA[1] = POSITION(1.48f, -0.52f, 0.0f);
    pA[2] = POSITION(1.98f, -0.52f, 0.0f);
    pA[3] = POSITION(2.48f, -0.52f, 0.0f);
    pA[4] = POSITION(0.3f, -0.52f, 0.0f);

    pBT = POSITION(0.3f, -1.5f, -PI/2);
    
    pBQR = POSITION(2.7f, -1.5f, 0.0f);

    pB[0] = POSITION(0.65f, -1.5f, 0.0f);
    pB[1] = POSITION(0.98f, -1.5f, 0.0f);
    pB[2] = POSITION(1.15f, -1.5f, 0.0f);
    pB[3] = POSITION(1.48f, -1.5f, 0.0f);
    pB[4] = POSITION(1.65f, -1.5f, 0.0f);
    pB[5] = POSITION(1.98f, -1.5f, 0.0f);
    pB[6] = POSITION(2.15f, -1.5f, 0.0f);
    pB[7] = POSITION(2.48f, -1.5f, 0.0f);

    pBLeft[0] = POSITION(2.5f, -1.5f, 0.0f);
    pBLeft[1] = POSITION(2.0f, -1.5f, 0.0f);
    pBLeft[2] = POSITION(1.5f, -1.5f, 0.0f);
    pBLeft[3] = POSITION(1.0f, -1.5f, 0.0f);

    pBRight[0] = POSITION(2.2f, -1.5f, 0.0f);
    pBRight[1] = POSITION(1.7f, -1.5f, 0.0f);
    pBRight[2] = POSITION(1.2f, -1.5f, 0.0f);
    pBRight[3] = POSITION(0.7f, -1.5f, 0.0f);

    pC[0] = POSITION(0.0f, -1.9437f, 0.0f);
    pC[1] = POSITION(0.45f, -1.9437f,  0.0f);
    pC[2] = POSITION(0.95f, -1.9437f,  0.0f);
    pC[3] = POSITION(1.45f, -1.9437f, 0.0f);
    pC[4] = POSITION(1.95f, -1.9437f,  0.0f);
    pC[5] = POSITION(2.60f, -1.9437f,  0.0f);
    pC[6] = POSITION(2.60f, -2.6537f,  -3.14f);
    pC[7] = POSITION(1.95f, -2.6537f,  -3.14f);
    pC[8] = POSITION(1.45f, -2.6537f,  -3.14f);
    pC[9] = POSITION(0.95f, -2.6537f,  -3.14f);
    pC[10] = POSITION(0.45f, -2.6537f, -3.14f);
    pC[11] = POSITION(0.34f, -3.15f, -PI/2);

    NavSimpefyInit();   // 初始化 C 区导航链表（环形链表 + 当前节点）
    Button_Init();      // 初始化启动按键 PC1（上拉输入）
#if _DEBUG_STEP_
    g_step_sem = xSemaphoreCreateBinary();
#endif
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
    // 空闲状态：持续检测启动按键 PC1，按下时启动 app
    if (Button_GetPressEvent()) {
        AppStart();
    }
}

void AppA(void)
{

    static uint8_t A_s = 0;

    switch (A_s)
    {
    case 0:
        /* 起始区：不校准，直接把初始坐标设为 (0.2, -0.51) */
        Voice_Play(VOICE_CLIP_TEAMINFOR);
        Robot_PosSet(0.198f, -0.51f);
        vTaskDelay(pdMS_TO_TICKS(100));

        /* 复位可能残留的完成信号（上次运行超时中止后遗留） */
        NavigationResetNotify();
        GrabResetNotify();
        GrabResetCount();   // 复位抓取果实计数
        A_s = 2;
        break;
    case 2:
        for (int i = 0; i < 4; i++) {
            DebugStepWait("A nav");
            if (Navigation_Req(pA[i].x, pA[i].y, pA[i].yaw) != 0 ||
                !NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
                printf("[APP] A nav timeout, abort\r\n");
                AppS = APPSTATE_IDLE;
                return;
            }

#if !APP_RUN_POINT_NO_GRAB
            DebugStepWait("A grab L");
            struct GrabReq_t req = {0.0f, 0.24f, 0, 0};   // 二号车 A 区观察位置
            xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
            if (!GrabNotifyWait(GRAB_TIMEOUT_MS)) {   // 阻塞等待抓取完成通知
                printf("[APP] A grab timeout, abort\r\n");
                AppS = APPSTATE_IDLE;
                return;
            }

            DebugStepWait("A grab R");
            req.y = -0.24f;
            xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
            if (!GrabNotifyWait(GRAB_TIMEOUT_MS)) {   // 阻塞等待抓取完成通知
                printf("[APP] A grab timeout, abort\r\n");
                AppS = APPSTATE_IDLE;
                return;
            }
#endif

        }
    
        A_s = 3;
        break;
    
    case 3:
        DebugStepWait("A nav pA4");
        if (Navigation_Req(pA[4].x, pA[4].y, pA[4].yaw) != 0 ||
            !NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
            printf("[APP] A nav timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            return;
        }
        A_s = 0 ;
#if _NORUN_B
        AppS = APPSTATE_C;
#else
        AppS = APPSTATE_B;
#endif
        break;
    default:
        break;
    }





    
}

void AppB(void)
{
    static uint8_t APPBS = 0;

    switch (APPBS)
    {
    case 0:
        /* 复位残留完成信号，准备 B 区 */
        NavigationResetNotify();
        GrabBResetNotify();
        APPBS = 1;
        break;

    case 1:
        /* 从 A 进 B：先到过渡点 pBT */
        DebugStepWait("B nav pBT");
        if (Navigation_Req(pBT.x, pBT.y, pBT.yaw) != 0 ||
            !NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
            printf("[APP] B nav pBT timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            APPBS = 0;
            return;
        }
        APPBS = 2;
        break;

    case 2:

#if !_B_RECOG_ONLY
        //前往二维码B点
        DebugStepWait("B nav QR");
        if (Navigation_Req(pBQR.x, pBQR.y, pBQR.yaw) != 0 ||
            !NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
            printf("[APP] B nav pBQR timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            APPBS = 0;
            return;
        }
#endif
        // /* 检测二维码（B区1~8）：结果暂存并打印，抓取由抓取任务按观测位自主判定 */
        // DebugStepWait("B scan QR");
        // {
        //     static struct QRPositionMessage_t b_qr;
        //     TickType_t qr_start = xTaskGetTickCount();
        //     bool qr_ok = false;
        //     while ((uint32_t)((xTaskGetTickCount() - qr_start) * portTICK_PERIOD_MS) < 10000) {
        //         uint8_t cmd = K230_GET_QR;
        //         xQueueSend(k230_cmd_tx_queue, &cmd, pdMS_TO_TICKS(20));
        //         if (xQueueReceive(qr_position_queue, &b_qr, pdMS_TO_TICKS(20)) == pdTRUE
        //             && b_qr.count > 0) {
        //             qr_ok = true;
        //             break;
        //         }
        //     }
        //     if (!qr_ok) {
        //         printf("[APP] B QR timeout, abort\r\n");
        //         AppS = APPSTATE_IDLE;
        //         APPBS = 0;
        //         return;
        //     }
        //     printf("[APP] B QR: %d fruits:", b_qr.count);
        //     for (uint8_t i = 0; i < b_qr.count; i++) {
        //         printf(" %d(t=%d)", b_qr.positions[i], b_qr.types[i]);
        //     }
        //     printf("\r\n");
        // }
        APPBS = 3;
        break;

    case 3:

        for(uint8_t i = 0;i<4;i++)
        {
            //先跑左边的点
            DebugStepWait("B nav left");
            if (Navigation_Req(pBLeft[i].x, pBLeft[i].y, pBLeft[i].yaw) != 0 ||
                !NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
                printf("[APP] B nav pBLeft timeout, abort\r\n");
                AppS = APPSTATE_IDLE;
                APPBS = 0;
                return;
            }

            DebugStepWait("B grab left");
#if !APP_RUN_POINT_NO_GRAB
            {
                struct GrabBReq_t req = {.dir = -1, .fruit_type = 0, .recog_only = _B_RECOG_ONLY};
                xQueueSend(grab_b_req, &req, pdMS_TO_TICKS(1));
                if (!GrabBNotifyWait(GRAB_TIMEOUT_MS)) {
                    printf("[APP] B grab left timeout, abort\r\n");
                    AppS = APPSTATE_IDLE;
                    APPBS = 0;
                    return;
                }
            }
#endif

            //再跑右边的点
            DebugStepWait("B nav right");
            if (Navigation_Req(pBRight[i].x, pBRight[i].y, pBRight[i].yaw) != 0 ||
                !NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航
                printf("[APP] B nav pBRight timeout, abort\r\n");
                AppS = APPSTATE_IDLE;
                APPBS = 0;
                return;
            }

            DebugStepWait("B grab right");
#if !APP_RUN_POINT_NO_GRAB
            {
                struct GrabBReq_t req = {.dir = 1, .fruit_type = 0, .recog_only = _B_RECOG_ONLY};
                xQueueSend(grab_b_req, &req, pdMS_TO_TICKS(1));
                if (!GrabBNotifyWait(GRAB_TIMEOUT_MS)) {
                    printf("[APP] B grab right timeout, abort\r\n");
                    AppS = APPSTATE_IDLE;
                    APPBS = 0;
                    return;
                }
            }
#endif
        }

        /* 遍历 8 个点（PB0~PB7）：每个点抓一次，PB0 右、PB1 左、…交替 */
        // for (int i = 0; i < 8; i++) {
        //     DebugStepWait("B nav");
        //     Navigation_Req(pB[i].x, pB[i].y, pB[i].yaw);
        //     if (!NavigationWaitDone(NAV_TIMEOUT_MS)) {  // 阻塞等导航完成
        //         printf("[APP] B nav timeout, abort\r\n");
        //         AppS = APPSTATE_IDLE;
        //         APPBS = 0;
        //         return;
        //     }

        //     /* 偶数点右(+1)，奇数点左(-1) */
        //     DebugStepWait("B grab");
        //     struct GrabBReq_t req = {.dir = (i % 2 == 0) ? 1 : -1, .fruit_type = 0};
        //     xQueueSend(grab_b_req, &req, pdMS_TO_TICKS(1));
        //     if (!GrabBNotifyWait(GRAB_TIMEOUT_MS)) {   // 阻塞等待播报完成
        //         printf("[APP] B grab timeout, abort\r\n");
        //         AppS = APPSTATE_IDLE;
        //         APPBS = 0;
        //         return;
        //     }
        // }
        APPBS = 4;
        break;

    case 4:
        /* 抓完回 pBT，车头朝右 */
        DebugStepWait("B nav back pBT");
        if (Navigation_Req(pBT.x, pBT.y, -PI / 2.0f) != 0 ||
            !NavigationWaitDone(NAV_TIMEOUT_MS)) {
            printf("[APP] B back nav timeout, abort\r\n");
        }
        APPBS = 0;
        AppS = APPSTATE_C;   
        break;

    default:
        APPBS = 0;
        break;
    }
}

/* 默认二维码数据（扫不到二维码时兜底）：点位 + 种类，与 _DEBUG_APP_C_1_ 共用 */
static void AppCLoadDefaultQR(uint8_t *nav_group, uint8_t *fruit_types, uint8_t *nav_group_len)
{
    static const uint8_t def_pos[8]  = {4, 3, 1, 10, 8, 9, 2, 11};
    static const uint8_t def_type[8] = {
        FRUIT_LAJIAO, FRUIT_TOMATO, FRUIT_NANGUA, FRUIT_ONION,   // 辣椒 西红柿 南瓜 洋葱
        FRUIT_LAJIAO, FRUIT_NANGUA, FRUIT_ONION, FRUIT_TOMATO    // 辣椒 南瓜 洋葱 西红柿
    };
    *nav_group_len = 8;
    for (uint8_t i = 0; i < 8; i++) {
        nav_group[i]   = def_pos[i];
        fruit_types[i] = def_type[i];
    }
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
    static uint8_t qr_use_default = 0;   // 1=扫码超时，用默认二维码数据

    switch (appCState)
    {
        
    case 0:
        // 跑到二维码观测点
#if _NORUN_A
        /* 跳过 A 区时补上 A 的初始化：设初始坐标、复位抓取计数 */
        Robot_PosSet(0.198f, -0.51f);
        GrabResetCount();
#endif
        NavigationResetNotify();
        GrabResetNotify();
        qr_use_default = 0;   // 复位：本次运行先尝试真扫，超时才兜底
        DebugStepWait("C nav QR");
        if (Navigation_Req(pC[11].x, pC[11].y, -PI / 2) != 0 ||
            !NavigationWaitDone(NAV_TIMEOUT_MS)) {
            printf("[APP] C nav timeout, abort\r\n");
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }
        NavSetCurrent(NavGetQRPoint());   // 到达 QR 点，记为当前节点
        appCState = 1;
#if _DEBUG_APP_C_1_
        appCState = 3;   // 调试：直接跳过扫码，改用写死的点位/种类
#endif
        break;

    case 1:
        // 机械臂让开相机视野（只做一次）
        /* Measured QR pose: metres, pitch radians (matrix R20/R21). */
        if (ArmReq(0.145920f, -0.001446f, 0.321846f, 0.05925f,
                   STRATEGY_NONE_STRATEGY) != 0) {
            printf("[APP] QR measured pose rejected, abort\r\n");
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }
        {
            TickType_t started = xTaskGetTickCount();
            while (!IsArmFree() && ArmGetError() == ARM_ERR_NONE &&
                   xTaskGetTickCount() - started < pdMS_TO_TICKS(10000)) {
                vTaskDelay(pdMS_TO_TICKS(20));
            }
            if (!IsArmFree() || ArmGetError() != ARM_ERR_NONE) {
                printf("[APP] QR measured pose failed/timeout, error=%d, abort\r\n", ArmGetError());
                AppS = APPSTATE_IDLE;
                appCState = 0;
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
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
        // 累计 10s 仍扫不到，改用默认二维码数据兜底继续跑
        if (elapsed_ms >= 10000) {
            printf("[APP] C QR timeout, use default data\r\n");
            qr_use_default = 1;
            appCState = 3;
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
#if _DEBUG_APP_C_1_
        // 调试：直接加载默认二维码数据，跳过扫码
        AppCLoadDefaultQR(nav_group, fruit_types, &nav_group_len);
        printf("[APP] C DEBUG (fixed): %d fruits:", nav_group_len);
#else
        if (qr_use_default) {
            // 扫码超时：加载默认二维码数据兜底
            AppCLoadDefaultQR(nav_group, fruit_types, &nav_group_len);
            printf("[APP] C QR timeout -> default: %d fruits:", nav_group_len);
        } else {
            // 把二维码位置 + 种类数据存进 nav_group / fruit_types
            nav_group_len = (qr_msg.count < 8) ? qr_msg.count : 8;
            for (uint8_t i = 0; i < nav_group_len; i++) {
                nav_group[i] = qr_msg.positions[i];
                fruit_types[i] = qr_msg.types[i];
            }
            printf("[APP] C QR: %d fruits:", nav_group_len);
        }
#endif
        for (uint8_t i = 0; i < nav_group_len; i++) {
            printf(" %d(t=%d)", nav_group[i], fruit_types[i]);
        }
        printf("\r\n");

        /* 扫完二维码后播报导航点顺序（语音 00021~00032 对应数字 1~12），等上一条播完再发 */
        for (uint8_t i = 0; i < nav_group_len; i++) {
            Voice_PlayNavPoint(nav_group[i]);
            Voice_WaitIdle(3000);
        }
        appCState = 4;
        break;

    case 4:
    {
        // 扫完码后先跑到 LeftGruop[0] 停车位，做一次坐标修正再开始抓取
        struct NavListItem* l0 = NavGetLeftGroup0();
        DebugStepWait("C nav L0");
        NavPlanPath(NavGetHead(), NavGetCurrent(), l0);
        NavWaypoint_t wp0;
        bool nav_fail = false;
        while (NavPathQueuePop(&wp0)) {
            if (Navigation_Req(wp0.x, wp0.y, wp0.yaw) != 0 ||
                !NavigationWaitDone(NAV_TIMEOUT_MS)) {
                printf("[APP] C nav LeftGroup0 timeout, abort\r\n");
                nav_fail = true;
                break;
            }
        }
        if (nav_fail) {
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }
        NavSetCurrent(l0);   // 到达 LeftGruop[0]，记为当前节点
        appCState = 5;
        break;
    }

    case 5:
    {
        // 在 LeftGruop[0] 做一次坐标修正（摄像头对准 + 激光），完成后继续 C 区逻辑
        DebugStepWait("C correct");
        NavCorrectResetNotify();
        if (NavCorrectTrigger() != 0) {
            printf("[APP] C correct trigger rejected, abort\r\n");
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }
        if (!NavCorrectNotifyWait(30000)) {
            printf("[APP] C correct failed/cancelled, abort\r\n");
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }
        appCState = 6;
        break;
    }

    case 6:
    {
        // 逐个水果：选最近导航点 → 规划路径 → 导航 → 抓取
        bool aborted = false;
        for (uint8_t k = 0; k < nav_group_len && !aborted; k++) {
            uint8_t fruit_id = nav_group[k];

            // 取该水果可达、且沿链表步数最近的路点
            struct NavListItem* w = FuritSelectNearest(fruit_id);
            if (w == NULL) continue;

            // 规划从当前节点到目标路点的最短路径，逐点导航
            DebugStepWait("C nav");
            NavPlanPath(NavGetHead(), NavGetCurrent(), w);
            NavWaypoint_t wp;
            while (NavPathQueuePop(&wp)) {
                if (Navigation_Req(wp.x, wp.y, wp.yaw) != 0 ||
                    !NavigationWaitDone(NAV_TIMEOUT_MS)) {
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
#if !APP_RUN_POINT_NO_GRAB
            DebugStepWait("C grab");
            float grab_y;
            if (fruit_id <= 4) {
                grab_y = 0.3f;                     // 往左
            } else if (fruit_id >= 9) {
                grab_y = -0.3f;                    // 往右
            } else {
                // 中间果实：下侧 y=-3.1437 往左，上侧 y=-2.4437 往右。
                grab_y = (w->y < -2.8f) ? 0.3f : -0.3f;
            }
            struct GrabReq_t req = {0.0f, grab_y, 1, fruit_types[k]};
            xQueueSend(grab_ac_req, &req, pdMS_TO_TICKS(1));
            if (!GrabNotifyWait(GRAB_TIMEOUT_MS)) {
                printf("[APP] C grab timeout, abort\r\n");
                aborted = true;
                break;
            }
#endif
        }
        NavPathQueueClear();   // 清空可能残留的路点
        if (aborted) {
            AppS = APPSTATE_IDLE;
            appCState = 0;
            break;
        }

        /* C 区任务结束：停靠 UpPoint[1]、车头朝 -PI/2，然后按种类播报抓取个数。
         * 不能从当前点直接直线冲过去（会穿树），先沿链表安全走廊走到 UpPoint[1]，再做最终停靠定位。 */
        {
            struct NavListItem* up = NavGetUpPoint1();
            DebugStepWait("C nav up");
            NavPlanPath(NavGetHead(), NavGetCurrent(), up);
            NavWaypoint_t upwp;
            while (NavPathQueuePop(&upwp)) {
                if (Navigation_Req(upwp.x, upwp.y, upwp.yaw) != 0 ||
                    !NavigationWaitDone(NAV_TIMEOUT_MS)) {
                    printf("[APP] C up path nav timeout\r\n");
                    NavPathQueueClear();
                    AppS = APPSTATE_IDLE;
                    appCState = 0;
                    return;
                }
            }
            NavSetCurrent(up);

            /* 最终停靠：直接停在 UpPoint[1]，车头朝 -PI/2（沿链表安全走廊到达，不再直线穿越） */
            if (Navigation_Req(up->x, up->y, -PI / 2.0f) != 0 ||
                !NavigationWaitDone(NAV_TIMEOUT_MS)) {
                printf("[APP] C up nav timeout\r\n");
                AppS = APPSTATE_IDLE;
                appCState = 0;
                return;
            }
        }

        /* 按水果种类逐个播报抓取个数（0 个不报）。每段等上一条播完（队列空 + DTM 空闲）再发，避免覆盖 */
        {
            static const uint8_t fruit_codes[6] = {
                FRUIT_APPLE, FRUIT_PEAR, FRUIT_NANGUA,
                FRUIT_LAJIAO, FRUIT_TOMATO, FRUIT_ONION
            };
            for (uint8_t i = 0; i < 6; i++) {
                uint8_t cnt = GrabGetCount(fruit_codes[i]);
                if (cnt == 0) continue;
                printf("[APP] fruit code=%u count=%u\r\n", fruit_codes[i], cnt);
                Voice_Play((VoiceClip)fruit_codes[i]);   // 水果名
                Voice_WaitIdle(3000);
                Voice_PlayNumber(cnt);                    // 个数
                Voice_WaitIdle(3000);
            }
        }

        uint32_t run_tick = HAL_GetTick() - run_start_tick;   /* 已过毫秒数（uint32 减法天然处理回绕） */
        uint32_t run_sec = run_tick / 1000;
        uint32_t run_min = run_sec / 60;
        printf("[APP] run time: %02lu:%02lu\r\n",
               (unsigned long)run_min, (unsigned long)(run_sec % 60));
        AppS = APPSTATE_IDLE;
        appCState = 0;
    }
    break;

    default:
        break;
    }
}


