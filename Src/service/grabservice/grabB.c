#include "grabservice.h"
#include <stdio.h>
#include "arm.h"
#include "arm_port.h"
#include "tim.h"
#include <math.h>
#include "myqueuepack.h"
#include "voice.h"

/* ===== 常量配置 ===== */
#ifndef PI
#define PI 3.14159265f
#endif
#define DEG2RAD(d) ((d) * PI / 180.0f)

/* 观测位底座方位角：左右由外界请求确定 */
#define B_OBS_LEFT_ANGLE    ( PI / 2.0f)   /* 左观测底座角（可调） */
#define B_OBS_RIGHT_ANGLE   (-PI / 2.0f)   /* 右观测底座角（可调） */

/* 大臂固定位姿（度 → 弧度）：大臂 25°、小臂 50°、手腕 15° */
#define B_J2_ANGLE  DEG2RAD(25.0f)   /* 大臂（肩） */
#define B_J3_ANGLE  DEG2RAD(50.0f)   /* 小臂（肘） */
#define B_J4_ANGLE  DEG2RAD(15.0f)   /* 手腕 */

/* 直接写关节角不走 ArmHandle 状态机，这里轮询各关节是否到位 */
#define B_MOVE_TIMEOUT_MS  5000      /* 到位超时，最多 5s */
#define B_MOVE_GAP         0.05f     /* 到位判据 (rad) */
#define B_TYPE_TIMEOUT_MS  1500      /* 种类查询超时 */
#define B_VOICE_TIMEOUT_MS 0xFFFFFF  /* 播报等待超时，最大等待（0xFFFFFF≈4.66h，等同不超时） */

enum GrabBState {
    GRAB_B_IDLE = 0,
    GRAB_B_DETECT_MOVE = 1,      /* 发起观测位运动 */
    GRAB_B_WAIT_DETECT_MOVE = 2, /* 等到观测位 */
    GRAB_B_DETECT = 3,           /* 发种类查询 */
    GRAB_B_WAIT_DETECT = 4,      /* 等种类结果 */
    GRAB_B_PLAY_VOICE = 5,       /* 推播报队列 */
    GRAB_B_WAIT_POSITION = 6,    /* 等播报完成 */
    GRAB_B_GRAB = 7,             /* 抓取：暂空 */
    GRAB_B_WAIT_GRAB = 8,        /* 抓取：暂空 */
    GRAB_B_DONE = 9,
};

QueueHandle_t grab_b_req;
static SemaphoreHandle_t g_grab_b_done_sem = NULL;

static enum GrabBState gsb = GRAB_B_IDLE;
static int8_t  g_dir = 1;               /* 当前观测左右 */
static uint8_t g_bfruit_type = 0;       /* 期望种类（暂留，将来按树匹配） */
static struct ObjMessage_t g_bfruit;    /* 检测到的水果 */
static uint32_t g_move_start = 0;       /* 观测运动起始时刻 */
static uint32_t g_voice_start = 0;      /* 播报等待起始时刻 */

/* 当前请求对应的底座观测角 */
static float GrabBObsBaseAngle(void)
{
    return (g_dir > 0) ? B_OBS_RIGHT_ANGLE : B_OBS_LEFT_ANGLE;
}

static void GrabBIdle(void)
{
    struct GrabBReq_t req;
    if (xQueueReceive(grab_b_req, &req, portMAX_DELAY) != pdTRUE) {
        return;
    }
    g_dir = req.dir;
    g_bfruit_type = req.fruit_type;
    printf("[GRABB] req dir=%d type=%u\r\n", g_dir, g_bfruit_type);
    gsb = GRAB_B_DETECT_MOVE;
}

static void GrabBDetectMove(void)
{
    /* 底座转左右观测角，大臂/小臂/手腕固定 25°/50°/15° */
    PortSetJointAngle(GrabBObsBaseAngle(), B_J2_ANGLE, B_J3_ANGLE, B_J4_ANGLE);
    g_move_start = GetTick_ms();
    gsb = GRAB_B_WAIT_DETECT_MOVE;
}

static void GrabBWaitDetectMove(void)
{
    /* 轮询各关节实际位置是否到位（read_angle 反映真实位置） */
    bool ok = true;
    if (fabsf(GetJoint(0)->read_angle() - GrabBObsBaseAngle()) > B_MOVE_GAP) ok = false;
    if (fabsf(GetJoint(1)->read_angle() - B_J2_ANGLE) > B_MOVE_GAP) ok = false;
    if (fabsf(GetJoint(2)->read_angle() - B_J3_ANGLE) > B_MOVE_GAP) ok = false;
    if (fabsf(GetJoint(3)->read_angle() - B_J4_ANGLE) > B_MOVE_GAP) ok = false;

    if (ok) {
        gsb = GRAB_B_DETECT;
        return;
    }

    if (GetTick_ms() - g_move_start > B_MOVE_TIMEOUT_MS) {
        printf("[GRABB] move timeout, proceed anyway\r\n");
        gsb = GRAB_B_DETECT;
    }
}

static void GrabBDetect(void)
{
    /* 到位：开夹爪让开相机视野，发种类查询 */
    GrabOpen();
    vTaskDelay(pdMS_TO_TICKS(200));
    {
        uint8_t cmd = K230_GET_TYPE;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
    }
    gsb = GRAB_B_WAIT_DETECT;
}

static void GrabBWaitDetect(void)
{
    if (xQueueReceive(obj_type_queue, &g_bfruit,
                      pdMS_TO_TICKS(B_TYPE_TIMEOUT_MS)) == pdTRUE) {
        printf("[GRABB] TYPE: lable=0x%02X name=\"%s\"\r\n",
               g_bfruit.lable, g_bfruit.name);
        gsb = GRAB_B_PLAY_VOICE;
    } else {
        /* 超时 / 无目标：不播报，直接结束 */
        printf("[GRABB] TYPE timeout, end\r\n");
        gsb = GRAB_B_DONE;
    }
}

static void GrabBPlayVoice(void)
{
    /* 推播报队列（水果名 + 成熟度），由 Voice_AnnounceTask 播放 */
    if (grab_c_voice_queue != NULL) {
        xQueueSend(grab_c_voice_queue, &g_bfruit, pdMS_TO_TICKS(1));
    }
    g_voice_start = GetTick_ms();
    gsb = GRAB_B_WAIT_POSITION;
}

static void GrabBWaitPosition(void)
{
    if (Voice_IsAnnounceDone()) {
        gsb = GRAB_B_DONE;
        return;
    }
    if (GetTick_ms() - g_voice_start > B_VOICE_TIMEOUT_MS) {
        printf("[GRABB] voice timeout, force end\r\n");
        Voice_Stop();
        gsb = GRAB_B_DONE;
    }
}

/* 抓取暂空：GRAB_B_GRAB / GRAB_B_WAIT_GRAB 保留，后续补抓取逻辑 */

static void GrabBDone(void)
{
    if (g_grab_b_done_sem != NULL) {
        xSemaphoreGive(g_grab_b_done_sem);
    }
    printf("[GRABB] cycle done\r\n");
    gsb = GRAB_B_IDLE;
}

void GrabBTask(void* param)
{
    (void)param;
    grab_b_req = xQueueCreate(1, sizeof(struct GrabBReq_t));
    if (grab_b_req == NULL) {
        while (1) {
            printf("[GRABB] queue create failed!\r\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    for (;;) {
        switch (gsb) {
        case GRAB_B_IDLE:             GrabBIdle();           break;
        case GRAB_B_DETECT_MOVE:      GrabBDetectMove();     break;
        case GRAB_B_WAIT_DETECT_MOVE: GrabBWaitDetectMove(); break;
        case GRAB_B_DETECT:           GrabBDetect();         break;
        case GRAB_B_WAIT_DETECT:      GrabBWaitDetect();     break;
        case GRAB_B_PLAY_VOICE:       GrabBPlayVoice();      break;
        case GRAB_B_WAIT_POSITION:    GrabBWaitPosition();   break;
        case GRAB_B_GRAB:             /* 抓取暂空 */         break;
        case GRAB_B_WAIT_GRAB:        /* 抓取暂空 */         break;
        case GRAB_B_DONE:             GrabBDone();           break;
        default:                      gsb = GRAB_B_IDLE;     break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void CreateGrabBTask(UBaseType_t priority, UBaseType_t stack_size)
{
    g_grab_b_done_sem = xSemaphoreCreateBinary();
    if (g_grab_b_done_sem == NULL) {
        printf("[GRABB] semaphore create failed!\r\n");
    }
    xTaskCreate(GrabBTask, "GrabB", stack_size, NULL, priority, NULL);
}

bool GrabBNotifyWait(uint32_t timeout_ms)
{
    if (g_grab_b_done_sem == NULL) {
        return false;
    }
    /* portMAX_DELAY 直接作为 tick 传给 xSemaphoreTake，避免 pdMS_TO_TICKS 溢出 */
    TickType_t ticks = (timeout_ms == portMAX_DELAY)
                       ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTake(g_grab_b_done_sem, ticks) == pdTRUE;
}

void GrabBResetNotify(void)
{
    if (g_grab_b_done_sem != NULL) {
        while (xSemaphoreTake(g_grab_b_done_sem, 0) == pdTRUE) {
        }
    }
}
