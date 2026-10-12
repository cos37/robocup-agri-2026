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

/* 层高：上层 HIGH / 下层 LOW（与 A/C 区共用同一套高度，现场标定） */
#define LOW_GRAB_Z 0.1486f
#define HIGH_GRAB_Z 0.322425f

/* 统一观测位（由末端矩阵反解关节角：大臂 -1.19° / 小臂 +47.55° / 手腕 +21.94°）
 * 底座角分左右：左观测 +95.5° / 右观测 -95.5°，由请求 dir 决定。 */
#define B_OBS_J0_LEFT   DEG2RAD(95.50f)   /* 底座：左观测 */
#define B_OBS_J0_RIGHT  DEG2RAD(-95.50f)  /* 底座：右观测 */
#define B_OBS_J1  DEG2RAD(-1.19f)   /* 大臂（肩） */
#define B_OBS_J2  DEG2RAD(47.55f)   /* 小臂（肘） */
#define B_OBS_J3  DEG2RAD(21.94f)   /* 手腕 */

/* 抓取侧角：左侧 +95.5° / 右侧 -95.5°（与观测位底座同值，正对树的两侧） */
#define B_SIDE_LEFT_ANGLE    DEG2RAD(10.50f)
#define B_SIDE_RIGHT_ANGLE   DEG2RAD(-10.50f)

/* 抓取 / 后退 / 放置 */
#define B_GRAB_RADIUS_DEFAULT 0.393f      /* 抓取半径 (m)，shell `b_grab radius` 可改 */
#define B_RETREAT_RADIUS      0.30f       /* 抓取后沿原方向后退半径 (m) */
#define B_GRAB_PITCH_DEFAULT  0.0f        /* 抓取姿态 (rad) */

/* 慢慢对准：先让 |dx| 对准到阈值内，再伸爪前伸 */
#define B_PIXEL_THRESH       100      /* dx 对准阈值 (px) */
#define B_ALIGN_STEP         0.05f    /* dx 未对准时底座微调步长 (rad) */

/* 放置点（参考 A/C 区：横移到 (0.12,0) 高度 0.2，姿态 60°，张开夹爪） */
#define B_RELEASE_X      0.12f
#define B_RELEASE_Y      0.0f
#define B_RELEASE_Z      0.20f
#define B_RELEASE_PITCH  DEG2RAD(60.0f)   /* 1.0472 rad */

/* 时序参数 */
#define B_MOVE_TIMEOUT_MS  5000      /* 观测位到位超时，最多 5s */
#define B_MOVE_GAP         0.05f     /* 到位判据 (rad) */
#define B_TYPE_TIMEOUT_MS  1500      /* 种类查询超时 */
#define B_VOICE_TIMEOUT_MS 0xFFFFFF  /* 播报等待超时，最大等待（0xFFFFFF≈4.66h，等同不超时） */
#define B_LOOK_RETRY_MAX   30        /* dx,dy 无应答重试上限 (100ms×30≈3s) */

enum GrabBState {
    GRAB_B_IDLE = 0,
    GRAB_B_OBS_MOVE = 1,        /* 发起统一观测位运动 */
    GRAB_B_WAIT_OBS_MOVE = 2,   /* 等到观测位 */
    GRAB_B_DETECT = 3,          /* 开夹爪 + 发种类查询 */
    GRAB_B_WAIT_DETECT = 4,     /* 等种类结果 */
    GRAB_B_LOOK = 5,            /* 查 dx,dy → 判左右/上下 */
    GRAB_B_ALIGN = 6,           /* 慢慢对准：底座转侧角 + dx 微调 */
    GRAB_B_APPROACH = 7,        /* 伸爪：沿对准方向前伸到抓取半径 */
    GRAB_B_WAIT_APPROACH = 8,   /* 等前伸到位 */
    GRAB_B_GRAB_CLOSE = 9,      /* 闭合夹爪 */
    GRAB_B_RETREAT = 10,        /* 沿原方向后退到 0.3 */
    GRAB_B_WAIT_RETREAT = 11,   /* 等后退到位 */
    GRAB_B_RELEASE_MOVE = 12,   /* 移动到放置点 */
    GRAB_B_WAIT_RELEASE = 13,   /* 等放置到位并张开 */
    GRAB_B_PLAY_VOICE = 14,     /* 推播报队列 */
    GRAB_B_WAIT_POSITION = 15,  /* 等播报完成 */
    GRAB_B_DONE = 16,
};

QueueHandle_t grab_b_req;
static SemaphoreHandle_t g_grab_b_done_sem = NULL;

static enum GrabBState gsb = GRAB_B_IDLE;
static int8_t  g_dir = 1;               /* 请求里带的侧向提示：-1 左观测 / +1 右观测（决定观测位底座角） */
static uint8_t g_bfruit_type = 0;       /* 期望种类（暂留，将来按树匹配） */
static uint8_t g_recog_only = 0;        /* 1=只识别+播报，不伸爪抓取 */
static float   g_b_obs_j0 = 0.0f;       /* 本次观测位底座目标角（由 dir 决定左右） */
static struct ObjMessage_t g_bfruit;    /* 检测到的水果 */
static uint32_t g_move_start = 0;       /* 观测运动起始时刻 */
static uint32_t g_voice_start = 0;      /* 播报等待起始时刻 */
static uint8_t g_look_retry  = 0;       /* dx,dy 查询重试计数 */
static bool    g_look_flush  = true;    /* 进入 LOOK 时清旧 dx,dy 数据 */

/* 本次抓取目标：由 dx 判侧角、由 dy 判层高 */
static float g_b_side_angle = 0.0f;
static float g_b_layer_z    = 0.0f;

/* 对准状态：先粗转侧角，再 dx 微调；g_b_grab_base 记录对准后实际底座角，前伸/后退共用 */
static uint8_t g_align_pre   = 0;
static float   g_b_grab_base = 0.0f;

/* 抓取参数，shell `b_grab` 可运行时修改（B区需现场标定） */
float g_b_grab_radius = B_GRAB_RADIUS_DEFAULT;
float g_b_layer_high  = HIGH_GRAB_Z;
float g_b_layer_low   = LOW_GRAB_Z;
float g_b_grab_pitch  = B_GRAB_PITCH_DEFAULT;

static void GrabBIdle(void)
{
    struct GrabBReq_t req;
    if (xQueueReceive(grab_b_req, &req, portMAX_DELAY) != pdTRUE) {
        return;
    }
    g_dir = req.dir;
    g_bfruit_type = req.fruit_type;
    g_recog_only = req.recog_only;
    printf("[GRABB] req dir=%d type=%u recog_only=%u\r\n", g_dir, g_bfruit_type, g_recog_only);
    gsb = GRAB_B_OBS_MOVE;
}

static void GrabBObsMove(void)
{
    /* 统一观测位：直接写关节角，不走 ArmHandle 状态机。
     * 底座角按 dir 分左右（左 +95.5° / 右 -95.5°），其余关节角左右对称。 */
    g_b_obs_j0 = (g_dir < 0) ? B_OBS_J0_LEFT : B_OBS_J0_RIGHT;
    PortSetJointAngle(g_b_obs_j0, B_OBS_J1, B_OBS_J2, B_OBS_J3);
    g_move_start = GetTick_ms();
    gsb = GRAB_B_WAIT_OBS_MOVE;
}

static void GrabBWaitObsMove(void)
{
    /* 轮询各关节实际位置是否到位（read_angle 反映真实位置） */
    bool ok = true;
    if (fabsf(GetJoint(0)->read_angle() - g_b_obs_j0) > B_MOVE_GAP) ok = false;
    if (fabsf(GetJoint(1)->read_angle() - B_OBS_J1) > B_MOVE_GAP) ok = false;
    if (fabsf(GetJoint(2)->read_angle() - B_OBS_J2) > B_MOVE_GAP) ok = false;
    if (fabsf(GetJoint(3)->read_angle() - B_OBS_J3) > B_MOVE_GAP) ok = false;

    if (ok) {
        gsb = GRAB_B_DETECT;
        return;
    }

    if (GetTick_ms() - g_move_start > B_MOVE_TIMEOUT_MS) {
        printf("[GRABB] obs move timeout, proceed anyway\r\n");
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

        /* 无目标 (0xFF) / 无名字：不播报。只识别模式回安全位后结束；抓取模式走 LOOK 用 dx/dy 复核 */
        if (g_bfruit.lable == OBJ_NO_TARGET || g_bfruit.name[0] == '\0') {
            printf("[GRABB] no target, end\r\n");
            gsb = g_recog_only ? GRAB_B_RELEASE_MOVE : GRAB_B_LOOK;
            return;
        }

        g_look_flush = true;   /* 新一次视觉查询，先清旧 dx,dy */
        g_look_retry = 0;
        /* 只识别模式：识别到种类后直接播报，不做对准/伸爪/抓取 */
        gsb = g_recog_only ? GRAB_B_PLAY_VOICE : GRAB_B_LOOK;
    } else {
        /* 超时 / 无目标：不播报，直接结束 */
        printf("[GRABB] TYPE timeout, end\r\n");
        gsb = GRAB_B_DONE;
    }
}

/* 查询 dx,dy：一次判定左右/上下，直接决定抓取侧角与层高 */
static void GrabBLook(void)
{
    struct ObjPositionMessage_t pos;

    /* 首次进入清掉 arm_target_queue 里的旧 dx,dy 数据，再发一次查询 */
    if (g_look_flush) {
        while (xQueueReceive(arm_target_queue, &pos, 0) == pdTRUE) {}
        g_look_flush = false;
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    /* 100ms 超时重发；超限放弃抓取，照常播报结束 */
    if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) != pdTRUE) {
        if (++g_look_retry >= B_LOOK_RETRY_MAX) {
            printf("[GRABB] dxdy timeout ×%d, skip grab\r\n", B_LOOK_RETRY_MAX);
            g_look_retry = 0;
            gsb = GRAB_B_PLAY_VOICE;
            return;
        }
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }
    g_look_retry = 0;

    if (pos.type != 2) {
        return;   /* 不是像素数据，丢弃 */
    }

    int16_t dx = pos.pixel[0];
    int16_t dy = pos.pixel[1];
    printf("[GRABB] K230: dx=%d dy=%d\r\n", dx, dy);

    /* 无检测 (dx=0 且 dy=0)：K230 没识别到果子，放弃抓取 */
    if (dx == 0 && dy == 0) {
        printf("[GRABB] no detect, skip grab\r\n");
        gsb = GRAB_B_PLAY_VOICE;
        return;
    }

    /* 判左右：dx>0 → 右侧(底座 -95.5°)，dx<0 → 左侧(+95.5°)  [符号现场标定] */
    g_b_side_angle = (dx > 0) ? B_SIDE_RIGHT_ANGLE : B_SIDE_LEFT_ANGLE;

    /* 判上下：dy>0 → 上层(HIGH)，dy<0 → 下层(LOW)  [符号现场标定] */
    g_b_layer_z = (dy > 0) ? g_b_layer_high : g_b_layer_low;

    printf("[GRABB] decide: %s / %s (side=%.1f° z=%.3f)\r\n",
           (dx > 0) ? "right" : "left",
           (dy > 0) ? "high" : "low",
           (double)(g_b_side_angle * 180.0f / PI),
           (double)g_b_layer_z);

    g_align_pre = 0;
    g_look_retry = 0;
    gsb = GRAB_B_ALIGN;
}

/* 慢慢对准：先把底座粗转到判出的侧角，再用 dx 反馈逐步微调，直到 |dx| < 阈值 */
static void GrabBAlign(void)
{
    struct ObjPositionMessage_t pos;

    /* 第一步：底座粗转到侧角（观测位在 95.5°，抓取侧角在 ±10.5°，先摆正方向） */
    if (g_align_pre == 0) {
        g_align_pre = 1;
        joint_t* j0 = GetJoint(0);
        j0->write_angle(g_b_side_angle);
        printf("[GRABB] align coarse: base -> %.1f°\r\n",
               (double)(g_b_side_angle * 180.0f / PI));
        vTaskDelay(pdMS_TO_TICKS(400));
        /* 清旧 dx,dy，再发一次查询 */
        while (xQueueReceive(arm_target_queue, &pos, 0) == pdTRUE) {}
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    /* 第二步：dx 反馈微调对准 */
    if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) != pdTRUE) {
        if (++g_look_retry >= B_LOOK_RETRY_MAX) {
            printf("[GRABB] align dxdy timeout ×%d, skip grab\r\n", B_LOOK_RETRY_MAX);
            g_look_retry = 0;
            gsb = GRAB_B_PLAY_VOICE;
            return;
        }
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }
    g_look_retry = 0;

    if (pos.type != 2) {
        return;   /* 不是像素数据，丢弃 */
    }

    int16_t dx = pos.pixel[0];
    printf("[GRABB] align: dx=%d\r\n", dx);

    /* 对准过程中目标消失，放弃抓取 */
    if (dx == 0 && pos.pixel[1] == 0) {
        printf("[GRABB] target lost during align, skip grab\r\n");
        gsb = GRAB_B_PLAY_VOICE;
        return;
    }

    /* 已对准 → 伸爪 */
    if (abs(dx) < B_PIXEL_THRESH) {
        g_b_grab_base = GetJoint(0)->read_angle();
        printf("[GRABB] aligned, base=%.1f°\r\n",
               (double)(g_b_grab_base * 180.0f / PI));
        gsb = GRAB_B_APPROACH;
        return;
    }

    /* 未对准 → 底座微调，再重发查询 */
    joint_t* j0 = GetJoint(0);
    float adj = (dx > 0) ? -B_ALIGN_STEP : B_ALIGN_STEP;
    float new_ang = j0->read_angle() + adj;
    if (new_ang > j0->joint_max) new_ang = j0->joint_max;
    if (new_ang < j0->joint_min) new_ang = j0->joint_min;
    j0->write_angle(new_ang);
    printf("[GRABB] align step: %+.3f -> %.1f°\r\n",
           (double)adj, (double)(new_ang * 180.0f / PI));
    vTaskDelay(pdMS_TO_TICKS(300));
    uint8_t cmd = K230_GET_DXDY;
    xQueueSend(k230_cmd_tx_queue, &cmd, 0);
}

/* 伸爪：沿对准后的底座方向，前伸到抓取半径/层高处 */
static void GrabBApproach(void)
{
    float tx = g_b_grab_radius * cosf(g_b_grab_base);
    float ty = g_b_grab_radius * sinf(g_b_grab_base);
    printf("[GRABB] approach: r=%.3f base=%.1f° -> x=%.3f y=%.3f z=%.3f pitch=%.3f\r\n",
           (double)g_b_grab_radius, (double)(g_b_grab_base * 180.0f / PI),
           (double)tx, (double)ty, (double)g_b_layer_z, (double)g_b_grab_pitch);
    if (ArmReq(tx, ty, g_b_layer_z, g_b_grab_pitch, STRATEGY_NONE_STRATEGY) != 0) {
        printf("[GRABB] approach ArmReq busy, state=%d\r\n", GetArmState());
    }
    gsb = GRAB_B_WAIT_APPROACH;
}

static void GrabBWaitApproach(void)
{
    if (IsArmFree()) {
        gsb = GRAB_B_GRAB_CLOSE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRABB] approach error: %d, skip to voice\r\n", ArmGetError());
        ArmClearError();
        GrabOpen();
        gsb = GRAB_B_PLAY_VOICE;
    }
}

/* 抓到位：闭合夹爪，稍作稳定 */
static void GrabBGrabClose(void)
{
    GrabClose();
    vTaskDelay(pdMS_TO_TICKS(400));
    gsb = GRAB_B_RETREAT;
}

/* 沿原方向（对准后的底座角）后退到 0.3，把果实从枝头拉出 */
static void GrabBRetreat(void)
{
    float tx = B_RETREAT_RADIUS * cosf(g_b_grab_base);
    float ty = B_RETREAT_RADIUS * sinf(g_b_grab_base);
    printf("[GRABB] retreat to r=%.3f (x=%.3f y=%.3f z=%.3f)\r\n",
           (double)B_RETREAT_RADIUS, (double)tx, (double)ty, (double)g_b_layer_z);
    if (ArmReq(tx, ty, g_b_layer_z, g_b_grab_pitch, STRATEGY_NONE_STRATEGY) != 0) {
        printf("[GRABB] retreat ArmReq busy, state=%d\r\n", GetArmState());
    }
    gsb = GRAB_B_WAIT_RETREAT;
}

static void GrabBWaitRetreat(void)
{
    if (IsArmFree()) {
        gsb = GRAB_B_RELEASE_MOVE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRABB] retreat error: %d, skip to release\r\n", ArmGetError());
        ArmClearError();
        gsb = GRAB_B_RELEASE_MOVE;
    }
}

/* 移动到放置点（参考 A/C 区），到位后张开夹爪 */
static void GrabBReleaseMove(void)
{
    printf("[GRABB] move to release (%.3f,%.3f,%.3f)\r\n",
           (double)B_RELEASE_X, (double)B_RELEASE_Y, (double)B_RELEASE_Z);
    if (ArmReq(B_RELEASE_X, B_RELEASE_Y, B_RELEASE_Z, B_RELEASE_PITCH,
               STRATEGY_NONE_STRATEGY) != 0) {
        printf("[GRABB] release ArmReq busy, state=%d\r\n", GetArmState());
    }
    gsb = GRAB_B_WAIT_RELEASE;
}

static void GrabBWaitRelease(void)
{
    /* 只识别模式：此处是"播报后回前方安全位"，到位后直接结束，不再推播报队列 */
    if (IsArmFree()) {
        GrabOpen();
        vTaskDelay(pdMS_TO_TICKS(400));
        gsb = g_recog_only ? GRAB_B_DONE : GRAB_B_PLAY_VOICE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRABB] release error: %d, open anyway\r\n", ArmGetError());
        ArmClearError();
        GrabOpen();
        gsb = g_recog_only ? GRAB_B_DONE : GRAB_B_PLAY_VOICE;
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
        /* 只识别模式：播报完后回前方放置位（与抓取流程一致的导航安全位），再结束 */
        gsb = g_recog_only ? GRAB_B_RELEASE_MOVE : GRAB_B_DONE;
        return;
    }
    if (GetTick_ms() - g_voice_start > B_VOICE_TIMEOUT_MS) {
        printf("[GRABB] voice timeout, force end\r\n");
        Voice_Stop();
        gsb = g_recog_only ? GRAB_B_RELEASE_MOVE : GRAB_B_DONE;
    }
}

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

    static enum GrabBState last_gsb = GRAB_B_IDLE;

    for (;;) {
        if (gsb != last_gsb) {
            printf("[GRABB] state: %d -> %d\r\n", last_gsb, gsb);
            last_gsb = gsb;
        }

        switch (gsb) {
        case GRAB_B_IDLE:             GrabBIdle();           break;
        case GRAB_B_OBS_MOVE:         GrabBObsMove();        break;
        case GRAB_B_WAIT_OBS_MOVE:    GrabBWaitObsMove();    break;
        case GRAB_B_DETECT:           GrabBDetect();         break;
        case GRAB_B_WAIT_DETECT:      GrabBWaitDetect();     break;
        case GRAB_B_LOOK:             GrabBLook();           break;
        case GRAB_B_ALIGN:            GrabBAlign();          break;
        case GRAB_B_APPROACH:         GrabBApproach();       break;
        case GRAB_B_WAIT_APPROACH:    GrabBWaitApproach();   break;
        case GRAB_B_GRAB_CLOSE:       GrabBGrabClose();      break;
        case GRAB_B_RETREAT:          GrabBRetreat();        break;
        case GRAB_B_WAIT_RETREAT:     GrabBWaitRetreat();    break;
        case GRAB_B_RELEASE_MOVE:     GrabBReleaseMove();    break;
        case GRAB_B_WAIT_RELEASE:     GrabBWaitRelease();    break;
        case GRAB_B_PLAY_VOICE:       GrabBPlayVoice();      break;
        case GRAB_B_WAIT_POSITION:    GrabBWaitPosition();   break;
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
