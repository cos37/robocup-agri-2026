#include "grabservice.h"
#include <stdio.h>
#include "arm.h"
#include "arm_port.h"
#include "tim.h"
#include <math.h>
#include "myqueuepack.h"
#include "voice.h"
#include "chass.h"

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

/* 抓取 / 后退 / 放置 */
#define B_GRAB_RADIUS_DEFAULT 0.393f      /* 抓取半径 (m)，shell `b_grab radius` 可改 */
#define B_RETREAT_RADIUS      0.30f       /* 抓取后沿原方向后退半径 (m) */
#define B_GRAB_PITCH_DEFAULT  0.0f        /* 抓取姿态 (rad) */

/* 对准策略：底盘前后微调 dx，机械臂高度对 dy（目标 +50，摄像头在爪子上方）。
 * 摄像头在爪子上方 → 爪子与果实同高时 dy≈+50。 */
#define B_DX_THRESH       50     /* dx 对准阈值 (px) */
#define B_DY_TARGET       50     /* dy 目标 (px) */
#define B_DY_THRESH       50     /* dy 对准容差 (px) */
#define B_DX_STEP         0.02f  /* 每次底盘前后微调步长 (m) */
#define B_DZ_STEP         0.01f  /* 每次机械臂高度微调步长 (m) */
#define B_ALIGN_MAX_ITER  6      /* 每轮对准微调上限 */
#define B_CHASS_SETTLE_MS 250    /* 底盘微调后稳定等待 (ms) */
#define B_DZ_STEP_SIGN    (-1)   /* dy>目标 下降(-1) / 抬升(+1)，需实测标定符号 */

/* 面积→半径反解：同一果实物距越远像素面积越小，r = k / sqrt(area)，k 现场标定 */
#define B_RADIUS_MIN              0.30f  /* 抓取半径下限 (m) */
#define B_RADIUS_MAX              0.45f  /* 抓取半径上限 (m) */
#define B_RADIUS_AREA_GAIN_DEFAULT 40.0f /* k (m·px)，r = k/sqrt(area) */
#define B_AREA_MIN                100    /* 面积下限 (px²)，低于视为无有效目标 */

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
    GRAB_B_LOOK = 5,            /* 查 dx,dy → 进入对准循环 */
    GRAB_B_ALIGN = 6,           /* 对准：底盘前后微调 dx + 机械臂高度对 dy */
    GRAB_B_APPROACH = 7,        /* 伸爪：沿观测底座方向前伸到反解半径 */
    GRAB_B_WAIT_APPROACH = 8,   /* 等前伸到位 */
    GRAB_B_GRAB_CLOSE = 9,      /* 闭合夹爪 */
    GRAB_B_RETREAT = 10,        /* 沿原方向后退到 0.3 */
    GRAB_B_WAIT_RETREAT = 11,   /* 等后退到位 */
    GRAB_B_RELEASE_MOVE = 12,   /* 移动到放置点 */
    GRAB_B_WAIT_RELEASE = 13,   /* 等放置到位并张开 */
    GRAB_B_PLAY_VOICE = 14,     /* 推播报队列 */
    GRAB_B_WAIT_POSITION = 15,  /* 等播报完成 */
    GRAB_B_DONE = 16,
    GRAB_B_ALIGN_MOVE_WAIT = 17,   /* 等底盘微调稳定后重查 dx/dy */
    GRAB_B_ALIGN_HEIGHT_WAIT = 18, /* 等机械臂高度到位后重查 dx/dy */
    GRAB_B_ALIGN_AREA_WAIT = 19,   /* 等面积应答，反解半径后前伸 */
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

/* 对准状态：g_b_grab_base 记录对准后实际底座角（=观测位底座角），前伸/后退共用 */
static float g_b_grab_base = 0.0f;
static float g_b_radius    = 0.0f;  /* 面积反解出的抓取半径 */

/* 对准过程的机械臂基准（观测位 FK）：高度对 dy 时保持 x/y/pitch 不变 */
static float g_align_x     = 0.0f;
static float g_align_y     = 0.0f;
static float g_align_z     = 0.0f;
static float g_align_pitch = 0.0f;

/* 对准迭代计数与底盘微调计时 */
static uint8_t  g_dx_iter          = 0;
static uint8_t  g_dy_iter          = 0;
static uint8_t  g_area_retry       = 0;
static uint32_t g_chass_move_tick  = 0;

/* 抓取参数，shell `b_grab` 可运行时修改（B区需现场标定） */
float g_b_grab_radius = B_GRAB_RADIUS_DEFAULT;
float g_b_layer_high  = HIGH_GRAB_Z;
float g_b_layer_low   = LOW_GRAB_Z;
float g_b_grab_pitch  = B_GRAB_PITCH_DEFAULT;
/* B区 面积→半径系数 k (m·px)，r = k/sqrt(area)，shell `b_grab areagain` 可改（现场标定） */
float g_b_radius_area_gain = B_RADIUS_AREA_GAIN_DEFAULT;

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

/* 查 dx,dy 后进入对准循环（底盘对 dx、机械臂高度对 dy） */
static void GrabBLook(void)
{
    struct ObjPositionMessage_t pos;

    /* 首次进入清掉 arm_target_queue 里的旧 dx,dy 数据，算观测位 FK 作为对准基准，再发一次查询 */
    if (g_look_flush) {
        while (xQueueReceive(arm_target_queue, &pos, 0) == pdTRUE) {}
        g_look_flush = false;
        g_dx_iter = 0;
        g_dy_iter = 0;
        ArmFK(g_b_obs_j0, B_OBS_J1, B_OBS_J2, B_OBS_J3,
              &g_align_x, &g_align_y, &g_align_z, &g_align_pitch);
        printf("[GRABB] obs FK: x=%.3f y=%.3f z=%.3f pitch=%.3f\r\n",
               (double)g_align_x, (double)g_align_y,
               (double)g_align_z, (double)g_align_pitch);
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

    /* 有目标 → 进入对准循环 */
    gsb = GRAB_B_ALIGN;
}

/* 对准：底盘前后微调 dx、机械臂高度对 dy（目标 +50），对准后查面积反解半径前伸 */
static void GrabBAlign(void)
{
    struct ObjPositionMessage_t pos;

    /* 100ms 超时重发；超限放弃抓取 */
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
    int16_t dy = pos.pixel[1];
    printf("[GRABB] align: dx=%d dy=%d\r\n", dx, dy);

    /* 对准过程中目标消失，放弃抓取 */
    if (dx == 0 && dy == 0) {
        printf("[GRABB] target lost during align, skip grab\r\n");
        gsb = GRAB_B_PLAY_VOICE;
        return;
    }

    /* 1) dx 未对准：底盘沿走廊方向前后微调，保持观测侧向距离不变 */
    if (abs(dx) >= B_DX_THRESH && g_dx_iter < B_ALIGN_MAX_ITER) {
        g_dx_iter++;
        /* dx>0 时底盘前进方向符号：左观测(+Y) 前进 / 右观测(-Y) 后退（现场标定） */
        float dx_sign = (g_dir < 0) ? 1.0f : -1.0f;
        float step = ((dx > 0) ? 1.0f : -1.0f) * B_DX_STEP * dx_sign;
        ChassPositioMove(step);
        g_chass_move_tick = GetTick_ms();
        printf("[GRABB] align dx=%d -> chass %+.3f m (%d/%d)\r\n",
               dx, (double)step, g_dx_iter, B_ALIGN_MAX_ITER);
        gsb = GRAB_B_ALIGN_MOVE_WAIT;
        return;
    }

    /* 2) dy 未对准：机械臂高度（世界 Z）微调，目标 dy≈+50（摄像头在爪子上方） */
    if (abs(dy - B_DY_TARGET) >= B_DY_THRESH && g_dy_iter < B_ALIGN_MAX_ITER) {
        g_dy_iter++;
        float dz = ((dy > B_DY_TARGET) ? 1.0f : -1.0f) * B_DZ_STEP * (float)B_DZ_STEP_SIGN;
        g_align_z += dz;
        if (ArmReq(g_align_x, g_align_y, g_align_z, g_align_pitch,
                   STRATEGY_NONE_STRATEGY) != 0) {
            printf("[GRABB] align height ArmReq busy, state=%d\r\n", GetArmState());
        }
        printf("[GRABB] align dy=%d -> arm z %+.3f m (%d/%d)\r\n",
               dy, (double)dz, g_dy_iter, B_ALIGN_MAX_ITER);
        gsb = GRAB_B_ALIGN_HEIGHT_WAIT;
        return;
    }

    /* 3) dx/dy 已对准：发一次面积查询，反解物距后前伸 */
    g_area_retry = 0;
    {
        int32_t stale;
        while (xQueueReceive(area_queue, &stale, 0) == pdTRUE) {}
    }
    {
        uint8_t cmd = K230_GET_AREA;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
    }
    printf("[GRABB] aligned dx=%d dy=%d, query area\r\n", dx, dy);
    gsb = GRAB_B_ALIGN_AREA_WAIT;
}

/* 底盘微调后等待稳定，再重查 dx/dy */
static void GrabBAlignMoveWait(void)
{
    if (GetTick_ms() - g_chass_move_tick >= B_CHASS_SETTLE_MS) {
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        gsb = GRAB_B_ALIGN;
    }
}

/* 机械臂高度到位后重查 dx/dy */
static void GrabBAlignHeightWait(void)
{
    if (IsArmFree()) {
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        gsb = GRAB_B_ALIGN;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRABB] align height error: %d, skip grab\r\n", ArmGetError());
        ArmClearError();
        gsb = GRAB_B_PLAY_VOICE;
    }
}

/* 等面积应答，反解半径后前伸 */
static void GrabBAlignAreaWait(void)
{
    int32_t area = 0;

    if (xQueueReceive(area_queue, &area, pdMS_TO_TICKS(100)) != pdTRUE) {
        if (++g_area_retry >= B_LOOK_RETRY_MAX) {
            printf("[GRABB] area timeout ×%d, skip grab\r\n", B_LOOK_RETRY_MAX);
            gsb = GRAB_B_PLAY_VOICE;
            return;
        }
        uint8_t cmd = K230_GET_AREA;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }
    g_area_retry = 0;

    if (area < B_AREA_MIN) {
        printf("[GRABB] area too small (%ld), skip grab\r\n", (long)area);
        gsb = GRAB_B_PLAY_VOICE;
        return;
    }

    float radius = g_b_radius_area_gain / sqrtf((float)area);
    if (radius < B_RADIUS_MIN) radius = B_RADIUS_MIN;
    if (radius > B_RADIUS_MAX) radius = B_RADIUS_MAX;
    g_b_grab_base = g_b_obs_j0;
    g_b_radius = radius;
    printf("[GRABB] area=%ld radius=%.3f z=%.3f\r\n",
           (long)area, (double)radius, (double)g_align_z);
    gsb = GRAB_B_APPROACH;
}

/* 伸爪：沿观测底座方向，前伸到 dy 反解出的抓取半径/对准高度处 */
static void GrabBApproach(void)
{
    float tx = g_b_radius * cosf(g_b_grab_base);
    float ty = g_b_radius * sinf(g_b_grab_base);
    printf("[GRABB] approach: r=%.3f base=%.1f° -> x=%.3f y=%.3f z=%.3f pitch=%.3f\r\n",
           (double)g_b_radius, (double)(g_b_grab_base * 180.0f / PI),
           (double)tx, (double)ty, (double)g_align_z, (double)g_b_grab_pitch);
    if (ArmReq(tx, ty, g_align_z, g_b_grab_pitch, STRATEGY_NONE_STRATEGY) != 0) {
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

/* 沿原方向（观测底座角）后退到 0.3，把果实从枝头拉出 */
static void GrabBRetreat(void)
{
    float tx = B_RETREAT_RADIUS * cosf(g_b_grab_base);
    float ty = B_RETREAT_RADIUS * sinf(g_b_grab_base);
    printf("[GRABB] retreat to r=%.3f (x=%.3f y=%.3f z=%.3f)\r\n",
           (double)B_RETREAT_RADIUS, (double)tx, (double)ty, (double)g_align_z);
    if (ArmReq(tx, ty, g_align_z, g_b_grab_pitch, STRATEGY_NONE_STRATEGY) != 0) {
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
        case GRAB_B_ALIGN_MOVE_WAIT:   GrabBAlignMoveWait();   break;
        case GRAB_B_ALIGN_HEIGHT_WAIT: GrabBAlignHeightWait(); break;
        case GRAB_B_ALIGN_AREA_WAIT:   GrabBAlignAreaWait();   break;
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
