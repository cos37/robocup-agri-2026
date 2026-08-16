#include "grabservice.h"
#include <stdio.h>
#include "arm.h"
#include "arm_port.h"
#include "tim.h"
#include <math.h>
#include "myqueuepack.h"
#include <stdbool.h>
#include "semphr.h"
#include "voice.h"

/* ===== 状态机 ===== */
enum GrabState_e {
    G_IDLE = 0,
    G_DECIDE,            // C 区按二维码结果查询是否抓取
    G_DETECT_MOVE,       // 移动到实测过箱安全位
    G_DETECT_DESCEND,    // 从安全位移动到实测观察位
    G_GET_TYPE,          // 查询水果种类和成熟度
    G_DETECT_LOOK,       // K230 视觉微调
    G_GRAB_WAIT,         // 等待抓取到位
    G_GRAB_CLOSE,        // 闭合夹爪 + 上抬
    G_GRAB_LIFT,         // 抬升
    G_GRAB_LIFT_WAIT,    // 等待抬升
    G_RELEASE_MOVE,      // 移动到释放点
    G_RELEASE_WAIT,      // 等待到达
    G_RELEASE_OPEN,      // 张开夹爪
    G_DONE,              // 本次抓取完成（移动回安全位）
    G_VOICE_WAIT,        // 等待播报完成
};

QueueHandle_t grab_ac_req;
SemaphoreHandle_t g_grab_done_sem = NULL;

static enum GrabState_e g_state = G_IDLE;
static float g_aim[2] = {0};       // 用户请求的目标 x,y
static float g_l_xy = 0.0f;        // 检测时末端在 XY 平面的投影距离
static uint8_t g_vision_retry = 0; // 视觉微调重试计数
static uint8_t g_grab_retry  = 0;  // 抓取整体重试计数
static bool    g_look_flush   = true; // 进入 LOOK 时清队列
static float   g_grab_xy[2]   = {0}; // 抓取时的目标 x,y
static uint8_t g_no_detect_count = 0;   // 连续无检测计数
static struct ObjMessage_t g_fruit;     // 暂存水果种类，供播报
static uint8_t  g_need_decision = 0;    // 本次请求是否先查 decision_queue 决策
static uint8_t  g_decide_retry  = 0;    // 决策重试计数
static uint8_t  g_type_retry    = 0;    // K230 类型查询重试计数
static uint32_t g_voice_wait_enter = 0; // 进入 G_VOICE_WAIT 的时刻(ms)
#define GRAB_MAX_RETRY 3
#define DECIDE_RETRY_MAX 3               // 决策 NO_TARGET 重试上限
#define TYPE_RETRY_MAX    3               // 首次返回无目标时再查询次数
#define TYPE_RETRY_DELAY_MS 300           // 等待 K230 更新识别结果
#define NO_DETECT_THRESH  3              // 连续无检测阈值，触发 pitch 调整
#define VOICE_WAIT_TIMEOUT_MS 10000      // 播报等待超时，超时终止播报

static inline void GetObservePoint(float *x, float *y, float *z, float *pitch)
{
    if (g_need_decision == 0U) {
        *x = A_OBSERVE_X;
        *y = (g_aim[1] < 0.0f) ? -A_OBSERVE_Y_ABS : A_OBSERVE_Y_ABS;
        *z = A_OBSERVE_Z;
        *pitch = A_OBSERVE_PITCH;
    } else {
        *x = C_OBSERVE_X;
        *y = (g_aim[1] < 0.0f) ? -C_OBSERVE_Y_ABS : C_OBSERVE_Y_ABS;
        *z = C_OBSERVE_Z;
        *pitch = C_OBSERVE_PITCH;
    }
}

static inline float GetTempZ(void)
{
    return (g_need_decision == 0U) ? A_TEMP_Z : C_TEMP_Z;
}

static inline float GetTempPitch(void)
{
    return (g_need_decision == 0U) ? A_TEMP_PITCH : C_TEMP_PITCH;
}

static inline float GetRetryPitch(void)
{
    return (g_need_decision == 0U) ? A_RETRY_PITCH : C_RETRY_PITCH;
}

static inline int GetPixelThreshold(void)
{
    return (g_need_decision == 0U) ? A_PIXEL_THRESH : C_PIXEL_THRESH;
}

static inline void GrabOpenByZone(void)
{
    set_servo_angle((g_need_decision == 0U) ?
                    A_GRIP_OPEN_ANGLE : C_GRIP_OPEN_ANGLE);
}

static inline void GrabCloseByZone(void)
{
    set_servo_angle((g_need_decision == 0U) ?
                    A_GRIP_CLOSE_ANGLE : C_GRIP_CLOSE_ANGLE);
}

/* ===== 辅助：发起运动 + 切状态 ===== */
static inline void ArmReqThen(enum GrabState_e next,
                               float x, float y, float z, float pitch,
                               ArmStrategy_t s)
{
    if (ArmReq(x, y, z, pitch, s) != 0) {
        printf("[GRAB] ArmReq busy, state=%d\r\n", GetArmState());
    }
    g_state = next;
}

/* ===== 各阶段实现 ===== */

static void GrabIdle(void)
{
    // IDLE 时阻塞等待，不空转
    struct GrabReq_t req;
    if (xQueueReceive(grab_ac_req, &req, portMAX_DELAY) != pdTRUE) {
        return;
    }

    g_aim[0] = req.x;
    g_aim[1] = req.y;
    g_need_decision = req.need_decision;

    printf("[GRAB] target: x=%.3f y=%.3f decide=%u\r\n",
           g_aim[0], g_aim[1], g_need_decision);

    // 限幅：太远拒绝；A 区过近时仍拉到 0.18m。
    // C 区观察位已实测为 0.13m，不能再被通用限幅改成 0.18m。
    float r = sqrtf(g_aim[0]*g_aim[0] + g_aim[1]*g_aim[1]);
    if (r > 0.45f) {
        printf("[GRAB] target too far (%.3f > 0.45)\r\n", r);
        return;  // 丢弃，保持 IDLE
    }
    if (r < 0.01f) {
        printf("[GRAB] target too close (%.3f)\r\n", r);
        return;
    }
    if (g_need_decision == 0U && r < 0.18f) {
        g_aim[0] *= 0.18f / r;
        g_aim[1] *= 0.18f / r;
    }
    g_l_xy = sqrtf(g_aim[0]*g_aim[0] + g_aim[1]*g_aim[1]);
    g_vision_retry = 0;
    g_grab_retry  = 0;
    g_decide_retry = 0;
    g_type_retry = 0;
    g_voice_wait_enter = 0;
    g_no_detect_count = 0;

    // 机械臂先延伸到目标上方；决策（是否抓）在拿到类型之后再判断
    ArmReqThen(G_DETECT_MOVE,
               g_aim[0], g_aim[1], GetTempZ(), GetTempPitch(),
               STRATEGY_NONE_STRATEGY);
}

static void GrabDecide(void)
{
    struct DecisionMessage_t dec;

    if (xQueueReceive(decision_queue, &dec, pdMS_TO_TICKS(3000)) != pdTRUE) {
        printf("[GRAB] decision timeout, resend CMD5\r\n");
        uint8_t cmd = K230_GET_DECISION;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    printf("[GRAB] decision: 0x%02X\r\n", dec.decision);

    switch (dec.decision) {
    case DECISION_GRAB:
    case DECISION_BAD_GRAB:
        /* 能抓 → 进入视觉微调（机械臂已在目标上方，类型已拿到） */
        g_look_flush = true;
        {
            uint8_t cmd = K230_GET_DXDY;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        }
        g_state = G_DETECT_LOOK;
        return;

    case DECISION_IMMATURE:
    case DECISION_WRONG_TYPE:
    case DECISION_SKIP:
    case DECISION_TASK_DONE:
        printf("[GRAB] skip (0x%02X)\r\n", dec.decision);
        g_state = G_IDLE;   // 回空闲，主循环会通知上层
        return;

    case DECISION_NO_TARGET:
        if (++g_decide_retry >= DECIDE_RETRY_MAX) {
            printf("[GRAB] NO_TARGET ×%d, give up\r\n", DECIDE_RETRY_MAX);
            g_state = G_IDLE;
        } else {
            vTaskDelay(pdMS_TO_TICKS(300));
            uint8_t cmd = K230_GET_DECISION;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        }
        return;

    case DECISION_QR_NOT_READY:
        vTaskDelay(pdMS_TO_TICKS(200));
        {
            uint8_t cmd = K230_GET_DECISION;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        }
        return;

    default:
        printf("[GRAB] unknown decision 0x%02X, skip\r\n", dec.decision);
        g_state = G_IDLE;
        return;
    }
}

static void GrabDetectMove(void)
{
    if (IsArmFree()) {
        float x, y, z, pitch;
        GetObservePoint(&x, &y, &z, &pitch);
        // Arm 原始临时高度到达，下降到原始观察位
        ArmReqThen(G_DETECT_DESCEND,
                   x, y, z, pitch,
                   STRATEGY_NONE_STRATEGY);
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] detect move error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            ArmReq(g_aim[0], g_aim[1], GetTempZ(), GetRetryPitch(),
                   STRATEGY_NONE_STRATEGY);
        } else {
            g_state = G_IDLE;
        }
    }
}

static void GrabDetectDescend(void)
{
    if (IsArmFree()) {
        // 到达观察高度，开夹爪，查询水果种类和成熟度
        GrabOpenByZone();
        vTaskDelay(pdMS_TO_TICKS(400));
        uint8_t cmd = K230_GET_TYPE;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        g_state = G_GET_TYPE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] descend error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            float x, y, z, pitch;
            GetObservePoint(&x, &y, &z, &pitch);
            ArmReq(x, y, z, pitch,
                   STRATEGY_NONE_STRATEGY);
        } else {
            g_state = G_IDLE;
        }
    }
}

static void GrabGetType(void)
{
    if (xQueueReceive(obj_type_queue, &g_fruit,
                      pdMS_TO_TICKS(1500)) == pdTRUE) {

        printf("[GRAB] TYPE: lable=0x%02X name=\"%s\"\r\n",
               g_fruit.lable, g_fruit.name);

        uint8_t lable = g_fruit.lable;

        /* OBJ_NO_TARGET (0xFF)：K230 画面可能刚稳定，短暂等待后重查。
         * 连续多次仍无目标才按原 Arm 逻辑跳过。 */
        if (lable == 0xFF) {
            if (g_type_retry < TYPE_RETRY_MAX) {
                g_type_retry++;
                printf("[GRAB] no target, retry TYPE %u/%u\r\n",
                       g_type_retry, TYPE_RETRY_MAX);
                vTaskDelay(pdMS_TO_TICKS(TYPE_RETRY_DELAY_MS));
                uint8_t cmd = K230_GET_TYPE;
                xQueueSend(k230_cmd_tx_queue, &cmd, 0);
                return;
            }
            g_type_retry = 0;
            printf("[GRAB] no target, skip\r\n");
            ArmReqThen(G_VOICE_WAIT, 0.25f, 0.0f, 0.2f, 0.0f,
                       STRATEGY_NONE_STRATEGY);
            return;
        }
        g_type_retry = 0;

        /* 推到播报队列（有目标才播报） */
        if (grab_c_voice_queue != NULL) {
            xQueueSend(grab_c_voice_queue, &g_fruit, pdMS_TO_TICKS(1));
        }

        /* 未成熟 (0x00)：不抓，移到安全位，等播报完成 */
        if (!(lable & OBJ_RIPE) && !(lable & OBJ_GOOFF)) {
            printf("[GRAB] immature (lable=0x00), skip\r\n");
            ArmReqThen(G_VOICE_WAIT, 0.25f, 0.0f, 0.2f, 0.0f,
                       STRATEGY_NONE_STRATEGY);
            return;
        }

        /* 成熟 (OBJ_RIPE) 或坏果 (OBJ_GOOFF)：继续对齐抓取 */
        printf("[GRAB] %s%s, proceed to align\r\n",
               (lable & OBJ_RIPE) ? "ripe" : "",
               (lable & OBJ_GOOFF) ? "bad" : "");
    } else {
        /* 超时：可能 K230 忙，重试一次后继续 */
        printf("[GRAB] TYPE timeout, proceed anyway\r\n");
        g_fruit.lable = 0;
        g_fruit.name[0] = '\0';
    }

    /* 拿到类型后：C区再问一次是否抓取，A区直接进入视觉微调 */
    if (g_need_decision) {
        uint8_t cmd = K230_GET_DECISION;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        g_state = G_DECIDE;
    } else {
        g_look_flush = true;
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        g_state = G_DETECT_LOOK;
    }
}

static void GrabDetectLook(void)
{
    struct ObjPositionMessage_t pos;

    // 首次进入时清空队列里的旧 K230 数据
    if (g_look_flush) {
        while (xQueueReceive(arm_target_queue, &pos, 0) == pdTRUE) {}
        g_look_flush = false;
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    // 阻塞等待 K230，100ms 超时就重发请求
    if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) != pdTRUE) {
        g_vision_retry++;
        printf("[GRAB] waiting K230... %d\r\n", g_vision_retry);
        uint8_t cmd = 1;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }
    g_vision_retry = 0;

    if (pos.type != 2) {
        printf("[GRAB] K230: wrong type=%d, skip\r\n", pos.type);
        return;  // 不是像素数据，丢弃
    }

    int16_t dx = pos.pixel[0];
    int16_t dy = pos.pixel[1];

    printf("[GRAB] K230: type=%d dx=%d dy=%d\r\n", pos.type, dx, dy);

    // ---- 无检测：dx=0 且 dy=0，说明 K230 没识别到果子 ----
    if (dx == 0 && dy == 0) {
        g_no_detect_count++;
        if (g_no_detect_count >= NO_DETECT_THRESH) {
            g_no_detect_count = 0;
            /* 只使用实测安全的观察姿态，不再自动改变 J4 俯仰角。 */
            printf("[GRAB] no detect %d times, keep observe pitch %.3f\r\n",
                    NO_DETECT_THRESH,
                    GetRetryPitch());
        }
        // 重发 K230 请求
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    // 有检测到果子，重置无检测计数
    g_no_detect_count = 0;

    // X方向对准 → 抓取
    if (abs(dx) < GetPixelThreshold() && dx != 0 && dy != 0) {
        float tx;
        float ty;
        float tz;
        float tpitch;
        if (g_need_decision == 0U) {
            tx = A_GRAB_X;
            ty = (g_aim[1] < 0.0f) ? -A_GRAB_Y_ABS : A_GRAB_Y_ABS;
            tz = A_GRAB_Z;
            tpitch = A_GRAB_PITCH;
        } else {
            float j1_ang = GetJoint(0)->read_angle();
            tx = C_GRAB_RADIUS * cosf(j1_ang);
            ty = C_GRAB_RADIUS * sinf(j1_ang);
            tz = C_GRAB_Z;
            tpitch = C_GRAB_PITCH;
        }
        printf("[GRAB] aligned, move to x=%.3f y=%.3f z=%.3f\r\n",
               tx, ty, tz);
        g_grab_xy[0] = tx;
        g_grab_xy[1] = ty;
        ArmReqThen(G_GRAB_WAIT,
                   tx, ty, tz, tpitch,
                   STRATEGY_NONE_STRATEGY);
        return;
    }

    // 微调 j1（检测到果子但水平未对准）
    joint_t* j1 = GetJoint(0);
    float adj = (dx > 0) ? -0.05f : 0.05f;

    float new_j1 = j1->read_angle() + adj;
    if (new_j1 < j1->joint_min) new_j1 = j1->joint_min;
    if (new_j1 > j1->joint_max) new_j1 = j1->joint_max;
    j1->write_angle(new_j1);
    printf("[GRAB] adjust j1: %+.3f -> %.3f\r\n", adj, new_j1);
    vTaskDelay(pdMS_TO_TICKS(300));

    // 重发 K230 请求
    uint8_t cmd = K230_GET_DXDY;
    xQueueSend(k230_cmd_tx_queue, &cmd, 0);
}

static void GrabWait(void)
{
    if (IsArmFree()) {
        GrabCloseByZone();
        vTaskDelay(pdMS_TO_TICKS(400));
        // 抓完直接用抓取目标坐标抬升，不依赖 FK
        float lift_z = (g_need_decision == 0U) ? A_LIFT_Z : C_LIFT_Z;
        float lift_pitch = (g_need_decision == 0U) ? A_LIFT_PITCH : C_LIFT_PITCH;
        printf("[GRAB] grip done, lift from (%.3f,%.3f) to z=%.3f\r\n",
               g_grab_xy[0], g_grab_xy[1], lift_z);
        ArmReqThen(G_GRAB_LIFT_WAIT,
                   g_grab_xy[0], g_grab_xy[1], lift_z, lift_pitch,
                   STRATEGY_NONE_STRATEGY);
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] grab error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            // 从检测阶段重新开始
            g_vision_retry = 0;
            g_look_flush = true;
            ArmReq(g_aim[0], g_aim[1], GetTempZ(), GetRetryPitch(),
                   STRATEGY_NONE_STRATEGY);
            g_state = G_DETECT_MOVE;
        } else {
            g_state = G_IDLE;
        }
    }
}

static void GrabLiftWait(void)
{
    if (IsArmFree()) {
        g_state = G_RELEASE_MOVE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] lift error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            g_vision_retry = 0;
            g_look_flush = true;
            ArmReq(g_aim[0], g_aim[1], GetTempZ(), GetRetryPitch(),
                   STRATEGY_NONE_STRATEGY);
            g_state = G_DETECT_MOVE;
        } else {
            g_state = G_IDLE;
        }
    }
}

static void GrabReleaseMove(void)
{
    // 移到释放点
    if (g_need_decision == 0U) {
        ArmReqThen(G_RELEASE_WAIT,
                   A_RELEASE_X, A_RELEASE_Y, A_RELEASE_Z, A_RELEASE_PITCH,
                   STRATEGY_NONE_STRATEGY);
    } else {
        ArmReqThen(G_RELEASE_WAIT,
                   C_RELEASE_X, C_RELEASE_Y, C_RELEASE_Z, C_RELEASE_PITCH,
                   STRATEGY_NONE_STRATEGY);
    }
}

static void GrabReleaseWait(void)
{
    if (IsArmFree()) {
        GrabOpenByZone();
        vTaskDelay(pdMS_TO_TICKS(400));
        g_state = G_DONE;
        return;
    }

    /* arm 报错（如 IK 超限），清错继续走 DONE → VOICE_WAIT */
    if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] release_wait arm error: %d, skip to done\r\n", ArmGetError());
        ArmClearError();
        GrabOpenByZone();
        g_state = G_DONE;
    }
}

static void GrabDone(void)
{
    // 回到安全位置，然后等播报完成再通知
    if (g_need_decision == 0U) {
        ArmReqThen(G_VOICE_WAIT,
                   A_HOME_X, A_HOME_Y, A_HOME_Z, A_HOME_PITCH,
                   STRATEGY_NONE_STRATEGY);
    } else {
        ArmReqThen(G_VOICE_WAIT,
                   C_HOME_X, C_HOME_Y, C_HOME_Z, C_HOME_PITCH,
                   STRATEGY_NONE_STRATEGY);
    }
    GrabOpenByZone();
}

static void GrabVoiceWait(void)
{
    uint32_t now = GetTick_ms();
    if (g_voice_wait_enter == 0) {
        g_voice_wait_enter = now;   // 首次进入记录起始时刻
    }

    /* 机械臂到达目标位 且 播报完成 → 通知上层 */
    if (IsArmFree() && Voice_IsAnnounceDone()) {
        g_voice_wait_enter = 0;
        g_state = G_IDLE;
        return;
    }

    /* 10s 超时保护：终止播报，强制结束，避免卡死 */
    if (now - g_voice_wait_enter > VOICE_WAIT_TIMEOUT_MS) {
        printf("[GRAB] voice_wait timeout %dms, stop announce\r\n",
               VOICE_WAIT_TIMEOUT_MS);
        Voice_Stop();
        g_voice_wait_enter = 0;
        g_state = G_IDLE;
        return;
    }

    /* 如果机械臂出错（如 IK 超限），清除错误后直接结束 */
    if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] voice_wait arm error: %d, force idle\r\n", ArmGetError());
        ArmClearError();
        g_voice_wait_enter = 0;
        g_state = G_IDLE;
    }
}

/* ===== 主任务 ===== */
void GrabACTask(void* param)
{
    grab_ac_req = xQueueCreate(1, sizeof(struct GrabReq_t));
    if (grab_ac_req == NULL) {
        while (1) {
            printf("[GRAB] queue create failed!\r\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    static uint32_t hb_tick = 0;
    static enum GrabState_e last_state = G_IDLE;

    for (;;) {
        // 状态变化时打印
        if (g_state != last_state) {
            printf("[GRAB] state: %d -> %d\r\n", last_state, g_state);
            // 从非 IDLE 回到 IDLE：通知等待者
            if (g_state == G_IDLE && last_state != G_IDLE) {
                xSemaphoreGive(g_grab_done_sem);
                printf("[GRAB] notify: grab cycle complete\r\n");
            }
            last_state = g_state;
        }
        // 心跳：卡在同一状态超 3 秒告警
        if (GetTick_ms() - hb_tick > 3000) {
            hb_tick = GetTick_ms();
            printf("[GRAB] heartbeat state=%d arm_state=%d arm_err=%d retry=%d\r\n",
                   g_state, GetArmState(), ArmGetError(), g_vision_retry);
        }

        switch (g_state) {
        case G_IDLE:           GrabIdle();          break;
        case G_DECIDE:         GrabDecide();        break;
        case G_DETECT_MOVE:    GrabDetectMove();    break;
        case G_DETECT_DESCEND: GrabDetectDescend(); break;
        case G_GET_TYPE:      GrabGetType();       break;
        case G_DETECT_LOOK:    GrabDetectLook();    break;
        case G_GRAB_WAIT:      GrabWait();          break;
        case G_GRAB_LIFT_WAIT: GrabLiftWait();      break;
        case G_RELEASE_MOVE:   GrabReleaseMove();   break;
        case G_RELEASE_WAIT:   GrabReleaseWait();   break;
        case G_DONE:           GrabDone();          break;
        case G_VOICE_WAIT:     GrabVoiceWait();     break;
        default:               g_state = G_IDLE;    break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void CreateGrabACTask(UBaseType_t priority, UBaseType_t stack_size)
{
    g_grab_done_sem = xSemaphoreCreateBinary();
    if (g_grab_done_sem == NULL) {
        printf("[GRAB] semaphore create failed!\r\n");
    }
    xTaskCreate(GrabACTask, "GrabAC", stack_size, NULL, priority, NULL);
}

void GrabNotifyWait(uint32_t timeout_ms)
{
    if (g_grab_done_sem != NULL) {
        xSemaphoreTake(g_grab_done_sem, timeout_ms);
    }
}
