#include "grabservice.h"
#include <stdio.h>
#include "arm.h"
#include "arm_port.h"
#include "tim.h"
#include <math.h>
#include "myqueuepack.h"

/* ===== 常量配置 ===== */
#define DETECT_Z       0.20f    // 观察高度 (base 系)
#define GRAB_Z        -0.12f    // 抓取高度
#define RELEASE_Z      0.10f    // 释放高度
#define GRAB_PITCH     0.7853f  // 观察/抓取姿态 (45°)
#define APPROACH_DIST  0.12f    // 对准后沿工具方向前伸距离 (m)，待视觉深度后替换
#define SAFE_Z         0.10f    // 安全高度
#define PIXEL_THRESH   50       // 像素对准阈值

/* ===== 状态机 ===== */
enum GrabState_e {
    G_IDLE = 0,
    G_DETECT_MOVE,       // 移动到检测点上方
    G_DETECT_WAIT,       // 等待到达 + 视觉对准
    G_DETECT_LOOK,       // K230 视觉微调
    G_GRAB_APPROACH,     // 向前伸出抓取
    G_GRAB_WAIT,         // 等待到达
    G_GRAB_CLOSE,        // 闭合夹爪 + 上抬
    G_GRAB_LIFT,         // 抬升
    G_GRAB_LIFT_WAIT,    // 等待抬升
    G_RELEASE_MOVE,      // 移动到释放点
    G_RELEASE_WAIT,      // 等待到达
    G_RELEASE_OPEN,      // 张开夹爪
    G_DONE,              // 本次抓取完成
};

QueueHandle_t grab_ac_req;

static enum GrabState_e g_state = G_IDLE;
static float g_aim[2] = {0};       // 用户请求的目标 x,y
static float g_l_xy = 0.0f;        // 检测时末端在 XY 平面的投影距离
static uint8_t g_vision_retry = 0; // 视觉重试计数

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
    if (xQueueReceive(grab_ac_req, &g_aim[0], portMAX_DELAY) != pdTRUE) {
        return;
    }

    printf("[GRAB] target: x=%.3f y=%.3f\r\n", g_aim[0], g_aim[1]);

    // 限幅：太远拒绝，太近拉到 0.18m
    float r = sqrtf(g_aim[0]*g_aim[0] + g_aim[1]*g_aim[1]);
    if (r > 0.45f) {
        printf("[GRAB] target too far (%.3f > 0.45)\r\n", r);
        return;  // 丢弃，保持 IDLE
    }
    if (r < 0.18f) {
        g_aim[0] *= 0.18f / r;
        g_aim[1] *= 0.18f / r;
    }
    g_l_xy = sqrtf(g_aim[0]*g_aim[0] + g_aim[1]*g_aim[1]);
    g_vision_retry = 0;

    ArmReqThen(G_DETECT_MOVE,
               g_aim[0], g_aim[1], DETECT_Z, GRAB_PITCH,
               STRATEGY_NONE_STRATEGY);
}

static void GrabDetectMove(void)
{
    if (IsArmFree()) {
        // 到位，发视觉请求
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        g_state = G_DETECT_LOOK;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] detect move error: %d\r\n", ArmGetError());
        ArmClearError();
        g_state = G_IDLE;
    }
}

static void GrabDetectLook(void)
{
    // 超时保护：K230 一直不响应就放弃
    g_vision_retry++;
    if (g_vision_retry > 50) {   // 50 * 20ms = 1 秒超时
        printf("[GRAB] K230 no response timeout\r\n");
        g_state = G_IDLE;
        return;
    }

    struct ObjPositionMessage_t pos;
    if (xQueueReceive(k230_message_rx_queue, &pos, 0) != pdTRUE) {
        return;  // 还没收到，继续等
    }

    // 收到数据，重置重试计数
    g_vision_retry = 0;

    int16_t dx = pos.pixel[0];
    int16_t dy = pos.pixel[1];

    printf("[GRAB] K230: dx=%d dy=%d\r\n", dx, dy);

    // 两个方向都在阈值内 → 对准了，前伸抓取
    if (abs(dx) < PIXEL_THRESH && abs(dy) < PIXEL_THRESH) {
        printf("[GRAB] aligned, approach %.3fm\r\n", APPROACH_DIST);
        g_state = G_GRAB_APPROACH;
        return;
    }

    // dx 大 → 微调 j1（底座旋转）
    if (abs(dx) >= PIXEL_THRESH) {
        joint_t* j1 = GetJoint(0);
        float adj = (dx > 0) ? -0.05f : 0.05f;
        float new_j1 = j1->read_angle() + adj;
        if (new_j1 < j1->joint_min) new_j1 = j1->joint_min;
        if (new_j1 > j1->joint_max) new_j1 = j1->joint_max;
        j1->write_angle(new_j1);
        printf("[GRAB] adjust j1: %+.3f -> %.3f\r\n", adj, new_j1);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    // dy 大 → 微调 j4（末端俯仰）
    if (abs(dy) >= PIXEL_THRESH) {
        joint_t* j4 = GetJoint(3);
        float adj = (dy > 0) ? 0.05f : -0.05f;
        float new_j4 = j4->read_angle() + adj;
        if (new_j4 < j4->joint_min) new_j4 = j4->joint_min;
        if (new_j4 > j4->joint_max) new_j4 = j4->joint_max;
        j4->write_angle(new_j4);
        printf("[GRAB] adjust j4: %+.3f -> %.3f\r\n", adj, new_j4);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    // 重发 K230 请求
    uint8_t cmd = K230_GET_DXDY;
    xQueueSend(k230_cmd_tx_queue, &cmd, 0);
}

static void GrabApproach(void)
{
    // 沿工具 Z 方向伸出 APPROACH_DIST
    if (ArmMoveRel(0, 0, APPROACH_DIST, STRATEGY_NONE_STRATEGY) == 0) {
        g_state = G_GRAB_WAIT;
    }
}

static void GrabWait(void)
{
    if (IsArmFree()) {
        GrabClose();
        vTaskDelay(pdMS_TO_TICKS(400));
        // 抓完上抬
        float cur_x, cur_y, cur_z, cur_p;
        ArmFK(GetJoint(0)->read_angle(), GetJoint(1)->read_angle(),
              GetJoint(2)->read_angle(), GetJoint(3)->read_angle(),
              &cur_x, &cur_y, &cur_z, &cur_p);
        ArmReqThen(G_GRAB_LIFT_WAIT,
                   cur_x, cur_y, SAFE_Z, cur_p,
                   STRATEGY_NONE_STRATEGY);
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] grab error: %d\r\n", ArmGetError());
        ArmClearError();
        g_state = G_IDLE;
    }
}

static void GrabLiftWait(void)
{
    if (IsArmFree()) {
        // 抬升完成，送去释放
        g_state = G_RELEASE_MOVE;
    }
}

static void GrabReleaseMove(void)
{
    // 移到释放点：从前方向后拉，抬到释放高度
    float j1_ang = GetJoint(0)->read_angle();
    float rx = -0.20f * cosf(j1_ang);
    float ry = -0.20f * sinf(j1_ang);
    ArmReqThen(G_RELEASE_WAIT,
               rx, ry, RELEASE_Z, GRAB_PITCH,
               STRATEGY_NONE_STRATEGY);
}

static void GrabReleaseWait(void)
{
    if (IsArmFree()) {
        GrabOpen();
        vTaskDelay(pdMS_TO_TICKS(400));
        g_state = G_DONE;
    }
}

static void GrabDone(void)
{
    // 回到安全位置
    ArmReqThen(G_IDLE, 0.20f, 0.0f, SAFE_Z, 0.0f, STRATEGY_NONE_STRATEGY);
    GrabClose();
}

/* ===== 主任务 ===== */
void GrabACTask(void* param)
{
    grab_ac_req = xQueueCreate(1, sizeof(float[2]));
    if (grab_ac_req == NULL) {
        while (1) {
            printf("[GRAB] queue create failed!\r\n");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    static uint32_t hb_tick = 0;
    static enum GrabState_e last_state = 99;

    for (;;) {
        // 状态变化时打印
        if (g_state != last_state) {
            printf("[GRAB] state: %d -> %d\r\n", last_state, g_state);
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
        case G_DETECT_MOVE:    GrabDetectMove();    break;
        case G_DETECT_LOOK:    GrabDetectLook();    break;
        case G_GRAB_APPROACH:  GrabApproach();      break;
        case G_GRAB_WAIT:      GrabWait();          break;
        case G_GRAB_LIFT_WAIT: GrabLiftWait();      break;
        case G_RELEASE_MOVE:   GrabReleaseMove();   break;
        case G_RELEASE_WAIT:   GrabReleaseWait();   break;
        case G_DONE:           GrabDone();          break;
        default:               g_state = G_IDLE;    break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void CreateGrabACTask(UBaseType_t priority, UBaseType_t stack_size)
{
    xTaskCreate(GrabACTask, "GrabAC", stack_size, NULL, priority, NULL);
}
