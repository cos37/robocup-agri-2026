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

/* ===== 常量配置 ===== */
/* Settling times in ms: preserve grip/release safety; tune after bench tests. */
#define GRAB_CAMERA_SETTLE_MS  250
#define GRAB_GRIP_SETTLE_MS    400
#define GRAB_OPEN_SETTLE_MS    400
#define DETECT_Z       0.20f    // 观察高度 (base 系)
#define TEMP_Z         0.25f    // 临时高度 (base 系)
#define GRAB_Z        0.04f    // 抓取高度
#define RELEASE_Z      0.2f    // 释放高度
#define DETECT_PITCH     1.0472f  // A区观察姿态 (60°)
#define DETECT_PITCH_C   0.3732f  // C区观察姿态 (23°)
#define GRAB_RADIUS_A    0.42f    // A区抓取半径 (m)
#define GRAB_RADIUS_C    0.37f    // C区抓取半径 (m)
#define DETECT_Z_C     0.04f    // C区最终观察高度 (base 系)，低于 A 区
#define RELEASE_PITCH  1.0472f  // 释放姿态 (60°)     
#define GRAB_PITCH    0.0f     // 抓取姿态 (水平)
#define APPROACH_DIST  0.12f    // 对准后沿工具方向前伸距离 (m)，待视觉深度后替换
#define SAFE_Z         0.22f    // 安全高度
#define PIXEL_THRESH   100      // X方向像素对准阈值
#define RADIUS_MIN      0.30f   // 抓取半径下限 (m)，距离不能小于 0.3
#define RADIUS_MAX      0.45f   // 抓取半径上限 (m)
#define RADIUS_DY_FAR   (100.0f) // C区 dy 最远参考点，对应 RADIUS_MAX
#define RADIUS_DY_NEAR  -1.0f  // C区 dy 最近参考点，对应 RADIUS_MIN
#define BAD_RELEASE_ROT 0.5236f // 坏果移除：J0 在释放位基础上旋转 30° (rad)

/* ===== 状态机 ===== */
enum GrabState_e {
    G_IDLE = 0,
    G_DECIDE,            // 已弃用：C区改用 MCU 侧 fruit_type 匹配，不再查 decision_queue
    G_DETECT_MOVE,       // 移动到临时高度 TEMP_Z
    G_DETECT_DESCEND,    // 下降到最终观察高度（A区 DETECT_Z / C区 DETECT_Z_C）
    G_DETECT_DESCEND_C,  // C区：先降到 0.2 中间高度，再降到最终观察高度
    G_GET_TYPE,          // 查询水果种类和成熟度
    G_DETECT_LOOK,       // K230 视觉微调
    G_GRAB_WAIT,         // 等待抓取到位
    G_GRAB_CLOSE,        // 闭合夹爪 + 上抬
    G_GRAB_LIFT,         // 抬升
    G_GRAB_LIFT_WAIT,    // 等待抬升
    G_RELEASE_MOVE,      // 移动到释放点
    G_RELEASE_WAIT,      // 等待到达
    G_RELEASE_OPEN,      // 张开夹爪
    G_BAD_RELEASE_ROTATE, // 坏果：抓取后不抬升，先旋转 J0 移除
    G_BAD_RELEASE_OPEN,   // 坏果：旋转稳定后释放爪子
    G_BAD_LIFT_WAIT,      // 坏果：释放后抬升
    G_LIFT_HOME,          // 跳过抓取：先抬升到安全高度，再回安全位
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
static uint8_t g_pitch_adj_step = 0;    // pitch 调整步数 (0=未调整)
static struct ObjMessage_t g_fruit;     // 暂存水果种类，供播报
static uint8_t  g_need_decision = 0;    // 1=C区按种类匹配，0=A区直接抓
static uint8_t  g_fruit_type = 0;       // 期望水果种类 (FRUIT_*)，仅 C区有效
static uint8_t  g_mature_only = 0;      // 1=只抓成熟(ripe)，跳过坏果
static uint8_t  g_decide_retry  = 0;    // 决策重试计数
static uint32_t g_voice_wait_enter = 0; // 进入 G_VOICE_WAIT 的时刻(ms)
static uint8_t  g_swing_step = 0;       // 无目标时 J0 摆动步数（0=未开始）
static float    g_j0_swing_ref = 0.0f;  // 进入摆动时的 J0 参考角
static uint8_t  g_is_bad = 0;           // 1=本次抓到坏果，释放时旋转 J0 移除
uint8_t g_force_bad = 0;                // 调试：=1 强制本次按坏果处理（走移除流程），shell `force_bad` 可改
float g_radius_dy_gain = (RADIUS_MAX - RADIUS_MIN) / (RADIUS_DY_NEAR - RADIUS_DY_FAR); // C区 dy→半径斜率 (m/px)，shell `radius_gain` 可改
/* 按水果种类分别计数（A区+C区 累加）。下标 = FRUIT code - FRUIT_APPLE：
 * 0=苹果 1=梨 2=南瓜 3=辣椒 4=西红柿 5=洋葱 */
static uint8_t  g_fruit_count[6] = {0};
#define GRAB_MAX_RETRY 3
#define DECIDE_RETRY_MAX 5               // 决策重试总上限（含 timeout / QR_NOT_READY / NO_TARGET）
#define NO_DETECT_THRESH  3              // 连续无检测阈值，触发 pitch 调整
#define VISION_RETRY_MAX  30             // K230 无应答重试上限（100ms×30≈3s）
#define PITCH_ADJ_MAX     4              // 无检测时 pitch 调整步数上限
#define VOICE_WAIT_TIMEOUT_MS 10000      // 播报等待超时，超时终止播报

/* J0 无目标摆动搜索：以参考角为中心、先逆时针后顺时针交替扫，幅度由大到小，正反两向都覆盖 */
#define SWING_MAX_STEPS   10
static const float SWING_ANGLES[SWING_MAX_STEPS] = {
    -0.6f, 0.6f, -0.45f, 0.45f, -0.3f, 0.3f, -0.15f, 0.15f, -0.08f, 0.08f
};

/* 按 A/C 区返回观察 pitch 与抓取半径 */
static inline float CurDetectPitch(void)
{
    return g_need_decision ? DETECT_PITCH_C : DETECT_PITCH;
}
static inline float CurGrabRadius(void)
{
    return g_need_decision ? GRAB_RADIUS_C : GRAB_RADIUS_A;
}
static inline float CurDetectZ(void)
{
    return g_need_decision ? DETECT_Z_C : DETECT_Z;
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

/* 跳过抓取：先抬升再回安全位（定义在下方，GrabGetType 之前用到，需前置声明） */
static void GrabSkipLift(void);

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
    g_fruit_type = req.fruit_type;
    g_mature_only = req.mature_only;

    printf("[GRAB] target: x=%.3f y=%.3f decide=%u type=%u mature_only=%u\r\n",
           g_aim[0], g_aim[1], g_need_decision, g_fruit_type, g_mature_only);

    // 限幅：太远拒绝，太近拉到 0.18m
    float r = sqrtf(g_aim[0]*g_aim[0] + g_aim[1]*g_aim[1]);
    if (r > 0.45f) {
        printf("[GRAB] target too far (%.3f > 0.45)\r\n", r);
        // 丢弃请求但也要通知等待者，否则上层 GrabNotifyWait 会永久阻塞
        if (g_grab_done_sem != NULL) {
            xSemaphoreGive(g_grab_done_sem);
        }
        return;  // 丢弃，保持 IDLE
    }
    if (r < 0.18f) {
        g_aim[0] *= 0.18f / r;
        g_aim[1] *= 0.18f / r;
    }
    g_l_xy = sqrtf(g_aim[0]*g_aim[0] + g_aim[1]*g_aim[1]);
    g_vision_retry = 0;
    g_grab_retry  = 0;
    g_decide_retry = 0;
    g_voice_wait_enter = 0;
    g_no_detect_count = 0;
    g_pitch_adj_step  = 0;
    g_swing_step = 0;
    g_is_bad = 0;

    // 机械臂先延伸到目标上方；决策（是否抓）在拿到类型之后再判断
    ArmReqThen(G_DETECT_MOVE,
               g_aim[0], g_aim[1], TEMP_Z, GRAB_PITCH,
               STRATEGY_NONE_STRATEGY);
}

static void GrabDecide(void)
{
    struct DecisionMessage_t dec;

    if (xQueueReceive(decision_queue, &dec, pdMS_TO_TICKS(3000)) != pdTRUE) {
        if (++g_decide_retry >= DECIDE_RETRY_MAX) {
            printf("[GRAB] decision timeout ×%d, give up\r\n", DECIDE_RETRY_MAX);
            g_state = G_IDLE;
            return;
        }
        printf("[GRAB] decision timeout, resend CMD5 (%d/%d)\r\n",
               g_decide_retry, DECIDE_RETRY_MAX);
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
        if (++g_decide_retry >= DECIDE_RETRY_MAX) {
            printf("[GRAB] QR_NOT_READY ×%d, give up\r\n", DECIDE_RETRY_MAX);
            g_state = G_IDLE;
            return;
        }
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
        if (g_need_decision) {
            // C区：先降到中间高度 DETECT_Z(0.2)，再降到最终观察高度
            ArmReqThen(G_DETECT_DESCEND_C,
                       g_aim[0], g_aim[1], DETECT_Z, CurDetectPitch(),
                       STRATEGY_NONE_STRATEGY);
        } else {
            // A区：直接下降到观察高度 DETECT_Z
            ArmReqThen(G_DETECT_DESCEND,
                       g_aim[0], g_aim[1], CurDetectZ(), CurDetectPitch(),
                       STRATEGY_NONE_STRATEGY);
        }
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] detect move error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            ArmReq(g_aim[0], g_aim[1], TEMP_Z, CurDetectPitch(),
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
        GrabOpen();
        vTaskDelay(pdMS_TO_TICKS(GRAB_CAMERA_SETTLE_MS));
        uint8_t cmd = K230_GET_TYPE;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        g_state = G_GET_TYPE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] descend error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            ArmReq(g_aim[0], g_aim[1], CurDetectZ(), CurDetectPitch(),
                   STRATEGY_NONE_STRATEGY);
        } else {
            g_state = G_IDLE;
        }
    }
}

/* C区两步下降：先到 0.2 中间高度，再到 0.1 最终观察高度（避免一次降太低撞到目标） */
static void GrabDetectDescendC(void)
{
    if (IsArmFree()) {
        // 到达 0.2 中间高度，继续下降到 C 区最终观察高度
        ArmReqThen(G_DETECT_DESCEND,
                   g_aim[0], g_aim[1], CurDetectZ(), CurDetectPitch(),
                   STRATEGY_NONE_STRATEGY);
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] C descend-mid error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            ArmReq(g_aim[0], g_aim[1], DETECT_Z, CurDetectPitch(),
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

        /* OBJ_NO_TARGET (0xFF)：无目标 → 不急着退出，先摆动 J0 左右扫找果子 */
        if (lable == 0xFF) {
            if (g_swing_step == 0) {
                g_j0_swing_ref = GetJoint(0)->read_angle();  // 记录进入摆动时的参考角
            }
            g_swing_step++;
            if (g_swing_step > SWING_MAX_STEPS) {
                printf("[GRAB] no target after %d swings, give up\r\n",
                       SWING_MAX_STEPS);
                g_swing_step = 0;
                GrabSkipLift();
                return;
            }

            joint_t* j0 = GetJoint(0);
            float new_j1 = g_j0_swing_ref + SWING_ANGLES[g_swing_step - 1];
            if (new_j1 < j0->joint_min) new_j1 = j0->joint_min;
            if (new_j1 > j0->joint_max) new_j1 = j0->joint_max;
            j0->write_angle(new_j1);
            printf("[GRAB] no target, swing J0 step=%d → %.3f\r\n",
                   g_swing_step, new_j1);
            vTaskDelay(pdMS_TO_TICKS(400));   // 摆动幅度变大，多留点稳定时间

            /* 清掉可能残留的旧 TYPE 响应，重发 TYPE，留在本状态继续等新结果 */
            while (xQueueReceive(obj_type_queue, &g_fruit, 0) == pdTRUE) {}
            uint8_t cmd = K230_GET_TYPE;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
            return;
        }

        /* 有目标：重置摆动步数，下次无目标重新从参考角扫 */
        g_swing_step = 0;

        /* 推到播报队列（有目标才播报） */
        if (grab_c_voice_queue != NULL) {
            xQueueSend(grab_c_voice_queue, &g_fruit, pdMS_TO_TICKS(1));
        }

        /* 未成熟 (0x00)：不抓，移到安全位，等播报完成 */
        if (!(lable & OBJ_RIPE) && !(lable & OBJ_GOOFF)) {
            printf("[GRAB] immature (lable=0x00), skip\r\n");
            GrabSkipLift();
            return;
        }

        /* 坏果 (OBJ_GOOFF)：该标签会同时出现在成熟和未成熟果实上，一旦出现必须去除，
         * 所以先判定坏果并放行，不受 mature_only 限制。 */
        g_is_bad = (lable & OBJ_GOOFF) ? 1 : 0;
        if (g_force_bad) g_is_bad = 1;   // 调试：强制按坏果处理

        /* mature_only=1：只抓成熟(ripe)；坏果已优先放行，仅对非坏果生效 */
        if (!g_is_bad && g_mature_only && !(lable & OBJ_RIPE)) {
            printf("[GRAB] mature_only, not ripe (lable=0x%02X), skip\r\n", lable);
            GrabSkipLift();
            return;
        }

        /* 成熟 (OBJ_RIPE) 或坏果 (OBJ_GOOFF)：继续对齐抓取 */
        printf("[GRAB] %s%s, proceed to align\r\n",
               (lable & OBJ_RIPE) ? "ripe" : "",
               g_is_bad ? "bad" : "");
    } else {
        /* 超时：可能 K230 忙，重试一次后继续 */
        printf("[GRAB] TYPE timeout, proceed anyway\r\n");
        g_fruit.lable = 0;
        g_fruit.name[0] = '\0';
    }

    /* 拿到类型后：C区按期望种类匹配（坏果直接抓），A区直接进入视觉微调。
     * 原来的 CMD5(decision_queue) 决策已弃用，改由 MCU 侧比对种类。 */
    if (g_need_decision && !(g_fruit.lable & OBJ_GOOFF)) {
        uint8_t detected = FruitNameToCode(g_fruit.name);
        if (detected != g_fruit_type) {
            printf("[GRAB] wrong type: detected=%d expected=%d, skip\r\n",
                   detected, g_fruit_type);
            GrabSkipLift();
            return;
        }
        printf("[GRAB] type match: detected=%d expected=%d\r\n",
               detected, g_fruit_type);
    }

    g_look_flush = true;
    {
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
    }
    g_state = G_DETECT_LOOK;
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

    // 阻塞等待 K230，100ms 超时就重发请求；重发次数达上限则放弃
    if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) != pdTRUE) {
        g_vision_retry++;
        if (g_vision_retry >= VISION_RETRY_MAX) {
            printf("[GRAB] vision timeout ×%d, give up\r\n", VISION_RETRY_MAX);
            GrabSkipLift();
            return;
        }
        printf("[GRAB] waiting K230... %d\r\n", g_vision_retry);
        uint8_t cmd = K230_GET_DXDY;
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
            g_pitch_adj_step++;
            if (g_pitch_adj_step >= PITCH_ADJ_MAX) {
                printf("[GRAB] no detect after %d pitch steps, give up\r\n",
                       PITCH_ADJ_MAX);
                GrabSkipLift();
                return;
            }

            // 交替方向：奇数次 +，偶数次 -
            int sign = (g_pitch_adj_step % 2 == 1) ? 1 : -1;
            float mag = ((g_pitch_adj_step + 1) / 2) * 0.1f;
            float new_pitch = CurDetectPitch() + sign * mag;

            // 限定在 [0.3, 1.3] rad
            if (new_pitch > 0.8f) new_pitch = 1.3f;
            if (new_pitch < 0.3f) new_pitch = 0.3f;

            joint_t* j4 = GetJoint(3);
            j4->write_angle(new_pitch);
            printf("[GRAB] no detect %d ×, adjust pitch step=%d → %.3f\r\n",
                   NO_DETECT_THRESH, g_pitch_adj_step, new_pitch);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        // 重发 K230 请求
        uint8_t cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    // 有检测到果子，重置无检测计数
    g_no_detect_count = 0;

    // X方向对准 → 抓取
    if (abs(dx) < PIXEL_THRESH && dx != 0 && dy != 0) {
        float j1_ang = GetJoint(0)->read_angle();
        // 用像素 dy 初判径向距离：C区 dy 直接映射到绝对半径（标定），两端饱和
        float radius;
        if (g_need_decision) {
            radius = RADIUS_MAX - g_radius_dy_gain * ((float)dy - RADIUS_DY_FAR);
        } else {
            radius = CurGrabRadius();   // A区：固定抓取半径
        }
        if (radius < RADIUS_MIN) radius = RADIUS_MIN;
        if (radius > RADIUS_MAX) radius = RADIUS_MAX;
        float tx = radius * cosf(j1_ang);
        float ty = radius * sinf(j1_ang);
        printf("[GRAB] aligned, dy=%d radius=%.3f, move to x=%.3f y=%.3f z=%.3f\r\n",
               dy, radius, tx, ty, GRAB_Z);
        g_grab_xy[0] = tx;
        g_grab_xy[1] = ty;
        ArmReqThen(G_GRAB_WAIT,
                   tx, ty, GRAB_Z, GRAB_PITCH,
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
        GrabClose();
        {
            uint8_t code = FruitNameToCode(g_fruit.name);   // 检测到的水果种类 11..16，未识别为 0
            if (code >= FRUIT_APPLE && code <= FRUIT_ONION) {
                g_fruit_count[code - FRUIT_APPLE]++;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(GRAB_GRIP_SETTLE_MS));

        if (g_is_bad) {
            // 坏果：抓取后不抬升，先旋转底座甩到侧边，释放后再上升
            printf("[GRAB] grip bad fruit, rotate base before lift\r\n");
            g_state = G_BAD_RELEASE_ROTATE;
        } else {
            // 好果：抓完直接用抓取目标坐标抬升，不依赖 FK
            printf("[GRAB] grip done, lift from (%.3f,%.3f) to z=%.3f\r\n",
                   g_grab_xy[0], g_grab_xy[1], SAFE_Z);
            ArmReqThen(G_GRAB_LIFT_WAIT,
                       g_grab_xy[0], g_grab_xy[1], SAFE_Z, GRAB_PITCH,
                       STRATEGY_NONE_STRATEGY);
        }
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] grab error: %d, retry %d/%d\r\n",
               ArmGetError(), g_grab_retry + 1, GRAB_MAX_RETRY);
        ArmClearError();
        if (++g_grab_retry < GRAB_MAX_RETRY) {
            // 从检测阶段重新开始
            g_vision_retry = 0;
            g_look_flush = true;
            ArmReq(g_aim[0], g_aim[1], TEMP_Z, CurDetectPitch(),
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
            ArmReq(g_aim[0], g_aim[1], TEMP_Z, CurDetectPitch(),
                   STRATEGY_NONE_STRATEGY);
            g_state = G_DETECT_MOVE;
        } else {
            g_state = G_IDLE;
        }
    }
}

static void GrabReleaseMove(void)
{
    // 好果：移动到释放点后释放
    ArmReqThen(G_RELEASE_WAIT,
               0.12f, 0.0f, RELEASE_Z, RELEASE_PITCH,
               STRATEGY_NONE_STRATEGY);
}

static void GrabBadReleaseRotate(void)
{
    // 坏果：抓取后不抬升，直接在抓取位旋转底座 30°（左 +30° 右 -30°），甩到同侧外沿
    joint_t* j0 = GetJoint(0);
    float dir = (g_aim[1] >= 0.0f) ? 1.0f : -1.0f;   // y≥0 判为左边，否则右边
    float new_ang = j0->read_angle() + dir * BAD_RELEASE_ROT;
    if (new_ang > j0->joint_max) new_ang = j0->joint_max;
    if (new_ang < j0->joint_min) new_ang = j0->joint_min;
    j0->write_angle(new_ang);
    printf("[GRAB] bad fruit: rotate J0 %+.0f° -> %.3f\r\n", dir * 30.0f, new_ang);
    g_state = G_BAD_RELEASE_OPEN;
}

static void GrabBadReleaseOpen(void)
{
    // 等旋转稳定后张开夹爪，坏果掉落
    vTaskDelay(pdMS_TO_TICKS(600));
    GrabOpen();
    vTaskDelay(pdMS_TO_TICKS(GRAB_OPEN_SETTLE_MS));
    // 释放后再抬升（抬到抓取点正上方的安全高度）
    printf("[GRAB] bad fruit released, lift to z=%.3f\r\n", SAFE_Z);
    ArmReqThen(G_BAD_LIFT_WAIT,
               g_grab_xy[0], g_grab_xy[1], SAFE_Z, GRAB_PITCH,
               STRATEGY_NONE_STRATEGY);
}

static void GrabBadLiftWait(void)
{
    if (IsArmFree()) {
        g_state = G_DONE;
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] bad lift error: %d, skip to done\r\n", ArmGetError());
        ArmClearError();
        g_state = G_DONE;
    }
}

static void GrabReleaseWait(void)
{
    if (IsArmFree()) {
        GrabOpen();
        vTaskDelay(pdMS_TO_TICKS(GRAB_OPEN_SETTLE_MS));
        g_state = G_DONE;
        return;
    }

    /* arm 报错（如 IK 超限），清错继续走 DONE → VOICE_WAIT */
    if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] release_wait arm error: %d, skip to done\r\n", ArmGetError());
        ArmClearError();
        GrabOpen();
        g_state = G_DONE;
    }
}

/* 跳过本次抓取：先原地抬升到安全高度（保持当前观察姿态，只加 z），
 * 到 G_LIFT_HOME 再横移回安全位，避免从低观察位直接复位导致碰撞。 */
static void GrabSkipLift(void)
{
    ArmReqThen(G_LIFT_HOME, g_aim[0], g_aim[1], SAFE_Z, CurDetectPitch(),
               STRATEGY_NONE_STRATEGY);
}

/* 抬升到位后，从安全高度横移回安全位 (0.25,0,0.2)，再等播报完成 */
static void GrabLiftHome(void)
{
    if (IsArmFree()) {
        ArmReqThen(G_VOICE_WAIT, 0.25f, 0.0f, 0.2f, 0.0f, STRATEGY_NONE_STRATEGY);
    } else if (ArmGetError() != ARM_ERR_NONE) {
        printf("[GRAB] lift_home arm error: %d, go home anyway\r\n", ArmGetError());
        ArmClearError();
        ArmReqThen(G_VOICE_WAIT, 0.25f, 0.0f, 0.2f, 0.0f, STRATEGY_NONE_STRATEGY);
    }
}

static void GrabDone(void)
{
    // 回到安全位置，然后等播报完成再通知
    ArmReqThen(G_VOICE_WAIT, 0.25f, 0.0f, 0.2f, 0.0f, STRATEGY_NONE_STRATEGY);
    GrabOpen();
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
        case G_DETECT_DESCEND:   GrabDetectDescend();   break;
        case G_DETECT_DESCEND_C: GrabDetectDescendC();  break;
        case G_GET_TYPE:      GrabGetType();       break;
        case G_DETECT_LOOK:    GrabDetectLook();    break;
        case G_GRAB_WAIT:      GrabWait();          break;
        case G_GRAB_LIFT_WAIT: GrabLiftWait();      break;
        case G_RELEASE_MOVE:   GrabReleaseMove();   break;
        case G_RELEASE_WAIT:   GrabReleaseWait();   break;
        case G_BAD_RELEASE_ROTATE: GrabBadReleaseRotate(); break;
        case G_BAD_RELEASE_OPEN:   GrabBadReleaseOpen();   break;
        case G_BAD_LIFT_WAIT:      GrabBadLiftWait();      break;
        case G_LIFT_HOME:          GrabLiftHome();        break;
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

bool GrabNotifyWait(uint32_t timeout_ms)
{
    if (g_grab_done_sem == NULL) {
        return false;
    }
    /* portMAX_DELAY 直接作为 tick 传给 xSemaphoreTake，不要再过 pdMS_TO_TICKS，
     * 否则会溢出成约 71 分钟的错误等待时长 */
    TickType_t ticks = (timeout_ms == portMAX_DELAY)
                       ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTake(g_grab_done_sem, ticks) == pdTRUE;
}

/* 清掉可能残留的历史完成信号（上次抓取超时中止后遗留），供下次运行前复位 */
void GrabResetNotify(void)
{
    if (g_grab_done_sem != NULL) {
        while (xSemaphoreTake(g_grab_done_sem, 0) == pdTRUE) {
        }
    }
}

/* 按水果种类返回抓取计数（fruit_code 取 FRUIT_APPLE..FRUIT_ONION），供 C 区结束后播报 */
uint8_t GrabGetCount(uint8_t fruit_code)
{
    if (fruit_code < FRUIT_APPLE || fruit_code > FRUIT_ONION) {
        return 0;
    }
    return g_fruit_count[fruit_code - FRUIT_APPLE];
}

void GrabResetCount(void)
{
    for (uint8_t i = 0; i < 6; i++) {
        g_fruit_count[i] = 0;
    }
}
