#include "chass.h"
#include "chass_private.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "myqueuepack.h"
/*============================ 类型定义 ============================*/

typedef enum {
    NAVIGATION_STATE_IDLE         = 0,  // 未接收到导航任务
    NAVIGATION_STATE_TARGET_ALIGN = 1,  // 车头对准目标方向
    NAVIGATION_STATE_MOVING       = 2,  // 导航巡航直线行走
    NAVIGATION_STATE_ARRIVED      = 3,  // 到达目的地，进行航向微调
    NAVIGATION_STATE_REVERSE_TARGET_ALIGN      = 4,  // 目标点在小车车尾处，使用倒车模式 
    NAVIGATION_STATE_REVERSE_MOVING = 5 ,
} Navigation_State_t;

typedef struct {
    float x;
    float y;
    float yaw;
} position_t;

QueueHandle_t nav_req_queue;
static SemaphoreHandle_t nav_done_sem = NULL;

/*============================ 全局变量 ============================*/

static Navigation_State_t navigation_state = NAVIGATION_STATE_IDLE;
static position_t target = {0};
static position_t start  = {0};
static bool nav_state_enter = true;
static uint32_t align_stable_since = 0;
static bool align_stable_active = false;
static volatile bool nav_cancel_requested = false;
static volatile bool nav_failed = false;

/* Require a continuous 100 ms within tolerance before leaving alignment. */
static bool Navigation_HeadingStable(float err, float tolerance)
{
    if (fabsf(err) >= tolerance) {
        align_stable_active = false;
        return false;
    }
    if (!align_stable_active) {
        align_stable_active = true;
        align_stable_since = HAL_GetTick();
    }
    return (uint32_t)(HAL_GetTick() - align_stable_since) >= 100U;
}

/*============================ 函数声明 ============================*/

static void Navigation_IDLE_Func(void);
static void Navigation_TALIGN_Func(void);
static void Navigation_MOVING_Func(void);
static void Navigation_ARRIVED_Func(void);
static void Navigation_Reverse_TARGET_ALIGN_Func(void);
static void Navigation_Reverse_MOVING_Func(void);

/*============================ 公共接口 ============================*/

/**
 * @brief Navigation初始化，队列初始化
 * 
 */
void ChassNavigationInit(void)
{
    nav_req_queue = xQueueCreate(1, 3 * sizeof(float));
    nav_done_sem = xSemaphoreCreateBinary();
}


/* 单次导航兜底超时：超过此时长仍没回到 IDLE，强制回 IDLE 并停轮，防止状态机自锁。
 * 需大于 application.c 的 NAV_TIMEOUT_MS(20s)，让 AppC 先超时中止，这里只做恢复兜底。 */
#define NAV_MOVE_TIMEOUT_MS  25000

/* 导航心跳间隔：导航耗时超过 3s 后周期性打印诊断信息 */
#define NAV_HEARTBEAT_MS     3000

/**
 * @brief 导航主控函数，由外部周期调用
 */
void Chass_NavigationControl(void)
{
    static uint32_t nav_begin_tick = 0;   /* 本次导航开始时刻 */
    static uint32_t nav_hb_tick = 0;      /* 上次心跳打印时刻 */
    Navigation_State_t prev_state = navigation_state;
    static Navigation_State_t dispatched_state = NAVIGATION_STATE_IDLE;
    /* Only the controller cancels, preventing an old iteration undoing stop. */
    if (nav_cancel_requested) {
        xQueueReset(nav_req_queue);
        navigation_state = NAVIGATION_STATE_IDLE;
        dispatched_state = NAVIGATION_STATE_IDLE;
        align_stable_active = false;
        Chass_SetSpeed(0.0f, 0.0f);
        nav_failed = true;
        nav_cancel_requested = false;
        return;
    }
    nav_state_enter = (navigation_state != dispatched_state);
    dispatched_state = navigation_state;
    if (nav_state_enter) align_stable_active = false;

    switch (navigation_state) {
        case NAVIGATION_STATE_IDLE:
            Navigation_IDLE_Func();
            break;
        case NAVIGATION_STATE_TARGET_ALIGN:
            Navigation_TALIGN_Func();
            break;
        case NAVIGATION_STATE_MOVING:
            Navigation_MOVING_Func();
            break;
        case NAVIGATION_STATE_ARRIVED:
            Navigation_ARRIVED_Func();
            break;
        case NAVIGATION_STATE_REVERSE_TARGET_ALIGN:
            Navigation_Reverse_TARGET_ALIGN_Func();
            break;
        case NAVIGATION_STATE_REVERSE_MOVING:
            Navigation_Reverse_MOVING_Func();
            break;
        default:
            Navigation_IDLE_Func();
            break;
    }

    /* 刚离开 IDLE 进入导航态：记录起始时刻 */
    if (prev_state == NAVIGATION_STATE_IDLE && navigation_state != NAVIGATION_STATE_IDLE) {
        nav_begin_tick = HAL_GetTick();
        nav_hb_tick = HAL_GetTick();
    }

    /* 导航中：超时兜底 + 心跳诊断 */
    if (navigation_state != NAVIGATION_STATE_IDLE) {
        uint32_t elapsed = HAL_GetTick() - nav_begin_tick;

        if (elapsed > NAV_MOVE_TIMEOUT_MS) {
            nav_failed = true;
            printf("[NAV] move timeout %dms, force idle (state=%d)\r\n",
                   NAV_MOVE_TIMEOUT_MS, navigation_state);
            Chass_SetSpeed(0.0f, 0.0f);
            navigation_state = NAVIGATION_STATE_IDLE;
        } else if (HAL_GetTick() - nav_hb_tick > NAV_HEARTBEAT_MS) {
            nav_hb_tick = HAL_GetTick();
            float dx = target.x - g_robot_pos.x;
            float dy = target.y - g_robot_pos.y;
            float dist = sqrtf(dx * dx + dy * dy);
            printf("[NAV] hb state=%d dist=%.3f yaw=%.2f target=(%.2f,%.2f,%.2f)\r\n",
                   navigation_state, dist, g_robot_pos.yaw * 57.29578f,
                   target.x, target.y, target.yaw);
        }
    }

    /* 从非 IDLE 回到 IDLE → 通知阻塞等待的 application */
    if (prev_state != NAVIGATION_STATE_IDLE && navigation_state == NAVIGATION_STATE_IDLE) {
        xSemaphoreGive(nav_done_sem);
    }
}

/**
 * @brief 请求导航任务（仅在空闲时生效）
 * @param aimX  目标点 X 坐标
 * @param aimY  目标点 Y 坐标
 * @param yaw   目标航向（弧度）
 * @return 0 成功，-1 失败（当前繁忙）
 */
uint8_t Navigation_Req(float aimX, float aimY, float yaw)
{
    // if (navigation_state == NAVIGATION_STATE_IDLE) {
    //     target.x = aimX;
    //     target.y = aimY;
    //     target.yaw = yaw;
    //     start.x = g_robot_pos.x;
    //     start.y = g_robot_pos.y;
    //     start.yaw = g_robot_pos.yaw;
    //     navigation_state = NAVIGATION_STATE_TARGET_ALIGN;
    //     return 0;
    // } else {
    //     return -1;
    // }
    float aim[3] = {0};
    aim[0] = aimX;
    aim[1] = aimY;
    aim[2] = yaw;
    if (nav_cancel_requested || navigation_state != NAVIGATION_STATE_IDLE ||
        uxQueueMessagesWaiting(nav_req_queue) != 0) return (uint8_t)-1;
    while (xSemaphoreTake(nav_done_sem, 0) == pdTRUE) {}
    nav_failed = false;
    if (xQueueSend(nav_req_queue, &aim[0], pdMS_TO_TICKS(1)) != pdPASS) {
        printf("[WARN] Nav queue full, send failed!\r\n");
        return -1;
    }
    return 0;
}

/**
 * @brief 查询导航系统是否空闲
 * @return true 空闲，false 忙碌
 */
bool NavigationISFree(void)
{
    return (navigation_state == NAVIGATION_STATE_IDLE);
}

/**
 * @brief 阻塞等待导航完成（不忙等，让出 CPU）
 * @param timeout_ms  超时时间 (ms)，portMAX_DELAY = 无限等
 * @return true 收到完成信号，false 超时
 */
bool NavigationWaitDone(uint32_t timeout_ms)
{
    if (nav_done_sem == NULL) {
        return false;
    }
    /* portMAX_DELAY 直接作为 tick 传给 xSemaphoreTake，不要再过 pdMS_TO_TICKS，
     * 否则会溢出成约 71 分钟的错误等待时长 */
    TickType_t ticks = (timeout_ms == portMAX_DELAY)
                       ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    if (xSemaphoreTake(nav_done_sem, ticks) == pdTRUE) return !nav_failed;
    nav_cancel_requested = true;
    /* Do not return control to the app until the navigation task has stopped. */
    while (nav_cancel_requested) vTaskDelay(pdMS_TO_TICKS(1));
    while (xSemaphoreTake(nav_done_sem, 0) == pdTRUE) {}
    return false;
}

/* 清掉可能残留的历史完成信号（上次导航超时中止后遗留），供下次运行前复位 */
void NavigationResetNotify(void)
{
    if (nav_done_sem != NULL) {
        while (xSemaphoreTake(nav_done_sem, 0) == pdTRUE) {
        }
    }
}

/*============================ 状态机函数 ============================*/

/* ---- 倒车判定阈值：目标方向与车头夹角 > 120°（即车尾 ±60° 锥内）---- */
#define REVERSE_ANGLE_THRESH  (2.0943951f)  /* 120° = 2*PI/3 */

/**
 * @brief 空闲状态处理函数（等队列数据，判断正/倒车）
 */
static void Navigation_IDLE_Func(void)
{
    float raw_msg[3] = {0};

    if (xQueueReceive(nav_req_queue, &raw_msg[0], portMAX_DELAY) != pdTRUE) {
        return;
    }

    target.x = raw_msg[0];
    target.y = raw_msg[1];
    target.yaw = raw_msg[2];

    start.x = g_robot_pos.x;
    start.y = g_robot_pos.y;
    start.yaw = g_robot_pos.yaw;

    /* 计算目标方向与车头夹角，决定正走还是倒车 */
    float dx = target.x - start.x;
    float dy = target.y - start.y;
    float target_angle = atan2f(dy, dx);

    float diff = target_angle - g_robot_pos.yaw;
    if (diff > PI) {
        diff -= TWO_PI;
    } else if (diff < -PI) {
        diff += TWO_PI;
    }

    if (fabsf(diff) > REVERSE_ANGLE_THRESH) {
        /* 目标在车尾方向 → 倒车模式 */
        printf("[NAV] reverse mode: diff=%.2f°\r\n", diff * 57.29578f);
        navigation_state = NAVIGATION_STATE_REVERSE_TARGET_ALIGN;
    } else {
        /* 目标在车头方向 → 正常导航 */
        navigation_state = NAVIGATION_STATE_TARGET_ALIGN;
    }
}

/*------------------ 目标对准状态 (TARGET_ALIGN) ------------------*/

#define ALIGN_KP         2.8f     // 比例系数
#define ALIGN_KD         0.3f     // 微分系数
#define ALIGN_FF_BASE    0.6f     // 前馈基础值
#define ALIGN_FF_THRESH  0.15f    // 前馈启用误差阈值
#define MAX_ANGULAR      0.5f     // 最大角速度 (rad/s)，同步主分支 b6349cb
#define ALIGN_ERR_THRESH 0.02f    // 对准完成误差阈值 (rad)

static void Navigation_TALIGN_Func(void)
{
    static bool first = true;                   // 首次进入标志
    static float TalingYaw = 0.0f;              // 目标航向角
    static uint32_t last_time = 0;              // 上次调用时刻
    static float last_err = 0.0f;               // 上次误差（用于微分）

    // 1. 状态切换检测，重置初始化标志
    if (nav_state_enter) {
        first = true;
        last_err = 0.0f;
    }

    // 2. 首次进入（或重新进入），计算目标航向
    if (first) {
        float dx = target.x - start.x;
        float dy = target.y - start.y;
        if (dx == 0.0f && dy == 0.0f) {
            navigation_state = NAVIGATION_STATE_ARRIVED;
            return;
        }
        TalingYaw = atan2f(dy, dx);
        printf("[NAV] TaingYaw = %.3f \r\n",TalingYaw);
        last_time = HAL_GetTick();
        first = false;
    }

    // 3. 计算角度误差（归一化到 [-PI, PI]）
    float current_yaw = g_robot_pos.yaw;
    float err = TalingYaw - current_yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    // 4. 计算时间间隔
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.01f;
    }

    // 5. 微分项
    float derivative = (err - last_err) / dt;

    // 6. 前馈项
    float feedforward = 0.0f;
    if (fabsf(err) > ALIGN_FF_THRESH) {
        feedforward = (err > 0.0f) ? ALIGN_FF_BASE : -ALIGN_FF_BASE;
    }

    // 7. PD + 前馈合成输出
    float angular_speed = ALIGN_KP * err + ALIGN_KD * derivative + feedforward;
    if (angular_speed > MAX_ANGULAR) {
        angular_speed = MAX_ANGULAR;
    } else if (angular_speed < -MAX_ANGULAR) {
        angular_speed = -MAX_ANGULAR;
    }

    if (fabsf(err) < ALIGN_ERR_THRESH) angular_speed = 0.0f;
    Chass_SetSpeed(0.0f, angular_speed);   // 原地旋转

    // 8. 更新状态变量
    last_err = err;
    last_time = now;

    // 9. 判断对准完成
    if (Navigation_HeadingStable(err, ALIGN_ERR_THRESH)) {
        Chass_SetSpeed(0.0f, 0.0f);
        navigation_state = NAVIGATION_STATE_MOVING;
        first = true;
    }
}

/*------------------ 直线巡航状态 (MOVING) ------------------*/

#define MOVE_LINEAR_SPEED    0.25f    // 巡航线速度 (m/s)
#define MOVE_ANGULAR_KP      1.5f    // 航向比例系数
#define MOVE_ANGULAR_KD      0.1f    // 航向微分系数
#define MOVE_ARRIVE_DIST     0.03f   // 到达判定距离 (m)
#define MOVE_MIN_LINEAR      0.02f   // 最小线速度 (减速时)
#define MOVE_MAX_ANGULAR     0.5f    // 最大角速度 (rad/s)

static void Navigation_MOVING_Func(void)
{
    static uint32_t last_time = 0;
    static float last_err = 0.0f;

    // 状态切换检测（重置 D 项）
    if (nav_state_enter) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }

    // 1. 计算到目标点的向量及距离
    float dx = target.x - g_robot_pos.x;
    float dy = target.y - g_robot_pos.y;
    float distance = sqrtf(dx * dx + dy * dy);

    // 2. 到达判断
    if (distance < MOVE_ARRIVE_DIST) {
        navigation_state = NAVIGATION_STATE_ARRIVED;
        Chass_SetSpeed(0.0f, 0.0f);
        return;
    }

    // 3. 实时计算目标航向（视线角）
    float target_yaw = atan2f(dy, dx);

    // 4. 航向误差（归一化）
    float current_yaw = g_robot_pos.yaw;
    float err = target_yaw - current_yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    // 5. 时间间隔
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.01f;
    }

    // 6. 微分项
    float derivative = (err - last_err) / dt;

    // 7. PD 控制输出角速度
    float angular_speed = MOVE_ANGULAR_KP * err + MOVE_ANGULAR_KD * derivative;
    if (angular_speed > MOVE_MAX_ANGULAR) {
        angular_speed = MOVE_MAX_ANGULAR;
    } else if (angular_speed < -MOVE_MAX_ANGULAR) {
        angular_speed = -MOVE_MAX_ANGULAR;
    }

    // 8. 线速度（带减速）
    float linear_speed = MOVE_LINEAR_SPEED;
    const float SLOW_DOWN_DIST = 0.2f;
    if (distance < SLOW_DOWN_DIST) {
        linear_speed = MOVE_LINEAR_SPEED * (distance / SLOW_DOWN_DIST);
        if (linear_speed < MOVE_MIN_LINEAR) {
            linear_speed = MOVE_MIN_LINEAR;
        }
    }

    // 9. 执行速度
    Chass_SetSpeed(linear_speed, angular_speed);

    // 10. 更新状态
    last_err = err;
    last_time = now;
}

/*------------------ 到达微调状态 (ARRIVED) ------------------*/

#define ARRIVED_ANGULAR_KP      2.8f    // 航向比例系数（与 ALIGN 对齐，避免小误差时输出过小）
#define ARRIVED_ANGULAR_KD      0.1f    // 航向微分系数
#define ARRIVED_MAX_ANGULAR     0.5f    // 微调最大角速度 (rad/s)
/* 对准完成阈值：原 0.01rad(0.57°)太紧。误差降到 0.6° 左右时 PD 输出只剩约 0.9RPM，
 * 落在电机低速死区里停住，永远到不了目标 → 卡死直到 20s 超时中止。
 * 放宽到与 ALIGN 一致的 0.03rad(1.7°)，在进入死区前就判到达。 */
#define ARRIVED_ERR_THRESH      0.02f   // 对准完成阈值 (rad)

/**
 * @brief 到达后的航向微调，完成后自动切回 IDLE
 */
static void Navigation_ARRIVED_Func(void)
{
    static uint32_t last_time = 0;
    static float last_err = 0.0f;

    // 状态切换检测（重置 D 项）
    if (nav_state_enter) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }

    // 1. 计算航向误差（归一化）
    float err = target.yaw - g_robot_pos.yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    // 2. 完成判断
    if (fabsf(err) < ARRIVED_ERR_THRESH) {
        Chass_SetSpeed(0.0f, 0.0f);
        if (Navigation_HeadingStable(err, ARRIVED_ERR_THRESH)) {
            navigation_state = NAVIGATION_STATE_IDLE;
        }
        return;
    }
    align_stable_active = false;

    // 3. 时间间隔
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.01f;
    }

    // 4. 微分项
    float derivative = (err - last_err) / dt;

    // 5. PD 控制输出角速度（线速度置零）
    float angular_speed = ARRIVED_ANGULAR_KP * err + ARRIVED_ANGULAR_KD * derivative;
    if (angular_speed > ARRIVED_MAX_ANGULAR) {
        angular_speed = ARRIVED_MAX_ANGULAR;
    } else if (angular_speed < -ARRIVED_MAX_ANGULAR) {
        angular_speed = -ARRIVED_MAX_ANGULAR;
    }

    Chass_SetSpeed(0.0f, angular_speed);

    // 6. 更新状态
    last_err = err;
    last_time = now;
}

/*------------------ 倒车对准状态 (REVERSE_TARGET_ALIGN) ------------------*/

/**
 * @brief 倒车对准：旋转车体使车尾对准目标方向
 *
 * 与正向对准逻辑相同，只是目标航向 = 目标方向角 + PI，
 * 这样车尾（yaw + PI）朝向目标，车头背对目标。
 */
static void Navigation_Reverse_TARGET_ALIGN_Func(void)
{
    static bool first = true;
    static float TalingYaw = 0.0f;
    static uint32_t last_time = 0;
    static float last_err = 0.0f;

    /* 状态切换：重置 */
    if (nav_state_enter) {
        first = true;
        last_err = 0.0f;
    }

    /* 首次进入：计算倒车对准目标航向 */
    if (first) {
        float dx = target.x - start.x;
        float dy = target.y - start.y;
        if (dx == 0.0f && dy == 0.0f) {
            navigation_state = NAVIGATION_STATE_ARRIVED;
            return;
        }
        /* 车尾对准目标方向 = 目标方向角 + PI */
        TalingYaw = atan2f(dy, dx) + PI;
        if (TalingYaw > PI) {
            TalingYaw -= TWO_PI;
        }
        printf("[NAV] reverse align: target_yaw=%.2f°\r\n", TalingYaw * 57.29578f);
        last_time = HAL_GetTick();
        first = false;
    }

    /* 角度误差（归一化到 [-PI, PI]） */
    float err = TalingYaw - g_robot_pos.yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    /* 时间间隔 */
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) dt = 0.001f;
    else if (dt > 0.1f) dt = 0.01f;

    /* 微分项 */
    float derivative = (err - last_err) / dt;

    /* 前馈项 */
    float feedforward = 0.0f;
    if (fabsf(err) > ALIGN_FF_THRESH) {
        feedforward = (err > 0.0f) ? ALIGN_FF_BASE : -ALIGN_FF_BASE;
    }

    /* PD + 前馈 → 角速度 */
    float angular_speed = ALIGN_KP * err + ALIGN_KD * derivative + feedforward;
    if (angular_speed > MAX_ANGULAR) {
        angular_speed = MAX_ANGULAR;
    } else if (angular_speed < -MAX_ANGULAR) {
        angular_speed = -MAX_ANGULAR;
    }

    if (fabsf(err) < ALIGN_ERR_THRESH) angular_speed = 0.0f;
    Chass_SetSpeed(0.0f, angular_speed);

    last_err = err;
    last_time = now;

    /* 对准完成 → 倒车巡航 */
    if (Navigation_HeadingStable(err, ALIGN_ERR_THRESH)) {
        Chass_SetSpeed(0.0f, 0.0f);
        printf("[NAV] reverse aligned, start backing\r\n");
        navigation_state = NAVIGATION_STATE_REVERSE_MOVING;
        first = true;
    }
}

/*------------------ 倒车巡航状态 (REVERSE_MOVING) ------------------*/

#define REV_LINEAR_SPEED    0.2f    // 倒车线速度 (m/s)，比正向慢
#define REV_ANGULAR_KP      1.5f     // 航向比例系数
#define REV_ANGULAR_KD      0.1f     // 航向微分系数
#define REV_ARRIVE_DIST     0.02f    // 到达判定距离 (m)
#define REV_MIN_LINEAR      0.02f    // 最小线速度
#define REV_MAX_ANGULAR     0.5f     // 最大角速度 (rad/s)

/**
 * @brief 倒车巡航：以负速度行驶，航向修正基于车尾方向
 *
 * 车尾方向 = yaw + PI，使其对准目标方向角，
 * 等效于正向 MOVING 中将 current_yaw 替换为 (current_yaw + PI)。
 */
static void Navigation_Reverse_MOVING_Func(void)
{
    static uint32_t last_time = 0;
    static float last_err = 0.0f;

    if (nav_state_enter) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }

    /* 1. 到目标点的向量及距离 */
    float dx = target.x - g_robot_pos.x;
    float dy = target.y - g_robot_pos.y;
    float distance = sqrtf(dx * dx + dy * dy);

    /* 2. 到达判断 → 最后航向微调 */
    if (distance < REV_ARRIVE_DIST) {
        navigation_state = NAVIGATION_STATE_ARRIVED;
        Chass_SetSpeed(0.0f, 0.0f);
        return;
    }

    /* 3. 目标方向角（视线角） */
    float target_dir = atan2f(dy, dx);

    /* 4. 航向误差（车尾 vs 目标方向） */
    float rear_yaw = g_robot_pos.yaw + PI;
    if (rear_yaw > PI) rear_yaw -= TWO_PI;
    float err = target_dir - rear_yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    /* 5. 时间间隔 */
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) dt = 0.001f;
    else if (dt > 0.1f) dt = 0.01f;

    /* 6. 微分项 */
    float derivative = (err - last_err) / dt;

    /* 7. PD 角速度 */
    float angular_speed = REV_ANGULAR_KP * err + REV_ANGULAR_KD * derivative;
    if (angular_speed > REV_MAX_ANGULAR) {
        angular_speed = REV_MAX_ANGULAR;
    } else if (angular_speed < -REV_MAX_ANGULAR) {
        angular_speed = -REV_MAX_ANGULAR;
    }

    /* 8. 线速度（负值 = 倒车，带减速） */
    float linear_speed = -REV_LINEAR_SPEED;
    const float SLOW_DOWN_DIST = 0.2f;
    float abs_speed = REV_LINEAR_SPEED;
    if (distance < SLOW_DOWN_DIST) {
        abs_speed = REV_LINEAR_SPEED * (distance / SLOW_DOWN_DIST);
        if (abs_speed < REV_MIN_LINEAR) {
            abs_speed = REV_MIN_LINEAR;
        }
    }
    linear_speed = -abs_speed;

    /* 9. 执行 */
    Chass_SetSpeed(linear_speed, angular_speed);

    last_err = err;
    last_time = now;
}
