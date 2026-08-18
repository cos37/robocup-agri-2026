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
    NAVIGATION_STATE_REVERSE_MOVING = 5,
    NAVIGATION_STATE_YAW_ALIGN    = 6,  // 只校正航向，不改变 X/Y
} Navigation_State_t;

typedef struct {
    float x;
    float y;
    float yaw;
} position_t;

typedef enum {
    NAV_REQUEST_MOVE = 0,
    NAV_REQUEST_ALIGN_YAW = 1,
} Navigation_Request_Type_t;

typedef struct {
    float x;
    float y;
    float yaw;
    Navigation_Request_Type_t type;
} Navigation_Request_t;

QueueHandle_t nav_req_queue;
static SemaphoreHandle_t nav_done_sem = NULL;

/*============================ 全局变量 ============================*/

static Navigation_State_t navigation_state = NAVIGATION_STATE_IDLE;
static position_t target = {0};
static position_t start  = {0};

/*============================ 函数声明 ============================*/

static void Navigation_IDLE_Func(void);
static void Navigation_TALIGN_Func(void);
static void Navigation_MOVING_Func(void);
static void Navigation_ARRIVED_Func(void);
static void Navigation_Reverse_TARGET_ALIGN_Func(void);
static void Navigation_Reverse_MOVING_Func(void);
static void Navigation_YAW_ALIGN_Func(void);

/*============================ 公共接口 ============================*/

/**
 * @brief Navigation初始化，队列初始化
 * 
 */
void ChassNavigationInit(void)
{
    nav_req_queue = xQueueCreate(1, sizeof(Navigation_Request_t));
    nav_done_sem = xSemaphoreCreateBinary();
}


/**
 * @brief 导航主控函数，由外部周期调用
 */
void Chass_NavigationControl(void)
{
    Navigation_State_t prev_state = navigation_state;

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
        case NAVIGATION_STATE_YAW_ALIGN:
            Navigation_YAW_ALIGN_Func();
            break;
        default:
            Navigation_IDLE_Func();
            break;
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
    Navigation_Request_t request = {
        .x = aimX,
        .y = aimY,
        .yaw = yaw,
        .type = NAV_REQUEST_MOVE,
    };
    if (xQueueSend(nav_req_queue, &request, pdMS_TO_TICKS(1)) != pdPASS) {
        printf("[WARN] Nav queue full, send failed!\r\n");
        return -1;
    }
    return 0;
}

/**
 * @brief 只校正车体航向，不改变目标 X/Y
 * @param yaw 目标航向（弧度）
 * @return 0 成功，-1 队列忙
 */
uint8_t Navigation_AlignYaw(float yaw)
{
    Navigation_Request_t request = {
        .x = 0.0f,
        .y = 0.0f,
        .yaw = yaw,
        .type = NAV_REQUEST_ALIGN_YAW,
    };
    if (xQueueSend(nav_req_queue, &request, pdMS_TO_TICKS(1)) != pdPASS) {
        printf("[WARN] Yaw align queue full, send failed!\r\n");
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
 */
void NavigationWaitDone(uint32_t timeout_ms)
{
    if (nav_done_sem != NULL) {
        xSemaphoreTake(nav_done_sem, pdMS_TO_TICKS(timeout_ms));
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
    Navigation_Request_t request = {0};

    if (xQueueReceive(nav_req_queue, &request, portMAX_DELAY) != pdTRUE) {
        return;
    }

    target.x = request.x;
    target.y = request.y;
    target.yaw = request.yaw;

    if (request.type == NAV_REQUEST_ALIGN_YAW) {
        printf("[NAV] yaw-only align start: target=%.2f deg\r\n",
               target.yaw * 57.29578f);
        navigation_state = NAVIGATION_STATE_YAW_ALIGN;
        return;
    }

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
#define ALIGN_KD         0.0f     // 关闭 D 项，避免陀螺仪抖动被微分放大
#define ALIGN_FF_BASE    0.6f     // 前馈基础值
#define ALIGN_FF_THRESH  0.15f    // 前馈启用误差阈值
#define MAX_ANGULAR      1.2f     // 最大角速度 (rad/s)
#define ALIGN_ERR_THRESH 0.03f    // 对准完成误差阈值：约 1.7 度 (rad)
#define ALIGN_FINE_ERR_THRESH 0.0872665f // 小于 5 度时进入低速精调
#define ALIGN_FINE_MAX_ANGULAR 0.2f      // 小角度原地旋转最大角速度 (rad/s)
#define ALIGN_STABLE_TIME_MS 100U        // 连续稳定时间，防止单次陀螺仪跳动

static void Navigation_TALIGN_Func(void)
{
    static bool first = true;                   // 首次进入标志
    static float TalingYaw = 0.0f;              // 目标航向角
    static uint32_t last_time = 0;              // 上次调用时刻
    static float last_err = 0.0f;               // 上次误差（用于微分）
    static uint32_t stable_start = 0;            // 进入允许误差范围的时刻
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    // 1. 状态切换检测，重置初始化标志
    if (last_state != NAVIGATION_STATE_TARGET_ALIGN) {
        first = true;
        last_err = 0.0f;
    }
    last_state = NAVIGATION_STATE_TARGET_ALIGN;

    // 2. 首次进入（或重新进入），计算目标航向
    if (first) {
        float dx = target.x - start.x;
        float dy = target.y - start.y;
        if (dx == 0.0f && dy == 0.0f) {
            navigation_state = NAVIGATION_STATE_IDLE;
            return;
        }
        TalingYaw = atan2f(dy, dx);
        last_time = HAL_GetTick();
        last_err = 0.0f;
        stable_start = 0U;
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

    // 4. 只有连续 100ms 都在精确阈值内，才认为真正对准。
    if (fabsf(err) < ALIGN_ERR_THRESH) {
        Chass_SetSpeed(0.0f, 0.0f);
        if (stable_start == 0U) {
            stable_start = now;
        } else if ((uint32_t)(now - stable_start) >= ALIGN_STABLE_TIME_MS) {
            navigation_state = NAVIGATION_STATE_MOVING;
            first = true;
            stable_start = 0U;
        }
        last_err = err;
        last_time = now;
        return;
    }
    stable_start = 0U;

    // 5. 计算时间间隔
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.01f;
    }

    // 6. 微分项
    float derivative = (err - last_err) / dt;

    // 7. 前馈项
    float feedforward = 0.0f;
    if (fabsf(err) > ALIGN_FF_THRESH) {
        feedforward = (err > 0.0f) ? ALIGN_FF_BASE : -ALIGN_FF_BASE;
    }

    // 8. PD + 前馈合成输出；接近目标角时限制转速，避免猛烈反转。
    float angular_speed = ALIGN_KP * err + ALIGN_KD * derivative + feedforward;
    float angular_limit = (fabsf(err) < ALIGN_FINE_ERR_THRESH)
                          ? ALIGN_FINE_MAX_ANGULAR : MAX_ANGULAR;
    if (angular_speed > angular_limit) {
        angular_speed = angular_limit;
    } else if (angular_speed < -angular_limit) {
        angular_speed = -angular_limit;
    }

    Chass_SetSpeed(0.0f, angular_speed);   // 原地旋转

    // 9. 更新状态变量
    last_err = err;
    last_time = now;
}

/*------------------ 直线巡航状态 (MOVING) ------------------*/

/* ===== 前进跑点调参区 =====
 * KP：回正力度，太大会左右摆；太小则回正慢。
 * KD：抑制快速摆动，但陀螺仪受碰撞时容易产生尖峰，首轮测试先设为 0。
 * DEADBAND：小于该角度不纠偏，避免陀螺仪静态抖动。
 * CORRECTION_RATIO：纠偏差速最多占当前线速度的比例，0.60 表示较慢一侧
 *                   仍至少保留 40% 的前进速度，不会因回正而反转。
 */
#define MOVE_LINEAR_SPEED       0.30f       // 巡航线速度 (m/s)
#define MOVE_ANGULAR_KP         1.00f       // 前进航向 P 参数：建议 0.6~1.5
#define MOVE_ANGULAR_KD         0.00f       // 前进航向 D 参数：建议 0~0.05
#define MOVE_HEADING_DEADBAND   0.0349066f  // 2 度 (rad)
#define MOVE_CORRECTION_RATIO   0.30f       // 纠偏最多占线速度 30%，两侧轮保持前进
#define MOVE_ARRIVE_DIST        0.02f       // 到达判定距离 (m)
#define MOVE_MIN_LINEAR         0.04f       // 减速区最低线速度 (m/s)
#define MOVE_MAX_ANGULAR        0.8f        // 绝对最大角速度 (rad/s)

static void Navigation_MOVING_Func(void)
{
    static uint32_t last_time = 0;
    static float last_err = 0.0f;
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    // 状态切换检测（重置 D 项）
    if (last_state != NAVIGATION_STATE_MOVING) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }
    last_state = NAVIGATION_STATE_MOVING;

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

    /* 小角度死区：静止抖动不参与回正。 */
    float control_err = err;
    bool heading_in_deadband = (fabsf(control_err) < MOVE_HEADING_DEADBAND);
    if (heading_in_deadband) {
        control_err = 0.0f;
    }

    // 5. 时间间隔
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.01f;
    }

    // 6. 微分项；进入死区时直接清零，避免死区边界产生一次尖峰。
    float derivative = heading_in_deadband ? 0.0f : (control_err - last_err) / dt;

    // 7. PD 控制输出角速度
    float angular_speed = MOVE_ANGULAR_KP * control_err + MOVE_ANGULAR_KD * derivative;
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

    /*
     * 低速时限制回正差速，防止 angular_speed * Wheel_L 大于 linear_speed，
     * 造成一侧车轮停止甚至反转。受到碰撞后仍优先向目标前进，而不是原地纠偏。
     */
    float speed_limited_omega = MOVE_CORRECTION_RATIO * fabsf(linear_speed) / Wheel_L;
    float angular_limit = (speed_limited_omega < MOVE_MAX_ANGULAR)
                          ? speed_limited_omega : MOVE_MAX_ANGULAR;
    if (angular_speed > angular_limit) {
        angular_speed = angular_limit;
    } else if (angular_speed < -angular_limit) {
        angular_speed = -angular_limit;
    }

    // 9. 执行速度
    Chass_SetSpeed(linear_speed, angular_speed);

    // 10. 更新状态
    last_err = control_err;
    last_time = now;
}

/*------------------ 到达微调状态 (ARRIVED) ------------------*/

#define ARRIVED_ANGULAR_KP      2.0f    // 航向比例系数
#define ARRIVED_ANGULAR_KD      0.0f    // 关闭 D 项，避免陀螺仪抖动被放大
#define ARRIVED_MAX_ANGULAR     0.6f    // 微调最大角速度 (rad/s)
#define ARRIVED_ERR_THRESH      0.02f   // 到点对准完成阈值：约 1.1 度 (rad)

/**
 * @brief 到达后的航向微调，完成后自动切回 IDLE
 */
static void Navigation_ARRIVED_Func(void)
{
    static uint32_t last_time = 0;
    static float last_err = 0.0f;
    static uint32_t stable_start = 0;
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    // 状态切换检测（重置 D 项）
    if (last_state != NAVIGATION_STATE_ARRIVED) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }
    last_state = NAVIGATION_STATE_ARRIVED;

    // 1. 计算航向误差（归一化）
    float err = target.yaw - g_robot_pos.yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    uint32_t now = HAL_GetTick();

    // 2. 连续 100ms 保持在精确阈值内才完成。
    if (fabsf(err) < ARRIVED_ERR_THRESH) {
        Chass_SetSpeed(0.0f, 0.0f);
        if (stable_start == 0U) {
            stable_start = now;
        } else if ((uint32_t)(now - stable_start) >= ALIGN_STABLE_TIME_MS) {
            navigation_state = NAVIGATION_STATE_IDLE;
            stable_start = 0U;
            last_err = 0.0f;
        }
        last_time = now;
        return;
    }
    stable_start = 0U;

    // 3. 时间间隔
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) {
        dt = 0.001f;
    } else if (dt > 0.1f) {
        dt = 0.01f;
    }

    // 4. 微分项
    float derivative = (err - last_err) / dt;

    // 5. PD 控制输出角速度；5 度以内限制为低速精调。
    float angular_speed = ARRIVED_ANGULAR_KP * err + ARRIVED_ANGULAR_KD * derivative;
    float angular_limit = (fabsf(err) < ALIGN_FINE_ERR_THRESH)
                          ? ALIGN_FINE_MAX_ANGULAR : ARRIVED_MAX_ANGULAR;
    if (angular_speed > angular_limit) {
        angular_speed = angular_limit;
    } else if (angular_speed < -angular_limit) {
        angular_speed = -angular_limit;
    }

    Chass_SetSpeed(0.0f, angular_speed);

    // 6. 更新状态
    last_err = err;
    last_time = now;
}

/*------------------ 单独航向回正状态 (YAW_ALIGN) ------------------*/

#define YAW_ALIGN_KP                 2.0f
#define YAW_ALIGN_MIN_ANGULAR        0.03f      // 约对应轮端 1 rpm，避免低速取整为零
#define YAW_ALIGN_MAX_ANGULAR        0.20f      // 小角度慢速回正
#define YAW_ALIGN_ERR_THRESH         0.00872665f // 0.5 度
#define YAW_ALIGN_STABLE_TIME_MS     200U

static void Navigation_YAW_ALIGN_Func(void)
{
    static bool first = true;
    static uint32_t stable_start = 0U;

    if (first) {
        stable_start = 0U;
        first = false;
        Chass_SetSpeed(0.0f, 0.0f);
    }

    float err = target.yaw - g_robot_pos.yaw;
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    uint32_t now = HAL_GetTick();
    if (fabsf(err) < YAW_ALIGN_ERR_THRESH) {
        Chass_SetSpeed(0.0f, 0.0f);
        if (stable_start == 0U) {
            stable_start = now;
        } else if ((uint32_t)(now - stable_start) >= YAW_ALIGN_STABLE_TIME_MS) {
            printf("[NAV] yaw-only align done: yaw=%.2f deg err=%.2f deg\r\n",
                   g_robot_pos.yaw * 57.29578f, err * 57.29578f);
            navigation_state = NAVIGATION_STATE_IDLE;
            stable_start = 0U;
            first = true;
        }
        return;
    }
    stable_start = 0U;

    float angular_speed = YAW_ALIGN_KP * err;
    if (angular_speed > YAW_ALIGN_MAX_ANGULAR) {
        angular_speed = YAW_ALIGN_MAX_ANGULAR;
    } else if (angular_speed < -YAW_ALIGN_MAX_ANGULAR) {
        angular_speed = -YAW_ALIGN_MAX_ANGULAR;
    } else if (angular_speed > 0.0f && angular_speed < YAW_ALIGN_MIN_ANGULAR) {
        angular_speed = YAW_ALIGN_MIN_ANGULAR;
    } else if (angular_speed < 0.0f && angular_speed > -YAW_ALIGN_MIN_ANGULAR) {
        angular_speed = -YAW_ALIGN_MIN_ANGULAR;
    }

    Chass_SetSpeed(0.0f, angular_speed);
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
    static uint32_t stable_start = 0;
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    /* 状态切换：重置 */
    if (last_state != NAVIGATION_STATE_REVERSE_TARGET_ALIGN) {
        first = true;
        last_err = 0.0f;
    }
    last_state = NAVIGATION_STATE_REVERSE_TARGET_ALIGN;

    /* 首次进入：计算倒车对准目标航向 */
    if (first) {
        float dx = target.x - start.x;
        float dy = target.y - start.y;
        if (dx == 0.0f && dy == 0.0f) {
            navigation_state = NAVIGATION_STATE_IDLE;
            return;
        }
        /* 车尾对准目标方向 = 目标方向角 + PI */
        TalingYaw = atan2f(dy, dx) + PI;
        if (TalingYaw > PI) {
            TalingYaw -= TWO_PI;
        }
        printf("[NAV] reverse align: target_yaw=%.2f°\r\n", TalingYaw * 57.29578f);
        last_time = HAL_GetTick();
        last_err = 0.0f;
        stable_start = 0U;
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

    /* 倒车前也要求连续稳定 100ms，避免角度跳动造成误判。 */
    if (fabsf(err) < ALIGN_ERR_THRESH) {
        Chass_SetSpeed(0.0f, 0.0f);
        if (stable_start == 0U) {
            stable_start = now;
        } else if ((uint32_t)(now - stable_start) >= ALIGN_STABLE_TIME_MS) {
            printf("[NAV] reverse aligned, start backing\r\n");
            navigation_state = NAVIGATION_STATE_REVERSE_MOVING;
            first = true;
            stable_start = 0U;
        }
        last_err = err;
        last_time = now;
        return;
    }
    stable_start = 0U;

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

    /* PD + 前馈 → 角速度；接近目标角时低速精调。 */
    float angular_speed = ALIGN_KP * err + ALIGN_KD * derivative + feedforward;
    float angular_limit = (fabsf(err) < ALIGN_FINE_ERR_THRESH)
                          ? ALIGN_FINE_MAX_ANGULAR : MAX_ANGULAR;
    if (angular_speed > angular_limit) {
        angular_speed = angular_limit;
    } else if (angular_speed < -angular_limit) {
        angular_speed = -angular_limit;
    }

    Chass_SetSpeed(0.0f, angular_speed);

    last_err = err;
    last_time = now;

}

/*------------------ 倒车巡航状态 (REVERSE_MOVING) ------------------*/

#define REV_LINEAR_SPEED    0.25f    // 倒车线速度 (m/s)，比正向慢
#define REV_ANGULAR_KP      1.5f     // 航向比例系数
#define REV_ANGULAR_KD      0.1f     // 航向微分系数
#define REV_ARRIVE_DIST     0.02f    // 到达判定距离 (m)
#define REV_MIN_LINEAR      0.02f    // 最小线速度
#define REV_MAX_ANGULAR     0.8f     // 最大角速度 (rad/s)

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
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    if (last_state != NAVIGATION_STATE_REVERSE_MOVING) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }
    last_state = NAVIGATION_STATE_REVERSE_MOVING;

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
