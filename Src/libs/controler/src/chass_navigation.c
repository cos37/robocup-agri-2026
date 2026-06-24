#include "chass.h"
#include "chass_private.h"
#include <math.h>
#include <stdbool.h>

typedef enum
{
    NAVIGATION_STATE_IDLE = 0, //未接收到导航任务
    NAVIGATION_STATE_TARGET_ALIGN = 1, //车头对准
    NAVIGATION_STATE_MOVING = 2, //导航巡航，直线行走
    NAVIGATION_STATE_ARRIVED = 3//到达目的地，这时后会进行微调，调整车头
}Navigation_State_t;

typedef struct 
{
    float x;
    float y;
    float yaw;
}position_t;




Navigation_State_t navigation_state = NAVIGATION_STATE_IDLE;
position_t target={0};
position_t last = {0};
position_t start ={0};

void Navigation_IDLE_Func(void);
void Navigation_TALIGN_Func(void);
void Navigation_MOVING_Func(void);
void Navigation_ARRIVED_Func(void);

void Chass_NavigationControl(void)
{
    switch (navigation_state)
    {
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
    default:
        break;
    }
}




uint8_t Navigation_Req(float aimX,float aimY,float yaw)
{

    if(navigation_state==NAVIGATION_STATE_IDLE)
    {
        target.x=aimX;
        target.y=aimY;
        target.yaw=yaw;
        start.x = g_robot_pos.x;
        start.y = g_robot_pos.y;
        start.yaw =g_robot_pos.yaw;
        navigation_state = NAVIGATION_STATE_TARGET_ALIGN;
        return 0;
    }else
    {
        return -1;
    }
}




void Navigation_IDLE_Func(void)
{
    return;
}


// ------------------- PD + 前馈 控制参数 -------------------
#define ALIGN_KP         2.8f    
#define ALIGN_KD         0.3f    
#define ALIGN_FF_BASE    0.6f    
#define ALIGN_FF_THRESH  0.15f   
#define MAX_ANGULAR      1.2f    
#define ALIGN_ERR_THRESH 0.03f   

void Navigation_TALIGN_Func(void)
{
    static bool first = true;           // 改为 true，表示"需要初始化"
    static float TalingYaw = 0.0f;
    static uint32_t last_time = 0;
    static float last_err = 0.0f;
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    // ---------- 1. 状态切换检测，重置初始化标志 ----------
    if (last_state != NAVIGATION_STATE_TARGET_ALIGN) {
        first = true;                   // 重新进入对准状态，需要重新计算目标
        last_err = 0.0f;                // 重置微分项，防止跳变
    }
    last_state = NAVIGATION_STATE_TARGET_ALIGN;

    // ---------- 2. 首次进入（或重新进入），计算目标航向 ----------
    if (first) {
        float dx = target.x - start.x;
        float dy = target.y - start.y;
        if (dx == 0.0f && dy == 0.0f) {
            navigation_state = NAVIGATION_STATE_IDLE;
            return;
        }
        TalingYaw = atan2f(dy, dx);
        last_time = HAL_GetTick();      // 记录初始时间
        first = false;                  // 标记已初始化
        // 注意：这里不 return，继续执行控制（第一次用误差0）
    }

    // ---------- 3. 计算角度误差 ----------
    float current_yaw = g_robot_pos.yaw;
    float err = TalingYaw - current_yaw;

    // 角度归一化到 [-PI, PI]
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    // ---------- 4. 计算时间间隔（毫秒级） ----------
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;  // 转换为秒

    // 防溢出保护
    if (dt <= 0.0f) {
        dt = 0.001f;    // 如果时间差为0，设为一个典型值（1ms）
    }
    if (dt > 0.1f) {
        dt = 0.01f;     // 如果时间间隔过大（如刚启动），使用默认值10ms
    }

    // ---------- 5. 计算微分项 ----------
    float derivative = (err - last_err) / dt;

    // ---------- 6. 计算前馈项 ----------
    float feedforward = 0.0f;
    if (fabsf(err) > ALIGN_FF_THRESH) {
        feedforward = (err > 0.0f) ? ALIGN_FF_BASE : -ALIGN_FF_BASE;
    }

    // ---------- 7. PD + 前馈 合成输出 ----------
    float angular_speed = ALIGN_KP * err + ALIGN_KD * derivative + feedforward;

    // 输出限幅
    if (angular_speed > MAX_ANGULAR) angular_speed = MAX_ANGULAR;
    else if (angular_speed < -MAX_ANGULAR) angular_speed = -MAX_ANGULAR;

    // 执行速度控制（原地旋转）
    Chass_SetSpeed(0.0f, angular_speed);

    // ---------- 8. 更新状态变量 ----------
    last_err = err;
    last_time = now;

    // ---------- 9. 判断对准完成 ----------
    if (fabsf(err) < ALIGN_ERR_THRESH) {
        navigation_state = NAVIGATION_STATE_MOVING;
        // 切换状态后，下次进入 TALIGN 时会通过 last_state 检测重置 first
    }
}

// ------------------- MOVING 控制参数 -------------------
#define MOVE_LINEAR_SPEED    0.2f    
#define MOVE_ANGULAR_KP      1.5f    
#define MOVE_ANGULAR_KD      0.1f    
#define MOVE_ARRIVE_DIST     0.05f   
#define MOVE_MIN_LINEAR      0.02f   
#define MOVE_MAX_ANGULAR     0.8f    

void Navigation_MOVING_Func(void)
{

    static uint32_t last_time = 0;
    static float last_err = 0.0f;
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    // ---------- 状态切换检测（仅重置 D 项，防止跳变） ----------
    if (last_state != NAVIGATION_STATE_MOVING) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }
    last_state = NAVIGATION_STATE_MOVING;

    // ---------- 1. 实时计算到目标点的向量 ----------
    float dx = target.x - g_robot_pos.x;
    float dy = target.y - g_robot_pos.y;
    float distance = sqrtf(dx*dx + dy*dy);

    // ---------- 2. 到达判断 ----------
    if (distance < MOVE_ARRIVE_DIST) {
        navigation_state = NAVIGATION_STATE_ARRIVED;
        Chass_SetSpeed(0.0f, 0.0f);
        return;
    }

    // ---------- 3. 【核心改进】实时计算目标航向（视线角） ----------
    float target_yaw = atan2f(dy, dx);   // 每周期都基于当前位置指向目标

    // ---------- 4. 航向误差计算 ----------
    float current_yaw = g_robot_pos.yaw;
    float err = target_yaw - current_yaw;

    // 角度归一化到 [-PI, PI]
    if (err > PI) err -= TWO_PI;
    else if (err < -PI) err += TWO_PI;

    // ---------- 5. 时间间隔（用于微分） ----------
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;
    if (dt <= 0.0f) dt = 0.001f;
    if (dt > 0.1f) dt = 0.01f;

    // ---------- 6. 微分项 ----------
    float derivative = (err - last_err) / dt;

    // ---------- 7. PD 控制输出角速度 ----------
    float angular_speed = MOVE_ANGULAR_KP * err + MOVE_ANGULAR_KD * derivative;
    if (angular_speed > MOVE_MAX_ANGULAR) angular_speed = MOVE_MAX_ANGULAR;
    else if (angular_speed < -MOVE_MAX_ANGULAR) angular_speed = -MOVE_MAX_ANGULAR;

    // ---------- 8. 线速度（带减速功能） ----------
    float linear_speed = MOVE_LINEAR_SPEED;
    const float SLOW_DOWN_DIST = 0.2f;
    if (distance < SLOW_DOWN_DIST) {
        linear_speed = MOVE_LINEAR_SPEED * (distance / SLOW_DOWN_DIST);
        if (linear_speed < MOVE_MIN_LINEAR) linear_speed = MOVE_MIN_LINEAR;
    }

    // ---------- 9. 执行速度 ----------
    Chass_SetSpeed(linear_speed, angular_speed);

    // ---------- 10. 更新状态 ----------
    last_err = err;
    last_time = now;
}

// ------------------- ARRIVED 微调控制参数 -------------------
#define ARRIVED_ANGULAR_KP      2.0f    // 航向对准比例系数
#define ARRIVED_ANGULAR_KD      0.1f    // 航向对准微分系数
#define ARRIVED_MAX_ANGULAR     0.6f    // 微调时最大角速度 (rad/s)，宜慢不宜快
#define ARRIVED_ERR_THRESH      0.02f   // 航向对准完成阈值 (rad)，约 1.15°

/**
 * @brief 到达后的航向微调函数，在 NAVIGATION_STATE_ARRIVED 状态下周期性调用
 * @note  该函数会在航向对准完成后，自动将导航状态切换回 NAVIGATION_STATE_IDLE
 */
void Navigation_ARRIVED_Func(void)
{
    static uint32_t last_time = 0;
    static float last_err = 0.0f;
    static Navigation_State_t last_state = NAVIGATION_STATE_IDLE;

    // ---------- 1. 状态切换检测（重置 D 项，防止首次控制跳变） ----------
    if (last_state != NAVIGATION_STATE_ARRIVED) {
        last_err = 0.0f;
        last_time = HAL_GetTick();
    }
    last_state = NAVIGATION_STATE_ARRIVED;

    // ---------- 2. 计算航向误差 ----------
    float err = target.yaw - g_robot_pos.yaw;

    // 角度归一化到 [-PI, PI]（处理 ±π 跳变）
    if (err > PI) {
        err -= TWO_PI;
    } else if (err < -PI) {
        err += TWO_PI;
    }

    // ---------- 3. 判断是否已完成微调 ----------
    if (fabsf(err) < ARRIVED_ERR_THRESH) {
        // 对准完成！停车，并切回空闲状态，标志着整个导航任务结束
        Chass_SetSpeed(0.0f, 0.0f);
        navigation_state = NAVIGATION_STATE_IDLE;
        return;
    }

    // ---------- 4. 计算时间间隔（用于微分） ----------
    uint32_t now = HAL_GetTick();
    float dt = (now - last_time) / 1000.0f;   // 毫秒 → 秒
    if (dt <= 0.0f) dt = 0.001f;              // 防止除零
    if (dt > 0.1f) dt = 0.01f;                // 防止异常跳变（如刚唤醒）

    // ---------- 5. 计算微分项 ----------
    float derivative = (err - last_err) / dt;

    // ---------- 6. PD 控制输出角速度（线速度强制为 0，原地微调） ----------
    float angular_speed = ARRIVED_ANGULAR_KP * err + ARRIVED_ANGULAR_KD * derivative;

    // 输出限幅（微调时速度放慢，避免转过头）
    if (angular_speed > ARRIVED_MAX_ANGULAR) angular_speed = ARRIVED_MAX_ANGULAR;
    else if (angular_speed < -ARRIVED_MAX_ANGULAR) angular_speed = -ARRIVED_MAX_ANGULAR;

    // ---------- 7. 执行速度控制 ----------
    Chass_SetSpeed(0.0f, angular_speed);

    // ---------- 8. 更新状态变量 ----------
    last_err = err;
    last_time = now;
}
