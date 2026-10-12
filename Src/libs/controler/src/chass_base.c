#include "chass.h"
#include "chass_map.h"
#include "chass_private.h"
#include "emm42_motor.h"
#include "can.h"
#include <stdint.h>

Emm42_Motor_t motor_left1;
Emm42_Motor_t motor_right1;
Emm42_Motor_t motor_left2;
Emm42_Motor_t motor_right2;

/* ==================== 同侧两轮滑移检测与修正 ==================== */
/* 同侧两轮脉冲差阈值：超过则认为其中一轮打滑，触发修正。shell 命令 slip 可改 */
int32_t g_chass_slip_thresh = 1000;
/* 当前是否检测到滑移（左右各一，供 shell 查询） */
uint8_t g_chass_left_slip  = 0;
uint8_t g_chass_right_slip = 0;

typedef struct {
    int32_t fused;   /* 上一次融合后的脉冲数 */
    uint8_t  init;   /* 是否已初始化 */
} side_fuse_t;

static side_fuse_t s_left_fuse  = {0, 0};
static side_fuse_t s_right_fuse = {0, 0};

/* 同侧两轮融合：正常取平均抵消随机误差；若两轮差距过大（打滑），取与上一次更连续的那一轮 */
static int32_t chass_fuse_side(int32_t a, int32_t b, side_fuse_t *s, uint8_t *slip)
{
    if (!s->init) {
        s->fused = (a + b) / 2;
        s->init  = 1;
        *slip = 0;
        return s->fused;
    }

    int32_t diff = a - b;
    if (diff < 0) diff = -diff;

    if (diff <= g_chass_slip_thresh) {
        *slip = 0;
        s->fused = (a + b) / 2;
        return s->fused;
    }

    /* 打滑：打滑的那一轮会相对上一时刻突然跳变，取更接近上一次融合值的一轮 */
    *slip = 1;
    int32_t da = a - s->fused; if (da < 0) da = -da;
    int32_t db = b - s->fused; if (db < 0) db = -db;
    s->fused = (da <= db) ? a : b;
    return s->fused;
}

void Chass_BaseInit(void)
{
    Emm42_Motor_Init(&motor_left1,&hcan1,2);
    Emm42_Motor_Init(&motor_right1,&hcan1,1);
    Emm42_Motor_Init(&motor_left2,&hcan1,4);
    Emm42_Motor_Init(&motor_right2,&hcan1,3);

    Emm42_Motor_SetEnable(&motor_left1,1);
    Emm42_Motor_SetEnable(&motor_right1,1);
    Emm42_Motor_SetEnable(&motor_left2,1);
    Emm42_Motor_SetEnable(&motor_right2,1);

    Robot_OdometryInit();
    MapInit();
}

void Chass_SensorQuery(void)
{
    Emm42_Motor_QueryPosition(&motor_left1);
    Emm42_Motor_QueryPosition(&motor_right1);
    Emm42_Motor_QueryPosition(&motor_left2);
    Emm42_Motor_QueryPosition(&motor_right2);

    // Emm42_Motor_QuerySpeed(&motor_left1);
    // Emm42_Motor_QuerySpeed(&motor_right1);
    // Emm42_Motor_QuerySpeed(&motor_left2);
    // Emm42_Motor_QuerySpeed(&motor_right2);

}

void Chass_Clear(void)
{
    Emm42_Motor_ResetPosition(&motor_left1);
    Emm42_Motor_ResetPosition(&motor_right1);
    Emm42_Motor_ResetPosition(&motor_left2);
    Emm42_Motor_ResetPosition(&motor_right2);

}

int32_t Chass_LeftPulse(void)
{
    return chass_fuse_side(motor_left1.real_position, motor_left2.real_position,
                           &s_left_fuse, &g_chass_left_slip);
}

int32_t Chass_RightPulse(void)
{
    return chass_fuse_side(motor_right1.real_position, motor_right2.real_position,
                           &s_right_fuse, &g_chass_right_slip);
}

int32_t Chass_LeftSpeed(void)
{
    return motor_left1.real_speed;
}

int32_t Chass_RightSpeed(void)
{
    return motor_right1.real_speed;
}

/* 四个驱动轮是否都已收到本轮最新的位置回传（保证里程计读数同一时刻） */
uint8_t Chass_PosFresh(void)
{
    return motor_left1.pos_fresh && motor_right1.pos_fresh
        && motor_left2.pos_fresh && motor_right2.pos_fresh;
}

int8_t sign_to_binary(int32_t x) {
    return x > 0 ? 0 : 1;
}

uint16_t absolute_value(int32_t x) {
    return x >= 0 ? x : -x;
}

/**
 * @brief left_right是选择目标左右速度的,!0设置左,0设置右
 */

/**
 * @brief 底盘同步速度设定：暂存左右轮目标转速，不立即执行，等待 Chass_SyncTrigger 统一触发
 * @param left_rpm  左轮目标转速（RPM，带符号，正值前进）
 * @param right_rpm 右轮目标转速（RPM，带符号，正值前进）
 * @param acc       加速度
 */
void Chass_SetSpeedSync(int32_t left_rpm, int32_t right_rpm, uint8_t acc)
{
    uint8_t left_sign  = sign_to_binary(-left_rpm);
    uint8_t right_sign = sign_to_binary(-right_rpm);

    Emm42_Motor_ControlSpeedSy(&motor_left1,  left_sign,  absolute_value(left_rpm),  acc);
    Emm42_Motor_ControlSpeedSy(&motor_left2,  left_sign,  absolute_value(left_rpm),  acc);
    Emm42_Motor_ControlSpeedSy(&motor_right1, right_sign, absolute_value(right_rpm), acc);
    Emm42_Motor_ControlSpeedSy(&motor_right2, right_sign, absolute_value(right_rpm), acc);
}

/**
 * @brief 底盘同步触发：让所有底盘电机立即执行上一次 Chass_SetSpeedSync 暂存的速度
 */
void Chass_SyncTrigger(void)
{
    Emm42_Motor_SyEnable(&motor_left1);
}

void Chass_SetSpeed(float liner,float angler)
{
    float left = liner -(angler*Wheel_L);
    float right = liner +(angler*Wheel_L);

    int32_t left_rpm = (int32_t)((left/(2*PI*Wheel_R))*60);
    int32_t right_rpm = (int32_t)((right/(2*PI*Wheel_R))*60);

    Chass_SetSpeedSync(left_rpm, right_rpm, 200);
    Chass_SyncTrigger();
}

/**
 * @brief 底盘位置模式直行：用相对位置模式让四轮同时走完指定距离
 * @param distance 移动距离（米，正值前进，负值后退）
 */
void ChassPositioMove(float distance)
{
    /* 方向与速度模式保持一致：前进（正 liner）时 dir=1 */
    uint8_t dir = (distance >= 0.0f) ? 1 : 0;
    float abs_dist = (distance >= 0.0f) ? distance : -distance;

    /* 距离(m) -> 脉冲数：每圈 EMM42_MOVE_PER_PLUSE 脉冲 */
    uint32_t pulses = (uint32_t)(abs_dist / (2 * PI * Wheel_R) * EMM42_MOVE_PER_PLUSE);

    /* 四轮先用同步位置指令暂存，再统一触发，保证同时启动 */
    Emm42_Motor_ControlPositionSy(&motor_left1,  dir, 200, 200, pulses, MOTOR_POS_REL);
    Emm42_Motor_ControlPositionSy(&motor_left2,  dir, 200, 200, pulses, MOTOR_POS_REL);
    Emm42_Motor_ControlPositionSy(&motor_right1, dir, 200, 200, pulses, MOTOR_POS_REL);
    Emm42_Motor_ControlPositionSy(&motor_right2, dir, 200, 200, pulses, MOTOR_POS_REL);
    Emm42_Motor_SyEnable(&motor_left1);
}



