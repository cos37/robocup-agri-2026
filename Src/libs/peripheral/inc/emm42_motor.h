#ifndef __EMM42_MOTOR_H
#define __EMM42_MOTOR_H

#include "stm32f4xx_hal.h"

// 电机方向定义
#define MOTOR_DIR_CW   0x00  // 顺时针
#define MOTOR_DIR_CCW  0x01  // 逆时针

// 位置模式属性定义（相对/绝对）
#define MOTOR_POS_ABS  0x00  // 绝对位置模式
#define MOTOR_POS_REL  0x01  // 相对位置模式

// 定义一个结构体来维护每个电机的实时状态（底盘里程计或机械臂角度）
typedef struct {
    CAN_HandleTypeDef *hcan; // 挂载的 CAN 总线 (&hcan1 或 &hcan2)
    uint8_t id;            
    int32_t  real_position;  // 实时位置/里程计脉冲数（Emm42 每圈固定 65536 脉冲）
    int32_t real_speed;     // 实时转速 (RPM)
    uint8_t  is_enabled;     // 使能状态：1使能，0释放
    volatile uint8_t pos_fresh; // 位置回传新鲜度：查询前清零，收到位置回传后置 1
} Emm42_Motor_t;


/* ==================== 开放的 API 接口 ==================== */

// 1. 电机初始化与中断绑定
int Emm42_Motor_Init(Emm42_Motor_t *motor, CAN_HandleTypeDef *hcan, uint8_t id);

// 2. 使能 / 释放控制
int Emm42_Motor_SetEnable(Emm42_Motor_t *motor, uint8_t enable);

// 3. 底盘专用的【速度控制】接口
int Emm42_Motor_ControlSpeed(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc);

// 3-1. 底盘专用的【同步速度控制】接口（多电机同步生效）
int Emm42_Motor_ControlSpeedSy(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc);

// 3-2. 底盘专用的【同步触发执行】接口（立即执行上一次的同步速度指令）
void Emm42_Motor_SyEnable(Emm42_Motor_t *motor);

// 4. 机械臂专用的【位置控制】接口
int Emm42_Motor_ControlPosition(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc, uint32_t pulses, uint8_t pos_mode);

// 4-1. 底盘专用的【同步位置控制】接口（多电机同步生效）
int Emm42_Motor_ControlPositionSy(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc, uint32_t pulses, uint8_t pos_mode);

int Emm57_Motor_ControlPosition(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint32_t pulses, uint8_t pos_mode);

// 5. 读取实时位置指令（触发电机上报）
int Emm42_Motor_QueryPosition(Emm42_Motor_t *motor);

// 6. 清零当前位置（可用于底盘里程计重置或机械臂校准归零）
int Emm42_Motor_ResetPosition(Emm42_Motor_t *motor);

// 7. 读取实时速度指令（触发电机上报）
int Emm42_Motor_QuerySpeed(Emm42_Motor_t* motor);

#endif /* __EMM42_MOTOR_H */
