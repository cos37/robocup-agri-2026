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
    // Emm42_Motor_QueryPosition(&motor_left2);
    // Emm42_Motor_QueryPosition(&motor_right2);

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
    return motor_left1.real_position;
}

int32_t Chass_RightPulse(void)
{
    return motor_right1.real_position;
}

int32_t Chass_LeftSpeed(void)
{
    return motor_left1.real_speed;
}

int32_t Chass_RightSpeed(void)
{
    return motor_right1.real_speed;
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

void Chass_SetSpeed(float liner,float angler)
{
    float left = liner -(angler*Wheel_L);
    float right = liner +(angler*Wheel_L);

    int32_t left_rpm = (int32_t)((left/(2*PI*Wheel_R))*60);
    int32_t right_rpm = (int32_t)((right/(2*PI*Wheel_R))*60);

    uint8_t left_sign = sign_to_binary(-left_rpm);
    uint8_t right_sign = sign_to_binary(-right_rpm);

    Emm42_Motor_ControlSpeed(&motor_left1,left_sign,absolute_value(left_rpm),200);
    Emm42_Motor_ControlSpeed(&motor_left2,left_sign,absolute_value(left_rpm),200);
    Emm42_Motor_ControlSpeed(&motor_right1,right_sign,absolute_value(right_rpm),200);
    Emm42_Motor_ControlSpeed(&motor_right2,right_sign,absolute_value(right_rpm),200);

}



