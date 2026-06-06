#include "chass.h"
#include "chass_private.h"
#include "emm42_motor.h"
#include "can.h"

Emm42_Motor_t motor_left1;
Emm42_Motor_t motor_right1;
Emm42_Motor_t motor_left2;
Emm42_Motor_t motor_right2;

void Chass_BaseInit(void)
{
    Emm42_Motor_Init(&motor_left1,&hcan1,1);
    Emm42_Motor_Init(&motor_right1,&hcan1,2);
    Emm42_Motor_Init(&motor_left2,&hcan1,3);
    Emm42_Motor_Init(&motor_right2,&hcan1,4);

    Emm42_Motor_SetEnable(&motor_left1,1);
    Emm42_Motor_SetEnable(&motor_right1,1);
    Emm42_Motor_SetEnable(&motor_left2,1);
    Emm42_Motor_SetEnable(&motor_right2,1);

}

void Chass_SensorQuery(void)
{
    Emm42_Motor_QueryPosition(&motor_left1);
    Emm42_Motor_QueryPosition(&motor_right1);
    Emm42_Motor_QueryPosition(&motor_left2);
    Emm42_Motor_QueryPosition(&motor_right2);

    Emm42_Motor_QuerySpeed(&motor_left1);
    Emm42_Motor_QuerySpeed(&motor_right1);
    Emm42_Motor_QuerySpeed(&motor_left2);
    Emm42_Motor_QuerySpeed(&motor_right2);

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

/**
 * @brief left_right是选择目标左右速度的,!0设置左,0设置右
 */
void Chass_SetSpeed(uint16_t speed_rpm,uint8_t dir,uint8_t acc, uint8_t left_right)
{
    if(left_right)
    {
        Emm42_Motor_ControlSpeed(&motor_left1,dir,speed_rpm,acc);
        Emm42_Motor_ControlSpeed(&motor_left2,dir,speed_rpm,acc);
    }else
    {
        Emm42_Motor_ControlSpeed(&motor_right1,dir,speed_rpm,acc);
        Emm42_Motor_ControlSpeed(&motor_right2,dir,speed_rpm,acc);
    }
}

