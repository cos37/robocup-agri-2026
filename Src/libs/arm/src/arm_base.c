#include "arm.h"
#include "emm42_motor.h"
#include "can.h"
#include <stdint.h>
#include "arm_private.h"

#define ARMCAN hcan2
#define PI 3.1415926f
#define RAD_PER_PULSE 3200
Emm42_Motor_t Joint[4] = {0};


/**
 * @brief 机械臂电机初始化
 * 
 */
void ArmInit(void)
{
    for(uint8_t i = 0;i<4;i++)
    {
        Emm42_Motor_Init(&Joint[i],&ARMCAN,i+1);
        Emm42_Motor_SetEnable(&Joint[i],1);
    }
}
/**
 * @brief 关节控制函数，输入弧度
 * 
 * @param id 
 * @param angler_rad 
 * @param dir 
 */
void ArmSetJointRad(uint8_t id,float angler_rad,uint8_t dir)
{
    uint32_t pulse = (uint32_t)(angler_rad /PI * RAD_PER_PULSE);
    Emm42_Motor_ControlPosition(&Joint[id],dir,30,0,pulse,1);
}

/**
 * @brief 关节控制函数，输入角度
 * 
 * @param id 
 * @param angler_deg 
 * @param dir 
 */
void ArmSetJointDeg(uint8_t id,uint16_t angler_deg,uint8_t dir)
{
    uint32_t pulse = (uint32_t)(angler_deg / 180 *3200);
    Emm42_Motor_ControlPosition(&Joint[id],dir,30,0,pulse,1);
}

/**
 * @brief 向can总线请求位置信息
 * 
 */
void ArmGetAngler(void)
{
    for(uint8_t i =0 ;i<4;i++)
    {
        Emm42_Motor_QueryPosition(&Joint[i]);
    }
}

/**
 * @brief 读取对应id的关节角度，单位为弧度
 * 
 * @param id 
 * @return float 
 */
float ArmReadJointAngler(Emm42_Motor_t* motor)
{
    float angler_rad = (float)motor->real_position / RAD_PER_PULSE * PI;
    return angler_rad;
}
