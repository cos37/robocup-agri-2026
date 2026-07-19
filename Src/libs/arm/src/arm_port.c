#include "arm_port.h"
#include "emm42_motor.h"
#include "arm.h"
#include <math.h>
#include "can.h"
#include <stdio.h>


#define ARM_HCAN hcan2
#define RAD_PER_PULSE 3200.0f
#define PI 3.1415926f
#define _2_PI 6.283185307179586f
Emm42_Motor_t a1;
Emm42_Motor_t a2;
Emm42_Motor_t a3;
Emm42_Motor_t a4;


void ArmWriteJointDir0(float j, void* this) {
    Emm42_Motor_t* m = (Emm42_Motor_t*)this;
    float rad = j;
    uint8_t dir = (rad >= 0) ? 0 : 1;   // 根据实际驱动定义
    uint32_t pulse = (uint32_t)(fabsf(rad) * RAD_PER_PULSE /_2_PI);
    printf("pulse = %u \n", (unsigned int)pulse);
    Emm42_Motor_ControlPosition(m, dir, 50, 100, pulse, 1);
}


void ArmWriteJointDir1(float j, void* this) {
    Emm42_Motor_t* m = (Emm42_Motor_t*)this;
    float rad = j;
    uint8_t dir = (rad >= 0) ? 1 : 0;   // 反向
    uint32_t pulse = (uint32_t)(fabsf(rad) * RAD_PER_PULSE / _2_PI);
    Emm42_Motor_ControlPosition(m, dir, 50, 100, pulse, 1);
}

float ArmReadJoint0(void* this)
{
    Emm42_Motor_t* m =(Emm42_Motor_t*)this;
    float ret = m->real_position/RAD_PER_PULSE*_2_PI;

    return ret;
}

float ArmReadJoint1(void* this)
{
    Emm42_Motor_t* m =(Emm42_Motor_t*)this;
    float ret = m->real_position/RAD_PER_PULSE*_2_PI;

    return -ret;
}


void ArmPortInit(void)
{
    Emm42_Motor_Init(&a1,&ARM_HCAN,1);
    Emm42_Motor_Init(&a2,&ARM_HCAN,2);
    Emm42_Motor_Init(&a3,&ARM_HCAN,3);
    Emm42_Motor_Init(&a4,&ARM_HCAN,4);
    Emm42_Motor_SetEnable(&a1,1);
    Emm42_Motor_SetEnable(&a2,1);
    Emm42_Motor_SetEnable(&a3,1);
    Emm42_Motor_SetEnable(&a4,1);
    motor_port_t init;
    //关节1 底座
    init.get_angle = ArmReadJoint0;
    init.set_angle = ArmWriteJointDir0;
    init.reduce = 2.0f/9.0f;
    init.joint_min = -PI/2;
    init.joint_max = PI/2;
    motor_port_t* m1 = NewMotor(&init);
    m1->usr_date = (void*)&a1;

    //关节2 大臂 减速比和底座一样
    init.joint_min = 0;
    init.joint_max = PI;
    init.get_angle = ArmReadJoint0;
    init.set_angle = ArmWriteJointDir0;
    motor_port_t* m2 = NewMotor(&init);
    m2->usr_date = (void*)&a2;

    //关节3 小臂
    init.joint_min = 0;
    init.joint_max = 2*PI/3;
    init.reduce = 4.0f/27.0f;
    init.get_angle = ArmReadJoint0;
    init.set_angle = ArmWriteJointDir0;
    motor_port_t* m3 = NewMotor(&init);
    m3->usr_date = (void*)&a3;
    
    //关节4 腕关节
    init.joint_min = -PI/2;
    init.joint_max = PI/2;
    init.reduce = 2.0f/27.0f;
    init.get_angle = ArmReadJoint1;
    init.set_angle = ArmWriteJointDir1;
    motor_port_t* m4 = NewMotor(&init);
    m4->usr_date = (void*)&a4;
}
