#include "arm_port.h"
#include "emm42_motor.h"
#include "arm.h"
#include <math.h>
#include "can.h"
#include <stdio.h>
#include "stm32f4xx_hal.h"

#define ARM_HCAN hcan2
#define RAD_PER_PULSE 3200.0f
#define READ_PER_PULSE 65536.0f
#define PI 3.1415926f
#define _2_PI 6.283185307179586f


Emm42_Motor_t a1;
Emm42_Motor_t a2;
Emm42_Motor_t a3;
Emm42_Motor_t a4;
static joint_t* j1;
static joint_t* j2;
static joint_t* j3;
static joint_t* j4;
motor_port_t* m1;
motor_port_t* m2;
motor_port_t* m3;
motor_port_t* m4;





void ArmWriteJointDir0(float j, motor_port_t* this) {
    Emm42_Motor_t* m = (Emm42_Motor_t*)this->usr_date;
    float rad = j;
    uint8_t dir = (rad >= 0) ? 0 : 1;
    uint32_t pulse = (uint32_t)(fabsf(rad) * RAD_PER_PULSE / _2_PI);
    this->aim = j;
    Emm42_Motor_ControlPosition(m, dir, 500, 50, pulse, 1);
}

float ArmReadJoint0(motor_port_t* this)
{
    Emm42_Motor_t* m =(Emm42_Motor_t*)this->usr_date;
    float ret = m->real_position/READ_PER_PULSE*_2_PI;
    return ret;
}


void ArmWriteJointDir1(float j, motor_port_t* this) {
    Emm42_Motor_t* m = (Emm42_Motor_t*)this->usr_date;
    float rad = j;
    uint8_t dir = (rad >= 0) ? 1 : 0;
    uint32_t pulse = (uint32_t)(fabsf(rad) * RAD_PER_PULSE / _2_PI);
    this->aim = j;
    Emm42_Motor_ControlPosition(m, dir, 500, 50, pulse, 1);
}


float ArmReadJoint1(motor_port_t* this)
{
    Emm42_Motor_t* m =(Emm42_Motor_t*)this->usr_date;
    float ret = m->real_position/READ_PER_PULSE*_2_PI;

    return -ret;
}


void J1Write(float j)
{
    float angle = j/m1->reduce;
    j1->aim = j;
    m1->set_angle(angle,m1);
}

void J2Write(float j)
{
    float angle = j/m2->reduce;
    float angle3 = (j3->aim - j/3)/m3->reduce;
    m2->set_angle(angle,m2);
    m3->set_angle(angle3,m3);
    j2->aim = j;
}

void J3Write(float j)
{
    float angle = (j - j2->aim/3)/m3->reduce;

    j3->aim = j;
    m3->set_angle(angle,m3);
}

void J4Write(float j)
{
    /* 编码器零点对应关节角 -90°，写回时加回偏置再折算到电机角 */
    float angle = (j + PI / 2.0f) / m4->reduce;
    j4->aim = j;
    m4->set_angle(angle,m4);
}

float J1Read(void)
{
    return m1->get_angle(m1)*m1->reduce;
}

float J2Read(void)
{
    return m2->get_angle(m2)*m2->reduce;
}

float J3Read(void)
{

    return m3->get_angle(m3)*m3->reduce + m2->get_angle(m2)*m2->reduce/3;
}

float J4Read(void)
{
    /* 编码器零点 = 关节角 -90°，读回时减去该偏置 */
    return m4->get_angle(m4)*m4->reduce - PI / 2.0f;
}


// ==================== ArmJointInit ====================
void ArmJointInit(void)
{
    // 关节1（底座）
    {
        joint_t init = {0};
        init.write_angle = J1Write;
        init.read_angle  = J1Read;
        init.joint_min   = -PI ;
        init.joint_max   =  PI ;
        init.id          = 0;
        j1 = NewJoint(&init);
    }

    // 关节2（大臂）
    {
        joint_t init = {0};
        init.write_angle = J2Write;
        init.read_angle  = J2Read;
        init.joint_min   = 0.0f;
        init.joint_max   = PI;
        init.id          = 1;
        j2 = NewJoint(&init);
    }

    // 关节3（小臂）
    {
        joint_t init = {0};
        init.write_angle = J3Write;
        init.read_angle  = J3Read;
        init.joint_min   = 0.0f;
        init.joint_max   = PI;
        init.id          = 2;
        j3 = NewJoint(&init);
    }

    // 关节4（手腕）
    {
        joint_t init = {0};
        init.write_angle = J4Write;
        init.read_angle  = J4Read;
        init.joint_min   = -PI / 2.0f;
        init.joint_max   =  PI / 2.0f;
        init.id          = 3;
        j4 = NewJoint(&init);
    }
}

uint32_t GetTick_ms(void) { 
    return HAL_GetTick();
}

// ==================== ArmPortInit（回调完全保持你的原样） ====================
void ArmPortInit(void)
{
    // ---- 初始化四个步进电机 ----
    Emm42_Motor_Init(&a1, &ARM_HCAN, 1);
    Emm42_Motor_Init(&a2, &ARM_HCAN, 2);
    Emm42_Motor_Init(&a3, &ARM_HCAN, 3);
    Emm42_Motor_Init(&a4, &ARM_HCAN, 4);

    Emm42_Motor_SetEnable(&a1, 1);
    Emm42_Motor_SetEnable(&a2, 1);
    Emm42_Motor_SetEnable(&a3, 1);
    Emm42_Motor_SetEnable(&a4, 1);

    // ---- 关节1（底座） ----
    {
        motor_port_t init = {0};
        init.get_angle = ArmReadJoint0;       // 保留你的原函数
        init.set_angle = ArmWriteJointDir0;   // 保留你的原函数
        init.reduce    = 2.0f / 9.0f;
        init.aim       = 0.0f;
        init.id        = 0;
        init.usr_date  = (void*)&a1;          // 🔧 修正：补上硬件句柄
        m1 = NewMotor(&init);
    }

    // ---- 关节2（大臂） ----
    {
        motor_port_t init = {0};
        init.get_angle = ArmReadJoint1;       // 保留你的原函数
        init.set_angle = ArmWriteJointDir1;   // 保留你的原函数
        init.reduce    = 2.0f / 9.0f;         // 显式赋值（原来靠继承，现在显式写清楚）
        init.aim       = 0.0f;
        init.id        = 1;
        init.usr_date  = (void*)&a2;          // 🔧 修正：补上硬件句柄
        m2 = NewMotor(&init);
    }

    // ---- 关节3（小臂） ----
    {
        motor_port_t init = {0};
        init.get_angle = ArmReadJoint0;       // ✅ 保持你的原样（你说它正确）
        init.set_angle = ArmWriteJointDir0;   // ✅ 保持你的原样（你说它正确）
        init.reduce    = 2.0f / 27.0f;
        init.aim       = 0.0f;
        init.id        = 2;
        init.usr_date  = (void*)&a3;          // 🔧 修正：补上硬件句柄
        m3 = NewMotor(&init);
    }

    // ---- 关节4（手腕） ----
    {
        motor_port_t init = {0};
        init.get_angle = ArmReadJoint1;       // ✅ 保持你的原样（你说它正确）
        init.set_angle = ArmWriteJointDir1;   // ✅ 保持你的原样（你说它正确）
        init.reduce    = 2.0f / 9.0f;
        init.aim       = 0.0f;
        init.id        = 3;
        init.usr_date  = (void*)&a4;          // 🔧 修正：补上硬件句柄
        m4 = NewMotor(&init);
    }

    // ---- 最后初始化关节 ----
    ArmJointInit();
}

void ARMMotorAngleReq(void)
{
    static uint8_t round = 0;
    switch (round) {
    case 0: Emm42_Motor_QueryPosition(&a1); break;
    case 1: Emm42_Motor_QueryPosition(&a2); break;
    case 2: Emm42_Motor_QueryPosition(&a3); break;
    case 3: Emm42_Motor_QueryPosition(&a4); break;
    }
    round = (round + 1) & 3;   // 0→1→2→3→0...
}

/**
 * @brief 设置机械臂四个关节的角度
 * 
 * @param j1_ 
 * @param j2_ 
 * @param j3_ 
 * @param j4_ 
 */
void PortSetJointAngle(float j1_,float j2_,float j3_,float j4_)
{
    float angle3 = (j3_ - j2_/3)/m3->reduce;
    m2->set_angle(j2_/m2->reduce,m2);
    m3->set_angle(angle3,m3);
    j1->write_angle(j1_);
    j4->write_angle(j4_);

    j1->aim = j1_;
    j2->aim = j2_;
    j3->aim = j3_;
    j4->aim = j4_;
}

void PortArmDisable(void)
{
    Emm42_Motor_SetEnable(&a1, 0);
    Emm42_Motor_SetEnable(&a2, 0);
    Emm42_Motor_SetEnable(&a3, 0);
    Emm42_Motor_SetEnable(&a4, 0);
}

void PortArmEnable(void)
{
    Emm42_Motor_SetEnable(&a1, 1);
    Emm42_Motor_SetEnable(&a2, 1);
    Emm42_Motor_SetEnable(&a3, 1);
    Emm42_Motor_SetEnable(&a4, 1);
}

