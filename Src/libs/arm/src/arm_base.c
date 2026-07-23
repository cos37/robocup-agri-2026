#include "arm_port.h"
#include "arm.h"
#include "arm_private.h"

#define MAX_ARM_MOTOR_NUM 5
static motor_port_t Motor_Pool[MAX_ARM_MOTOR_NUM] = {0};
static uint8_t is_used_flag[MAX_ARM_MOTOR_NUM] = {0};

#define MAX_JOINT_NUM 5
static joint_t JointPool[MAX_JOINT_NUM] ={0};
static uint8_t Joint_is_used_flag[MAX_JOINT_NUM] = {0};


motor_port_t* NewMotor(motor_port_t* init)
{
    if (init == NULL) return NULL;


    for (uint8_t i = 0; i < MAX_ARM_MOTOR_NUM; i++) {
        if (is_used_flag[i] && Motor_Pool[i].id == init->id) {
            return NULL; 
        }
    }


    for (uint8_t i = 0; i < MAX_ARM_MOTOR_NUM; i++) {
        if (is_used_flag[i] == 0) {
            motor_port_t* ret = &Motor_Pool[i];
            

            ret->set_angle = init->set_angle;
            ret->get_angle = init->get_angle;
            ret->aim       = init->aim;
            ret->reduce    = init->reduce;
            ret->id        = init->id;        
            ret->usr_date  = init->usr_date;  
            
            is_used_flag[i] = 1;
            return ret;
        }
    }
    return NULL; // 对象池已满
}


motor_port_t* GetMotor(uint8_t id)
{
    if (id >= MAX_ARM_MOTOR_NUM) return NULL;
    for (uint8_t i = 0; i < MAX_ARM_MOTOR_NUM; i++) {
        if (is_used_flag[i] && Motor_Pool[i].id == id) {
            return &Motor_Pool[i];
        }
    }
    return NULL;
}


joint_t* NewJoint(joint_t* init)
{
    if (init == NULL) return NULL;

    // 1. 检查 ID 冲突
    for (uint8_t i = 0; i < MAX_JOINT_NUM; i++) {
        if (Joint_is_used_flag[i] && JointPool[i].id == init->id) {
            return NULL;
        }
    }

    for(uint8_t i = 0; i < MAX_JOINT_NUM; i++) {
        if(Joint_is_used_flag[i] == 0) {
            joint_t* ret = &JointPool[i];
            

            ret->write_angle = init->write_angle;
            ret->read_angle  = init->read_angle;
            ret->id          = init->id;          
            ret->aim         = init->aim;
            ret->joint_min   = init->joint_min;   
            ret->joint_max   = init->joint_max;   
            Joint_is_used_flag[i] = 1;
            return ret;
        }
    }
    return NULL;
}


joint_t* GetJoint(uint8_t id)
{
    if(id >= MAX_JOINT_NUM) return NULL;
    for(uint8_t i = 0; i < MAX_JOINT_NUM; i++) {
        if(Joint_is_used_flag[i] && JointPool[i].id == id) {
            return &JointPool[i];
        }
    }
    return NULL;
}

__attribute__((weak)) uint32_t GetTick_ms(void) {
    return 0; 
}

void ArmInit(void)
{
    ArmPortInit();
    ArmFKInit();
}
