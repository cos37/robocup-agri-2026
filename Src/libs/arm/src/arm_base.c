#include "arm_port.h"
#include "arm.h"
#include "arm_private.h"

#define MAX_ARM_MOTOR_NUM 5
static motor_port_t Motor_Pool[MAX_ARM_MOTOR_NUM] = {0};
static uint8_t is_used_flag[MAX_ARM_MOTOR_NUM] = {0};

motor_port_t* NewMotor(motor_port_t* init)
{
    if (init == NULL) return NULL;

    static uint8_t next_id = 0;
    for (uint8_t i = 0; i < MAX_ARM_MOTOR_NUM; i++) {
        if (is_used_flag[i] == 0) {
            motor_port_t* ret = &Motor_Pool[i];
            ret->set_angle = init->set_angle;
            ret->get_angle = init->get_angle;
            ret->joint_min = init->joint_min;
            ret->joint_max = init->joint_max;
            ret->reduce = init->reduce;
            ret->id = next_id++;      // 正确赋值
            is_used_flag[i] = 1;
            return ret;
        }
    }
    return NULL;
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

void ArmInit(void)
{
    ArmPortInit();
    ArmFKInit();
}