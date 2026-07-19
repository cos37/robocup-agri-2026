#ifndef _ARM_PORT_H_
#define _ARM_PORT_H_

#include <stdint.h>

typedef struct motor_port_t {
    void (*set_angle)(float j,void* this);
    float (*get_angle)(void* this);
    float joint_min;
    float joint_max;
    float reduce;
    uint8_t id;
    void* usr_date;
} motor_port_t;

motor_port_t* NewMotor(motor_port_t* init);
motor_port_t* GetMotor(uint8_t id);
void ArmPortInit(void);
#endif