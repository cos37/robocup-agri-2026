#ifndef _ARM_PORT_H_
#define _ARM_PORT_H_

#include <stdint.h>

typedef struct motor_port_t {
    void (*set_angle)(float j,struct motor_port_t* this);
    float (*get_angle)(struct motor_port_t* this);
    
    float aim;
    float reduce;
    uint8_t id;
    void* usr_date;
} motor_port_t;

typedef struct joint_t
{
    void(*write_angle)(float j);

    float(*read_angle)(void);

    uint8_t id;

    float joint_min;
    
    float joint_max;

    float aim;

}joint_t;

#define NEW_MOTOR(...)   NewMotor(&(motor_port_t){ __VA_ARGS__ })
#define NEW_JOINT(...)   NewJoint(&(joint_t){ __VA_ARGS__ })


motor_port_t* NewMotor(motor_port_t* init);
motor_port_t* GetMotor(uint8_t id);

joint_t* NewJoint(joint_t* init);
joint_t* GetJoint(uint8_t id);
void ArmPortInit(void);
void ARMMotorAngleReq(void);
uint32_t GetTick_ms(void);
void PortSetJointAngle(float j1_,float j2_,float j3_,float j4_);
void PortArmDisable(void);
void PortArmEnable(void);
#endif
