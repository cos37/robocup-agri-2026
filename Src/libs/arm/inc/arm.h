#ifndef _ARM_4DOF_
#define _ARM_4DOF_

#include "emm42_motor.h"










void ArmInit(void);
void ArmSetJointRad(uint8_t id,float angler_rad,uint8_t dir);
void ArmSetJointDeg(uint8_t id,uint16_t angler_deg,uint8_t dir);
void ArmGetAngler(void);
float ArmReadJointAngler(Emm42_Motor_t* motor);


#endif
