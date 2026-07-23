#ifndef _ARM_4DOF_
#define _ARM_4DOF_

#include <stdlib.h>
#include "arm_port.h"
#include "arm_tree.h"
#include "arm_matrix.h"

void ArmInit(void);
int ArmReq(float x,float y,float z,float pitch,ArmTreeNode_t* axi);
void ArmHandle(void);
int GetArmState(void);
#endif
