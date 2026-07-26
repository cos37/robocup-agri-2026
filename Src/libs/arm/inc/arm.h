#ifndef _ARM_4DOF_
#define _ARM_4DOF_

#include <stdlib.h>
#include "arm_port.h"
#include "arm_tree.h"
#include "arm_matrix.h"

typedef enum {
    STRATEGY_DIRECT = 0,            // 直线插补（无过渡点，风险自负）
    STRATEGY_THREE_SEGMENT = 1,     // 经典抬升-平移-下降（三段式）
    STRATEGY_NONE_STRATEGY = 2,         // 直接走,没策略
} ArmStrategy_t;


void ArmInit(void);
int ArmReq(float x,float y,float z,float pitch,ArmStrategy_t S);
void ArmHandle(void);
int GetArmState(void);
uint8_t IsArmFree(void);
#endif
