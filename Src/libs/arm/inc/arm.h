#ifndef _ARM_4DOF_
#define _ARM_4DOF_

#include <stdlib.h>
#include "arm_port.h"
#include "arm_tree.h"
#include "arm_matrix.h"

typedef enum {
    STRATEGY_DIRECT = 0,            // 直线插补（无过渡点，风险自负）
    STRATEGY_THREE_SEGMENT = 1,     // 经典抬升-平移-下降（三段式）
    STRATEGY_NONE_STRATEGY = 2,     // 直接走,没策略
    STRATEGY_SMOOTH = 3,            // T型速度插值（平滑运动）
} ArmStrategy_t;

/* 机械臂错误码 */
typedef enum ArmError_t {
    ARM_ERR_NONE = 0,               // 无错误
    ARM_ERR_IK_FAILED = -1,         // IK 无解（目标点超出工作空间）
    ARM_ERR_JOINT_LIMIT = -2,       // 规划点超出关节限位
    ARM_ERR_TIMEOUT = -3,           // 运动超时（电机可能卡住或通信断开）
} ArmError_t;


void ArmInit(void);
int ArmReq(float x,float y,float z,float pitch,ArmStrategy_t S);
void ArmHandle(void);
int GetArmState(void);
uint8_t IsArmFree(void);
void ArmAbort(void);
int ArmGetError(void);
void ArmClearError(void);
void ArmMatrixUpdate(void);

void ArmDisable(void);
void ArmEnable(void);

/* 直接访问运动学树节点 */
extern struct ArmTreeNode* base;
extern struct ArmTreeNode* e_grab;

/* 工具坐标系相对运动（基于矩阵库） */
void ArmGetToolAxis(int axis, float* dx, float* dy, float* dz);
int ArmMoveRel(float dx, float dy, float dz, ArmStrategy_t S);
void ArmFK(float a1, float a2, float a3, float a4,
           float* x, float* y, float* z, float* pitch);
void ArmFK_Geom(float a1, float a2, float a3, float a4,
                float* x, float* y, float* z, float* pitch);
#endif
