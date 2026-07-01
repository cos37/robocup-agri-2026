#ifndef _ARM_4DOF_
#define _ARM_4DOF_

#include "emm42_motor.h"




typedef struct {

    float a;      // 连杆长度 (沿 x 轴)

    float alpha;  // 连杆扭角 (绕 x 轴)

    float d;      // 连杆偏距 (沿 z 轴)

    float theta;  // 关节角 (绕 z 轴)

} DHParam;

typedef struct {
    float m[4][4];
} TransformMatrix;

typedef struct ArmTreeNode{

    char name[20];

    DHParam dh_param;

    TransformMatrix transform;  // 当前节点参考根节点的变换矩阵

    Emm42_Motor_t* joint_motor; // 当前关节电机
    
    float gear_ratio;      //减速比

    uint8_t cache_valid; // 0表示无效(需要重算)，1表示有效

    struct ArmTreeNode* parent;

    struct ArmTreeNode* child;

    struct ArmTreeNode* next_sibling;

}ArmTreeNode_t;

TransformMatrix dh_transform(DHParam param);
TransformMatrix rotation_transform(float roll, float pitch, float yaw);
TransformMatrix RotationMatrixonlyZ(float yaw);
TransformMatrix RotationMatrixonlyX(float roll);
TransformMatrix RotationMatrixonlyY(float pitch);
TransformMatrix mat_multiply(const TransformMatrix *A, const TransformMatrix *B);

void ArmInit(void);
void ArmSetJointRad(uint8_t id,float angler_rad,uint8_t dir);
void ArmSetJointDeg(uint8_t id,uint16_t angler_deg,uint8_t dir);
void ArmGetAngler(void);
float ArmReadJointAngler(Emm42_Motor_t* motor);



#endif
