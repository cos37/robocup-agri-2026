/**
 * @file arm_fkik.c
 * @author cos37 (cos37@qq.com)
 * @brief 这里做机械臂的正逆运动学计算，使用了 DH 参数法
 * @version 0.1
 * @date 2026-07-01
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "arm_private.h"
#include <math.h>
#include "arm_matrix.h"
#include "arm_tree.h"
#include "arm.h"


static ArmTreeNode_t* base;
static ArmTreeNode_t* j1;
static ArmTreeNode_t* j2;
static ArmTreeNode_t* j3;
static ArmTreeNode_t* dummpy_j34;
static ArmTreeNode_t* j4;
static ArmTreeNode_t* dummpy_link1;
static ArmTreeNode_t* e_grab;

void ArmFKInit(void)
{
    base = NewTreeNode("base");
    j1 = NewTreeNode("j1");
    j2 = NewTreeNode("j2");
    j3 = NewTreeNode("j3");
    dummpy_j34 = NewTreeNode("d_j34");
    j4 = NewTreeNode("j4");
    dummpy_link1 = NewTreeNode("d1");
    e_grab = NewTreeNode("grab");
    // ArmTreeNode_t* e_camera = NewTreeNode("camera");

    LinkParentChild(base, j1);
    LinkParentChild(j1, j2);
    LinkParentChild(j2, j3);
    LinkParentChild(j3, dummpy_j34);
    LinkParentChild(dummpy_j34, j4);
    LinkParentChild(j4, dummpy_link1);
    LinkParentChild(dummpy_link1, e_grab);
    // LinkParentChild(dummpy_link1, e_camera);

    // 设置 DH 参数
    ModefiedDHParam dh = (ModefiedDHParam){0, 0, 0.10f, 0};   //dh顺序 连杆长度a,连杆扭角alpha,连杆偏距d,关节角theta 
    SetDHParams(base, dh);
    dh = (ModefiedDHParam){0, 0, 0.058f, 0};   //dh顺序 连杆长度a,连杆扭角alpha,连杆偏距d,关节角theta 
    SetDHParams(j1, dh);
    dh = (ModefiedDHParam){0, M_PI_2, 0, M_PI}; // j2
    SetDHParams(j2, dh);
    dh = (ModefiedDHParam){0.15f, 0, 0, -M_PI_2}; // j3
    SetDHParams(j3, dh);
    dh = (ModefiedDHParam){0.05f, 0, 0.0f, -M_PI_2}; // dummpy_j34
    SetDHParams(dummpy_j34, dh);
    dh = (ModefiedDHParam){0.23473f, 0, 0.0f, -M_PI_2}; // j4
    SetDHParams(j4, dh);
    dh = (ModefiedDHParam){0.0755f, 0, 0, M_PI_2}; // dummpy_link1
    SetDHParams(dummpy_link1, dh);
    dh = (ModefiedDHParam){0.10163f, 0, 0, 0}; // e_grab
    SetDHParams(e_grab, dh);
}




void SwichJointToQ(float j2, float j3, float *q2, float *q3)
{
    *q2 = M_PI - j2;                                    // 虚拟肩关节
    *q3 = -j2 + j3 + 0.209874f;                         // 虚拟肘关节（去偏置）
     // 虚拟末端朝向（去工具偏置）
}

void SwichQToJoint(float q2, float q3, float *j2, float *j3)
{
    // 1. 从虚拟肩关节还原物理肩关节
    *j2 = M_PI - q2;

    // 2. 从虚拟肘关节还原物理肘关节（加回L型偏置）
    *j3 = q3 + (*j2) - 0.209874f;

}


void ArmFK(float x, float y, float z, float pitch, 
           float* j1, float* j2, float* j3, float* j4)
{
    // ---------- 固定几何参数 ----------
    const float L1 = 0.15f;                // 大臂长度
    const float L2 = 0.239996f;            // 等效小臂长度（J3→J4轴心）
    const float L_tool = 0.126605f;        // 工具长度（J4轴心→末端）
    const float offset_L = 0.209874f;      // L型拐角偏置角
    const float offset_tool = 0.638936f;   // 工具安装偏置角
    const float PI = 3.1415926535f;

    // 1. 基座关节（直接求解）
    *j1 = atan2f(y, x);

    // 2. 水平距离
    float l = sqrtf(x*x + y*y);

    // 3. 虚拟末端朝向角 q4（去掉工具偏置）
    float q4 = pitch - offset_tool;   // pitch 即为末端物理姿态角 θ

    // 4. 补偿工具长度，得到腕心位置 (在 R-Z 平面)
    float x_w = l - L_tool * cosf(q4);
    float y_w = z - L_tool * sinf(q4);

    // 5. 二连杆逆解求虚拟肩 q2 和虚拟肘 q3
    // 余弦定理求 cos(q3)
    float cos_q3 = (x_w*x_w + y_w*y_w - L1*L1 - L2*L2) / (2.0f * L1 * L2);
    // 数值夹紧（防止浮点溢出）
    if (cos_q3 > 1.0f) cos_q3 = 1.0f;
    if (cos_q3 < -1.0f) cos_q3 = -1.0f;
    // 这里只取负解（肘部向上/下，根据你的机械臂构型选择）
    float q3 = -acosf(cos_q3);   

    // 求虚拟肩关节 q2
    float q2 = atan2f(y_w, x_w) - atan2f(L2 * sinf(q3), L1 + L2 * cosf(q3));

    // 6. 虚拟角 → 物理角（逆变换）
    float phys_j2 = PI - q2;
    float phys_j3 = q3 + phys_j2 - offset_L;
    // 末端物理姿态角即为 pitch，由 θ = -j2 + j3 + j4 得 j4 = θ + j2 - j3
    float phys_j4 = pitch + phys_j2 - phys_j3;

    // 7. 输出
    *j2 = phys_j2;
    *j3 = phys_j3;
    *j4 = phys_j4;
}



