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
#include <string.h>
#include <stdbool.h>
#include <stdio.h>
#include "arm.h"

enum ArmHandleState_t {
    ARM_STATE_IDLE = 0, //机械臂handle空闲
    ARM_STATE_IKCACULATE = 1, //机械臂接收到空闲请求后，开始计算
    ARM_STATE_DETECT = 2 , //判断是否满足关节限位
    ARM_STATE_MOVING = 3 //使用梯型插值的方法，移动到目标关节
};



static ArmTreeNode_t* base;
static ArmTreeNode_t* j1;
static ArmTreeNode_t* j2;
static ArmTreeNode_t* j3;
static ArmTreeNode_t* dummpy_j34;
static ArmTreeNode_t* j4;
static ArmTreeNode_t* dummpy_link1;
static ArmTreeNode_t* e_grab;
static joint_t* joint1;
static joint_t* joint2;
static joint_t* joint3;
static joint_t* joint4;
static joint_t* j_group[4];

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
    ModefiedDHParam dh = (ModefiedDHParam){0, 0, 0.162f, 0};   //dh顺序 连杆长度a,连杆扭角alpha,连杆偏距d,关节角theta 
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

    //获取对应关节句柄
    joint1 = GetJoint(0);

    joint2 = GetJoint(1);

    joint3 = GetJoint(2);

    joint4 = GetJoint(3);

    j_group[0] = joint1;
    j_group[1] = joint2;
    j_group[2] = joint3;
    j_group[3] = joint4;
}

void RelativeMartixUpdate(void)
{
    float angle1 = joint1->read_angle();
    float angle2 = joint2->read_angle();
    float angle3 = joint3->read_angle();
    float angle4 = joint4->read_angle();
    TransformMatrix t1 = BuildLocalFromModifiedDH(j1->dh_param,angle1);
    TransformMatrix t2 = BuildLocalFromModifiedDH(j2->dh_param,angle2);
    TransformMatrix t3 = BuildLocalFromModifiedDH(j3->dh_param,angle3);
    TransformMatrix t4 = BuildLocalFromModifiedDH(j4->dh_param,angle4);
    ArmTreeNodeProduceLocal(j1,&t1);
    ArmTreeNodeProduceLocal(j2,&t2);
    ArmTreeNodeProduceLocal(j3,&t3);
    ArmTreeNodeProduceLocal(j4,&t4);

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


void ArmIK(float x, float y, float z, float pitch, 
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
    float q4 = pitch + M_PI_2 - offset_tool;   // pitch 即为末端物理姿态角 θ

    // 4. 补偿工具长度，得到腕心位置 (在 R-Z 平面)
    float x_w = l - L_tool * cosf(q4);
    float y_w = z - L_tool * sinf(q4);

    // 5. 二连杆逆解求虚拟肩 q2 和虚拟肘 q3
    // 余弦定理求 cos(q3)
    float cos_q3 = (L1*L1 + L2*L2 - x_w*x_w - y_w*y_w) / (2.0f * L1 * L2);
    // 数值夹紧（防止浮点溢出）
    if (cos_q3 > 1.0f) cos_q3 = 1.0f;
    if (cos_q3 < -1.0f) cos_q3 = -1.0f;

    float q3 = acosf(cos_q3);   

    // 求虚拟肩关节 q2
    float q2 = atan2f(y_w, x_w) + atan2f(L2 * sinf(q3), L1 - L2 * cosf(q3));

    // 6. 虚拟角 → 物理角（逆变换）
    float phys_j2 = PI - q2;
    float phys_j3 = q3 - offset_L;
    // 末端物理姿态角即为 pitch，由 θ = -j2 + j3 + j4 得 j4 = θ + j2 - j3
    float phys_j4 = pitch;

    // 7. 输出
    *j2 = phys_j2;
    *j3 = phys_j3;
    *j4 = phys_j4;
}




/*******************************************************************/
/**
 * @brief 机械臂状态机handle的具体实现
 * 
 */

#define TIMEGAP 1000.0f   //1000.0fms规定运动时间
#define OMEGA_RAD 1.0f
#define TIM_CYCLE 20.0f //20ms
typedef struct Target_Point
{
    float x;

    float y;

    float z;

    float pitch;

}Target_Point_t;

float aim_angle[4] = {0};
float start_anggle[4] = {0}; //在req里进行初始化
float cur_angle[4] = {0};  //req里初始化
Target_Point_t target_point = {0};

static enum ArmHandleState_t arm_state = ARM_STATE_IDLE;

void ArmIdleFunc(void);
void ArmIkcaclulateFunc(void);
void ArmDetectFunc(void);
void ArmMovingFunc(void);

int GetArmState(void)
{
    
    return (int)arm_state;
}

int ArmReq(float x,float y,float z,float pitch,ArmTreeNode_t* axi)
{
    if(arm_state == ARM_STATE_IDLE)
    {
        for(uint8_t i = 0 ;i < 4;i++)
        {
            start_anggle[i] = j_group[i]->read_angle();
            cur_angle[i] = start_anggle[i];
        }
        target_point.x = x;
        target_point.y = y;
        target_point.z = z;
        target_point.pitch = pitch;
        arm_state = ARM_STATE_IKCACULATE;
        return 0;
    }
    return GetArmState();
}

void ArmHandle(void)
{
    switch (arm_state)
    {
    case ARM_STATE_IDLE:
        ArmIdleFunc();
        break;
    case ARM_STATE_IKCACULATE:
        ArmIkcaclulateFunc();
        break;
    case ARM_STATE_DETECT:
        ArmDetectFunc();
        break;
    case ARM_STATE_MOVING:
        ArmMovingFunc();
        break;
    default:
        break;
    }
}

/**
 * @brief 空闲状态
 * 
 */
void ArmIdleFunc(void)
{
    //什么都不做
}

/**
 * @brief 计算状态
 * 
 */
void ArmIkcaclulateFunc(void)
{
    ArmIK(target_point.x,target_point.y,target_point.z,target_point.pitch
    ,&aim_angle[0],&aim_angle[1],&aim_angle[2],&aim_angle[3]);
    arm_state =ARM_STATE_DETECT;
    for(uint8_t i =0;i<4;i++)
    {
        printf("angle[%d] == %.3f \n",i,aim_angle[i]);
    }
}

/**
 * @brief 限位检测
 * 
 */
void ArmDetectFunc(void)
{
    //之后再写
    arm_state = ARM_STATE_MOVING;
}

/**
 * @brief T型插值
 * 
 */
#define THE_MIN_ERROR 0.008726646259971f
float k_angle[4] = {0};
float time_min_gap[4] = {0};

void ArmMovingFunc(void)
{
    static float gap_rad = OMEGA_RAD*TIMEGAP/1000.0f;
    static bool first = true;
    static uint32_t start_tick_ms = 0;
    static uint8_t complete_flag[4] = {0};
    if(first)
    {
        for(uint8_t i =0;i<4;i++)
        {
            k_angle[i] = (aim_angle[i]-start_anggle[i])/TIMEGAP;
            time_min_gap[i] = k_angle[i] * TIM_CYCLE; //每个周期运动间隔
        }
        first = false;
        start_tick_ms =GetTick_ms();
        return ;
    }

    float dt = (GetTick_ms()-start_tick_ms)/1000.0f;
    float next_angle[4] = {0};

    //更新一下关节值
    for(uint8_t i =0;i<4;i++)
    {
        cur_angle[i] = j_group[i]->read_angle();
    }

    //计算下一个关节角度
    for(uint8_t i =0;i<4;i++)
    {
        if(fabs(cur_angle[i] - aim_angle[i]) <= 3*gap_rad)
        {
            next_angle[i] = aim_angle[i];
            complete_flag[i] = 1;
        }else
        {
            next_angle[i] = start_anggle[i] + k_angle[i]*dt;
        }
    }
    //执行
    for(uint8_t i =0;i<4;i++)
    {
        // printf("write_angle = %.4f",next_angle[i]);
        j_group[i]->write_angle(next_angle[i]);
    }

    //判断是否完成
    if(complete_flag[0]&&complete_flag[1]&&complete_flag[2]&&complete_flag[3])
    {
        first =true;
        memset(complete_flag,0,4);
        arm_state =ARM_STATE_IDLE;
    }
}



