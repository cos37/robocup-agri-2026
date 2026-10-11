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





ArmTreeNode_t* base;
static ArmTreeNode_t* j1;
static ArmTreeNode_t* j2;
static ArmTreeNode_t* j3;
static ArmTreeNode_t* dummpy_j34;
static ArmTreeNode_t* j4;
static ArmTreeNode_t* dummpy_link1;
ArmTreeNode_t* e_grab;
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
    ModefiedDHParam dh = (ModefiedDHParam){0, 0, 0.1420f, 0};   // base 是坐标原点 (0,0,0)
    SetDHParams(base, dh);
    dh = (ModefiedDHParam){0, 0, 0.058f, 0};   //dh顺序 连杆长度a,连杆扭角alpha,连杆偏距d,关节角theta 
    SetDHParams(j1, dh);
    dh = (ModefiedDHParam){0, M_PI_2, 0, M_PI}; // j2 (上臂 L1=0.15)
    SetDHParams(j2, dh);
    dh = (ModefiedDHParam){0.15f, 0, 0, -M_PI_2}; // j3 关节节点
    SetDHParams(j3, dh);
    dh = (ModefiedDHParam){0.05f, 0, 0.0f, -M_PI_2}; // dummpy_j34 (前臂 L2≈0.24)
    SetDHParams(dummpy_j34, dh);
    dh = (ModefiedDHParam){0.23473f, 0, 0.0f, -M_PI_2}; // j4 关节节点
    SetDHParams(j4, dh);
    dh = (ModefiedDHParam){0.072f, 0, 0, M_PI_2}; // dummpy_link1 (工具 L_tool≈0.16)
    SetDHParams(dummpy_link1, dh);
    dh = (ModefiedDHParam){0.13822f, 0, 0, 0}; // e_grab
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

    // 为固定节点（非关节）计算并发布局部变换矩阵，这些矩阵在整个运动过程中不变
    TransformMatrix t;
    t = BuildLocalFromModifiedDH(base->dh_param, 0.0f);
    ArmTreeNodeProduceLocal(base, &t);

    t = BuildLocalFromModifiedDH(dummpy_j34->dh_param, 0.0f);
    ArmTreeNodeProduceLocal(dummpy_j34, &t);

    t = BuildLocalFromModifiedDH(dummpy_link1->dh_param, 0.0f);
    ArmTreeNodeProduceLocal(dummpy_link1, &t);

    t = BuildLocalFromModifiedDH(e_grab->dh_param, 0.0f);
    ArmTreeNodeProduceLocal(e_grab, &t);
}

void RelativeMartixUpdate(void)
{
    float angle1 = joint1->read_angle();
    float angle2 = joint2->read_angle();
    float angle3 = joint3->read_angle();
    float angle4 = joint4->read_angle();
    TransformMatrix t1 = BuildLocalFromModifiedDH(j1->dh_param,angle1);
    TransformMatrix t2 = BuildLocalFromModifiedDH(j2->dh_param,-angle2);
    TransformMatrix t3 = BuildLocalFromModifiedDH(j3->dh_param,angle3);
    TransformMatrix t4 = BuildLocalFromModifiedDH(j4->dh_param,angle4-angle3+angle2);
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

/**
 * @brief 获取机械臂末端的齐次变换矩阵（基于运动学树和矩阵库）
 *
 * 1. 从硬件读取当前关节角度，更新关节节点的局部变换矩阵
 * 2. 从根节点递归更新整棵树的绝对变换矩阵
 * 3. 返回末端执行器 (e_grab) 的绝对变换矩阵
 *
 * @return TransformMatrix 末端在世界坐标系下的 4x4 齐次变换矩阵
 */
TransformMatrix GetArmEndMartix(void)
{
    RelativeMartixUpdate();           // 用当前关节角度更新局部矩阵
    ArmTreeNodeUpdate(base);          // 递归传播，计算所有绝对矩阵
    return *e_grab->p_absolute;       // 返回末端绝对位姿矩阵
}

/**
 * @brief 定时更新运动学树中所有节点的矩阵（供定时器/周期任务调用）
 *
 * 调用频率建议 50~200Hz，内部做两件事：
 *   1. 从硬件读取各关节当前角度，更新关节节点的局部变换矩阵
 *   2. 从根节点递归更新整棵树的绝对变换矩阵
 *
 * 调用后，任意节点的 p_absolute 指向其最新的绝对位姿矩阵，
 * 读者可直接通过 e_grab->p_absolute 获取末端位姿（双缓冲保证线程安全）。
 *
 * 典型用法：在 10ms 定时器中断中调用
 *   void TIM_IRQHandler(void) { ArmMatrixUpdate(); }
 */
void ArmMatrixUpdate(void)
{
    RelativeMartixUpdate();
    ArmTreeNodeUpdate(base);
}

int ArmIK(float x, float y, float z, float pitch,
           float* j1, float* j2, float* j3, float* j4)
{
    // ---------- 固定几何参数 ----------
    const float L1 = 0.15f;                // 大臂长度
    const float L2 = 0.239996f;            // 等效小臂长度（J3→J4轴心）
    const float L_tool = 0.16076f;        // 工具长度（J4轴心→末端）
    const float offset_L = 0.209874f;      // L型拐角偏置角
    const float offset_tool = 0.480234f;   // 工具安装偏置角
    const float SHOULDER_Z = 0.2f;       // 肩关节在 base 坐标系中的 Z (j1.d)
    const float PI = 3.1415926535f;

    // 将 base 坐标系下的 z 转换到肩关节坐标系
    float z_sh = z - SHOULDER_Z;

    if(sqrt(x*x+y*y+z_sh*z_sh)>0.6f)
    {
        return -1;
    }
    // 1. 基座关节（直接求解）

    *j1 = atan2f(y, x);

    // 2. 水平距离
    float l = sqrtf(x*x + y*y);

    // 3. 虚拟末端朝向角 q4（去掉工具偏置）
    float q4 = pitch + offset_tool;   // pitch 即为末端物理姿态角 θ

    // 4. 补偿工具长度，得到腕心位置 (在 R-Z 平面，肩关节坐标系)
    float x_w = l - L_tool * cosf(q4);
    float y_w = z_sh + L_tool * sinf(q4);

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
    return 0;
}

/**
 * @brief 正向运动学：给定四个关节角度，计算末端位姿
 *
 * 使用矩阵库和运动学树来计算，而非手动三角函数。
 * 好处：DH 参数只在一处定义 (ArmFKInit)，修改 DH 参数后 FK 自动更新，
 * 无需同步修改此函数中的几何常量。
 *
 * @param angle1 关节1角度 (rad)
 * @param angle2 关节2角度 (rad)
 * @param angle3 关节3角度 (rad)
 * @param angle4 关节4角度 (rad)
 * @param x 输出末端 x 坐标
 * @param y 输出末端 y 坐标
 * @param z 输出末端 z 坐标
 * @param pitch 输出末端俯仰角 (rad)
 */
void ArmFK(float angle1, float angle2, float angle3, float angle4,
           float* x, float* y, float* z, float *pitch)
{
    // 1. 根据给定关节角度，构建各关节的局部变换矩阵并发布到树节点
    TransformMatrix t1 = BuildLocalFromModifiedDH(j1->dh_param, angle1);
    TransformMatrix t2 = BuildLocalFromModifiedDH(j2->dh_param, -angle2);
    TransformMatrix t3 = BuildLocalFromModifiedDH(j3->dh_param, angle3);
    TransformMatrix t4 = BuildLocalFromModifiedDH(j4->dh_param, angle4-angle3+angle2);
    ArmTreeNodeProduceLocal(j1, &t1);
    ArmTreeNodeProduceLocal(j2, &t2);
    ArmTreeNodeProduceLocal(j3, &t3);
    ArmTreeNodeProduceLocal(j4, &t4);

    // 2. 从根节点递归更新整棵树的绝对变换矩阵
    ArmTreeNodeUpdate(base);

    // 3. 从末端执行器的绝对矩阵中提取位置 (平移分量)
    TransformMatrix T = *e_grab->p_absolute;
    *x = T.m[0][3];
    *y = T.m[1][3];
    *z = T.m[2][3];

    *pitch = angle4;  // 末端姿态角即为关节4的角度
}

/**
 * @brief 几何法正向运动学（与 IK 共用同一套几何参数，用于校准矩阵 FK）
 *
 * 此函数是 ArmIK 的逆过程，使用的 L1/L2/L_tool/SHOULDER_Z/offset_L/offset_tool
 * 与 ArmIK 完全一致。若 ArmFK（矩阵法）与此函数输出不一致，说明 DH 参数表需要修正。
 */
void ArmFK_Geom(float angle1, float angle2, float angle3, float angle4,
                float* x, float* y, float* z, float* pitch)
{
    const float L1 = 0.15f;
    const float L2 = 0.239996f;
    const float L_tool = 0.16076f;
    const float offset_L = 0.209874f;
    const float offset_tool = 0.480234f;
    const float SHOULDER_Z = 0.215f;

    // 物理角 → 虚拟角（与 IK 中的逆变换对应）
    float q2 = M_PI - angle2;
    float q3 = angle3 + offset_L;
    float q4 = angle4 + offset_tool;

    // 腕心在肩关节坐标系的 R-Z 平面位置
    float x_w = L1 * cosf(q2) - L2 * cosf(q2 - q3);
    float y_w = L1 * sinf(q2) - L2 * sinf(q2 - q3);

    // 末端 = 腕心 + 工具偏移
    float l_ = x_w + L_tool * cosf(q4);
    *x = l_ * cosf(angle1);
    *y = l_ * sinf(angle1);
    *z = y_w - L_tool * sinf(q4) + SHOULDER_Z;
    *pitch = angle4;
}

/**
 * @brief 获取末端工具坐标系的指定轴在世界坐标系中的单位方向向量
 *
 * 利用矩阵库：旋转矩阵的列向量即为工具坐标系的轴在世界系中的方向。
 * 这直接复用了 DH→矩阵→绝对位姿 的完整计算链路。
 *
 * @param axis 0=X轴, 1=Y轴, 2=Z轴（通常Z轴为工具前进/接近方向）
 * @param dx   [出] 方向向量的X分量
 * @param dy   [出] 方向向量的Y分量
 * @param dz   [出] 方向向量的Z分量
 */
void ArmGetToolAxis(int axis, float* dx, float* dy, float* dz)
{
    TransformMatrix T = GetArmEndMartix();
    *dx = T.m[0][axis];
    *dy = T.m[1][axis];
    *dz = T.m[2][axis];
}

/**
 * @brief 沿末端工具坐标系方向相对移动
 *
 * 核心思路（全用矩阵库完成）：
 *   1. GetArmEndMartix() 拿到末端当前位姿矩阵 T_cur（世界系下的4x4齐次矩阵）
 *   2. 用 TranslationMatrix 构造工具系下的平移量 T_rel
 *   3. 矩阵乘法合成目标位姿：T_target = T_cur * T_rel
 *      （右乘 = 在工具系中变换，矩阵乘法的结合律自动处理旋转变换）
 *   4. 从 T_target 提取目标位置，调用 ArmReq 发起运动
 *
 * @param dx  沿工具X轴位移 (米)
 * @param dy  沿工具Y轴位移 (米)
 * @param dz  沿工具Z轴位移 (米)，正值=工具前进方向
 * @param S   路径策略
 * @return 0 成功, 非0=机械臂忙（ArmReq的返回值）
 */
int ArmMoveRel(float dx, float dy, float dz, ArmStrategy_t S)
{
    // 1. 获取当前末端在世界系下的位姿矩阵
    TransformMatrix T_cur = GetArmEndMartix();

    // 2. 构建工具坐标系下的相对平移变换
    TransformMatrix T_rel = TranslationMatrix(dx, dy, dz);

    // 3. 矩阵合成：右乘 = 在工具系中变换
    //    T_target = T_cur * T_rel
    //    T_cur 的旋转部分自动将工具系位移旋转到世界系
    TransformMatrix T_target = mat_multiply(&T_cur, &T_rel);

    // 4. 从目标矩阵中提取世界系位置
    float target_x = T_target.m[0][3];
    float target_y = T_target.m[1][3];
    float target_z = T_target.m[2][3];

    // 5. 姿态不变（纯平移），保持当前 pitch
    float sin_p = -T_cur.m[2][0];
    if (sin_p > 1.0f)  sin_p = 1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;
    float cur_pitch = asinf(sin_p);

    // 6. 发起运动请求
    return ArmReq(target_x, target_y, target_z, cur_pitch, S);
}



/*******************************************************************/
/**
 * @brief 机械臂状态机handle的具体实现
 *
 */
#define Q_MAX_SIZE     10
#define JOINT_DIM      4
#define ARM_MOVE_TIMEOUT_MS  1000   // 单段运动超时时间 (ms)
#define MOVE_TIMEOUT_RETRY_MAX  3   // 超时后重发未完成关节的上限次数

typedef struct ArmPoint
{
    float x;

    float y;

    float z;

    float pitch;

}ArmPoint_t;

// 队列中每个节点存储的内容
typedef struct {
    float joint_angle[JOINT_DIM];  // 关节弧度值
    ArmPoint_t cart_pos;           // 对应的末端笛卡尔坐标 (x, y, z, pitch)
} QueueNode_t;

// 循环队列结构体
typedef struct {
    QueueNode_t buffer[Q_MAX_SIZE];
    uint8_t head;     // 队首索引（读位置）
    uint8_t tail;     // 队尾索引（写位置）
    uint8_t count;    // 当前已存节点数量
} SimpleQueue_t;


/*******队列操作**********/
/**
 * @brief 初始化队列（清空）
 */
void Queue_Init(SimpleQueue_t *q) 
{
    q->head = 0;
    q->tail = 0;
    q->count = 0;
}

/**
 * @brief 判断队列是否为空
 */
static inline bool Queue_IsEmpty(SimpleQueue_t *q) 
{
    return (q->count == 0);
}

/**
 * @brief 判断队列是否已满
 */
static inline bool Queue_IsFull(SimpleQueue_t *q) 
{
    return (q->count >= Q_MAX_SIZE);
}

/**
 * @brief 入队：将数据拷贝到队尾
 * @return true: 成功; false: 队列已满
 */
bool Queue_Push(SimpleQueue_t *q, const QueueNode_t *p_data) 
{
    if (Queue_IsFull(q)) {
        return false; // 溢出保护，规划层应限制点数量
    }
    
    // 拷贝结构体（包含浮点数组和坐标）
    q->buffer[q->tail] = *p_data; 
    
    // 移动尾指针（循环）
    q->tail = (q->tail + 1) % Q_MAX_SIZE;
    q->count++;
    return true;
}

/**
 * @brief 出队：从队首取出数据并移除
 * @return true: 成功; false: 队列为空
 */
bool Queue_Pop(SimpleQueue_t *q, QueueNode_t *p_out) 
{
    if (Queue_IsEmpty(q)) {
        return false;
    }
    
    // 拷贝数据到输出指针
    if (p_out != NULL) {
        *p_out = q->buffer[q->head];
    }
    
    // 移动头指针（循环）
    q->head = (q->head + 1) % Q_MAX_SIZE;
    q->count--;
    return true;
}

/**
 * @brief 窥视队首元素（不移除）
 */
bool Queue_Peek(SimpleQueue_t *q, QueueNode_t *p_out) 
{
    if (Queue_IsEmpty(q) || p_out == NULL) {
        return false;
    }
    *p_out = q->buffer[q->head];
    return true;
}

/**
 * @brief 清空队列（直接重置计数，快速恢复）
 */
void Queue_Clear(SimpleQueue_t *q) 
{
    q->head = 0;
    q->tail = 0;
    q->count = 0;
}


enum ArmHandleState_t {
    ARM_STATE_IDLE = 0,       // 空闲，等待请求
    ARM_STATE_PLANNING = 1,   // 路径规划
    ARM_STATE_VALIDATE = 2,   // 路径校验（关节限位检查）
    ARM_STATE_MOVING = 3,     // 执行运动
    ARM_STATE_ERROR = 4,      // 错误状态，需手动清除
};






static ArmPoint_t target_point = {0};
static ArmPoint_t start_point = {0};
static enum ArmHandleState_t arm_state = ARM_STATE_IDLE;
static ArmStrategy_t path_strategy = STRATEGY_DIRECT;
static SimpleQueue_t arm_path_queue;
static bool planning_entered = false;   // Planning 状态的首次进入标志
static enum ArmError_t arm_error = ARM_ERR_NONE;

void ArmPlanningFunc(void);
void ArmValidateFunc(void);
void ArmMovingFunc(void);
void MovingNoInterpolation(void);

int GetArmState(void)
{
    return (int)arm_state;
}

uint8_t IsArmFree(void)
{
    return (arm_state == ARM_STATE_IDLE) ? 1 : 0;
}

int ArmGetError(void)
{
    return (int)arm_error;
}

void ArmClearError(void)
{
    if (arm_state == ARM_STATE_ERROR) {
        arm_state = ARM_STATE_IDLE;
    }
    arm_error = ARM_ERR_NONE;
}

void ArmAbort(void)
{
    Queue_Clear(&arm_path_queue);
    arm_state = ARM_STATE_IDLE;
    arm_error = ARM_ERR_NONE;
    planning_entered = false;
}

int ArmReq(float x, float y, float z, float pitch, ArmStrategy_t S)
{
    if (arm_state != ARM_STATE_IDLE) {
        return (int)arm_state;   // 忙或错误，返回当前状态
    }

    // 用当前关节角做一次 FK，确定起始位姿
    float cur_angle[4];
    for (uint8_t i = 0; i < 4; i++) {
        cur_angle[i] = j_group[i]->read_angle();
    }
    ArmFK(cur_angle[0], cur_angle[1], cur_angle[2], cur_angle[3],
          &start_point.x, &start_point.y, &start_point.z, &start_point.pitch);

    target_point.x = x;
    target_point.y = y;
    target_point.z = z;
    target_point.pitch = pitch;

    // 初始化队列和 planning 进入标志
    Queue_Init(&arm_path_queue);
    planning_entered = true;
    arm_error = ARM_ERR_NONE;

    arm_state = ARM_STATE_PLANNING;
    path_strategy = S;

    printf("fk: x=%.3f y=%.3f z=%.3f\r\n",
           start_point.x, start_point.y, start_point.z);
    return 0;
}

void ArmHandle(void)
{
    switch (arm_state)
    {
    case ARM_STATE_IDLE:
        break;   // 空闲，什么都不做
    case ARM_STATE_PLANNING:
        ArmPlanningFunc();
        break;
    case ARM_STATE_VALIDATE:
        ArmValidateFunc();
        break;
    case ARM_STATE_MOVING:
        if (path_strategy == STRATEGY_SMOOTH) {
            ArmMovingFunc();
        } else {
            MovingNoInterpolation();
        }
        break;
    case ARM_STATE_ERROR:
        break;   // 停在错误状态，等待 ArmClearError()
    default:
        break;
    }
}

/**
 * @brief 直线插补器 — 在起止点之间等距插入 N 个中间点
 *
 * 改进点：
 *   1. 使用浮点比例 t = i/N，消除整数除法精度损失
 *   2. 循环 i=1..N，包含终点 (i=N 时 t=1.0)
 *   3. 步长从 5cm → 1cm，路径更平滑
 *   4. 上限 20 点防止队列溢出
 */
void DirectPlaner(void)
{
    const float step_len = 0.01f;   // 每段约 1cm
    const uint8_t max_steps = 20;   // 最多 20 段 (20cm)

    float dx = target_point.x - start_point.x;
    float dy = target_point.y - start_point.y;
    float dz = target_point.z - start_point.z;
    float dp = target_point.pitch - start_point.pitch;
    float dist = sqrtf(dx*dx + dy*dy + dz*dz);

    uint8_t n = (uint8_t)(dist / step_len);
    if (n < 1) n = 1;
    if (n > max_steps) n = max_steps;

    QueueNode_t node;
    float jnt[4];

    for (uint8_t i = 1; i <= n; i++) {
        float t = (float)i / (float)n;   // 浮点比例, i=n 时 t=1.0 即终点
        ArmPoint_t p;
        p.x     = start_point.x     + dx * t;
        p.y     = start_point.y     + dy * t;
        p.z     = start_point.z     + dz * t;
        p.pitch = start_point.pitch + dp * t;

        if (ArmIK(p.x, p.y, p.z, p.pitch,
                  &jnt[0], &jnt[1], &jnt[2], &jnt[3]) != 0) {
            arm_error = ARM_ERR_IK_FAILED;
            return;
        }
        memcpy(&node.cart_pos, &p, sizeof(p));
        memcpy(&node.joint_angle, jnt, sizeof(jnt));
        Queue_Push(&arm_path_queue, &node);
    }
}

/**
 * @brief 三点式规划 — 抬升→平移→下降（或平移→下降，取决于当前高度）
 *
 * 中间过渡点做 pitch 的线性插值，避免姿态突变。
 * 抬升高度 = max(start.z, target.z) + safe_z，确保不撞障碍物。
 */
void ThreePoint(void)
{
    const float safe_z = 0.1f;      // 安全高度 (m)

    float joint_node[4] = {0};
    QueueNode_t node = {0};
    int ik_ok = 0;

    // 过渡高度：max(起点, 终点) + 安全余量
    float lift_z = (start_point.z > target_point.z ? start_point.z : target_point.z) + safe_z;

    // 起点或终点低于安全高度时走三段式，否则直接平移
    if (start_point.z < safe_z || target_point.z < safe_z) {
        // ===== 三阶段：升 → 平移 → 降 =====

        // 阶段1：抬升（保持 start pitch）
        ik_ok = ArmIK(start_point.x, start_point.y, lift_z, start_point.pitch,
                      &joint_node[0], &joint_node[1], &joint_node[2], &joint_node[3]);
        if (ik_ok != 0) { arm_error = ARM_ERR_IK_FAILED; return; }
        memcpy(&node.joint_angle, joint_node, sizeof(node.joint_angle));
        node.cart_pos.x = start_point.x;
        node.cart_pos.y = start_point.y;
        node.cart_pos.z = lift_z;
        node.cart_pos.pitch = start_point.pitch;
        Queue_Push(&arm_path_queue, &node);

        // 阶段2：平移（pitch 线性过渡到目标的一半）
        float mid_pitch = start_point.pitch + (target_point.pitch - start_point.pitch) * 0.5f;
        ik_ok = ArmIK(target_point.x, target_point.y, lift_z, mid_pitch,
                      &joint_node[0], &joint_node[1], &joint_node[2], &joint_node[3]);
        if (ik_ok != 0) { arm_error = ARM_ERR_IK_FAILED; return; }
        node.cart_pos.x = target_point.x;
        node.cart_pos.y = target_point.y;
        node.cart_pos.z = lift_z;
        node.cart_pos.pitch = mid_pitch;
        memcpy(&node.joint_angle, joint_node, sizeof(node.joint_angle));
        Queue_Push(&arm_path_queue, &node);

        // 阶段3：下降（到位）
        ik_ok = ArmIK(target_point.x, target_point.y, target_point.z, target_point.pitch,
                      &joint_node[0], &joint_node[1], &joint_node[2], &joint_node[3]);
        if (ik_ok != 0) { arm_error = ARM_ERR_IK_FAILED; return; }
        memcpy(&node.joint_angle, joint_node, sizeof(node.joint_angle));
        memcpy(&node.cart_pos, &target_point, sizeof(target_point));
        Queue_Push(&arm_path_queue, &node);

    } else {
        // ===== 两阶段：平移 → 下降（已经在安全高度以上）=====

        ik_ok = ArmIK(target_point.x, target_point.y, start_point.z, start_point.pitch,
                      &joint_node[0], &joint_node[1], &joint_node[2], &joint_node[3]);
        if (ik_ok != 0) { arm_error = ARM_ERR_IK_FAILED; return; }
        node.cart_pos.x = target_point.x;
        node.cart_pos.y = target_point.y;
        node.cart_pos.z = start_point.z;
        node.cart_pos.pitch = start_point.pitch;
        memcpy(&node.joint_angle, joint_node, sizeof(node.joint_angle));
        Queue_Push(&arm_path_queue, &node);

        // 到位
        ik_ok = ArmIK(target_point.x, target_point.y, target_point.z, target_point.pitch,
                      &joint_node[0], &joint_node[1], &joint_node[2], &joint_node[3]);
        if (ik_ok != 0) { arm_error = ARM_ERR_IK_FAILED; return; }
        memcpy(&node.joint_angle, joint_node, sizeof(node.joint_angle));
        memcpy(&node.cart_pos, &target_point, sizeof(target_point));
        Queue_Push(&arm_path_queue, &node);
    }
}

void NoPlanning(void)
{
    float joint_node[4] = {0};
    QueueNode_t node = {0};
    if (ArmIK(target_point.x, target_point.y, target_point.z, target_point.pitch,
              &joint_node[0], &joint_node[1], &joint_node[2], &joint_node[3]) != 0) {
        arm_error = ARM_ERR_IK_FAILED;
        return;
    }
    memcpy(&node.joint_angle, joint_node, sizeof(node.joint_angle));
    memcpy(&node.cart_pos, &target_point, sizeof(target_point));
    Queue_Push(&arm_path_queue, &node);
}

/**
 * @brief 规划状态 — 进入时生成路径队列，完成后自动转入 VALIDATE
 */
void ArmPlanningFunc(void)
{
    if (planning_entered) {
        Queue_Init(&arm_path_queue);
        planning_entered = false;
    }

    switch (path_strategy) {
    case STRATEGY_DIRECT:
        DirectPlaner();
        break;
    case STRATEGY_THREE_SEGMENT:
        ThreePoint();
        break;
    case STRATEGY_NONE_STRATEGY:
        NoPlanning();
        break;
    case STRATEGY_SMOOTH:
        NoPlanning();   // SMOOTH 策略：规划阶段一样，区别在执行阶段
        break;
    default:
        break;
    }

    // 检查规划阶段是否出错
    if (arm_error != ARM_ERR_NONE) {
        arm_state = ARM_STATE_ERROR;
        printf("[ARM] planning error: %d\r\n", (int)arm_error);
    } else {
        arm_state = ARM_STATE_VALIDATE;
    }
}

/**
 * @brief 路径校验 — 遍历队列中所有路径点，检查每个关节角是否在限位范围内
 *
 * 进入 MOVING 之前做一次完整校验，避免运动中才发现关节超限。
 */
void ArmValidateFunc(void)
{
    if (Queue_IsEmpty(&arm_path_queue)) {
        arm_state = ARM_STATE_IDLE;   // 空队列，直接结束
        return;
    }

    // 遍历队列副本（只看不移除），检查每个点的关节角
    uint8_t idx = arm_path_queue.head;
    for (uint8_t n = 0; n < arm_path_queue.count; n++) {
        QueueNode_t *p_node = &arm_path_queue.buffer[idx];

        for (uint8_t j = 0; j < 4; j++) {
            float ang = p_node->joint_angle[j];
            if (ang < j_group[j]->joint_min || ang > j_group[j]->joint_max) {
                arm_error = ARM_ERR_JOINT_LIMIT;
                arm_state = ARM_STATE_ERROR;
                printf("[ARM] joint %d limit: %.3f not in [%.3f, %.3f]\r\n",
                       j, ang, j_group[j]->joint_min, j_group[j]->joint_max);
                return;
            }
        }

        idx = (idx + 1) % Q_MAX_SIZE;
    }

    // 全部通过 → 执行运动
    arm_state = ARM_STATE_MOVING;
}



/**
 * @brief T型插值执行器 — 按最大关节速率同步插值
 *
 * 速率模型：
 *   - 每段的运动时间由转角最大的关节决定: T = max(|Δθ_i|) / V_MAX
 *   - 所有关节同步完成，保证末端走直线（笛卡尔规划时）
 *   - V_MAX = 1.0 rad/s（可调）
 */
void ArmMovingFunc(void)
{
    static bool first = true;
    static float seg_start[4];
    static float seg_aim[4];
    static float seg_time;             // 本段规划时间 (秒)
    static uint32_t seg_start_tick;    // 本段起始时刻
    static uint8_t complete_flag[4];
    static const float gap_rad = 0.02f;
    static const float V_MAX = 1.0f;   // 最大关节角速度 rad/s
    static const float T_MIN = 0.1f;   // 最短段时长 (秒)

    if (first) {
        QueueNode_t target_node;
        if (!Queue_Pop(&arm_path_queue, &target_node)) {
            first = true;
            arm_state = ARM_STATE_IDLE;
            return;
        }

        // 计算各关节转角差，取最大者决定段时长
        float max_delta = 0.0f;
        for (uint8_t i = 0; i < 4; i++) {
            seg_start[i] = j_group[i]->read_angle();
            seg_aim[i]   = target_node.joint_angle[i];
            float d = fabsf(seg_aim[i] - seg_start[i]);
            if (d > max_delta) max_delta = d;
        }

        seg_time = max_delta / V_MAX;
        if (seg_time < T_MIN) seg_time = T_MIN;

        memset(complete_flag, 0, sizeof(complete_flag));
        seg_start_tick = GetTick_ms();
        first = false;
        return;
    }

    // ---- 超时检测 ----
    if (GetTick_ms() - seg_start_tick > (uint32_t)(seg_time * 1000.0f + 2000.0f)) {
        arm_error = ARM_ERR_TIMEOUT;
        arm_state = ARM_STATE_ERROR;
        first = true;
        printf("[ARM] smooth move timeout\r\n");
        return;
    }

    float dt = (GetTick_ms() - seg_start_tick) / 1000.0f;
    float t = dt / seg_time;   // 0..1 的进展比例
    if (t > 1.0f) t = 1.0f;

    float next_angle[4];
    for (uint8_t i = 0; i < 4; i++) {
        float cur = j_group[i]->read_angle();

        if (fabsf(cur - seg_aim[i]) <= 3.0f * gap_rad) {
            next_angle[i] = seg_aim[i];
            complete_flag[i] = 1;
        } else {
            next_angle[i] = seg_start[i] + (seg_aim[i] - seg_start[i]) * t;
        }
        j_group[i]->write_angle(next_angle[i]);
    }

    if (complete_flag[0] && complete_flag[1] && complete_flag[2] && complete_flag[3]) {
        first = true;
    }
}

void MovingNoInterpolation(void)
{
    static bool first = true;
    static float seg_aim[4];
    static uint8_t complete_flag[4] = {0};
    static float gap_rad = 0.03f;
    static uint32_t segment_start_tick = 0;   // 当前段开始时刻，用于超时检测
    static uint8_t timeout_retry = 0;         // 超时后重发未完成关节的次数

    if (first) {
        timeout_retry = 0;
        QueueNode_t target_node;
        if (!Queue_Pop(&arm_path_queue, &target_node)) {
            first = true;   // 复位
            arm_state = ARM_STATE_IDLE;
            return;
        }

        for (uint8_t i = 0; i < 4; i++) {
            seg_aim[i] = target_node.joint_angle[i];
        }

        memset(complete_flag, 0, sizeof(complete_flag));
        PortSetJointAngle(seg_aim[0], seg_aim[1], seg_aim[2], seg_aim[3]);

        segment_start_tick = GetTick_ms();
        first = false;
        return;
    }

    // ---- 超时检测 ----
    if (GetTick_ms() - segment_start_tick > ARM_MOVE_TIMEOUT_MS) {
        printf("[ARM] move timeout\r\n");
        printf("  J1: cur=%.3f aim=%.3f ok=%d\r\n",
               j_group[0]->read_angle(), seg_aim[0], complete_flag[0]);
        printf("  J2: cur=%.3f aim=%.3f ok=%d\r\n",
               j_group[1]->read_angle(), seg_aim[1], complete_flag[1]);
        printf("  J3: cur=%.3f aim=%.3f ok=%d\r\n",
               j_group[2]->read_angle(), seg_aim[2], complete_flag[2]);
        printf("  J4: cur=%.3f aim=%.3f ok=%d\r\n",
               j_group[3]->read_angle(), seg_aim[3], complete_flag[3]);

        // 超过重发上限才判错误；否则重发未完成关节并重新计时
        if (++timeout_retry > MOVE_TIMEOUT_RETRY_MAX) {
            arm_error = ARM_ERR_TIMEOUT;
            arm_state = ARM_STATE_ERROR;
            first = true;
            printf("[ARM] move timeout retry exhausted\r\n");
            return;
        }

        for (uint8_t i = 0; i < 4; i++) {
            if (!complete_flag[i]) {
                printf("[ARM] re-send J%d -> %.3f\r\n", i + 1, (double)seg_aim[i]);
                j_group[i]->write_angle(seg_aim[i]);
            }
        }
        segment_start_tick = GetTick_ms();   // 重新计时
        return;
    }

    // 检查各关节是否到达目标
    for (uint8_t i = 0; i < 4; i++) {
        float cur = j_group[i]->read_angle();
        if (fabsf(cur - seg_aim[i]) <= 3.0f * gap_rad) {
            complete_flag[i] = 1;
        }
    }

    if (complete_flag[0] && complete_flag[1] && complete_flag[2] && complete_flag[3]) {
        first = true;   // 加载下一段
    }
}
