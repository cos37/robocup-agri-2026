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
    dh = (ModefiedDHParam){0.03219f, 0, 0, M_PI_2}; // dummpy_link1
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


int ArmIK(float x, float y, float z, float pitch, 
           float* j1, float* j2, float* j3, float* j4)
{
    // ---------- 固定几何参数 ----------
    const float L1 = 0.15f;                // 大臂长度
    const float L2 = 0.239996f;            // 等效小臂长度（J3→J4轴心）
    const float L_tool = 0.16076f;        // 工具长度（J4轴心→末端）
    const float offset_L = 0.209874f;      // L型拐角偏置角
    const float offset_tool = 0.228811066545057f;   // 工具安装偏置角
    const float PI = 3.1415926535f;

    if(sqrt(x*x+y*y+z*z)>0.42f)
    {
        return -1;
    }
    // 1. 基座关节（直接求解）
    *j1 = atan2f(y, x);

    // 2. 水平距离
    float l = sqrtf(x*x + y*y);

    // 3. 虚拟末端朝向角 q4（去掉工具偏置）
    float q4 = pitch + offset_tool;   // pitch 即为末端物理姿态角 θ

    // 4. 补偿工具长度，得到腕心位置 (在 R-Z 平面)
    float x_w = l - L_tool * cosf(q4);
    float y_w = z + L_tool * sinf(q4);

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

void ArmFK(float j1, float j2, float j3, float j4,float* x,float* y,float* z,float *pitch)
{
    // ---------- 固定几何参数 ----------
    const float L1 = 0.15f;                // 大臂长度
    const float L2 = 0.239996f;            // 等效小臂长度（J3→J4轴心）
    const float L_tool = 0.16076f;        // 工具长度（J4轴心→末端）
    const float offset_L = 0.209874f;      // L型拐角偏置角
    const float offset_tool = 0.228811066545057f;   // 工具安装偏置角
    const float PI = 3.1415926535f;

    //转换成关节角
    float q2 = PI - j2;         
    float q3 = j3 + offset_L;
    float q4 = j4 + offset_tool;

    float q = atan2f(L2*sinf(q3),L1-L2*cosf(q3));
    //腕心到原点与x轴的夹角
    float theta = q2 - q;

    //腕心到原点的距离
    float l = sqrt(L1*L1+L2*L2-2*L1*L2*cosf(q3));

    //腕心部分x,y坐标
    float x_w = l*cosf(theta);     
    float y_w = l*sinf(theta);

    float l_ = x_w + L_tool*cosf(q4);
    *z = y_w - L_tool*sinf(q4);

    *x = l_*cosf(j1);
    *y = l_*sinf(j1); 

    *pitch = j4;
    
}



/*******************************************************************/
/**
 * @brief 机械臂状态机handle的具体实现
 * 
 */
#define TIMEGAP 1000.0f   //1000.0fms规定运动时间
#define OMEGA_RAD 1.0f
#define TIM_CYCLE 20.0f //20ms
#define MAX_PATHQUEEN_POOL 10
#define Q_MAX_SIZE 10          
#define JOINT_DIM 4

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
    ARM_STATE_IDLE = 0, //机械臂handle空闲
    ARM_STATE_PLANNING = 1, //规划层,在目标点和起始点规划几个路径点
    ARM_STATE_DETECT = 2 , //判断是否满足关节限位
    ARM_STATE_MOVING = 3 ,//使用梯型插值的方法，移动到目标关节

};





float aim_angle[4] = {0};
float start_anggle[4] = {0}; //在req里进行初始化
float cur_angle[4] = {0};  //req里初始化
static ArmPoint_t target_point = {0};
static ArmPoint_t start_point = {0};
static enum ArmHandleState_t arm_state = ARM_STATE_IDLE;
static ArmStrategy_t path_strategy = STRATEGY_DIRECT;
static SimpleQueue_t arm_path_queue; //简单的队列

void ArmIdleFunc(void);
void ArmPlanningFunc(void);
void ArmDetectFunc(void);
void ArmMovingFunc(void);
void MovingNoInterpolation(void);

int GetArmState(void)
{
    
    return (int)arm_state;
}


int ArmReq(float x,float y,float z,float pitch,ArmStrategy_t S)
{
    if(arm_state == ARM_STATE_IDLE)
    {
        for(uint8_t i = 0 ;i < 4;i++)
        {
            start_anggle[i] = j_group[i]->read_angle();
            cur_angle[i] = start_anggle[i];
        }
        ArmFK(cur_angle[0],cur_angle[1],cur_angle[2],cur_angle[3],&start_point.x,&start_point.y,&start_point.z,&start_point.pitch);
        target_point.x = x;
        target_point.y = y;
        target_point.z = z;
        target_point.pitch = pitch;
        arm_state = ARM_STATE_PLANNING;
        path_strategy = S;
        printf("fk: x = %.3f , y = %.3f ,z = %.3f \r\n",start_point.x,start_point.y,start_point.z);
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
    case ARM_STATE_PLANNING:
        ArmPlanningFunc();
        break;
    case ARM_STATE_DETECT:
        ArmDetectFunc();
        break;
    case ARM_STATE_MOVING:
        MovingNoInterpolation();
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
 * @brief 直线插补器
 * 
 */

void DirectPlaner(void)
{
    static float min_step_len = 0.05f;

    float dx_ = target_point.x-start_point.x;
    float dy_ = target_point.y-start_point.y;
    float dz_ = target_point.z-start_point.z;
    float dpitch = target_point.pitch - start_point.pitch;
    float l = sqrtf(dx_*dx_+dy_*dy_+dz_);

    uint8_t step = (uint8_t)(l/min_step_len);
    QueueNode_t node;
    float joint_node[4] = {0};
    ArmPoint_t p;
    if(step == 0)
    {
        
        memcpy(&node.cart_pos, &target_point, sizeof(ArmPoint_t));
        ArmIK(target_point.x,target_point.y,target_point.z,target_point.pitch,
        &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
        memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
        Queue_Push(&arm_path_queue,&node);
    }else
    {
        uint8_t cur_step = 1;
        uint8_t sum_step = step;
        while(cur_step != sum_step )
        {
            p.x = start_point.x + dx_*cur_step/sum_step;
            p.y = start_point.y + dy_*cur_step/sum_step;
            p.z = start_point.z + dz_*cur_step/sum_step;
            p.pitch = start_point.pitch + dpitch*cur_step/sum_step;
            cur_step++;
            ArmIK(p.x,p.y,p.z,p.pitch,&joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
            memcpy(&node.cart_pos,&p,sizeof(p));
            memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
            Queue_Push(&arm_path_queue,&node);
        }
    }

}

/**
 * @brief 三点式规划
 * 
 */
void ThreePoint(void)
{
    float joint_node[4] = {0};
    QueueNode_t node = {0};
    //先判断当前机械臂末端高度
    if(start_point.z < -0.05f)   //如果末端位置比较低
    {
        //先升高
        ArmIK(start_point.x,start_point.y,0.1f,start_point.pitch,
        &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
        memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
        memcpy(&node.cart_pos,&start_point,sizeof(start_point));
        node.cart_pos.z = 0.1f;
        Queue_Push(&arm_path_queue,&node);

        //然后平移
        ArmIK(target_point.x,target_point.y,0.1f,start_point.pitch,
        &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
        node.cart_pos.x = target_point.x;
        node.cart_pos.y = target_point.y;
        node.cart_pos.z = 0.1f;
        node.cart_pos.pitch = start_point.pitch;
        memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
        Queue_Push(&arm_path_queue,&node);

        //最后达到位置
        ArmIK(target_point.x,target_point.y,target_point.z,target_point.pitch,
        &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
        memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
        memcpy(&node.cart_pos,&target_point,sizeof(target_point));
        Queue_Push(&arm_path_queue,&node);
    }else
    {
        //先平移
        ArmIK(target_point.x,target_point.y,start_point.z,start_point.pitch,
        &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
        node.cart_pos.x = target_point.x;
        node.cart_pos.y = target_point.y;
        node.cart_pos.z = start_point.z;
        node.cart_pos.pitch = start_point.pitch;
        memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
        Queue_Push(&arm_path_queue,&node);

        //最后达到位置
        ArmIK(target_point.x,target_point.y,target_point.z,target_point.pitch,
        &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
        memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
        memcpy(&node.cart_pos,&target_point,sizeof(target_point));
        Queue_Push(&arm_path_queue,&node);
    }
}

void NoPlanning(void)
{
    float joint_node[4] = {0};
    QueueNode_t node = {0};
    ArmIK(target_point.x,target_point.y,target_point.z,target_point.pitch,
    &joint_node[0],&joint_node[1],&joint_node[2],&joint_node[3]);
    memcpy(&node.joint_angle,joint_node,sizeof(node.joint_angle));
    memcpy(&node.cart_pos,&target_point,sizeof(target_point));
    Queue_Push(&arm_path_queue,&node);
}

/**
 * @brief 规划状态
 * 
 */
void ArmPlanningFunc(void)
{
    static bool first = true;
    if(first)
    {
        Queue_Init(&arm_path_queue);
        first = false;
    }

    switch (path_strategy)
    {
    case STRATEGY_DIRECT:
        DirectPlaner();
        break;
    case STRATEGY_THREE_SEGMENT:
        ThreePoint();
        break;
    case STRATEGY_NONE_STRATEGY:
        NoPlanning();
        break;
    default:
        break;
    }
    arm_state = ARM_STATE_DETECT;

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
 * @brief T型插值执行器（支持多段队列）
 */
#define THE_MIN_ERROR 0.008726646259971f

void ArmMovingFunc(void)
{
    // ---------- 段状态变量（静态，保持跨调用） ----------
    static bool first = true;                 // 是否需要加载新段
    static float seg_start[4];               // 当前段起点（弧度）
    static float seg_aim[4];                 // 当前段终点（弧度）
    static float k_angle[4];                 // 斜率（弧度/毫秒）
    static uint32_t start_tick_ms = 0;       // 段开始时刻
    static uint8_t complete_flag[4] = {0};   // 各关节是否到达终点
    static float gap_rad = 0.5f; // 终点判断阈值

    // ---------- ① 首次进入或上一段完成，尝试加载新段 ----------
    if (first) {
        // 从队列中弹出一个目标点
        QueueNode_t target_node;
        if (!Queue_Pop(&arm_path_queue, &target_node)) {
            // 队列空  所有路径点已执行完毕  回到空闲
            first = true;                 // 复位（方便下次调用）
            arm_state = ARM_STATE_IDLE;
            // printf("Path queue empty, back to IDLE.\n");
            return;
        }

        // 加载新段：起点 = 当前实际关节角（消除累积误差）
        for (uint8_t i = 0; i < 4; i++) {
            seg_start[i] = j_group[i]->read_angle();
            seg_aim[i]   = target_node.joint_angle[i];
            // 计算插补斜率（弧度/毫秒）
            k_angle[i] = (seg_aim[i] - seg_start[i]);
        }

        // 复位完成标志
        memset(complete_flag, 0, sizeof(complete_flag));
        start_tick_ms = GetTick_ms();
        first = false;   // 进入执行阶段

        // printf("New segment: start=[%.3f,%.3f,%.3f,%.3f] -> aim=[%.3f,%.3f,%.3f,%.3f]\n",
        //        seg_start[0], seg_start[1], seg_start[2], seg_start[3],
        //        seg_aim[0],   seg_aim[1],   seg_aim[2],   seg_aim[3]);
        // printf("position x = %.3f,y = %.3f ,z = %.3f",)
        return; 
    }

    // ---------- ② 正常插补周期（逐次逼近终点） ----------
    float dt = (GetTick_ms() - start_tick_ms) / 1000.0f;

    // printf("dt = %f",dt);

    float next_angle[4];
    for (uint8_t i = 0; i < 4; i++) {
        // 读取当前实际角度（用于判断是否到达）
        float cur = j_group[i]->read_angle();

        // 如果已接近终点（误差 < 3*步长），直接钳位到终点
        if (fabs(cur - seg_aim[i]) <= 3 * gap_rad) {
            next_angle[i] = seg_aim[i];
            complete_flag[i] = 1;
        } else {
            // 线性插值
            next_angle[i] = seg_start[i] + k_angle[i] * dt; 
            // next_angle[i] = seg_aim[i];
        }
        // 执行
        // printf("angle [%d] = %.3f \r\n",i,next_angle[i]);
        j_group[i]->write_angle(next_angle[i]);
    }

    // ---------- ③ 检查当前段是否完成 ----------
    if (complete_flag[0] && complete_flag[1] && complete_flag[2] && complete_flag[3]) {
        first = true;   // 标记需要加载下一段
        // 注意：不立即清空complete_flag，下个循环first分支会重置
        // printf("Segment reached.\n");
        // 若队列非空，下个周期会立即加载新段；若空则回到IDLE
    }
}

/**
 * @brief 看看机械臂是否空闲
 * 
 * @return uint8_t 
 */
uint8_t IsArmFree(void)
{
    if(arm_state == ARM_STATE_IDLE)
    {
        return 1;
    }
    return 0;
}

// #define THE_MIN_ERROR 0.008726646259971f
// float k_angle[4] = {0};
// float time_min_gap[4] = {0};

// void ArmMovingFunc(void)
// {
//     static float gap_rad = OMEGA_RAD*TIMEGAP/1000.0f;
//     static bool first = true;
//     static uint32_t start_tick_ms = 0;
//     static uint8_t complete_flag[4] = {0};
//     if(first)
//     {
//         QueueNode_t target_node;
//         if (!Queue_Pop(&arm_path_queue, &target_node)) {
//             // 队列空  所有路径点已执行完毕  回到空闲
//             first = true;                 // 复位（方便下次调用）
//             arm_state = ARM_STATE_IDLE;
//             // printf("Path queue empty, back to IDLE.\n");
//             return;
//         }
        
//         for(uint8_t i =0;i<4;i++)
//         {
//             k_angle[i] = (aim_angle[i]-start_anggle[i])/TIMEGAP;
//             time_min_gap[i] = k_angle[i] * TIM_CYCLE; //每个周期运动间隔
//         }
//         first = false;
//         start_tick_ms =GetTick_ms();
//         return ;
//     }

//     float dt = (GetTick_ms()-start_tick_ms)/1000.0f;
//     float next_angle[4] = {0};

//     //更新一下关节值
//     for(uint8_t i =0;i<4;i++)
//     {
//         cur_angle[i] = j_group[i]->read_angle();
//     }

//     //计算下一个关节角度
//     for(uint8_t i =0;i<4;i++)
//     {
//         if(fabs(cur_angle[i] - aim_angle[i]) <= 3*gap_rad)
//         {
//             next_angle[i] = aim_angle[i];
//             complete_flag[i] = 1;
//         }else
//         {
//             next_angle[i] = start_anggle[i] + k_angle[i]*dt;
//         }
//     }
//     //执行
//     for(uint8_t i =0;i<4;i++)
//     {
//         // printf("write_angle = %.4f",next_angle[i]);
//         j_group[i]->write_angle(next_angle[i]);
//     }

//     //判断是否完成
//     if(complete_flag[0]&&complete_flag[1]&&complete_flag[2]&&complete_flag[3])
//     {
//         first =true;
//         memset(complete_flag,0,4);
//         arm_state =ARM_STATE_IDLE;
//     }
// }

void MovingNoInterpolation(void)
{
    static bool first = true;                 // 是否需要加载新段
    static float seg_aim[4];                 // 当前段终点（弧度）
    static uint8_t complete_flag[4] = {0};   // 各关节是否到达终点
    static float gap_rad = 0.02f; // 终点判断阈值
    static uint32_t last_tick = 0;

    if (first) {
        // 从队列中弹出一个目标点
        QueueNode_t target_node;
        if (!Queue_Pop(&arm_path_queue, &target_node)) {
            // 队列空  所有路径点已执行完毕  回到空闲
            first = true;                 // 复位（方便下次调用）
            arm_state = ARM_STATE_IDLE;
            // printf("Path queue empty, back to IDLE.\n");
            return;
        }

        // 加载新段：起点 = 当前实际关节角（消除累积误差）
        for (uint8_t i = 0; i < 4; i++) {

            seg_aim[i]   = target_node.joint_angle[i];
        }

        // // 复位完成标志
        memset(complete_flag, 0, sizeof(complete_flag));
        first = false;   // 进入执行阶段
        // for (uint8_t i = 0; i < 4; i++)
        // {
        //     j_group[i]->write_angle(seg_aim[i]);
        // }
        PortSetJointAngle(seg_aim[0],seg_aim[1],seg_aim[2],seg_aim[3]);
        
        last_tick = GetTick_ms();
        return; 
    }

    if(GetTick_ms()-last_tick >= 1000)
    {
        // for (uint8_t i = 0; i < 4; i++)
        // {
        //     j_group[i]->write_angle(seg_aim[i]);
        // }
        PortSetJointAngle(seg_aim[0],seg_aim[1],seg_aim[2],seg_aim[3]);
        last_tick = GetTick_ms();
    }
    
    for (uint8_t i = 0; i < 4; i++) {
        // 读取当前实际角度（用于判断是否到达）
        float cur = j_group[i]->read_angle();

        // 如果已接近终点（误差 < 3*步长），直接钳位到终点
        if (fabs(cur - seg_aim[i]) <= 3 * gap_rad) {
            
            complete_flag[i] = 1;
        }         
    }

    if (complete_flag[0] && complete_flag[1] && complete_flag[2] && complete_flag[3]) {
        first = true;   // 标记需要加载下一段
    }

}
