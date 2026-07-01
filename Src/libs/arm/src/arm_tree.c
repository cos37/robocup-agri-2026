/**
 * @file arm_tree.c
 * @author cos37 (cos37@qq.com)
 * @brief 树结构表示机械臂的关节和连杆关系，使用 DH 参数法
 * 机械臂的正逆运动学计算基于树结构进行，树的根节点是 base_link，叶子节点是 end_effector
 * @version 0.1
 * @date 2026-07-01
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include "arm_private.h"
#include "arm.h"
#include <string.h>

#define M_PI_2 1.57079632679489661923f

struct ArmTreeNode base_link;
struct ArmTreeNode joint1_link;
struct ArmTreeNode joint2_link;
struct ArmTreeNode joint3_link;
struct ArmTreeNode joint4_link;
struct ArmTreeNode end_grab_link;
struct ArmTreeNode end_camera_link;

/**
 * @brief 初始化一个树节点
 * 
 * @param node 
 * @param name 
 * @param dh_param 
 */
void TreeNodeInit(struct ArmTreeNode* node,char* name,DHParam dh_param)
{
    node->parent = NULL;
    node->child = NULL;
    node->next_sibling = NULL;
    node->joint_motor = NULL; //先初始化为空
    node->gear_ratio = 1.0f; //默认减速比为1
    node->cache_valid = 0;
    strncpy(node->name, name, sizeof(node->name) - 1);
    node->name[sizeof(node->name) - 1] = '\0'; //Ensure null termination
    // 初始化 DH 参数
    node->dh_param = dh_param;
    node->transform = dh_transform(dh_param);
    
}

void ArmTreeInit(void)
{
    // 初始化树节点
    DHParam dh;
    dh.a = 0.0f; dh.alpha = 0.0f; dh.d = 0.10f; dh.theta = 0.0f;
    TreeNodeInit(&base_link, "base_link", dh);

    dh.a = 0.0f; dh.alpha = -M_PI_2; dh.d = 0.0f; dh.theta = 0.0f;
    TreeNodeInit(&joint1_link, "joint1_link", dh);

    dh.a = 0.20f; dh.alpha = 0.0f; dh.d = 0.0f; dh.theta = 0.0f;
    TreeNodeInit(&joint2_link, "joint2_link", dh);

    dh.a = 0.20f; dh.alpha = 0.0f; dh.d = 0.0f; dh.theta = 0.0f;
    TreeNodeInit(&joint3_link, "joint3_link", dh);

    dh.a = 0.05f; dh.alpha = M_PI_2; dh.d = 0.0f; dh.theta = 0.0f;
    TreeNodeInit(&joint4_link, "joint4_link", dh);

    // end effector
    dh.a = 0.05f; dh.alpha = M_PI_2; dh.d = 0.05f; dh.theta = 0.0f;
    TreeNodeInit(&end_grab_link, "end_grab_link", dh);

    // camera link
    dh.a = 0.05f; dh.alpha = M_PI_2; dh.d = -0.05f; dh.theta = 0.0f;
    TreeNodeInit(&end_camera_link, "end_camera_link", dh);

    // 构建树结构
    base_link.child = &joint1_link;
    joint1_link.parent = &base_link;
    joint1_link.child = &joint2_link;
    joint2_link.parent = &joint1_link;
    joint2_link.child = &joint3_link;
    joint3_link.parent = &joint2_link;
    joint3_link.child = &joint4_link;
    joint4_link.parent = &joint3_link;
    joint4_link.child = &end_grab_link;
    end_grab_link.parent = &joint4_link;
    joint4_link.next_sibling = &end_camera_link;
    end_camera_link.parent = &joint4_link;
    
}

/**
 * @brief 更新机械臂树节点的变换矩阵
 * 
 * @param head 
 */
void ArmTreeNodeUpdate(struct ArmTreeNode* head)
{
    if(head == NULL) return;

    float current_joint_angle = ArmReadJointAngler(head->joint_motor)/head->gear_ratio;
    TransformMatrix A = RotationMatrixonlyZ(current_joint_angle);
    head->transform = mat_multiply(&A,&head->transform);

    ArmTreeNodeUpdate(head->child);

    ArmTreeNodeUpdate(head->next_sibling);
    
}
