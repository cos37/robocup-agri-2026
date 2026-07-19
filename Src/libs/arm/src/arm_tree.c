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
#include "arm_tree.h"
#include <string.h>
#include "cmsis_gcc.h"

#define MAX_NODES 20
static ArmTreeNode_t node_pool[MAX_NODES] = {0};
static TransformMatrix g_local_pool[MAX_NODES][2] __attribute__((section(".ccmram")));
static TransformMatrix g_abs_pool[MAX_NODES][2] __attribute__((section(".ccmram")));
//写入索引
static uint8_t g_local_wr_idx[MAX_NODES]; 
static uint8_t g_abs_wr_idx[MAX_NODES]; 

/**
 * @brief 从节点池中创建一个新的树节点
 * 
 * @param name 
 * @return ArmTreeNode_t* 
 */
ArmTreeNode_t* NewTreeNode(const char* name) {

    for (int i = 0; i < MAX_NODES; i++) {

        if (node_pool[i].name[0] == '\0') {

            strncpy(node_pool[i].name, name, sizeof(node_pool[i].name)-1);

            node_pool[i].name[sizeof(node_pool[i].name)-1] = '\0';

            node_pool[i].parent = NULL;

            node_pool[i].child = NULL;

            node_pool[i].next_sibling = NULL;

            node_pool[i].node_id = i;  

            node_pool[i].p_local = &g_local_pool[i][0];

            node_pool[i].p_absolute = &g_abs_pool[i][0];

            *node_pool[i].p_local = IdentityMatrix();

            *node_pool[i].p_absolute = IdentityMatrix();

            g_local_wr_idx[i] = 0;

            g_abs_wr_idx[i] = 0;

            return &node_pool[i];

        }
    }
    return NULL;
}

/**
 * @brief 删除一个节点
 * 
 * @param node 
 */
void FreeTreeNode(ArmTreeNode_t* node)
{
    if(node == NULL) return;
    node->name[0] = '\0';
    node->parent = NULL;
    node->child = NULL;
    node->next_sibling = NULL;
    node->node_id = 0;
    node->p_local = NULL;
    node->p_absolute = NULL;
}

/**
 * @brief 连接父节点和子节点,当父节点已有子节点时，将新子节点添加为最后一个兄弟节点
 * 
 * @param parent 
 * @param child 
 */
void LinkParentChild(ArmTreeNode_t* parent, ArmTreeNode_t* child) {

    if (parent == NULL || child == NULL) return;

    // ===== 关键增强：遍历 child 及其所有兄弟，统一设置父指针 =====

    ArmTreeNode_t* iter = child;

    while (iter != NULL) {

        iter->parent = parent;

        iter = iter->next_sibling;

    }

    // ===== 原有追加逻辑保持不变 =====

    if (parent->child == NULL) {

        parent->child = child;

    } else {

        ArmTreeNode_t* sibling = parent->child;

        while (sibling->next_sibling != NULL) {

            sibling = sibling->next_sibling;

        }
        
        sibling->next_sibling = child;
    }
}

/**
 * @brief 连接兄弟节点,将 sibling 添加为 node 的最后一个兄弟节点
 * 
 * @param node 
 * @param sibling 
 */
void LinkSibling(ArmTreeNode_t* node, ArmTreeNode_t* sibling) {

    if (node == NULL || sibling == NULL) return;

    while (node->next_sibling != NULL) {

        node = node->next_sibling;

    }

    node->next_sibling = sibling;

    sibling->next_sibling = NULL;

    sibling->parent = node->parent;

}

/**
 * @brief 通过名字寻找节点
 * 
 * @param root 
 * @param name 
 * @return ArmTreeNode_t* 
 */
ArmTreeNode_t* FindNodeByName(ArmTreeNode_t* root, const char* name)
{
    if(root == NULL) return NULL;
    if(strcmp(root->name,name) == 0)
    {
        return root;
    }
    ArmTreeNode_t* found = FindNodeByName(root->child,name);
    if(found != NULL) return found;
    return FindNodeByName(root->next_sibling,name);
}

/**
 * @brief 寻找根节点
 * 
 * @param node 
 * @return ArmTreeNode_t* 
 */
ArmTreeNode_t* FindRootNode(ArmTreeNode_t* node)
{
    ArmTreeNode_t* ret = node;
    
    while(ret->parent != NULL)
    {
        ret = ret->parent;
    }

    return ret;
}

/**
 * @brief 递归更新树中所有节点的绝对变换矩阵,使用了双缓冲和内存屏障来确保线程安全
 * 
 * @param head 
 */
void ArmTreeNodeUpdate(ArmTreeNode_t* head) {

    if (head == NULL) return;

    // 捕获局部指针（原子读取）
    TransformMatrix* local_ptr = head->p_local;

    uint8_t id = head->node_id;

    // 1. 计算绝对矩阵，写入后台缓冲
    TransformMatrix* abs_back = &g_abs_pool[id][g_abs_wr_idx[id]];

    if (head->parent != NULL) {

        TransformMatrix* parent_abs = head->parent->p_absolute;

        mat_multiply_to(parent_abs, local_ptr, abs_back);

    } else {
        // 根节点：绝对 = 局部
        memcpy(abs_back, local_ptr, sizeof(TransformMatrix));
    }

    // 2. 内存屏障，确保写入完成
    __DMB();

    // 3. 原子发布绝对矩阵指针
    head->p_absolute = abs_back;

    // 4. 切换写入索引
    g_abs_wr_idx[id] ^= 1;

    // 5. 递归更新子节点（子节点会使用父节点已发布的 p_absolute）
    ArmTreeNodeUpdate(head->child);

    ArmTreeNodeUpdate(head->next_sibling);
}   


/**
 * @brief 生成新的局部变换矩阵,使用了双缓冲和内存屏障来确保线程安全
 * 
 * @param node 
 * @param new_local 
 */
void ArmTreeNodeProduceLocal(ArmTreeNode_t* node, TransformMatrix* new_local) {

    if (node == NULL || new_local == NULL) return;

    uint8_t id = node->node_id;

    // 1. 写入后台缓冲（当前 wr_idx 指向的块）
    TransformMatrix* back = &g_local_pool[id][g_local_wr_idx[id]];

    memcpy(back, new_local, sizeof(TransformMatrix));

    // 2. 内存屏障，确保数据写入完成
    __DMB();

    // 3. 原子发布指针（单条 STR 指令）
    node->p_local = back;

    // 4. 切换写入索引，下次写到另一块
    g_local_wr_idx[id] ^= 1;
}

/**
 * @brief 获取两个节点之间的变换矩阵
 * 
 * @param parent
 * @param child
 * @return TransformMatrix
 */
TransformMatrix GetTransformBetweenNodes(ArmTreeNode_t* parent, ArmTreeNode_t* child) {
    if (parent == NULL || child == NULL) {
        return IdentityMatrix();
    }

    // 1. 获取子节点的绝对变换矩阵
    TransformMatrix* child_abs = child->p_absolute;

    // 2. 获取父节点的绝对变换矩阵
    TransformMatrix* parent_abs = parent->p_absolute;

    // 3. 计算父节点绝对矩阵的逆
    TransformMatrix parent_inv = transform_inverse(*parent_abs);

    // 4. 计算从父节点到子节点的变换矩阵
    TransformMatrix result = mat_multiply(&parent_inv, child_abs);

    return result;
}

/**
 * @brief 设置节点的 DH 参数
 * 
 * @param node
 * @param dh
 */
void SetDHParams(ArmTreeNode_t* node, ModefiedDHParam dh) {
    if (node == NULL) return;
    node->dh_param = dh;
}
