#ifndef _ARM_TREE_H__
#define _ARM_TREE_H__

#include "arm_matrix.h"
#include <stdint.h>

typedef struct ArmTreeNode {

    char name[20];                  // 节点唯一名称（用于回调匹配）

    DHParam dh_param;            // 固定几何参数
    
    TransformMatrix* p_local;       // 指向当前有效的局部变换矩阵 (生产者提供)

    TransformMatrix* p_absolute;    // 指向当前有效的绝对变换矩阵 (消费者计算)

    struct ArmTreeNode* parent;

    struct ArmTreeNode* child;

    struct ArmTreeNode* next_sibling;

    uint8_t node_id;                    

} ArmTreeNode_t;

ArmTreeNode_t* NewTreeNode(const char* name);
void DeleteTreeNode(ArmTreeNode_t* node);
void LinkParentChild(ArmTreeNode_t* parent, ArmTreeNode_t* child);
void LinkSibling(ArmTreeNode_t* node, ArmTreeNode_t* sibling);
TransformMatrix GetTransformBetweenNodes(ArmTreeNode_t* parent, ArmTreeNode_t* child);
void ArmTreeNodeUpdate(struct ArmTreeNode* head);
void ArmTreeNodeProduceLocal(struct ArmTreeNode* node, TransformMatrix* new_local);

#endif
