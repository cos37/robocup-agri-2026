#ifndef _ARM_TREE_H__
#define _ARM_TREE_H__

#include "arm_matrix.h"
#include <stdint.h>
#define M_PI_2 1.57079632679489661923f
#define M_PI 3.14159265358979323846f
typedef struct ArmTreeNode {

    char name[20];                  // 节点唯一名称（用于回调匹配）

    ModefiedDHParam dh_param;            // 固定几何参数
    
    TransformMatrix* p_local;       // 指向当前有效的局部变换矩阵 (生产者提供)

    TransformMatrix* p_absolute;    // 指向当前有效的绝对变换矩阵 (消费者计算)

    struct ArmTreeNode* parent;

    struct ArmTreeNode* child;

    struct ArmTreeNode* next_sibling;

    uint8_t node_id;                    

} ArmTreeNode_t;

void SetDHParams(ArmTreeNode_t* node, ModefiedDHParam dh);
ArmTreeNode_t* NewTreeNode(const char* name);
void DeleteTreeNode(ArmTreeNode_t* node);
void LinkParentChild(ArmTreeNode_t* parent, ArmTreeNode_t* child);
void LinkSibling(ArmTreeNode_t* node, ArmTreeNode_t* sibling);
ArmTreeNode_t* FindRootNode(ArmTreeNode_t* node);
ArmTreeNode_t* FindNodeByName(ArmTreeNode_t* root, const char* name);
TransformMatrix GetTransformBetweenNodes(ArmTreeNode_t* parent, ArmTreeNode_t* child);
void ArmTreeNodeUpdate(ArmTreeNode_t* head);
void ArmTreeNodeProduceLocal(ArmTreeNode_t* node, TransformMatrix* new_local);

#endif
