#ifndef _NAV_SMIPEFY_C_H_
#define _NAV_SMIPEFY_C_H_

#include "nav_list.h"
#include <stdbool.h>
#include <stdint.h>

/* 简化后的路点（导航只需知道 x/y） */
typedef struct {
    float x;
    float y;
    float yaw;
} NavWaypoint_t;

/* C区导航链表初始化（建立环形链表 + 当前节点），需在使用前调用一次 */
void NavSimpefyInit(void);

/**
 * @brief 找出环形链表里 start → end 的步数最小路径
 *
 * 双向环形链表有两个方向：沿 next 走、沿 prve 走。
 * 分别数步数，取较少者，把沿途节点存进内部静态数组。
 *
 * @param head  链表头（哨兵节点）
 * @param start 起点节点（必须在链表中）
 * @param end   终点节点（必须在链表中）
 * @return      路径节点数（含 start 和 end），失败返回 0
 */
int NavFindShortestPath(struct NavListItem *head,
                        struct NavListItem *start,
                        struct NavListItem *end);

/**
 * @brief 对最短路径做共线化简，压入路点队列
 *
 * 用叉积判断连续三点是否共线，去掉直线上的中间节点，
 * 只保留"拐角"节点，然后压入内部路点队列。
 *
 * @param path_count  NavFindShortestPath 返回的节点数
 * @return            队列里的路点数
 */
int NavSimplifyAndEnqueue(int path_count);

/**
 * @brief 一步到位：最短路径 + 共线化简 + 入队
 * @return 队列路点数，失败返回 0
 */
int NavPlanPath(struct NavListItem *head,
                struct NavListItem *start,
                struct NavListItem *end);

/* ---- 路点队列操作（供导航消费） ---- */

bool NavPathQueuePop(NavWaypoint_t *out);
bool NavPathQueueIsEmpty(void);
void NavPathQueueClear(void);

/* ---- 水果 ↔ 导航点映射 ---- */

struct NavListItem* NavGetHead(void);
struct NavListItem* NavGetQRPoint(void);
/* C 区右下转角，也是二号车收集更换区停车点 (2.40, -2.66)。 */
struct NavListItem* NavGetRightLowerTurnPoint(void);
void NavSetCurrent(struct NavListItem* node);
struct NavListItem* NavGetCurrent(void);
void FuritMapping(uint8_t fruit_id, struct NavListItem** WayPoint1,
                  struct NavListItem** WayPoint2);
struct NavListItem* FuritSelectNearest(uint8_t fruit_id);
struct NavListItem* NavLocateNearestNode(float x, float y);

#endif
