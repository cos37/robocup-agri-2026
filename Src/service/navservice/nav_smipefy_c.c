/**
 * @file nav_smipefy_c.c
 * @brief C区导航简单版
 *
 * 节点连成环形链表后，给定 start/end 求步数最小路径，
 * 再用叉积判共线去掉直线上的中间节点，压入路点队列。
 */

#include "nav_smipefy_c.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>

#ifndef PI
#define PI 3.14159265f
#endif

/* C 区实测导航地图（2026-08-16），位置单位 m，yaw 单位 rad。 */
#define C_NEAR_ROW_Y          (-1.94f)
#define C_FAR_ROW_Y           (-2.68f)
#define C_NEAR_FIRST_X        0.545f
#define C_FAR_FIRST_X         1.95f
#define C_WORK_POINT_STEP_X   0.50f
#define C_TURN_X              2.45f
#define C_LEFT_TURN_X         0.06f

/* 二维码扫描位保持原参数，不属于实测地图中的左端转弯点。 */
#define C_QR_X                0.06f
#define C_QR_Y                (-2.61f)
#define C_QR_YAW              (-PI / 2.0f)

/* ===================================================================
 * 环形链表节点定义（C区 8 个点 + temp + qr）
 *
 * 布局：
 *   outl(outr 侧)   outr(outl 侧)
 *    1(左0)          5(右0)
 *    2(左1)          6(右1)
 *    3(左2)          7(右2)
 *    4(左3)          8(右3)
 *   temp             qr
 *
 * 前进/后退代价小，转弯代价大 → 所以只保留拐角点。
 * =================================================================== */

static struct NavListItem head = {0};
static struct NavListItem LeftGruop[4]  = {0};
static struct NavListItem rightGruop[4] = {0};
static struct NavListItem QR_Point = {0};
static struct NavListItem TempNode  = {0};
static struct NavListItem UpPoint[2] = {0};
static struct NavListItem LeftTurnPoint = {0};

/* 当前小车所在链表节点（上次到达的路点） */
static struct NavListItem* current_node = NULL;

/**
 * @brief 简单C区导航初始化
 */
void NavSimpefyInit(void)
{
    struct NavListItem* p;

    CreateNavListItemStatic(&head);

    /* 第一个点 TEMP */
    TempNode.x = C_LEFT_TURN_X;
    TempNode.y = C_NEAR_ROW_Y;
    TempNode.yaw = 0.0f;
    AddNavListItemTail(&head, &TempNode);

    /* 左列抓取节点 (x = 0.545, 1.045, 1.545, 2.045) */
    for (int i = 0; i < 4; i++) {
        p = &LeftGruop[i];
        p->x = C_NEAR_FIRST_X + C_WORK_POINT_STEP_X * i;
        p->y = C_NEAR_ROW_Y;
        p->yaw = 0.0f;
        AddNavListItemTail(&head, p);
    }

    /* 上侧两个转弯点 (2.45, -1.94) → (2.45, -2.68) */
    for (int i = 0; i < 2; i++) {
        p = &UpPoint[i];
        p->x = C_TURN_X;
        p->y = (i == 0) ? C_NEAR_ROW_Y : C_FAR_ROW_Y;
        p->yaw = (i == 0) ? 0.0f : -PI;
        AddNavListItemTail(&head, p);
    }

    /* 右列抓取节点 (x = 1.95, 1.45, 0.95, 0.45)，y=-2.68 */
    for (int i = 0; i < 4; i++) {
        p = &rightGruop[i];
        p->x = C_FAR_FIRST_X - C_WORK_POINT_STEP_X * i;
        p->y = C_FAR_ROW_Y;
        p->yaw = -PI;
        AddNavListItemTail(&head, p);
    }

    /* 远排左端转弯点：这不是二维码扫描点。 */
    LeftTurnPoint.x = C_LEFT_TURN_X;
    LeftTurnPoint.y = C_FAR_ROW_Y;
    LeftTurnPoint.yaw = -PI;
    AddNavListItemTail(&head, &LeftTurnPoint);

    /* 二维码扫描点保持原位置和朝向。 */
    QR_Point.x = C_QR_X;
    QR_Point.y = C_QR_Y;
    QR_Point.yaw = C_QR_YAW;
    AddNavListItemTail(&head, &QR_Point);

    /* 初始当前位置为 TEMP */
    current_node = &TempNode;
}

/* ===================================================================
 * 内部静态缓冲
 * =================================================================== */

#define NAV_MAX_PATH_LEN   16U          /* 路径最多节点数 */
#define NAV_PATH_QUEUE_LEN 16U          /* 路点队列容量 */
#define COLLINEAR_EPS      1e-4f        /* 共线判定阈值 (m) */

static struct NavListItem *nav_path_nodes[NAV_MAX_PATH_LEN];
static int  nav_path_count = 0;

/* ---- 路点队列（环形缓冲，FIFO） ---- */
static NavWaypoint_t nav_path_queue[NAV_PATH_QUEUE_LEN];
static int nav_queue_head  = 0;
static int nav_queue_tail  = 0;
static int nav_queue_count = 0;

static bool NavQueuePush(float x, float y, float yaw)
{
    if (nav_queue_count >= (int)NAV_PATH_QUEUE_LEN) {
        return false;
    }
    nav_path_queue[nav_queue_tail].x = x;
    nav_path_queue[nav_queue_tail].y = y;
    nav_path_queue[nav_queue_tail].yaw = yaw;
    nav_queue_tail = (nav_queue_tail + 1) % NAV_PATH_QUEUE_LEN;
    nav_queue_count++;
    return true;
}

/* ===================================================================
 * 1. 找 start → end 的步数最小路径
 * =================================================================== */

int NavFindShortestPath(struct NavListItem *head,
                        struct NavListItem *start,
                        struct NavListItem *end)
{
    if (start == NULL || end == NULL) {
        return 0;
    }

    /* start == end：路径就一个节点 */
    if (start == end) {
        nav_path_nodes[0] = start;
        nav_path_count = 1;
        return 1;
    }

    /* 1) 沿 next 走，数步数（跳过 head 哨兵节点） */
    int fwd_steps = 0;
    struct NavListItem *p = start;
    while (p != end) {
        p = p->next;
        if (p == head) continue;   /* 哨兵不是真实路点，跳过且不计数 */
        fwd_steps++;
        if (fwd_steps > (int)NAV_MAX_PATH_LEN) {
            return 0;   /* 安全护栏：end 不可达 */
        }
    }

    /* 2) 沿 prve 走，数步数 */
    int bwd_steps = 0;
    p = start;
    while (p != end) {
        p = p->prve;
        if (p == head) continue;
        bwd_steps++;
        if (bwd_steps > (int)NAV_MAX_PATH_LEN) {
            return 0;
        }
    }

    /* 3) 取步数较少的方向 */
    bool go_forward = (fwd_steps <= bwd_steps);
    int  steps      = go_forward ? fwd_steps : bwd_steps;

    /* 4) 收集沿途节点（含 start、end，跳过 head） */
    int count = 0;
    nav_path_nodes[count++] = start;

    int collected = 0;
    p = start;
    while (collected < steps) {
        p = go_forward ? p->next : p->prve;
        if (p == head) continue;   /* 跳过哨兵，不占 collected */
        nav_path_nodes[count++] = p;
        collected++;
    }

    nav_path_count = count;
    return count;
}

/* ===================================================================
 * 2. 叉积判共线化简 + 压入队列
 * =================================================================== */

/* 三点叉积： (B-A) × (C-A)，≈0 说明 A、B、C 共线 */
static float NavCross(struct NavListItem *a,
                      struct NavListItem *b,
                      struct NavListItem *c)
{
    float abx = b->x - a->x;
    float aby = b->y - a->y;
    float acx = c->x - a->x;
    float acy = c->y - a->y;
    return abx * acy - aby * acx;
}

int NavSimplifyAndEnqueue(int path_count)
{
    if (path_count <= 0 || path_count > (int)NAV_MAX_PATH_LEN) {
        return 0;
    }

    /* 清空旧队列 */
    nav_queue_head = nav_queue_tail = nav_queue_count = 0;

    /* 起点一定保留 */
    struct NavListItem *first = nav_path_nodes[0];
    NavQueuePush(first->x, first->y, first->yaw);
    int last_kept = 0;   /* 上一个保留节点在 nav_path_nodes 里的下标 */

    /* 中间节点：与前后两保留点不共线才保留 */
    for (int i = 1; i < path_count - 1; i++) {
        struct NavListItem *a = nav_path_nodes[last_kept];
        struct NavListItem *b = nav_path_nodes[i];
        struct NavListItem *c = nav_path_nodes[i + 1];

        if (fabsf(NavCross(a, b, c)) > COLLINEAR_EPS) {
            NavQueuePush(b->x, b->y, b->yaw);
            last_kept = i;
        }
        /* 共线则丢弃 b，last_kept 不变，继续用 a 和下一个 c 判断 */
    }

    /* 终点一定保留 */
    struct NavListItem *last = nav_path_nodes[path_count - 1];
    NavQueuePush(last->x, last->y, last->yaw);

    return nav_queue_count;
}

/* ===================================================================
 * 3. 一步到位
 * =================================================================== */

int NavPlanPath(struct NavListItem *head,
                struct NavListItem *start,
                struct NavListItem *end)
{
    int count = NavFindShortestPath(head, start, end);
    if (count == 0) {
        return 0;
    }
    return NavSimplifyAndEnqueue(count);
}

/* ===================================================================
 * 路点队列操作
 * =================================================================== */

bool NavPathQueuePop(NavWaypoint_t *out)
{
    if (nav_queue_count == 0 || out == NULL) {
        return false;
    }
    *out = nav_path_queue[nav_queue_head];
    nav_queue_head = (nav_queue_head + 1) % NAV_PATH_QUEUE_LEN;
    nav_queue_count--;
    return true;
}

bool NavPathQueueIsEmpty(void)
{
    return (nav_queue_count == 0);
}

void NavPathQueueClear(void)
{
    nav_queue_head = nav_queue_tail = nav_queue_count = 0;
}

/**
 * @brief 取链表头哨兵节点（供 NavPlanPath 传入）
 */
struct NavListItem* NavGetHead(void)
{
    return &head;
}

/**
 * @brief 水果编号 → 可抓取的导航点
 *
 * 中间的水果（5~8）左右两行都能抓，返回两个导航点；
 * 两边的水果（1~4 左 / 9~12 右）只有一个导航点，WayPoint2 置 NULL。
 * 调用方应先把 *WayPoint1 / *WayPoint2 初始化为 NULL。
 */
void FuritMapping(uint8_t fruit_id, struct NavListItem** WayPoint1, struct NavListItem** WayPoint2)
{
    if (fruit_id == 0) {
        printf("no zero point \r\n");
        return;
    }
    if (fruit_id > 12) {
        printf("no such point \r\n");
        return;
    }

    /* 水果在左边：只有左侧导航点 */
    if (fruit_id <= 4) {
        *WayPoint1 = &LeftGruop[4 - fruit_id];
        *WayPoint2 = NULL;
        return;
    }

    /* 水果在右边：只有右侧导航点 */
    if (fruit_id >= 9) {
        *WayPoint1 = &rightGruop[fruit_id - 9];
        *WayPoint2 = NULL;
        return;
    }

    /* 水果在中间（5~8）：左右两侧都能抓 */
    {
        uint8_t left_id  = 8 - fruit_id;
        uint8_t right_id = fruit_id - 5;
        *WayPoint1 = &LeftGruop[left_id];
        *WayPoint2 = &rightGruop[right_id];
        return;
    }
}

/* ---- 当前节点跟踪（小车沿链表流动，记上次到达的路点） ---- */

void NavSetCurrent(struct NavListItem* node)
{
    current_node = node;
}

struct NavListItem* NavGetCurrent(void)
{
    return current_node;
}

struct NavListItem* NavGetQRPoint(void)
{
    return &QR_Point;
}

/* 沿链表数 from→to 的最少步数（跳过 head 哨兵），不可达返回 -1 */
static int NavCountSteps(struct NavListItem* from, struct NavListItem* to)
{
    if (from == NULL || to == NULL) return -1;
    if (from == to) return 0;

    int fwd = 0;
    struct NavListItem* p = from;
    while (p != to) {
        p = p->next;
        if (p == &head) continue;
        fwd++;
        if (fwd > (int)NAV_MAX_PATH_LEN) { fwd = -1; break; }
    }

    int bwd = 0;
    p = from;
    while (p != to) {
        p = p->prve;
        if (p == &head) continue;
        bwd++;
        if (bwd > (int)NAV_MAX_PATH_LEN) { bwd = -1; break; }
    }

    if (fwd < 0) return bwd;
    if (bwd < 0) return fwd;
    return (fwd <= bwd) ? fwd : bwd;
}

/**
 * @brief 在 fruit_id 可达的导航点里，选沿链表步数更少的那个
 * @return 最近导航点，无效返回 NULL
 */
struct NavListItem* FuritSelectNearest(uint8_t fruit_id)
{
    struct NavListItem* w1 = NULL;
    struct NavListItem* w2 = NULL;
    FuritMapping(fruit_id, &w1, &w2);

    if (w1 == NULL) return w2;
    if (w2 == NULL) return w1;

    struct NavListItem* from = (current_node != NULL) ? current_node : &QR_Point;
    int s1 = NavCountSteps(from, w1);
    int s2 = NavCountSteps(from, w2);
    return (s1 <= s2) ? w1 : w2;
}

/**
 * @brief 备用：按欧氏距离找离 (x,y) 最近的链表节点（不含 head）。
 *        当前节点跟踪丢失时，用它 + NavSetCurrent 恢复。
 */
struct NavListItem* NavLocateNearestNode(float x, float y)
{
    struct NavListItem* best = NULL;
    float best_d2 = 0.0f;
    int started = 0;

    struct NavListItem* p = head.next;
    while (p != &head) {
        float dx = p->x - x, dy = p->y - y;
        float d2 = dx * dx + dy * dy;
        if (!started || d2 < best_d2) {
            best = p;
            best_d2 = d2;
            started = 1;
        }
        p = p->next;
    }
    return best;
}
