/**
 * @file nav_smipefy_c.c
 * @brief C区导航简单版
 *
 * 节点连成环形链表后，给定 start/end 求步数最小路径，
 * 再用叉积判共线去掉直线上的中间节点，压入路点队列。
 */

#include "nav_smipefy_c.h"
#include <math.h>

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

/**
 * @brief 简单C区导航初始化
 */
void NavSimpefyInit(void)
{
    struct NavListItem* p;

    CreateNavListItemStatic(&head);

    /* 第一个点 TEMP */
    TempNode.x = 0.0f;
    TempNode.y = -1.90f;
    AddNavListItemTail(&head, &TempNode);

    /* 左侧抓取节点 (x = 0.045, 0.545, 1.045, 1.545) */
    for (int i = 0; i < 4; i++) {
        p = &LeftGruop[i];
        p->x = 0.045f + 0.5f * i;
        p->y = -1.90f;
        AddNavListItemTail(&head, p);
    }

    /* 上侧两个点 (2.45, -1.90) → (2.45, -2.61) */
    for (int i = 0; i < 2; i++) {
        p = &UpPoint[i];
        p->x = 2.45f;
        p->y = -1.90f - i * 0.71f;
        AddNavListItemTail(&head, p);
    }

    /* 右侧抓取节点 (x = 1.95, 1.45, 0.95, 0.45) */
    for (int i = 0; i < 4; i++) {
        p = &rightGruop[i];
        p->x = 2.45f - 0.5f * (i + 1);
        p->y = -1.90f;
        AddNavListItemTail(&head, p);
    }

    /* QR 点 */
    QR_Point.x = 0.0f;
    QR_Point.y = -2.61f;
    AddNavListItemTail(&head, &QR_Point);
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

static bool NavQueuePush(float x, float y)
{
    if (nav_queue_count >= (int)NAV_PATH_QUEUE_LEN) {
        return false;
    }
    nav_path_queue[nav_queue_tail].x = x;
    nav_path_queue[nav_queue_tail].y = y;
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
    NavQueuePush(first->x, first->y);
    int last_kept = 0;   /* 上一个保留节点在 nav_path_nodes 里的下标 */

    /* 中间节点：与前后两保留点不共线才保留 */
    for (int i = 1; i < path_count - 1; i++) {
        struct NavListItem *a = nav_path_nodes[last_kept];
        struct NavListItem *b = nav_path_nodes[i];
        struct NavListItem *c = nav_path_nodes[i + 1];

        if (fabsf(NavCross(a, b, c)) > COLLINEAR_EPS) {
            NavQueuePush(b->x, b->y);
            last_kept = i;
        }
        /* 共线则丢弃 b，last_kept 不变，继续用 a 和下一个 c 判断 */
    }

    /* 终点一定保留 */
    struct NavListItem *last = nav_path_nodes[path_count - 1];
    NavQueuePush(last->x, last->y);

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
