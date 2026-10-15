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
#include <stdlib.h>

#include "myqueuepack.h"   /* K230_GET_DXDY / arm_target_queue / k230_cmd_tx_queue */
#include "chass.h"         /* Chass_SetSpeed / Robot_PosSet */
#include "tof.h"           /* TofGetAutoDistance */
#include "arm.h"           /* ArmReq / IsArmFree / ArmGetError / ArmClearError / GetArmState */
#include "semphr.h"        /* 修正任务完成信号量 */

#ifndef PI
#define PI 3.14159265f
#endif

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

 typedef struct FruitPosition_t {
    float x;
    float y;
    float yaw;
 } FruitPosition_t; 

 #define FRUIT_POSITION(x, y, yaw) ((struct FruitPosition_t){x, y, yaw})

FruitPosition_t position_left[4] = {0};
FruitPosition_t position_right[4] = {0};
FruitPosition_t position_medium[4] = {0};

static struct NavListItem head = {0};
static struct NavListItem LeftGruop[4]  = {0};
static struct NavListItem rightGruop[4] = {0};
static struct NavListItem QR_Point = {0};
static struct NavListItem TempNode  = {0};
static struct NavListItem UpPoint[2] = {0};

/* 当前小车所在链表节点（上次到达的路点） */
static struct NavListItem* current_node = NULL;

/**
 * @brief 简单C区导航初始化
 */
void NavSimpefyInit(void)
{
    position_left[0] = FRUIT_POSITION(2.2f, -2.1f, 0.0f);
    position_left[1] = FRUIT_POSITION(1.7f, -2.1f, 0.0f);
    position_left[2] = FRUIT_POSITION(1.2f, -2.1f, 0.0f);
    position_left[3] = FRUIT_POSITION(0.7f, -2.1f, 0.0f);

    position_medium[0] = FRUIT_POSITION(2.2f, -2.8f, 0.0f);
    position_medium[1] = FRUIT_POSITION(1.7f, -2.8f, 0.0f);
    position_medium[2] = FRUIT_POSITION(1.2f, -2.8f, 0.0f);
    position_medium[3] = FRUIT_POSITION(0.7f, -2.8f, 0.0f);

    position_right[0] = FRUIT_POSITION(2.2f, -3.5f, 0.0f);
    position_right[1] = FRUIT_POSITION(1.7f, -3.5f, 0.0f);
    position_right[2] = FRUIT_POSITION(1.2f, -3.5f, 0.0f);
    position_right[3] = FRUIT_POSITION(0.7f, -3.5f, 0.0f);
    struct NavListItem* p;

    CreateNavListItemStatic(&head);

    /* 第一个点 TEMP */
    TempNode.x = 0.34f;  // 与二维码停车点同列
    TempNode.y = (position_left[0].y+position_medium[0].y) / 2.0f;  // C route Y -4.37 cm; QR point unchanged
    AddNavListItemTail(&head, &TempNode);

    /* 左侧抓取节点 (x = 0.045, 0.545, 1.045, 1.545) */
    for (int i = 0; i < 4; i++) {
        p = &LeftGruop[i];
        // p->x = 0.7f + 0.5f * i;
        // p->y = -2.4437f;
        p->x = (position_left[3-i].x+position_medium[3-i].x) / 2.0f;  // Match the actual left group positions
        p->y = (position_left[3-i].y+position_medium[3-i].y) / 2.0f;
        AddNavListItemTail(&head, p);
    }

    /* 右侧转角：UpPoint[0]/UpPoint[1]，坐标由左右两侧果实的中间列 + 0.3 得出。
     * 每个节点只插入一次（曾经重复插入会把 prve 指针打成死环，
     * 导致 NavFindShortestPath 反向数步数超限 return 0，导航空转）。 */
    p = &UpPoint[0];
    p->x = (position_left[0].x+position_medium[0].x) / 2.0f + 0.35f;
    p->y = (position_left[0].y+position_medium[0].y) / 2.0f;
    AddNavListItemTail(&head, p);

    p = &UpPoint[1];
    p->x = (position_right[0].x+position_medium[0].x) / 2.0f + 0.35f;
    p->y = (position_right[0].y+position_medium[0].y) / 2.0f;
    AddNavListItemTail(&head, p);

    /* 右侧抓取节点 (x = 1.95, 1.45, 0.95, 0.45)，在下面一行 y=-2.61 */
    for (int i = 0; i < 4; i++) {
        p = &rightGruop[i];
        // p->x = 2.7f - 0.5f * (i + 1);
        // p->y = -3.1437f;
        p->x = (position_medium[i].x+position_right[i].x) / 2.0f;  // Match the actual UpPoint positions
        p->y = (position_medium[i].y+position_right[i].y) / 2.0f;
        AddNavListItemTail(&head, p);
    }

    /* QR 点：扫二维码时朝向 -pi/2，其余路点统一朝向 0.0f */
    QR_Point.x = 0.34f;
    QR_Point.y = (position_right[0].y+position_medium[0].y) / 2.0f;  // Match the actual QR parking target in application.c
    QR_Point.yaw = -PI / 2.0f;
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

    /* Already at the start node: do not issue a short return movement. */
    if (path_count == 1) return 0;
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

struct NavListItem* NavGetUpPoint1(void)
{
    return &UpPoint[1];
}

struct NavListItem* NavGetLeftGroup0(void)
{
    return &LeftGruop[0];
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

/* ===================================================================
 * 坐标修正：在 LeftGroup[0] 停车位，用摄像头 + 激光修正 g_robot_pos
 *
 * 前提：小车已停在 LeftGroup[0] 附近（里程计有累积漂移）。
 * 步骤：
 *  1. 机械臂摆到"朝向右边"的观测位（只看果实位置，不识别种类）
 *  2. 循环读 K230 的 dx（果实相对画面中心的水平像素差），缓慢直接
 *     驱动小车（不走导航状态机）使 |dx| ≤ 阈值，让小车激光对准果实；
 *     移动期间读里程计 yaw 闭环锁住参考航向，尽量保持车头方向不变
 *  3. 触发一次 TOF 测距，读出车 → 果实的激光距离
 *  4. Robot_PosSet(L0->x + 激光 + 小车偏移, L0->y) 修正坐标
 *
 * 注意：本函数会阻塞（vTaskDelay / xQueueReceive），在专用修正任务
 *       NavCorrectTask 内运行；其它模块通过 NavCorrectTrigger 触发。
 *       返回 0 成功，-1 失败（视觉超时 / 激光无读数）。
 * =================================================================== */

/* ---- 修正参数（现场标定） ---- */
#define CORRECT_DX_THRESH       10        /* dx 对准阈值 (px)，|dx| 小于它即认为对准 */
#define CORRECT_DX_RETRY_MAX    40        /* dx 无应答重试上限（100ms × 40 ≈ 4s） */
#define CORRECT_CART_SPEED      0.06f     /* 缓慢对准时的线速度 (m/s) */
#define CORRECT_CART_OFFSET     0.125f    /* 小车偏移 12.5cm：激光安装点 → 里程计原点 */
#define CORRECT_ARM_TIMEOUT_MS  5000      /* 臂到位等待上限 */
#define CORRECT_LASER_MAX_MM    2000u     /* 激光有效距离上限，超过视为超量程/无目标 */
/* dx>0 时小车前进方向符号：+1 = 沿 +x 前进，-1 = 沿 -x（现场标定） */
#define CORRECT_DX_SPEED_SIGN   (-1.0f)

/* 对准移动期间的航向锁定：读里程计 yaw，闭环修正漂移，尽量保持车头方向不变 */
#define CORRECT_YAW_KP          1.5f     /* 航向比例增益（rad/s per rad） */
#define CORRECT_YAW_MAX_ANGULAR 0.20f    /* 航向修正角速度上限 (rad/s) */

/* 观测位（base 系，机械臂朝右看果实；需现场标定，参考 C 区观察姿态） */
#define CORRECT_OBS_X      0.0f
#define CORRECT_OBS_Y     -0.2f    /* -y 为车体右侧 */
#define CORRECT_OBS_Z      0.18f
#define CORRECT_OBS_PITCH  0.9f  /* 俯角 ≈23° */

/* 修正完成后机械臂回前方（参考抓取后回安全位 (0.25,0,0.2,0) 的姿态） */
#define CORRECT_HOME_X      0.25f
#define CORRECT_HOME_Y      0.0f
#define CORRECT_HOME_Z      0.2f
#define CORRECT_HOME_PITCH  0.0f

/* 机械臂回前方安全位（修正结束/失败都调用，避免臂停留在朝右的观测位） */
static volatile bool correct_busy = false;
static volatile bool correct_cancel = false;
static volatile int correct_result = -1;
static uint32_t correct_started;

static bool CorrectExpired(void)
{
    return correct_cancel || (uint32_t)(HAL_GetTick() - correct_started) >= 20000U;
}

static int NavCorrectArmHome(void)
{
    if (ArmReq(CORRECT_HOME_X, CORRECT_HOME_Y, CORRECT_HOME_Z, CORRECT_HOME_PITCH,
               STRATEGY_NONE_STRATEGY) != 0) {
        printf("[CORRECT] arm-home ArmReq busy, state=%d\r\n", GetArmState());
        return -1;
    }
    for (int i = 0; i < (int)(CORRECT_ARM_TIMEOUT_MS / 20); i++) {
        if (CorrectExpired() || ArmGetError() != ARM_ERR_NONE) return -1;
        if (IsArmFree()) return 0;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return -1;
}

static int NavCorrectRun(void)
{
    struct ObjPositionMessage_t pos;
    uint8_t cmd;
    int16_t dx, dy;
    int retry;
    Ext_Robot_Pos_t cur_pos;   /* 里程计位姿快照（航向锁定用） */
    float ref_yaw;             /* 对准开始时的参考航向，移动中尽量保持它 */
    float yaw_err, angler;

    /* ---- 1. 机械臂朝右摆观测位 ---- */
    if (ArmReq(CORRECT_OBS_X, CORRECT_OBS_Y, CORRECT_OBS_Z, CORRECT_OBS_PITCH,
               STRATEGY_NONE_STRATEGY) != 0) {
        printf("[CORRECT] ArmReq busy, state=%d\r\n", GetArmState());
        return -1;
    }
    for (int i = 0; i < (int)(CORRECT_ARM_TIMEOUT_MS / 20); i++) {
        if (CorrectExpired() || ArmGetError() != ARM_ERR_NONE) return -1;
        if (IsArmFree()) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!IsArmFree()) return -1;
    vTaskDelay(pdMS_TO_TICKS(200));   /* 等相机画面稳定 */

    /* ---- 2. 摄像头对齐小车：缓慢移动直到 |dx| ≤ 阈值 ---- */
    Robot_PosGet(&cur_pos);   /* 记录对准开始时的航向，移动中闭环锁住它 */
    ref_yaw = cur_pos.yaw;

    while (xQueueReceive(arm_target_queue, &pos, 0) == pdTRUE) {}   /* 清旧数据 */
    cmd = K230_GET_DXDY;
    xQueueSend(k230_cmd_tx_queue, &cmd, 0);

    retry = 0;
    for (;;) {
        if (CorrectExpired()) return -1;
        if (xQueueReceive(arm_target_queue, &pos, pdMS_TO_TICKS(100)) != pdTRUE) {
            Chass_SetSpeed(0, 0);
            if (++retry >= CORRECT_DX_RETRY_MAX) {
                printf("[CORRECT] dx timeout ×%d, abort\r\n", CORRECT_DX_RETRY_MAX);
                Chass_SetSpeed(0, 0);
                return -1;
            }
            cmd = K230_GET_DXDY;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
            continue;
        }
        retry = 0;

        if (pos.type != 2) {
            Chass_SetSpeed(0, 0);
            continue;   /* 不是像素数据，丢弃 */
        }

        dx = pos.pixel[0];
        dy = pos.pixel[1];

        if (dx == 0 && dy == 0) {   /* 无检测：重发查询继续等 */
            Chass_SetSpeed(0, 0);
            cmd = K230_GET_DXDY;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        printf("[CORRECT] dx=%d dy=%d\r\n", dx, dy);

        if (abs(dx) <= CORRECT_DX_THRESH) {   /* 已对准 */
            Chass_SetSpeed(0, 0);
            break;
        }

        /* 未对准：缓慢移动小车，方向由 CORRECT_DX_SPEED_SIGN 现场标定 */
        float liner = (dx > 0) ? CORRECT_CART_SPEED * CORRECT_DX_SPEED_SIGN
                               : -CORRECT_CART_SPEED * CORRECT_DX_SPEED_SIGN;

        /* 航向锁定：闭环修正 yaw 漂移，移动时尽量保持车头方向（ref_yaw）不变 */
        Robot_PosGet(&cur_pos);
        yaw_err = ref_yaw - cur_pos.yaw;
        if (yaw_err > PI)      yaw_err -= TWO_PI;
        else if (yaw_err < -PI) yaw_err += TWO_PI;
        angler = CORRECT_YAW_KP * yaw_err;
        if (angler >  CORRECT_YAW_MAX_ANGULAR) angler =  CORRECT_YAW_MAX_ANGULAR;
        else if (angler < -CORRECT_YAW_MAX_ANGULAR) angler = -CORRECT_YAW_MAX_ANGULAR;

        Chass_SetSpeed(liner, angler);
        vTaskDelay(pdMS_TO_TICKS(80));   /* 走一小段再测 */
        Chass_SetSpeed(0, 0); /* Never coast while waiting for the next image. */
        cmd = K230_GET_DXDY;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
    }

    /* ---- 3. 激光测距：激光自动回传（周期 50ms），直接读最新值 ---- */
    uint16_t laser_mm = TofGetAutoDistance();

    if (laser_mm == 0 || laser_mm >= CORRECT_LASER_MAX_MM) {
        printf("[CORRECT] laser invalid (%u), abort\r\n", (unsigned)laser_mm);
        return -1;
    }
    float laser_m = (float)laser_mm / 1000.0f;

    /* ---- 4. 修正坐标 ---- */
    float new_x = position_medium[3].x ;
    float new_y = position_medium[3].y + laser_m + CORRECT_CART_OFFSET;
    if (CorrectExpired()) return -1;
    Robot_PosSet(new_x, new_y);

    printf("[CORRECT] laser=%.3fm -> set x=%.3f y=%.3f\r\n",
           (double)laser_m, (double)new_x, (double)new_y);

    /* ---- 5. 机械臂回前方 ---- */
    return NavCorrectArmHome();
}

/* ===================================================================
 * 坐标修正任务：独立线程运行 NavCorrectRun，其它模块通过
 * NavCorrectTrigger 触发一次修正，用 NavCorrectNotifyWait 等待完成。
 * =================================================================== */

static QueueHandle_t nav_correct_req = NULL;         /* 触发队列（1×uint8_t） */
static SemaphoreHandle_t nav_correct_done_sem = NULL; /* 完成信号量 */

static void NavCorrectTask(void *param)
{
    (void)param;
    uint8_t token;

    for (;;) {
        /* 阻塞等触发 */
        if (xQueueReceive(nav_correct_req, &token, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        correct_started = HAL_GetTick();
        int r = correct_cancel ? -1 : NavCorrectRun();
        Chass_SetSpeed(0, 0);
        correct_result = r;
        printf("[CORRECT] task done: %s\r\n", (r == 0) ? "ok" : "fail");

        /* 通知等待者（成功/失败都通知，避免上层永久阻塞） */
        if (nav_correct_done_sem != NULL) {
            xSemaphoreGive(nav_correct_done_sem);
        }
        correct_busy = false;
    }
}

/**
 * @brief 创建坐标修正任务（在 main.c 里调用一次）
 */
void NavCorrectCreateTask(UBaseType_t priority, UBaseType_t stack_size)
{
    nav_correct_req      = xQueueCreate(1, sizeof(uint8_t));
    nav_correct_done_sem = xSemaphoreCreateBinary();
    configASSERT(nav_correct_req != NULL);
    configASSERT(nav_correct_done_sem != NULL);
    xTaskCreate(NavCorrectTask, "NavCorrect", stack_size, NULL, priority, NULL);
}

/**
 * @brief 触发一次坐标修正（非阻塞），返回 0 成功 / -1 任务忙或未创建
 */
int NavCorrectTrigger(void)
{
    if (nav_correct_req == NULL || !NavigationISFree()) {
        return -1;
    }
    taskENTER_CRITICAL();
    if (correct_busy) {
        taskEXIT_CRITICAL();
        return -1;
    }
    correct_busy = true;
    correct_cancel = false;
    correct_result = -1;
    taskEXIT_CRITICAL();
    NavCorrectResetNotify();
    uint8_t token = 1;
    if (xQueueSend(nav_correct_req, &token, 0) == pdTRUE) return 0;
    correct_busy = false;
    return -1;
}

/**
 * @brief 阻塞等待修正完成，返回 true 收到完成信号 / false 超时
 */
bool NavCorrectNotifyWait(uint32_t timeout_ms)
{
    if (nav_correct_done_sem == NULL) {
        return false;
    }
    TickType_t ticks = (timeout_ms == portMAX_DELAY)
                       ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    bool completed = xSemaphoreTake(nav_correct_done_sem, ticks) == pdTRUE;
    if (!completed) correct_cancel = true;
    /* A timeout is a cancellation request, not permission to drive concurrently. */
    while (correct_busy) vTaskDelay(pdMS_TO_TICKS(1));
    if (!completed) {
        while (xSemaphoreTake(nav_correct_done_sem, 0) == pdTRUE) {}
    }
    return completed && correct_result == 0;
}

/**
 * @brief 清掉可能残留的完成信号（上次超时中止后遗留）
 */
void NavCorrectResetNotify(void)
{
    if (nav_correct_done_sem != NULL) {
        while (xSemaphoreTake(nav_correct_done_sem, 0) == pdTRUE) {}
    }
}
