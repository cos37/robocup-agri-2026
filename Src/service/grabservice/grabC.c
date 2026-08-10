/**
 * @file grabC.c
 * @brief C 区抓取调度服务
 *
 * 职责单一：收到目标后问 K230「能不能抓」。
 *   能 → 先取 TYPE（果子还在视野里）→ 委托 A 区抓取 → 推播报队列 → 通知完成
 *   不能 → 跳过 → 通知完成
 *
 * 不负责：导航、二维码扫描、位置映射。
 * 这些由上层 application 在调用前完成。
 */
#include "grabservice.h"
#include <stdio.h>

/* ===================================================================
 * 状态机
 * =================================================================== */
enum GrabCState_e {
    C_IDLE = 0,        // 空闲，阻塞等 grab_c_req_queue
    C_DECIDE,          // 发送 CMD5，等 decision_queue
    C_GET_TYPE,        // 发送 CMD2，收水果种类（抓之前，果子还在视野里）
    C_GRAB_WAIT,       // 委托 A 区抓取，阻塞等完成
    C_DONE,            // 本次完成，通知上层
};

/* ===================================================================
 * 全局变量
 * =================================================================== */
QueueHandle_t grab_c_req_queue;
SemaphoreHandle_t g_grab_c_done_sem;

static enum GrabCState_e c_state = C_IDLE;
static float c_aim[2] = {0};         // 上层传入的目标 (相对机器人)
static uint8_t c_retry = 0;
static struct ObjMessage_t c_fruit;  // 暂存水果种类，供抓取后播报

#define C_RETRY_MAX  3

/* ===================================================================
 * 各阶段实现
 * =================================================================== */

static void C_Idle(void)
{
    if (xQueueReceive(grab_c_req_queue, &c_aim[0], portMAX_DELAY) != pdTRUE) {
        return;
    }
    printf("[GRAB_C] aim: x=%.3f y=%.3f\r\n", c_aim[0], c_aim[1]);

    c_retry = 0;
    uint8_t cmd = K230_GET_DECISION;
    xQueueSend(k230_cmd_tx_queue, &cmd, 0);
    c_state = C_DECIDE;
}

static void C_Decide(void)
{
    struct DecisionMessage_t dec;

    if (xQueueReceive(decision_queue, &dec,
                      pdMS_TO_TICKS(3000)) != pdTRUE) {
        printf("[GRAB_C] decision timeout, resend CMD5\r\n");
        uint8_t cmd = K230_GET_DECISION;
        xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        return;
    }

    printf("[GRAB_C] decision: 0x%02X\r\n", dec.decision);

    switch (dec.decision) {

    case DECISION_GRAB:
    case DECISION_BAD_GRAB:
        /* ── 能抓：先取 TYPE（果子还在视野里）── */
        {
            uint8_t cmd = K230_GET_TYPE;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        }
        c_state = C_GET_TYPE;
        return;

    case DECISION_IMMATURE:
    case DECISION_WRONG_TYPE:
    case DECISION_SKIP:
        printf("[GRAB_C] skip (0x%02X)\r\n", dec.decision);
        c_state = C_DONE;
        return;

    case DECISION_NO_TARGET:
        c_retry++;
        if (c_retry >= C_RETRY_MAX) {
            printf("[GRAB_C] NO_TARGET ×%d, give up\r\n", C_RETRY_MAX);
            c_state = C_DONE;
        } else {
            vTaskDelay(pdMS_TO_TICKS(300));
            uint8_t cmd = K230_GET_DECISION;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        }
        return;

    case DECISION_QR_NOT_READY:
        vTaskDelay(pdMS_TO_TICKS(200));
        {
            uint8_t cmd = K230_GET_DECISION;
            xQueueSend(k230_cmd_tx_queue, &cmd, 0);
        }
        return;

    case DECISION_TASK_DONE:
        printf("[GRAB_C] K230 says TASK_DONE\r\n");
        c_state = C_DONE;
        return;

    default:
        printf("[GRAB_C] unknown decision 0x%02X, skip\r\n", dec.decision);
        c_state = C_DONE;
        return;
    }
}

static void C_GetType(void)
{
    if (xQueueReceive(obj_type_queue, &c_fruit,
                      pdMS_TO_TICKS(1000)) == pdTRUE) {
        printf("[GRAB_C] fruit: lable=0x%02X name=\"%s\"\r\n",
               c_fruit.lable, c_fruit.name);
    } else {
        printf("[GRAB_C] get TYPE timeout, use empty\r\n");
        c_fruit.lable = 0;
        c_fruit.name[0] = '\0';
    }

    /* 委托 A 区执行物理抓取 */
    if (xQueueSend(grab_ac_req, &c_aim, pdMS_TO_TICKS(1)) != pdTRUE) {
        printf("[GRAB_C] grab_ac_req full, retry...\r\n");
        return;   // 下轮重发
    }
    c_state = C_GRAB_WAIT;
}

static void C_GrabWait(void)
{
    /* 阻塞直到 A 区抓取服务完成（检测→对准→抓取→释放） */
    GrabNotifyWait(portMAX_DELAY);
    printf("[GRAB_C] grab done\r\n");

    /* 推播报队列（语音模块消费，句柄由外部创建） */
    if (c_fruit.name[0] != '\0') {
        if (grab_c_voice_queue != NULL) {
            xQueueSend(grab_c_voice_queue, &c_fruit, pdMS_TO_TICKS(1));
        }
    }

    c_state = C_DONE;
}

static void C_Done(void)
{
    printf("[GRAB_C] cycle complete\r\n");
    xSemaphoreGive(g_grab_c_done_sem);
    c_state = C_IDLE;
}

/* ===================================================================
 * 主任务
 * =================================================================== */
void GrabCTask(void* param)
{
    (void)param;

    static enum GrabCState_e last_state = C_IDLE;

    for (;;) {
        if (c_state != last_state) {
            printf("[GRAB_C] state: %d -> %d\r\n", last_state, c_state);
            last_state = c_state;
        }

        switch (c_state) {
        case C_IDLE:       C_Idle();      break;
        case C_DECIDE:     C_Decide();    break;
        case C_GET_TYPE:   C_GetType();   break;
        case C_GRAB_WAIT:  C_GrabWait();  break;
        case C_DONE:       C_Done();      break;
        default:           c_state = C_IDLE; break;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ===================================================================
 * 对外接口
 * =================================================================== */
void CreateGrabCTask(UBaseType_t priority, UBaseType_t stack_size)
{
    grab_c_req_queue = xQueueCreate(1, sizeof(float[2]));
    if (grab_c_req_queue == NULL) {
        printf("[GRAB_C] req queue create failed!\r\n");
    }

    g_grab_c_done_sem = xSemaphoreCreateBinary();
    if (g_grab_c_done_sem == NULL) {
        printf("[GRAB_C] done sem create failed!\r\n");
    }

    xTaskCreate(GrabCTask, "GrabC", stack_size, NULL, priority, NULL);
}

void GrabCNotifyWait(uint32_t timeout_ms)
{
    if (g_grab_c_done_sem != NULL) {
        xSemaphoreTake(g_grab_c_done_sem, timeout_ms);
    }
}
