#ifndef _GRAB_SERVICE_H_
#define _GRAB_SERVICE_H_

#include <stdint.h>
#include <stdbool.h>
#include "freertos.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "myqueuepack.h"

/* ========================= A 区 ========================= */
extern SemaphoreHandle_t g_grab_done_sem;
/* 抓取半径 dy 修正增益 (m/px)，shell 命令 radius_gain 可运行时修改 */
extern float g_radius_dy_gain;
/* 调试：=1 强制本次抓取按坏果处理（走移除流程），shell 命令 force_bad 可运行时修改 */
extern uint8_t g_force_bad;

void CreateGrabACTask(UBaseType_t priority, UBaseType_t stack_size);
/* 阻塞等待抓取完成，返回 true 表示收到完成信号，false 表示超时 */
bool GrabNotifyWait(uint32_t timeout_ms);
/* 清掉残留的完成信号，供一次运行开始前复位 */
void GrabResetNotify(void);

/* 按水果种类返回抓取计数（fruit_code 取 FRUIT_APPLE..FRUIT_ONION），供 C 区结束后播报 */
uint8_t GrabGetCount(uint8_t fruit_code);
void GrabResetCount(void);

/* ========================= B 区 ========================= */
/* B区抓取半径/层高/姿态，shell 命令 b_grab 可运行时修改（现场标定） */
extern float g_b_grab_radius;
extern float g_b_layer_high;
extern float g_b_layer_low;
extern float g_b_grab_pitch;
/* B区 面积→半径系数 k (m·px)，r = k/sqrt(area)，shell `b_grab areagain` 可改（现场标定） */
extern float g_b_radius_area_gain;

void CreateGrabBTask(UBaseType_t priority, UBaseType_t stack_size);
/* 阻塞等待抓取（观测+播报）完成，返回 true 表示收到完成信号，false 表示超时 */
bool GrabBNotifyWait(uint32_t timeout_ms);
/* 清掉残留的完成信号，供一次运行开始前复位 */
void GrabBResetNotify(void);

#endif
