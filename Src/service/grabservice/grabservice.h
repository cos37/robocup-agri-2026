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

void CreateGrabACTask(UBaseType_t priority, UBaseType_t stack_size);
/* 阻塞等待抓取完成，返回 true 表示收到完成信号，false 表示超时 */
bool GrabNotifyWait(uint32_t timeout_ms);
/* 清掉残留的完成信号，供一次运行开始前复位 */
void GrabResetNotify(void);

/* 按水果种类返回抓取计数（fruit_code 取 FRUIT_APPLE..FRUIT_ONION），供 C 区结束后播报 */
uint8_t GrabGetCount(uint8_t fruit_code);
void GrabResetCount(void);

/* ========================= B 区 ========================= */
void CreateGrabBTask(UBaseType_t priority, UBaseType_t stack_size);
/* 阻塞等待抓取（观测+播报）完成，返回 true 表示收到完成信号，false 表示超时 */
bool GrabBNotifyWait(uint32_t timeout_ms);
/* 清掉残留的完成信号，供一次运行开始前复位 */
void GrabBResetNotify(void);

#endif
