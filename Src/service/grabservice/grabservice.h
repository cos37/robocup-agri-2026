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

/* 抓取果实计数（成功夹取次数），供 C 区结束后播报 */
uint8_t GrabGetCount(void);
void GrabResetCount(void);

#endif
