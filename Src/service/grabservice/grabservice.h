#ifndef _GRAB_SERVICE_H_
#define _GRAB_SERVICE_H_

#include <stdint.h>
#include "freertos.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "myqueuepack.h"

/* ========================= A 区 ========================= */
extern SemaphoreHandle_t g_grab_done_sem;

#define GRAB_HARVEST_KIND_COUNT 6U

void CreateGrabACTask(UBaseType_t priority, UBaseType_t stack_size);
void GrabNotifyWait(uint32_t timeout_ms);

/* 已成功放入收集箱的果蔬统计，数组顺序为类型 11~16。 */
uint8_t GrabGetCount(void);
void GrabResetCount(void);
void GrabGetHarvestCounts(uint8_t counts[GRAB_HARVEST_KIND_COUNT]);

#endif
