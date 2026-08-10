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

void CreateGrabACTask(UBaseType_t priority, UBaseType_t stack_size);
void GrabNotifyWait(uint32_t timeout_ms);

/* ========================= C 区 ========================= */
extern QueueHandle_t grab_c_req_queue;
extern SemaphoreHandle_t g_grab_c_done_sem;

void CreateGrabCTask(UBaseType_t priority, UBaseType_t stack_size);
void GrabCNotifyWait(uint32_t timeout_ms);

#endif
