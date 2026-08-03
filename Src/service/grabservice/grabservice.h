#ifndef _GRAB_SERVICE_H_
#define _GRAB_SERVICE_H_

#include <stdint.h>
#include "freertos.h"
#include "task.h"
#include "queue.h"
#include "myqueuepack.h"


void CreateGrabACTask(UBaseType_t priority,UBaseType_t stack_size);
#endif
