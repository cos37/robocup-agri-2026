#ifndef _K230_H__
#define _K230_H__

#include "usart.h"
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "myqueuepack.h"

#define K230_HUART huart6




void K230CreateLSTask(uint32_t uxPriority,uint32_t stack);
void K230CreateSendTask(uint32_t uxPriority,uint32_t stack);
#endif
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            