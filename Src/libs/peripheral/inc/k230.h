#ifndef _K230_H__
#define _K230_H__

#include "usart.h"
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "myqueuepack.h"

#define K230_HUART huart6


typedef enum K230SendCmd_e K230ReceveMessageType_e;  

/**
 * @brief K230数据包格式
 * 
 */
struct K230Message_t
{
    K230ReceveMessageType_e type;

    union k230pack
    {
        struct ObjPositionMessage_t position;
        struct ObjMessage_t name_state;
    }k230pack;
    
};

void K230CreateLSTask(uint32_t uxPriority,uint32_t stack);
void K230CreateSendTask(uint32_t uxPriority,uint32_t stack);
#endif
                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            