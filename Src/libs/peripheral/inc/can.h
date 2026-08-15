#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_can.h"


#define CAN_TX_QUEUE_SIZE  24
#define CAN_MAX_SUBSCRIBERS  20



extern CAN_HandleTypeDef hcan1;

extern CAN_HandleTypeDef hcan2;


void MX_CAN1_Init(void);
void MX_CAN2_Init(void);
void Sys_CAN_Filter_Config(void);
// 1. 定义函数指针类型：带数据指针和长度，方便业务层直接拿到原始数据
typedef void (*CAN_RxCallback_t)(uint8_t *pData, uint16_t len,void* pArg);

typedef struct {
    CAN_HandleTypeDef *hcan;     // 核心修改：指定是 &hcan1 还是 &hcan2
    uint8_t msgId;             // 关注的 CAN ID
    uint8_t  idType;            // CAN_ID_STD 或 CAN_ID_EXT
    CAN_RxCallback_t callback;  // 回调函数
    void* pArg;
} CAN_RxCB_Map_t;


typedef struct {
    CAN_TxHeaderTypeDef Header;
    uint8_t             Data[8];
} CAN_TxMsgTypeDef;

typedef struct {
    CAN_TxMsgTypeDef  buffer[CAN_TX_QUEUE_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint16_t count;
} CAN_TxQueueTypeDef;



int Sys_CAN_Register_ID_CB(CAN_HandleTypeDef *hcan, uint8_t msg_id, uint8_t id_type, CAN_RxCallback_t callback,void* pArg);
uint8_t CAN_TxPush(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *pHeader, uint8_t *pData);
uint8_t CAN_TxPushBatch(CAN_HandleTypeDef *hcan,
                        const CAN_TxMsgTypeDef *pMsgs,
                        uint8_t msgCount);
void CAN_TxProcessQueue(CAN_HandleTypeDef *hcan);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

