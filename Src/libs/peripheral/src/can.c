#include "can.h"
#include <string.h>
#include <stdio.h>
static CAN_RxCB_Map_t Sys_CAN_Subscribers[CAN_MAX_SUBSCRIBERS] = {0};
CAN_TxQueueTypeDef canTxQueue1 = {0};
CAN_TxQueueTypeDef canTxQueue2 = {0};

CAN_HandleTypeDef hcan1;
CAN_HandleTypeDef hcan2;

void MX_CAN1_Init(void)
{
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;           // 6 → 3
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_10TQ; // 不变
  hcan1.Init.TimeSeg2 = CAN_BS2_3TQ;  // 不变
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  /* EMM42 position commands span multiple CAN frames.  Preserve software
   * queue order across the three hardware mailboxes so a later sensor query
   * cannot overtake the continuation frame of a motor command. */
  hcan1.Init.TransmitFifoPriority = ENABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_CAN2_Init(void)
{
  hcan2.Instance = CAN2;
  hcan2.Init.Prescaler = 3;           // 6 → 3
  hcan2.Init.Mode = CAN_MODE_NORMAL;
  hcan2.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan2.Init.TimeSeg1 = CAN_BS1_10TQ; // 不变
  hcan2.Init.TimeSeg2 = CAN_BS2_3TQ;  // 不变
  hcan2.Init.TimeTriggeredMode = DISABLE;
  hcan2.Init.AutoBusOff = ENABLE;    // 注意：CAN1 是 ENABLE，CAN2 是 DISABLE，确认是否故意
  hcan2.Init.AutoWakeUp = DISABLE;
  /* 使用单次发送，避免总线暂时无应答时三个硬件邮箱被无限重传占死。
   * EMM42 多帧指令的连续性由软件队列的批量入队保证。 */
  hcan2.Init.AutoRetransmission = DISABLE;
  hcan2.Init.ReceiveFifoLocked = DISABLE;
  /* CAN2 drives the arm.  Multi-frame position commands must reach each
   * motor in exactly the order in which Emm42_CAN_Send queued them. */
  hcan2.Init.TransmitFifoPriority = ENABLE;
  if (HAL_CAN_Init(&hcan2) != HAL_OK)
  {
    Error_Handler();
  }
}

static uint32_t HAL_RCC_CAN1_CLK_ENABLED=0;

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspInit 0 */

  /* USER CODE END CAN2_MspInit 0 */
    /* CAN2 clock enable */
    __HAL_RCC_CAN2_CLK_ENABLE();
    HAL_RCC_CAN1_CLK_ENABLED++;
    if(HAL_RCC_CAN1_CLK_ENABLED==1){
      __HAL_RCC_CAN1_CLK_ENABLE();
    }

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**CAN2 GPIO Configuration
    PB12     ------> CAN2_RX
    PB13     ------> CAN2_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* CAN2 interrupt Init */
    HAL_NVIC_SetPriority(CAN2_RX0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN2_RX1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN2_RX1_IRQn);
  /* USER CODE BEGIN CAN2_MspInit 1 */

  /* USER CODE END CAN2_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
  else if(canHandle->Instance==CAN2)
  {
  /* USER CODE BEGIN CAN2_MspDeInit 0 */

  /* USER CODE END CAN2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN2_CLK_DISABLE();
    HAL_RCC_CAN1_CLK_ENABLED--;
    if(HAL_RCC_CAN1_CLK_ENABLED==0){
      __HAL_RCC_CAN1_CLK_DISABLE();
    }

    /**CAN2 GPIO Configuration
    PB12     ------> CAN2_RX
    PB13     ------> CAN2_TX
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12|GPIO_PIN_13);

    /* CAN2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN2_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN2_RX1_IRQn);
  /* USER CODE BEGIN CAN2_MspDeInit 1 */

  /* USER CODE END CAN2_MspDeInit 1 */
  }
}

/**
 * @brief  配置 CAN1 和 CAN2 的硬件接收过滤器
 * @note   STM32F407 共有 28 个过滤器组，本配置将 0~13 分给 CAN1，14~27 分给 CAN2
 */
void Sys_CAN_Filter_Config(void)
{
    CAN_FilterTypeDef CAN_FilterInitStructure;

    /* ==================== 1. 配置 CAN1 接收过滤器 ==================== */
    CAN_FilterInitStructure.FilterBank = 0;                             // CAN1 使用第 0 号过滤器组
    CAN_FilterInitStructure.FilterMode = CAN_FILTERMODE_IDMASK;         // 掩码模式
    CAN_FilterInitStructure.FilterScale = CAN_FILTERSCALE_32BIT;        // 32位宽
    
    // 清零表示不对任何特定 ID 过滤，等同于放行所有数据
    CAN_FilterInitStructure.FilterIdHigh = 0x0000;
    CAN_FilterInitStructure.FilterIdLow = 0x0000;
    CAN_FilterInitStructure.FilterMaskIdHigh = 0x0000;
    CAN_FilterInitStructure.FilterMaskIdLow = 0x0000;
    
    CAN_FilterInitStructure.FilterFIFOAssignment = CAN_RX_FIFO0;        // 接收到的数据放入 FIFO 0
    CAN_FilterInitStructure.FilterActivation = CAN_FILTER_ENABLE;       // 激活该过滤器
    
    // 关键参数：设置 CAN1 与 CAN2 的分界线
    // 设为 14 代表：0~13 号过滤器分配给 CAN1，14~27 号过滤器分配给 CAN2
    CAN_FilterInitStructure.SlaveStartFilterBank = 14; 

    if (HAL_CAN_ConfigFilter(&hcan1, &CAN_FilterInitStructure) != HAL_OK)
    {
        Error_Handler(); // 配置失败进入错误处理
    }

    /* ==================== 2. 配置 CAN2 接收过滤器 ==================== */
    // 注意：由于 CAN2 是从控制器，必须借用 Bank 14 及以后的资源
    CAN_FilterInitStructure.FilterBank = 14;                            // CAN2 使用第 14 号过滤器组
    CAN_FilterInitStructure.FilterMode = CAN_FILTERMODE_IDMASK;         // 掩码模式
    CAN_FilterInitStructure.FilterScale = CAN_FILTERSCALE_32BIT;        // 32位宽
    
    // 同样清零掩码，放行 CAN2 总线上的所有报文
    CAN_FilterInitStructure.FilterIdHigh = 0x0000;
    CAN_FilterInitStructure.FilterIdLow = 0x0000;
    CAN_FilterInitStructure.FilterMaskIdHigh = 0x0000;
    CAN_FilterInitStructure.FilterMaskIdLow = 0x0000;
    
    CAN_FilterInitStructure.FilterFIFOAssignment = CAN_RX_FIFO0;        // CAN2 接收同样存入各自的 FIFO 0
    CAN_FilterInitStructure.FilterActivation = CAN_FILTER_ENABLE;
    CAN_FilterInitStructure.SlaveStartFilterBank = 14;                  // 保持一致

    if (HAL_CAN_ConfigFilter(&hcan2, &CAN_FilterInitStructure) != HAL_OK)
    {
        Error_Handler();
    }

    /* ==================== 3. 启动 CAN 外设并使能接收中断 ==================== */
    // 硬件配置完了，必须显式启动 CAN 硬件，否则无法收发
    HAL_CAN_Start(&hcan1);
    HAL_CAN_Start(&hcan2);

    // 激活 FIFO 0 消息挂起中断（这样只要收到一帧，就会跳入你刚才写的 HAL_CAN_RxFifo0MsgPendingCallback 中）
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);

    // HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY);
    // HAL_CAN_ActivateNotification(&hcan2, CAN_IT_TX_MAILBOX_EMPTY);
}
/**
  * @brief This function handles CAN1 RX0 interrupts.
  */
void CAN1_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */
}

/**
  * @brief This function handles CAN1 RX1 interrupt.
  */
void CAN1_RX1_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX1_IRQn 0 */

  /* USER CODE END CAN1_RX1_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX1_IRQn 1 */

  /* USER CODE END CAN1_RX1_IRQn 1 */
}

/**
  * @brief This function handles CAN2 RX0 interrupts.
  */
void CAN2_RX0_IRQHandler(void)
{

  HAL_CAN_IRQHandler(&hcan2);

}

/**
  * @brief This function handles CAN2 RX1 interrupt.
  */
void CAN2_RX1_IRQHandler(void)
{

  HAL_CAN_IRQHandler(&hcan2);
}

/**
 * @brief  注册支持双 CAN 总线的动态接收回调函数
 * @param  hcan: &hcan1 或 &hcan2
 * @param  msg_id: 需要监听的 CAN ID
 * @param  id_type: CAN_ID_STD 或 CAN_ID_EXT
 * @param  callback: 触发时的回调函数指针
 * @return int: 0 成功，-1 队列已满
 */
int Sys_CAN_Register_ID_CB(CAN_HandleTypeDef *hcan, uint8_t msg_id, uint8_t id_type, CAN_RxCallback_t callback,void* pArg)
{
    // 1. 遍历名册，防止在【同一条总线】上重复注册相同的 ID
    for (int i = 0; i < CAN_MAX_SUBSCRIBERS; i++) 
    {
        if (Sys_CAN_Subscribers[i].hcan == hcan && 
            Sys_CAN_Subscribers[i].msgId == msg_id && 
            Sys_CAN_Subscribers[i].idType == id_type) 
        {
            Sys_CAN_Subscribers[i].callback = callback; // 覆写
            return 0;
        }
    }
    
    // 2. 找空位插入
    for (int i = 0; i < CAN_MAX_SUBSCRIBERS; i++) 
    {
        if (Sys_CAN_Subscribers[i].callback == NULL) 
        {
            Sys_CAN_Subscribers[i].hcan = hcan;
            Sys_CAN_Subscribers[i].msgId = msg_id;
            Sys_CAN_Subscribers[i].idType = id_type;
            Sys_CAN_Subscribers[i].callback = callback;
            Sys_CAN_Subscribers[i].pArg = pArg;
            return 0;
        }
    }
    return -1;
}


/**
 * @brief 注销指定 CAN 总线上的某个 ID
 */
void Sys_CAN_Unregister_ID_CB(CAN_HandleTypeDef *hcan, uint32_t msg_id, uint8_t id_type)
{
    for (int i = 0; i < CAN_MAX_SUBSCRIBERS; i++) 
    {
        if (Sys_CAN_Subscribers[i].hcan == hcan && 
            Sys_CAN_Subscribers[i].msgId == msg_id && 
            Sys_CAN_Subscribers[i].idType == id_type) 
        {
            Sys_CAN_Subscribers[i].hcan = NULL;
            Sys_CAN_Subscribers[i].msgId = 0;
            Sys_CAN_Subscribers[i].idType = 0;
            Sys_CAN_Subscribers[i].callback = NULL;
            return;
        }
    }
}


/**
 * @brief HAL 库统一的 CAN FIFO 0 接收中断回调（同时处理 CAN1 和 CAN2）
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t RxData[8];

    // 无论哪个 CAN 触发，都从它各自的 FIFO 0 中取出报文
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) == HAL_OK) 
    {
        uint32_t received_id = (RxHeader.IDE == CAN_ID_STD) ? RxHeader.StdId : RxHeader.ExtId;
        uint8_t id = received_id>>8;
        uint8_t received_type = RxHeader.IDE;

        // 遍历名册：必须【总线实例 + ID + ID类型】全匹配，才进行投递
        for (int i = 0; i < CAN_MAX_SUBSCRIBERS; i++) 
        {
            if (Sys_CAN_Subscribers[i].callback != NULL && 
                Sys_CAN_Subscribers[i].hcan == hcan &&          // 核心校验：是不是订阅这条总线的设备
                Sys_CAN_Subscribers[i].msgId == id && 
                Sys_CAN_Subscribers[i].idType == received_type) 
            {
                Sys_CAN_Subscribers[i].callback(RxData, RxHeader.DLC,Sys_CAN_Subscribers[i].pArg);
                return; // 成功投递，退出
            }
        }
    }
}

static CAN_TxQueueTypeDef* CAN_GetQueue(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1)
    {
        return &canTxQueue1;
    }
    else if (hcan->Instance == CAN2)
    {
        return &canTxQueue2;
    }
    return NULL;  // 异常
}



static uint8_t CAN_TxPop(CAN_HandleTypeDef *hcan, CAN_TxMsgTypeDef *pMsg)
{
    CAN_TxQueueTypeDef *pQueue = CAN_GetQueue(hcan);
    if (pQueue == NULL) return 1;

    __disable_irq();

    if (pQueue->count == 0)
    {
        __enable_irq();
        return 1;  // 队列空
    }

    uint16_t idx = pQueue->tail;
    memcpy(pMsg, &pQueue->buffer[idx], sizeof(CAN_TxMsgTypeDef));

    pQueue->tail = (pQueue->tail + 1) % CAN_TX_QUEUE_SIZE;
    pQueue->count--;
    
    __enable_irq();
    return 0;
}

void CAN_TxProcessQueue(CAN_HandleTypeDef *hcan)
{
    CAN_TxMsgTypeDef msg;
    uint32_t txMailbox;

    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) > 0)
    {
        if (CAN_TxPop(hcan, &msg) != 0)
        {
            break;  // 该通道队列空了
        }

        if (HAL_CAN_AddTxMessage(hcan, &msg.Header, msg.Data, &txMailbox) != HAL_OK)
        {
            break;
        }
    }
}

uint8_t CAN_TxPush(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *pHeader, uint8_t *pData)
{
    CAN_TxQueueTypeDef *pQueue = CAN_GetQueue(hcan);
    if (pQueue == NULL) return 1;

    __disable_irq();

    if (pQueue->count >= CAN_TX_QUEUE_SIZE)
    {
        __enable_irq();
        return 1;
    }

    uint16_t idx = pQueue->head;
    memcpy(&pQueue->buffer[idx].Header, pHeader, sizeof(CAN_TxHeaderTypeDef));
    memcpy(pQueue->buffer[idx].Data, pData, 8);

    pQueue->head = (pQueue->head + 1) % CAN_TX_QUEUE_SIZE;
    pQueue->count++;

    __enable_irq();

    // 纯任务方案：入队后什么都不做，等任务来取
    return 0;
}

uint8_t CAN_TxPushBatch(CAN_HandleTypeDef *hcan,
                        const CAN_TxMsgTypeDef *pMsgs,
                        uint8_t msgCount)
{
    CAN_TxQueueTypeDef *pQueue = CAN_GetQueue(hcan);
    if (pQueue == NULL || pMsgs == NULL || msgCount == 0 ||
        msgCount > CAN_TX_QUEUE_SIZE) {
        return 1;
    }

    /* 一次锁住整个批次，保证同一条多帧电机指令在软件队列中连续。
     * 位置查询任务即使抢占，也只能排在整条指令之前或之后。 */
    __disable_irq();

    if (msgCount > (CAN_TX_QUEUE_SIZE - pQueue->count)) {
        __enable_irq();
        return 1;
    }

    for (uint8_t i = 0; i < msgCount; i++) {
        uint16_t idx = pQueue->head;
        memcpy(&pQueue->buffer[idx], &pMsgs[i], sizeof(CAN_TxMsgTypeDef));
        pQueue->head = (pQueue->head + 1) % CAN_TX_QUEUE_SIZE;
    }
    pQueue->count += msgCount;

    __enable_irq();
    return 0;
}

void HAL_CAN_TxMailbox0CompleteCallback(CAN_HandleTypeDef *hcan) { CAN_TxProcessQueue(hcan); }
void HAL_CAN_TxMailbox1CompleteCallback(CAN_HandleTypeDef *hcan) { CAN_TxProcessQueue(hcan); }
void HAL_CAN_TxMailbox2CompleteCallback(CAN_HandleTypeDef *hcan) { CAN_TxProcessQueue(hcan); }
