#include "emm42_motor.h"
#include "can.h"  // 引入刚才做好的安全 CAN 订阅层
#include <string.h>
#include <stdio.h>

// /**
//  * @brief Emm42内部的收发函数
//  */
// static int Emm42_CAN_Send(CAN_HandleTypeDef *hcan, uint8_t addr, uint8_t *pData, uint8_t len)
// {
//     CAN_TxHeaderTypeDef TxHeader;
//     uint32_t TxMailbox;
    
//     TxHeader.ExtId = ext_id;
//     TxHeader.IDE = CAN_ID_EXT;     // Emm42 固定使用扩展帧
//     TxHeader.RTR = CAN_RTR_DATA;
//     TxHeader.DLC = len;
//     TxHeader.TransmitGlobalTime = DISABLE;
    
//     // 调用 HAL 库发送
//     if (HAL_CAN_AddTxMessage(hcan, &TxHeader, pData, &TxMailbox) != HAL_OK) {
//         return -1; // 发送失败
//     }
//     return 0;
// }
/**
  * @brief  适配 Emm42 闭环电机的标准多包发送函数（完美保留原项目成功逻辑）
  * @param  hcan:   CAN外设句柄指针
  * @param  addr:   电机自己的ID (物理地址，如 1, 2...)，注意：这里传物理地址
  * @param  cmd:    待发送的数据缓冲区
  * @param  len:    数据总长度
  * @retval 0:成功, -1:失败
  */
static int Emm42_CAN_Send(CAN_HandleTypeDef *hcan, uint8_t addr, uint8_t *cmd, uint8_t len)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint8_t TxData[8];
    uint8_t pkg_num = 0;
    uint8_t sent = 0;

    TxHeader.IDE = CAN_ID_EXT;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.TransmitGlobalTime = DISABLE;

    while (sent < len)
    {
        /* 组帧：低8位融合包序号，高位融合物理地址 */
        TxHeader.ExtId = ((uint32_t)addr << 8) | pkg_num;

        if (pkg_num == 0)
        {
            uint8_t n = (len > 8) ? 8 : len;
            memcpy(TxData, cmd, n);
            TxHeader.DLC = n;
            sent += n;
        }
        else
        {
            TxData[0] = cmd[0];  // 功能码
            uint8_t remain = len - sent;
            if (remain > 7) remain = 7;
            memcpy(&TxData[1], &cmd[sent], remain);
            TxHeader.DLC = 1 + remain;
            sent += remain;
        }

        /* 统一入队，由中断自动发送 */
        if (CAN_TxPush(hcan, &TxHeader, TxData) != 0)
        {
            printf("error can tx queue full, addr=%d, pkg=%d\n", addr, pkg_num);
            return -1;  // 队列满，发送失败
        }

        pkg_num++;
    }

    return 0;  // 全部帧成功入队
}

// 内部私有回调：接收到电机数据时的安全解析
static void Emm42_Motor_Rx_Callback(uint8_t *pData, uint16_t len, void *pArg)
{
    // 1. 安全强转：把 void* 还原为当前触发中断的电机对象指针
    Emm42_Motor_t *motor = (Emm42_Motor_t *)pArg;
    if (motor == NULL) return;

    // 2. 解析数据并直接写入该对象
    if (pData[0] == 0x36) // 实时位置/里程计
    {
        uint8_t sign = pData[1];
        uint32_t pulse_abs = ((uint32_t)pData[2] << 24) | ((uint32_t)pData[3] << 16) | 
                             ((uint32_t)pData[4] << 8)  | pData[5];
        
        // 直接更新当前电机的状态，完成了回传！
        motor->real_position = (sign == 0x01) ? -(int32_t)pulse_abs : (int32_t)pulse_abs;
        motor->pos_fresh = 1; // 标记：本电机已收到最新位置回传
    }
    else if (pData[0] == 0xF3) // 假设这是驱动器回传的使能状态确认
    {
        motor->is_enabled = (pData[3] == 0x01) ? 1 : 0;
    }else if (pData[0] == 0x35)
    {
        uint8_t sign = pData[1];
        uint16_t speed_abs = ((uint16_t)pData[2]<<8)|((uint16_t)pData[3]);
        motor->real_speed = (sign == 0x01) ? -(int32_t)speed_abs : (int32_t)speed_abs;

    }
    
}

/**
 * @brief  初始化电机实例，并将该电机的 ID 与 CAN 安全接收分发层绑定
 */
int Emm42_Motor_Init(Emm42_Motor_t *motor, CAN_HandleTypeDef *hcan, uint8_t id)
{
    if (motor == NULL || hcan == NULL) return -1;
    
    motor->hcan = hcan;
    motor->id = id;
    motor->real_position = 0;
    motor->real_speed = 0;
    motor->is_enabled = 0;
    
    // 安全注册：只要当前总线上收到这个电机的 ID，就丢给内部的统一解析器
    return Sys_CAN_Register_ID_CB(hcan, id, CAN_ID_EXT, Emm42_Motor_Rx_Callback,(void*)motor);
}

/**
 * @brief  控制电机使能 / 释放
 */
int Emm42_Motor_SetEnable(Emm42_Motor_t *motor, uint8_t enable)
{
    uint8_t tx_buf[5];

    
    tx_buf[0] = 0xF3;
    tx_buf[1] = 0xAB;
    tx_buf[2] = enable ? 0x01 : 0x00;
    tx_buf[3] = 0x00;   // 0x00 表示非多机同步，立即生效
    tx_buf[4] = 0x6B; 
    
    if (Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 5) == 0) {
        motor->is_enabled = enable;
        return 0;
    }
    return -1;
}

/**
 * @brief  底盘专用：速度控制模式
 */
int Emm42_Motor_ControlSpeed(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc)
{
    uint8_t tx_buf[7];

    

    tx_buf[0] = 0xF6;
    tx_buf[1] = dir;
    tx_buf[2] = (uint8_t)((speed_rpm >> 8) & 0xFF); // 速度高字节
    tx_buf[3] = (uint8_t)(speed_rpm & 0xFF);        // 速度低字节
    tx_buf[4] = acc;                                // 加速度
    tx_buf[5] = 0x00;                               // 立即生效
    tx_buf[6] = 0x6B;
    
    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 7);
}

/**
 * @brief 同步型控制底盘速度模式，适用于多电机同时控制的场景
 * 
 * @param motor 
 * @param dir 
 * @param speed_rpm 
 * @param acc 
 * @return int 
 */
int Emm42_Motor_ControlSpeedSy(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc)
{
    uint8_t tx_buf[7];

    tx_buf[0] = 0xF6;
    tx_buf[1] = dir;
    tx_buf[2] = (uint8_t)((speed_rpm >> 8) & 0xFF); // 速度高字节
    tx_buf[3] = (uint8_t)(speed_rpm & 0xFF);        // 速度低字节
    tx_buf[4] = acc;                                // 加速度
    tx_buf[5] = 0x01;                               // 同步生效
    tx_buf[6] = 0x6B;

    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 7);
}
/**
 * @brief 同步触发所有电机立即执行上一次的同步速度指令
 * 
 * @param motor 
 */
void Emm42_Motor_SyEnable(Emm42_Motor_t *motor)
{
    uint8_t tx_buf[3];

    tx_buf[0] = 0xFF;
    tx_buf[1] = 0x66;
    tx_buf[2] = 0x6B; 

    Emm42_CAN_Send(motor->hcan, 0x00, tx_buf, 3);
}

/**
 * @brief  机械臂专用：位置/角度控制模式
 */
int Emm42_Motor_ControlPosition(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc, uint32_t pulses, uint8_t pos_mode)
{
    uint8_t tx_buf[12];

    

    tx_buf[0] = 0xFD;
    tx_buf[1] = dir;
    tx_buf[2] = (uint8_t)((speed_rpm >> 8) & 0xFF);
    tx_buf[3] = (uint8_t)(speed_rpm & 0xFF);
    tx_buf[4] = acc;
    // 4字节脉冲数拆分
    tx_buf[5] = (uint8_t)((pulses >> 24) & 0xFF);
    tx_buf[6] = (uint8_t)((pulses >> 16) & 0xFF);
    tx_buf[7] = (uint8_t)((pulses >> 8) & 0xFF);
    tx_buf[8] = (uint8_t)(pulses & 0xFF);
    
    tx_buf[9] = pos_mode; // 0x01相对位置，0x00绝对位置
    tx_buf[10] = 0x00;     // 立即生效
    tx_buf[11] = 0x6B;
    
    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 12);
}

/**
 * @brief  底盘专用：位置/角度控制的同步版本（多电机同步生效）
 * @note   与 Emm42_Motor_ControlPosition 相同，仅把"立即生效"改为"同步生效"，
 *         需配合 Emm42_Motor_SyEnable 触发
 */
int Emm42_Motor_ControlPositionSy(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint8_t acc, uint32_t pulses, uint8_t pos_mode)
{
    uint8_t tx_buf[12];

    tx_buf[0] = 0xFD;
    tx_buf[1] = dir;
    tx_buf[2] = (uint8_t)((speed_rpm >> 8) & 0xFF);
    tx_buf[3] = (uint8_t)(speed_rpm & 0xFF);
    tx_buf[4] = acc;
    // 4字节脉冲数拆分
    tx_buf[5] = (uint8_t)((pulses >> 24) & 0xFF);
    tx_buf[6] = (uint8_t)((pulses >> 16) & 0xFF);
    tx_buf[7] = (uint8_t)((pulses >> 8) & 0xFF);
    tx_buf[8] = (uint8_t)(pulses & 0xFF);

    tx_buf[9] = pos_mode; // 0x01相对位置，0x00绝对位置
    tx_buf[10] = 0x01;    // 同步生效
    tx_buf[11] = 0x6B;

    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 12);
}

/**
 * @brief  机械臂专用：位置/角度控制模式
 */
int Emm57_Motor_ControlPosition(Emm42_Motor_t *motor, uint8_t dir, uint16_t speed_rpm, uint32_t pulses, uint8_t pos_mode)
{
    uint8_t tx_buf[11];

    tx_buf[0] = 0xFB;
    tx_buf[1] = dir;
    tx_buf[2] = (uint8_t)((speed_rpm >> 8) & 0xFF);
    tx_buf[3] = (uint8_t)(speed_rpm & 0xFF);

    // 4字节脉冲数拆分
    tx_buf[4] = (uint8_t)((pulses >> 24) & 0xFF);
    tx_buf[5] = (uint8_t)((pulses >> 16) & 0xFF);
    tx_buf[6] = (uint8_t)((pulses >> 8) & 0xFF);
    tx_buf[7] = (uint8_t)(pulses & 0xFF);
    
    tx_buf[8] = pos_mode; // 0x01相对位置，0x00绝对位置
    tx_buf[9] = 0x00;     // 立即生效
    tx_buf[10] = 0x6B;
    
    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 11);
}

/**
 * @brief  向电机发送查询实时位置（里程计）的请求
 */
int Emm42_Motor_QueryPosition(Emm42_Motor_t *motor)
{
    uint8_t tx_buf[2];
    tx_buf[0] = 0x36;
    tx_buf[1] = 0x6B;

    motor->pos_fresh = 0; // 查询前清零，等待新的位置回传置位

    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 2);
}

/**
 * @brief  位置置零（复位）
 */
int Emm42_Motor_ResetPosition(Emm42_Motor_t *motor)
{
    uint8_t tx_buf[3];
    tx_buf[0] = 0x4A;
    tx_buf[1] = 0xC5;
    tx_buf[2] = 0x6B;
    
    return Emm42_CAN_Send(motor->hcan, motor->id, tx_buf, 3);
}

int Emm42_Motor_QuerySpeed(Emm42_Motor_t* motor)
{
    uint8_t buff[2] = {0};
    buff[0] = 0x35;
    buff[1] = 0x6B;

    return Emm42_CAN_Send(motor->hcan, motor->id, buff, 2);
}
