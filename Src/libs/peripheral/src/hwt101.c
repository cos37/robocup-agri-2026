#include "hwt101.h"
#include "usart.h"
#include <stdint.h>

#define HWT101_HUART huart1

// ================= 全局变量 =================
uint8_t  rx_buffer[11];        // 维特智能单包数据标准为 11 字节
uint8_t  rx_temp[1];           // 单字节临时接收缓冲
float    current_yaw = 0.0f;   // 改造完成：直接使用 float 存储角度值（单位：度）
float    current_omega = 0.0f; // 角速度（单位：度/秒）
// 状态机变量
static uint8_t RxState = 0;
static uint8_t pRxPacket = 0;

/**
 * 串口接收完成回调函数
 */
void IMU_UART_CALLBACK(void)
{
    uint8_t Rxdata = rx_temp[0];
    
    switch(RxState)
    {
        case 0:
            if (Rxdata == 0x55) // 帧头 1
            {
                pRxPacket = 0; // 确保索引清零
                rx_buffer[pRxPacket++] = Rxdata;
                RxState = 1;
            }
            break;
            
        case 1:
            if (Rxdata == 0x53) // 帧头 2 (角度包标识)
            {
                rx_buffer[pRxPacket++] = Rxdata;
                RxState = 2;
            }
            else if(Rxdata == 0x52)
            {
                RxState = 3; // 角速度标识
                rx_buffer[pRxPacket++] = Rxdata;
            }
            else
            {
                pRxPacket = 0;
                RxState = 0;
                // 这是个注释
            }
            break;
            
        case 2:
            // 维特智能协议单包一共 11 个字节（索引 0 到 10）
            if (pRxPacket < 11)
            {
                rx_buffer[pRxPacket++] = Rxdata;
            }
            
            // 接收满 11 个字节后立即进入解析
            if (pRxPacket >= 11)
            {
                // 1. 校验和检查 (Checksum) —— 增加协议鲁棒性
                uint8_t sum = 0;
                for (uint8_t i = 0; i < 10; i++) 
                {
                    sum += rx_buffer[i];
                }
                
                if (sum == rx_buffer[10]) 
                {
                    // 2. 校验通过，提取 Yaw 原始数据
                    // 角度包中：rx_buffer[6] 是 Yaw低八位，rx_buffer[7] 是 Yaw高八位
                    int16_t yaw_raw = (int16_t)((rx_buffer[7] << 8) | rx_buffer[6]);
                    
                    // 3. 改造核心：直接换算为浮点数
                    // 官方公式：Yaw = (yaw_raw / 32768.0) * 180.0
                    // 优化计算：180.0 / 32768.0 = 0.0054931640625f
                    current_yaw = (float)yaw_raw * 0.0054931640625f;
                }
                
                // 复位状态机
                pRxPacket = 0;
                RxState = 0;
            }
            break;

        case 3:
            if(pRxPacket < 11)
            {
                rx_buffer[pRxPacket++] = Rxdata;
            }
            if(pRxPacket >= 11)
            {
                // 校验和检查
                uint8_t sum = 0;
                for (uint8_t i = 0; i < 10; i++) 
                {
                    sum += rx_buffer[i];
                }

                if (sum == rx_buffer[10]) 
                {
                    /**
                     * 角速度Z=((WzH<<8)|WzL)/32768*2000°/s
                     */
                    int16_t omega_raw = (int16_t)((rx_buffer[7] << 8) | rx_buffer[6]);
                    current_omega = (float)omega_raw * 0.06103515625f; 
                }

                
                pRxPacket = 0;
                RxState = 0;
            }
            break;
        default:
            pRxPacket = 0;
            RxState = 0;
            break;
    }
    
    // 继续开启下一次中断接收
    HAL_UART_Receive_IT(&HWT101_HUART, rx_temp, 1);
}

/**
 * 初始化USART2
 */
void HWT101_Receive_IT_Start(void)
{
    void (*callback)(void) = IMU_UART_CALLBACK;
    USART_EnableUARTx_RXIT_CB(&HWT101_HUART, callback);
    HAL_UART_Receive_IT(&HWT101_HUART, rx_temp, 1);
}

/**
 * 获取当前角度的浮点值（供其他任务调用）
 */
float get_yaw_float(void)
{
    return current_yaw;
}

float get_omega_float(void)
{
    return current_omega*3.14159265358979323846f / 180.0f; // 转换为弧度/秒
}
/**
 * 串口错误回调
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        
        pRxPacket = 0;
        RxState = 0;
        
        HAL_UART_Receive_IT(&HWT101_HUART, rx_temp, 1);
    }
}
