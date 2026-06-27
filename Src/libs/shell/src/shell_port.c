// shell_port.c
#include "shell_port.h"
#include "shell.h"
#include "stm32f4xx_hal.h"
#include "usart.h"

#define SHELL_HUART huart4

Shell shell;
char shellBuffer[512];

#define SHELL_QUEUE_LEN 128

static uint8_t shell_queue[SHELL_QUEUE_LEN];
static volatile uint8_t head_p = 0;   
static volatile uint8_t tail_p = 0;
static volatile uint8_t rx = 0;       

/**
 * @brief 进入队列，0成功，-1满
 */
static int8_t Enqueue(uint8_t data)
{
    uint8_t next_tail = (tail_p + 1) % SHELL_QUEUE_LEN;
    
    if (next_tail == head_p) {
        return -1;  // 队列满，丢弃数据
    }
    
    shell_queue[tail_p] = data;
    tail_p = next_tail;
    return 0;
}

/**
 * @brief 从队列取出，0成功，-1空
 */
static int8_t Dequeue(uint8_t *ret)
{
    if (head_p == tail_p) {
        return -1;  // 队列空
    }
    
    *ret = shell_queue[head_p];
    head_p = (head_p + 1) % SHELL_QUEUE_LEN;
    return 0;
}

/**
 * @brief UART 接收中断回调
 * @note  在中断上下文中执行，尽量简短
 */
void ShellRxCb(void)
{
    Enqueue(rx);
    HAL_UART_Receive_IT(&SHELL_HUART, (uint8_t *)&rx, 1);
}

/**
 * @brief 写函数：发送 len 个字节
 */
signed short shellWrite(char *data, unsigned short len)
{
    if (HAL_UART_Transmit(&SHELL_HUART, (uint8_t *)data, len, 0xFFFF) == HAL_OK) {
        return len;
    }
    return -1;
}

/**
 * @brief 读函数：尝试读取最多 len 个字节
 * @note  当前实现每次只读 1 个字节（非阻塞）
 */
signed short shellRead(char *data, unsigned short len)
{
    (void)len;  // 暂时忽略 len，避免编译器警告
    
    if (Dequeue((uint8_t *)data) == 0) {
        return 1;   // 成功读取 1 个字节
    }
    return -1;      // 无数据
}

/**
 * @brief 初始化 Shell
 */
void shellPortInit(void)
{
    USART_EnableUARTx_RXIT_CB(&SHELL_HUART, ShellRxCb);
    HAL_UART_Receive_IT(&SHELL_HUART, (uint8_t *)&rx, 1);
    
    shell.write = shellWrite;
    shell.read = shellRead;
    shellInit(&shell, shellBuffer, 512);
}
