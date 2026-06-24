// shell_port.c
#include "shell_port.h"
#include "shell.h"
#include "usart.h"

#define SHELL_HUART huart4

Shell shell;
char shellBuffer[512];

/**
 * @brief 写函数：发送 len 个字节的数据
 * @param data 数据指针
 * @param len  数据长度
 * @return 返回实际发送的字节数（成功返回 len，失败返回 -1）
 */
signed short shellWrite(char *data, unsigned short len) {
    if (HAL_UART_Transmit(&SHELL_HUART, (uint8_t*)data, len, 0xFFFF) == HAL_OK) {
        return len;   // 返回发送的字节数
    }
    return -1;        // 发送失败
}

/**
 * @brief 读函数：尝试读取最多 len 个字节
 * @param data 接收缓冲区
 * @param len  缓冲区大小
 * @return 实际读取的字节数（成功）或 -1（无数据）
 */
signed short shellRead(char *data, unsigned short len) {
    // 尝试读取一个字节（非阻塞）
    if (HAL_UART_Receive(&SHELL_HUART, (uint8_t*)data, 1, 0) == HAL_OK) {
        return 1;   // 成功读取1个字节
    }
    return -1;      // 没有数据
}

/**
 * @brief 初始化 Shell
 */
void shellPortInit(void) {
    shell.write = shellWrite;
    shell.read = shellRead;
    shellInit(&shell, shellBuffer, 512);
}
