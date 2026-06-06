/**
 * 上位机通信部分,使用串口6,速率为512000,
 * 规定包头是0x37,包尾是0x6B
 * 数据帧 包头 + 数据长 + 里程计x + 里程计 y + 航角yaw + 角速度 + 左轮速 + 右轮速 + 时间戳 + 包尾
 */
#include "usart.h"
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include "upbroad.h"
//通用头,不论机械臂还是底盘
#define UPBROAD_HEAD 0x37
#define UPBROAD_TAIL 0x6B

static uint8_t chass_tx_buff[128];
volatile bool chass_tx_busy = false;

static motor_cmd_t g_motor_cmd = {0};
static parse_state_t g_state = STATE_WAIT_HEADER;
static uint8_t chass_data_buffer[128];   // 底盘暂存数据域
static uint8_t chass_data_index = 0;
static uint8_t chass_expected_len = 0;
void Chass_ReceiveCB(void);

/**
 * @brief float → uint8_t[4]，小端输出（STM32 默认）
 * @param f     输入浮点数
 * @param buf   输出缓冲区，至少 4 字节
 */
void float_to_bytes(float f, uint8_t buf[4])
{
    memcpy(buf, &f, sizeof(float));
}

/**
 * @brief uint8_t[4] → float，小端输入
 */
float bytes_to_float(const uint8_t buf[4])
{
    float f;
    memcpy(&f, buf, sizeof(float));
    return f;
}


/**
 * 负责底盘的发送,发送内容包括里程计、航角、轮速等信息
 * 发送频率由调用频率决定，10ms调用一次
 */
void Chass_Send(int32_t left_pulse, int32_t right_pulse, 
                  float yaw, float omega_vel,
                  int32_t left_rpm, int32_t right_rpm)
{
    uint8_t len = 0;

    if(chass_tx_busy) {
        return;
    }

    /* ---------- 帧头 + 长度占位 ---------- */
    chass_tx_buff[len++] = UPBROAD_HEAD;
    chass_tx_buff[len++] = 0;              // 长度占位，后面回填

    /* ---------- left_pulse: 大端 int32 ---------- */
    chass_tx_buff[len++] = (uint8_t)(left_pulse  >> 24);
    chass_tx_buff[len++] = (uint8_t)(left_pulse  >> 16);
    chass_tx_buff[len++] = (uint8_t)(left_pulse  >>  8);
    chass_tx_buff[len++] = (uint8_t)(left_pulse       );

    /* ---------- right_pulse: 大端 int32 ---------- */
    chass_tx_buff[len++] = (uint8_t)(right_pulse >> 24);
    chass_tx_buff[len++] = (uint8_t)(right_pulse >> 16);
    chass_tx_buff[len++] = (uint8_t)(right_pulse >>  8);
    chass_tx_buff[len++] = (uint8_t)(right_pulse       );

    /* ---------- yaw: 小端 float ---------- */
    memcpy(&chass_tx_buff[len], &yaw, 4);
    len += 4;

    /* ---------- omega_vel: 小端 float ---------- */
    memcpy(&chass_tx_buff[len], &omega_vel, 4);
    len += 4;

    /* ---------- left_rpm: 大端 int32 ---------- */
    chass_tx_buff[len++] = (uint8_t)(left_rpm  >> 24);
    chass_tx_buff[len++] = (uint8_t)(left_rpm  >> 16);
    chass_tx_buff[len++] = (uint8_t)(left_rpm  >>  8);
    chass_tx_buff[len++] = (uint8_t)(left_rpm       );

    /* ---------- right_rpm: 大端 int32 ---------- */
    chass_tx_buff[len++] = (uint8_t)(right_rpm >> 24);
    chass_tx_buff[len++] = (uint8_t)(right_rpm >> 16);
    chass_tx_buff[len++] = (uint8_t)(right_rpm >>  8);
    chass_tx_buff[len++] = (uint8_t)(right_rpm       );

    /* ---------- timestamp: 大端 uint32 ---------- */
    uint32_t current_tick = HAL_GetTick();
    chass_tx_buff[len++] = (uint8_t)(current_tick >> 24);
    chass_tx_buff[len++] = (uint8_t)(current_tick >> 16);
    chass_tx_buff[len++] = (uint8_t)(current_tick >>  8);
    chass_tx_buff[len++] = (uint8_t)(current_tick       );

    /* ---------- 回填长度 ---------- */
    chass_tx_buff[1] = len - 2;    // 数据域字节数 = 44 -16 - 2(包头+长度) = 26

    /* ---------- 帧尾 ---------- */
    chass_tx_buff[len++] = UPBROAD_TAIL;

    /* ---------- 发送 ---------- */
    HAL_UART_Transmit(&huart6, chass_tx_buff, len, HAL_MAX_DELAY);
}

// 将4个字节（小端）组装为 int32_t
static int32_t bytes_to_int32(const uint8_t *bytes) {
    return (int32_t)(bytes[0]      |
                    (bytes[1] << 8) |
                    (bytes[2] << 16)|
                    (bytes[3] << 24));
}

// 解析单个字节（放在串口接收中断中调用）
void chass_parse_serial_byte(uint8_t data) {
    switch(g_state) {
        case STATE_WAIT_HEADER:
            if(data == FRAME_HEADER) {
                g_state = STATE_READ_LEN;
                chass_data_index = 1;
            }
            break;

        case STATE_READ_LEN:
            chass_expected_len = data;   // 包长 = 数据域字节数
            if(chass_expected_len > 0 && chass_expected_len <= sizeof(chass_data_buffer)) {
                g_state = STATE_READ_DATA;
            } else {
                // 非法长度，回到等待包头
                g_state = STATE_WAIT_HEADER;
            }
            break;

        case STATE_READ_DATA:
            chass_data_buffer[chass_data_index] = data;
            chass_data_index++;
            if(chass_data_index > chass_expected_len) {
                g_state = STATE_WAIT_TAIL;
            }
            break;

        case STATE_WAIT_TAIL:
            if(data == FRAME_TAIL) {
                // 收到完整且正确的帧，解析数据
                if(chass_expected_len == 8) {  // 2个int32_t = 8字节
                    // 解析左轮速度 (字节0-3)
                    g_motor_cmd.left_wheel_rpm = bytes_to_int32(&chass_data_buffer[1]);
                    // 右轮速度 (字节4-7)
                    g_motor_cmd.right_wheel_rpm = bytes_to_int32(&chass_data_buffer[5]);
                    // // 角度 a1 (字节8-11)
                    // g_motor_cmd.angle[0] = bytes_to_int32(&chass_data_buffer[8]);
                    // g_motor_cmd.angle[1] = bytes_to_int32(&chass_data_buffer[12]);
                    // g_motor_cmd.angle[2] = bytes_to_int32(&chass_data_buffer[16]);
                    // g_motor_cmd.angle[3] = bytes_to_int32(&chass_data_buffer[20]);

                    // 置位新帧标志
                    g_motor_cmd.frame_received = true;
                }
            }
            // 无论是否成功，都回到等待包头状态
            g_state = STATE_WAIT_HEADER;
            break;

        default:
            g_state = STATE_WAIT_HEADER;
            break;
    }
    HAL_UART_Receive_IT(&huart6, (uint8_t *)&chass_data_buffer[0], 1);  // 继续接收下一个字节
}

void Chass_Receive_IT_Start(void) {
    // 启动 USART6 的接收中断，单字节接收
    USART_EnableUARTx_RXIT_CB(&huart6, Chass_ReceiveCB);
    HAL_UART_Receive_IT(&huart6, (uint8_t *)&chass_data_buffer[0], 1);
}
void Chass_ReceiveCB(void)
{
    chass_parse_serial_byte(chass_data_buffer[0]);
}

// 提供给主循环使用的获取最新指令的接口（可选）
// 注意：使用前建议关闭中断或复制数据，避免竞争
bool get_motor_command(motor_cmd_t *cmd) {
    if(g_motor_cmd.frame_received) {
        // 复制数据并清除标志
        *cmd = g_motor_cmd;
        g_motor_cmd.frame_received = false;
        return true;
    }
    return false;
}


/* 发送完成回调：HAL 自动调用 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        chass_tx_busy = false;
    }
}
