#include "k230.h"
#include <string.h>
#include "myqueuepack.h"
#include <stdio.h>
QueueHandle_t k230_message_rx_queue;
QueueHandle_t k230_cmd_tx_queue;
QueueHandle_t arm_target_queue;
QueueHandle_t language_queue;
QueueHandle_t qr_position_queue;
QueueHandle_t decision_queue;
QueueHandle_t obj_type_queue;
QueueHandle_t area_queue;

TaskHandle_t xK230LSHandle = NULL;

static uint8_t rx_state = 0;      // 0:等待帧头, 1:等待命令, 2:接收数据
static uint8_t rx_cmd;            // 当前帧的命令码
static uint8_t rx_count;          // 已接收数据字节计数
static uint8_t rx_data[20];       // 数据缓存（最大13字节，留有余量）
static uint8_t rx_expected_len;   // 当前命令下应接收的数据长度
static uint8_t rx_buff;           // 接收缓冲区

static inline float bytes_to_float_be(const uint8_t *bytes) {
    
    uint32_t raw = ((uint32_t)bytes[0] << 24) |
                   ((uint32_t)bytes[1] << 16) |
                   ((uint32_t)bytes[2] << 8)  |
                   bytes[3];
    // 手动交换字节序（大端→小端）
    raw = ((raw & 0xFF000000) >> 24) |
          ((raw & 0x00FF0000) >> 8)  |
          ((raw & 0x0000FF00) << 8)  |
          ((raw & 0x000000FF) << 24);
    float f;
    memcpy(&f, &raw, 4);
    return f;
}

static inline int16_t bytes_to_int16_be(const uint8_t *bytes) {
    // 直接组合（高位在前），小端系统下数值表示不变，因为int16_t是数值，不涉及字节序
    return (int16_t)((bytes[0] << 8) | bytes[1]);
}

static inline int32_t bytes_to_int32_be(const uint8_t *bytes) {
    return (int32_t)(((uint32_t)bytes[0] << 24) |
                     ((uint32_t)bytes[1] << 16) |
                     ((uint32_t)bytes[2] << 8)  |
                      bytes[3]);
}

// ------------------- 各命令解析函数（static inline） -------------------
static inline void parse_get_dxdy(const uint8_t *data,struct K230Message_t *msg) {
    struct ObjPositionMessage_t pos;
    pos.type = data[0]; // 应为 2
    pos.pixel[0] = bytes_to_int16_be(&data[1]);
    pos.pixel[1] = bytes_to_int16_be(&data[3]);
    msg->k230pack.position = pos;
}

static inline void parse_get_area(const uint8_t *data, struct K230Message_t *msg) {
    // data[0] = 3 (type)，data[1..4] = area (int32 BE)
    msg->k230pack.area = bytes_to_int32_be(&data[1]);
}

static inline void parse_get_xyz(const uint8_t *data, struct K230Message_t *msg) {
    struct ObjPositionMessage_t pos;
    pos.type = data[0]; // 应为 1
    for (int i = 0; i < 3; i++) {
        pos.fposition[i] = bytes_to_float_be(&data[1 + i * 4]);
    }
    msg->k230pack.position = pos;
}

static inline void parse_get_type(const uint8_t *data, uint8_t name_len, struct K230Message_t *msg) {
    struct ObjMessage_t obj;
    obj.lable = data[0]; // 第一个字节是 lable
    // 复制名字（最多 11 个字符，留 1 个给 '\0'）
    uint8_t len = (name_len < 11) ? name_len : 11;
    memcpy(obj.name, &data[1], len);
    obj.name[len] = '\0';
    msg->k230pack.name_state = obj;
}

static inline void parse_get_qr(const uint8_t *data, struct K230Message_t *msg) {
    struct QRPositionMessage_t qr;
    qr.count = 8;
    for (uint8_t i = 0; i < 8; i++) {
        qr.positions[i] = data[i];     // 位置[0..7]
        qr.types[i] = data[8 + i];     // 种类[0..7]
    }
    msg->k230pack.qr_positions = qr;
}



/**
 * @brief K230接收中断回调函数，负责解析接收到的数据并发送到队列
 * 
 */
void K230ListenCB(void) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    switch (rx_state) {
        case 0: // 等待帧头 0x25
            if (rx_buff == 0x25) {
                rx_state = 1;
            }
            break;

        case 1: // 接收命令码
            rx_cmd = rx_buff;
            switch (rx_cmd) {
                case K230_GET_DXDY:
                    rx_expected_len = 1 + 2 * sizeof(int16_t); // 5 字节
                    rx_state = 2;
                    rx_count = 0;
                    break;
                case K230_GET_XYZ:
                    rx_expected_len = 1 + 3 * sizeof(float);   // 13 字节
                    rx_state = 2;
                    rx_count = 0;
                    break;
                case K230_GET_TYPE:
                    // 变长命令，先收 lable (1字节)，再收名字直到 '\r'
                    rx_expected_len = 0; // 不使用
                    rx_state = 2;
                    rx_count = 0;         // 用于计数已收字节（包括 lable）
                    break;
                case K230_GET_QR:
                    // 固定 16 字节：8 位置 + 8 种类
                    rx_expected_len = 16;
                    rx_state = 2;
                    rx_count = 0;
                    break;
                case K230_GET_DECISION:
                    rx_expected_len = 1;  // 固定 1 字节
                    rx_state = 2;
                    rx_count = 0;
                    break;
                case K230_GET_AREA:
                    rx_expected_len = 1 + sizeof(int32_t); // 5 字节
                    rx_state = 2;
                    rx_count = 0;
                    break;
                default:
                    rx_state = 0; // 未知命令，重置
                    break;
            }
            break;

        case 2: // 接收数据
            if (rx_cmd == K230_GET_TYPE) {
                // -------- 变长命令处理 --------
                if (rx_count == 0) {
                    // 第一个字节是 lable
                    rx_data[rx_count++] = rx_buff;
                } else {
                    // 后续字节是名字字符
                    if (rx_buff == '\r') {
                        // 收到结束符，名字长度 = rx_count - 1
                        uint8_t name_len = rx_count - 1;
                        struct K230Message_t msg;
                        msg.type = K230_GET_TYPE;
                        parse_get_type(rx_data, name_len, &msg);
                        xQueueSendFromISR(k230_message_rx_queue, &msg, &xHigherPriorityTaskWoken);
                        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                        rx_state = 0; // 重置，等待下一帧
                    } else {
                        // 存储名字字符（防止溢出）
                        if (rx_count < sizeof(rx_data)) {
                            rx_data[rx_count++] = rx_buff;
                        } else {
                            // 缓冲区溢出，重置状态机
                            rx_state = 0;
                        }
                    }
                }
            } else {
                // -------- 固定长度命令处理（QR 也是固定 16 字节） --------
                if (rx_count < rx_expected_len) {
                    rx_data[rx_count++] = rx_buff;
                    if (rx_count >= rx_expected_len) {
                        // 数据收齐，解析并发送
                        struct K230Message_t msg;
                        msg.type = (K230ReceveMessageType_e)rx_cmd;
                        switch (rx_cmd) {
                            case K230_GET_DXDY:
                                parse_get_dxdy(rx_data, &msg);
                                break;
                            case K230_GET_XYZ:
                                parse_get_xyz(rx_data, &msg);
                                break;
                            case K230_GET_QR:
                                parse_get_qr(rx_data, &msg);
                                break;
                            case K230_GET_DECISION:
                                msg.k230pack.decision.decision = rx_data[0];
                                break;
                            case K230_GET_AREA:
                                parse_get_area(rx_data, &msg);
                                break;
                            default:
                                break;
                        }
                        xQueueSendFromISR(k230_message_rx_queue, &msg, &xHigherPriorityTaskWoken);
                        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                        rx_state = 0; // 重置，等待下一帧
                    }
                } else {
                    // 数据溢出，重置
                    rx_state = 0;
                }
            }
            break;

        default:
            rx_state = 0;
            break;
    }
    HAL_UART_Receive_IT(&K230_HUART,&rx_buff,1);
}

void K230ListenAndSendTask(void* parm)
{
    k230_message_rx_queue = xQueueCreate(1, sizeof(struct K230Message_t));
    arm_target_queue     = xQueueCreate(1, sizeof(struct ObjPositionMessage_t)); //覆盖型
    qr_position_queue    = xQueueCreate(1, sizeof(struct QRPositionMessage_t));
    decision_queue       = xQueueCreate(1, sizeof(struct DecisionMessage_t));
    obj_type_queue       = xQueueCreate(1, sizeof(struct ObjMessage_t));
    area_queue           = xQueueCreate(1, sizeof(int32_t));

    USART_EnableUARTx_RXIT_CB(&K230_HUART,K230ListenCB);
    HAL_UART_Receive_IT(&K230_HUART,&rx_buff,1);
    static struct ObjPositionMessage_t position;
    struct K230Message_t raw_message;
    for(;;)
    {
        if(xQueueReceive(k230_message_rx_queue,&raw_message,portMAX_DELAY)==pdTRUE)
        {
            switch (raw_message.type)
            {
            case K230_GET_DXDY:
                position.type = 2;
                position.pixel[0] = -raw_message.k230pack.position.pixel[0];
                position.pixel[1] = -raw_message.k230pack.position.pixel[1];
                xQueueSend(arm_target_queue,&position,pdMS_TO_TICKS(1));
                #ifdef DEBUG_K230
                printf("dxdy: %d,%d\r\n",position.pixel[0],position.pixel[1]);
                #endif
                break;
            case K230_GET_TYPE:
                {
                    struct ObjMessage_t obj;
                    obj.lable = raw_message.k230pack.name_state.lable;
                    strncpy(obj.name, raw_message.k230pack.name_state.name, sizeof(obj.name) - 1);
                    obj.name[sizeof(obj.name) - 1] = '\0';
                    xQueueSend(obj_type_queue, &obj, pdMS_TO_TICKS(1));
                    #ifdef DEBUG_K230
                    printf("TYPE: lable=0x%02X name=%s\r\n", obj.lable, obj.name);
                    #endif
                }
                break;
            case K230_GET_XYZ:
                position.type = 1;
                position.fposition[0] = raw_message.k230pack.position.fposition[0];
                position.fposition[1] = raw_message.k230pack.position.fposition[1];
                position.fposition[2] = raw_message.k230pack.position.fposition[2];
                xQueueSend(arm_target_queue,&position,pdMS_TO_TICKS(1));
                #ifdef DEBUG_K230
                printf("xyz: %f,%f,%f\r\n",position.fposition[0],position.fposition[1],position.fposition[2]);
                #endif

                break;
            case K230_GET_QR:
                xQueueSend(qr_position_queue,
                           &raw_message.k230pack.qr_positions,
                           pdMS_TO_TICKS(1));
                #ifdef DEBUG_K230
                printf("QR: count=%d pos=", raw_message.k230pack.qr_positions.count);
                for (uint8_t i = 0; i < raw_message.k230pack.qr_positions.count; i++)
                    printf("%d ", raw_message.k230pack.qr_positions.positions[i]);
                printf("type=");
                for (uint8_t i = 0; i < raw_message.k230pack.qr_positions.count; i++)
                    printf("%d ", raw_message.k230pack.qr_positions.types[i]);
                printf("\r\n");
                #endif
                break;
            case K230_GET_DECISION:
                xQueueSend(decision_queue,
                           &raw_message.k230pack.decision,
                           pdMS_TO_TICKS(1));
                #ifdef DEBUG_K230
                printf("DECISION: 0x%02X\r\n", raw_message.k230pack.decision.decision);
                #endif
                break;
            case K230_GET_AREA:
                {
                    int32_t area = raw_message.k230pack.area;
                    xQueueSend(area_queue, &area, pdMS_TO_TICKS(1));
                    #ifdef DEBUG_K230
                    printf("area: %ld\r\n", (long)area);
                    #endif
                }
                break;
            default:
                break;
            }
        }
        
    }
    vTaskDelay(pdMS_TO_TICKS(20)); //避免任务过度占用CPU
}


/**
 * @brief 负责给k230发送信息的任务  
 * 
 * @param parm 
 */
void K230SendTask(void* parm)
{
    k230_cmd_tx_queue = xQueueCreate(4,sizeof(uint8_t));
    static enum K230SendCmd_e raw_msg;
    for(;;)
    {
        if(xQueueReceive(k230_cmd_tx_queue,&raw_msg,portMAX_DELAY)==pdTRUE)
        {
            //命令结构是 0x25 + 命令 + 0xAA
            uint8_t buff[3];
            buff[0] = 0x25;
            buff[1] = (uint8_t)raw_msg;
            buff[2] = 0xAA;
            HAL_UART_Transmit(&K230_HUART,&buff[0],3,HAL_MAX_DELAY);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(20)); //避免任务过度占用CPU
}

void K230CreateLSTask(uint32_t uxPriority,uint32_t stack)
{
    xTaskCreate(K230ListenAndSendTask,"k230",stack,NULL,uxPriority,&xK230LSHandle);
}

void K230CreateSendTask(uint32_t uxPriority,uint32_t stack)
{
    xTaskCreate(K230SendTask,"k230_send",stack,NULL,uxPriority,NULL);
}
