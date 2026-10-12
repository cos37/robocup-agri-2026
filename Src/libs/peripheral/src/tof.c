#include "tof.h"
#include "stm32f4xx_hal.h"

#define MAX_TOF_POOL 4

/* 读取冷却：TOF200F 采集周期 200ms，读一次后等这么久确保下次读到的是新测量值。
 * 校准要连续采样取平均，故从 300ms 降到 200ms 提速（保持 ≥ 采集周期，避免读缓存值） */
#define TOF_COOLDOWN_MS 200

QueueHandle_t tof_cmd_queue;   /* 外部给 id（从机地址），触发一次测距 */
QueueHandle_t tof_rx_queue;    /* 应答 {id, distance} 从这里取出 */

/* ---- 调试统计：定位"没返回消息"时卡在硬件层还是解析层 ---- */
volatile uint16_t g_tof_rx_byte_cnt = 0;   /* 中断收到的总字节数 */
volatile uint16_t g_tof_frame_cnt   = 0;   /* 通过 CRC 校验的有效帧数 */
volatile uint8_t  g_tof_raw[TOF_RAW_LEN] = {0}; /* 最近收到的原始字节(环形) */
volatile uint8_t  g_tof_last_reply = 0;    /* 1=上次收到应答(可能超量程), 0=超时无应答 */
#define TOF_AUTO_ADDR 0x01   /* 自动测距模式下的从机地址，固定 0x01 */
/* >0 时丢弃后续字节（写寄存器应答的 8 字节回显），避免污染读状态机 */
static volatile uint8_t tof_discard_rx = 0;

/**
 * @brief CRC校验规则为CRC-16/MODBUS X16+X15+X2+1
 *
 * @param uint8_t* date
 * @param uint8_t len
 * @return uint16_t
 */
uint16_t TOF_CRC(uint8_t* date, uint8_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < len; i++)
    {
        crc ^= date[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ================================================================
 * Modbus-RTU 接收状态机（串口中断内运行）
 *
 * 读距离应答固定 7 字节：
 *   [addr][0x03][0x02][DH][DL][CRCL][CRCH]
 *
 * 帧无头尾定界符，靠 "addr 0x03 0x02" 重新对齐；CRC 校验通过才算一帧。
 * ================================================================ */
static uint8_t tof_rx_byte;        /* HAL_UART_Receive_IT 单字节目标 */
static uint8_t tof_rx_state = 0;   /* 0=addr 1=func 2=len 3=DH 4=DL 5=CRCL 6=CRCH */
static uint8_t tof_rx_buf[5];      /* 前 5 字节: addr func len DH DL */
static uint8_t tof_rx_crc[2];      /* 后 2 字节: CRCL CRCH */
static uint16_t auto_distance_value = 0;   /* 最近一次测距值 */

static void TofAutoISR(void)
{
    static uint8_t auto_rx_state = 0;
    uint8_t b = tof_rx_byte;
    static uint16_t raw_distance = 0;   /* DH/DL 分两次中断到达，须 static 保留高字节 */

    switch (auto_rx_state)
    {
    case 0: /* 等从机地址 */
        if (b == TOF_AUTO_ADDR) {
            auto_rx_state = 1;
        }
        break;
    
    case 1: /* 等功能码 0x03 */
        if (b == TOF_FUNC_READ) {
            auto_rx_state = 2;
        } else {
            auto_rx_state = 0;
        }
        break;
    case 2: /* 等字节数 0x02（读 1 个寄存器） */
        if (b == 0x02) {
            auto_rx_state = 3;
        } else {
            auto_rx_state = 0;
        }
        break;
    case 3: /* 数据高字节 DH */
        raw_distance = (uint16_t)(b << 8);
        auto_rx_state = 4;
        break;
    case 4: /* 数据低字节 DL */
        raw_distance |= (uint16_t)b;
        auto_distance_value = raw_distance;
        auto_rx_state = 0;
        break;

    default:
        auto_rx_state = 0;
        break;

    }
    HAL_UART_Receive_IT(&TOF_HUART, &tof_rx_byte, 1);
}

uint16_t TofGetAutoDistance(void)
{
    return auto_distance_value -43;//有固定距离偏差
}

static void TofRxISR(void)
{
    uint8_t b = tof_rx_byte;

    /* 写寄存器应答是 8 字节回显，直接丢弃，不进读状态机 */
    if (tof_discard_rx > 0) {
        tof_discard_rx--;
        HAL_UART_Receive_IT(&TOF_HUART, &tof_rx_byte, 1);
        return;
    }

    /* 原始字节记账（供 shell 调试，看是否有字节到达） */
    g_tof_raw[g_tof_rx_byte_cnt & (TOF_RAW_LEN - 1)] = b;
    g_tof_rx_byte_cnt++;

    switch (tof_rx_state)
    {
    case 0: /* 等从机地址 */
        tof_rx_buf[0] = b;
        tof_rx_state = 1;
        break;

    case 1: /* 等功能码 0x03 */
        if (b == TOF_FUNC_READ) {
            tof_rx_buf[1] = b;
            tof_rx_state = 2;
        } else {
            /* 不是读应答，把当前字节当下一帧地址重新对齐 */
            tof_rx_buf[0] = b;
            tof_rx_state = 1;
        }
        break;

    case 2: /* 等字节数 0x02（读 1 个寄存器） */
        if (b == 0x02) {
            tof_rx_buf[2] = b;
            tof_rx_state = 3;
        } else {
            tof_rx_buf[0] = b;
            tof_rx_state = 1;
        }
        break;

    case 3: /* 数据高字节 DH */
        tof_rx_buf[3] = b;
        tof_rx_state = 4;
        break;

    case 4: /* 数据低字节 DL */
        tof_rx_buf[4] = b;
        tof_rx_state = 5;
        break;

    case 5: /* CRC 低字节 */
        tof_rx_crc[0] = b;
        tof_rx_state = 6;
        break;

    case 6: /* CRC 高字节 -> 校验并投递 */
    default:
    {
        tof_rx_crc[1] = b;

        uint16_t crc_calc = TOF_CRC(tof_rx_buf, 5);
        uint16_t crc_recv = (uint16_t)(tof_rx_crc[0] | (tof_rx_crc[1] << 8));

        if (crc_calc == crc_recv) {
            struct TofMessage_t msg;
            msg.id       = tof_rx_buf[0];
            msg.distance = (uint16_t)((tof_rx_buf[3] << 8) | tof_rx_buf[4]);

            g_tof_frame_cnt++;

            BaseType_t xHPW = pdFALSE;
            xQueueSendFromISR(tof_rx_queue, &msg, &xHPW);
            portYIELD_FROM_ISR(xHPW);
        }
        tof_rx_state = 0;
        break;
    }
    }

    HAL_UART_Receive_IT(&TOF_HUART, &tof_rx_byte, 1);
}

/**
 * @brief 发送读距离命令
 */
static void TofSendReadCmd(uint8_t id)
{
    uint8_t frame[8];
    uint16_t crc;

    frame[0] = id;               /* 从机地址 */
    frame[1] = TOF_FUNC_READ;    /* 功能码：读寄存器 */
    frame[2] = (uint8_t)(TOF_REG_DISTANCE >> 8);   /* 寄存器地址高 */
    frame[3] = (uint8_t)(TOF_REG_DISTANCE & 0xFF); /* 寄存器地址低 */
    frame[4] = 0x00;             /* 寄存器数量高 */
    frame[5] = 0x01;             /* 寄存器数量低（读 1 个） */

    crc = TOF_CRC(frame, 6);
    frame[6] = (uint8_t)(crc & 0xFF);   /* CRC 低字节在前 */
    frame[7] = (uint8_t)(crc >> 8);     /* CRC 高字节在后 */

    HAL_UART_Transmit(&TOF_HUART, frame, 8, HAL_MAX_DELAY);
}

/**
 * @brief TOF 测距服务任务
 */
static void TofTask(void* parm)
{
    (void)parm;

    tof_cmd_queue = xQueueCreate(MAX_TOF_POOL, sizeof(uint8_t));
    tof_rx_queue  = xQueueCreate(MAX_TOF_POOL, sizeof(struct TofMessage_t));
    configASSERT(tof_cmd_queue != NULL);
    configASSERT(tof_rx_queue != NULL);

    USART_EnableUARTx_RXIT_CB(&TOF_HUART, TofAutoISR);   /* 自动测距模式中断回调 */
    HAL_UART_Receive_IT(&TOF_HUART, &tof_rx_byte, 1);

    uint8_t id;
    for (;;)
    {
        if (xQueueReceive(tof_cmd_queue, &id, portMAX_DELAY) == pdTRUE)
        {
            TofSendReadCmd(id);
        }
    }
}

void TofCreateTask(UBaseType_t priority, uint16_t stack_size)
{
    xTaskCreate(TofTask, "Tof", stack_size, NULL, priority, NULL);
}

uint16_t TofGetDistance(uint8_t id, uint32_t timeout_ms)
{
    struct TofMessage_t msg;
    const int max_attempts = 3;   /* 超时后最多重发 3 次 */

    /* 采集周期 200ms：读一次后冷却 TOF_COOLDOWN_MS，确保下次读到的是新测量值而非旧缓存 */
    vTaskDelay(pdMS_TO_TICKS(TOF_COOLDOWN_MS));

    /* 严格串行：发一次 -> 等到应答或超时 -> 才发下一次。
     * 重发也是等上一个 timeout 走完（超时=没等到应答）之后才发。 */
    for (int attempt = 0; attempt < max_attempts; attempt++)
    {
        if (xQueueSend(tof_cmd_queue, &id, pdMS_TO_TICKS(1)) != pdTRUE) {
            g_tof_last_reply = 0;
            return TOF_DISTANCE_INVALID;
        }

        if (xQueueReceive(tof_rx_queue, &msg, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            continue;   /* 超时没应答，重发一次 */
        }

        if (msg.id != id) {
            g_tof_last_reply = 0;
            return TOF_DISTANCE_INVALID;
        }

        g_tof_last_reply = 1;
        return msg.distance;    /* 可能是 0xFFFF = 超量程/无目标 */
    }

    g_tof_last_reply = 0;
    return TOF_DISTANCE_INVALID;
}

/**
 * @brief 写单个寄存器（功能码 0x06）
 */
void TofWriteRegister(uint8_t id, uint16_t reg, uint16_t value)
{
    uint8_t frame[8];
    uint16_t crc;

    frame[0] = id;
    frame[1] = TOF_FUNC_WRITE;
    frame[2] = (uint8_t)(reg >> 8);
    frame[3] = (uint8_t)(reg & 0xFF);
    frame[4] = (uint8_t)(value >> 8);
    frame[5] = (uint8_t)(value & 0xFF);

    crc = TOF_CRC(frame, 6);
    frame[6] = (uint8_t)(crc & 0xFF);
    frame[7] = (uint8_t)(crc >> 8);

    /* 先标记丢弃随后 8 字节回显，再发送，避免污染读状态机 */
    tof_discard_rx = 8;
    HAL_UART_Transmit(&TOF_HUART, frame, 8, HAL_MAX_DELAY);

    /* 等待回显被 ISR 丢弃（最长 50ms），超时强制清零，防止误吞后续读应答 */
    for (uint32_t i = 0; i < 50 && tof_discard_rx > 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    tof_discard_rx = 0;
}
