#include "voice.h"

#include "stm32f4xx_hal.h"
#include "task.h"
#include "queue.h"
#include "usart.h"
#include "myqueuepack.h"
#include <string.h>

/**
 * 00001~00032: 语音播报文件
 * 00001~00010: 播报数字 1~10
 * 00011~00016: 播报水果名称
 * 11 苹果
 * 12 梨
 * 13 南瓜
 * 14 辣椒
 * 15 西红柿
 * 16 洋葱
 * 00017~00020: 播报其他信息
 * 17 队伍信息
 * 18 成熟
 * 19 未成熟
 * 20 坏果
 */

#define VOICE_QUEUE_LENGTH  12U
#define VOICE_VOLUME        28U
#define VOICE_CLIP_TIMEOUT_MS 5000U
#define JQ8X00_FLASH        0x02U

typedef enum {
    VOICE_REQUEST_CLIP,
    VOICE_REQUEST_FRUIT,
    VOICE_REQUEST_STOP,
} VoiceRequestType;

typedef struct {
    VoiceRequestType type;
    VoiceClip clip;
    uint8_t quantity;
} VoiceRequest;

static QueueHandle_t voice_queue;
static TaskHandle_t voice_task;

static const char *const voice_paths[] = {
    [VOICE_CLIP_NUM_1] = "/00001",
    [VOICE_CLIP_NUM_2] = "/00002",
    [VOICE_CLIP_NUM_3] = "/00003",
    [VOICE_CLIP_NUM_4] = "/00004",
    [VOICE_CLIP_NUM_5] = "/00005",
    [VOICE_CLIP_NUM_6] = "/00006",
    [VOICE_CLIP_NUM_7] = "/00007",
    [VOICE_CLIP_NUM_8] = "/00008",
    [VOICE_CLIP_NUM_9] = "/00009",
    [VOICE_CLIP_NUM_10] = "/00010",
    [VOICE_CLIP_APPLE] = "/00011",
    [VOICE_CLIP_PEAR] = "/00012",
    [VOICE_CLIP_PUMPKIN] = "/00013",
    [VOICE_CLIP_PEPPER] = "/00014",
    [VOICE_CLIP_TOMATO] = "/00015",
    [VOICE_CLIP_EGGPLANT] = "/00016",
    [VOICE_CLIP_TEAMINFOR] = "/00017",
    [VOICE_CLIP_MATURE] = "/00018",
    [VOICE_CLIP_INMATURE] = "/00019",
    [VOICE_CLIP_BAD] = "/00020",
    [VOICE_CLIP_NAV_1] = "/00021",
    [VOICE_CLIP_NAV_2] = "/00022",
    [VOICE_CLIP_NAV_3] = "/00023",
    [VOICE_CLIP_NAV_4] = "/00024",
    [VOICE_CLIP_NAV_5] = "/00025",
    [VOICE_CLIP_NAV_6] = "/00026",
    [VOICE_CLIP_NAV_7] = "/00027",
    [VOICE_CLIP_NAV_8] = "/00028",
    [VOICE_CLIP_NAV_9] = "/00029",
    [VOICE_CLIP_NAV_10] = "/00030",
    [VOICE_CLIP_NAV_11] = "/00031",
    [VOICE_CLIP_NAV_12] = "/00032",
    [VOICE_CLIP_MUSIC] = "/00099",
};

static const char *Voice_Path(VoiceClip clip)
{
    if ((uint32_t)clip >= (sizeof(voice_paths) / sizeof(voice_paths[0]))) {
        return NULL;
    }
    return voice_paths[clip];
}

static void Voice_SendCommand(uint8_t command, const uint8_t *data, uint8_t data_len)
{
    uint8_t frame[3U + 16U + 1U] = {0};
    uint8_t index;
    uint8_t checksum = 0U;

    frame[0] = 0xAAU;
    frame[1] = command;
    frame[2] = data_len;
    for (index = 0U; index < data_len; ++index) {
        frame[3U + index] = data[index];
    }
    for (index = 0U; index < (uint8_t)(3U + data_len); ++index) {
        checksum = (uint8_t)(checksum + frame[index]);
    }
    frame[3U + data_len] = checksum;
    (void)HAL_UART_Transmit(&huart5, frame, (uint16_t)(4U + data_len), HAL_MAX_DELAY);
}

static void Voice_PlayPath(const char *path)
{
    uint8_t payload[11] = {JQ8X00_FLASH, '/', '0', '0', '0', '0', '0', '*', '?', '?', '?'};

    if (path == NULL) {
        return;
    }
    for (uint8_t index = 0U; index < 6U; ++index) {
        payload[1U + index] = (uint8_t)path[index];
    }
    Voice_SendCommand(0x08U, payload, sizeof(payload));
}

static void Voice_Task(void *argument)
{
    VoiceRequest request;
    const uint8_t volume[] = {VOICE_VOLUME};
    (void)argument;

    Voice_SendCommand(0x13U, volume, sizeof(volume));
    vTaskDelay(pdMS_TO_TICKS(100U));

    for (;;) {
        if (xQueueReceive(voice_queue, &request, portMAX_DELAY) != pdPASS) {
            continue;
        }

        if (request.type == VOICE_REQUEST_STOP) {
            Voice_SendCommand(0x03U, NULL, 0U);
        } else if (request.type == VOICE_REQUEST_CLIP) {
            Voice_PlayPath(Voice_Path(request.clip));
        } else if (request.type == VOICE_REQUEST_FRUIT) {
            Voice_PlayPath(Voice_Path(request.clip));
            vTaskDelay(pdMS_TO_TICKS(1000U));
            Voice_PlayPath(Voice_Path((VoiceClip)request.quantity));
        }

        /* Keep command frames separated without blocking other RTOS tasks. */
        vTaskDelay(pdMS_TO_TICKS(20U));
    }
}

void Voice_StartTask(UBaseType_t priority, uint16_t stack_depth_words)
{
    if (voice_task != NULL) {
        return;
    }
    voice_queue = xQueueCreate(VOICE_QUEUE_LENGTH, sizeof(VoiceRequest));
    configASSERT(voice_queue != NULL);
    configASSERT(xTaskCreate(Voice_Task, "Voice", stack_depth_words, NULL,
                             priority, &voice_task) == pdPASS);
}

static bool Voice_Enqueue(VoiceRequestType type, VoiceClip clip, uint8_t quantity)
{
    const VoiceRequest request = {.type = type, .clip = clip, .quantity = quantity};
    return (voice_queue != NULL) && (xQueueSend(voice_queue, &request, 0U) == pdPASS);
}

bool Voice_Play(VoiceClip clip)
{
    return (Voice_Path(clip) != NULL) && Voice_Enqueue(VOICE_REQUEST_CLIP, clip, 0U);
}

bool Voice_PlayFruit(VoiceClip fruit, uint8_t quantity)
{
    return (Voice_Path(fruit) != NULL) && (quantity >= 1U) && (quantity <= 10U) &&
           Voice_Enqueue(VOICE_REQUEST_FRUIT, fruit, quantity);
}

bool Voice_Stop(void)
{
    return Voice_Enqueue(VOICE_REQUEST_STOP, VOICE_CLIP_NUM_1, 0U);
}

/* 播报导航点编号 (1~12)，对应语音 00021~00032 */
bool Voice_PlayNavPoint(uint8_t point)
{
    if (point < 1U || point > 12U) {
        return false;
    }
    return Voice_Play((VoiceClip)(VOICE_CLIP_NAV_1 + point - 1U));
}

/* 播报数字 (1~10)，对应语音 00001~00010 */
bool Voice_PlayNumber(uint8_t number)
{
    if (number < 1U || number > 10U) {
        return false;
    }
    return Voice_Play((VoiceClip)(VOICE_CLIP_NUM_1 + number - 1U));
}

/* ===================================================================
 * K230 水果播报
 * =================================================================== */

QueueHandle_t grab_c_voice_queue;

/* ---- K230 水果名 / 成熟度 -> VoiceClip ---- */

VoiceClip Voice_NameToClip(const char *name)
{
    if (name == NULL) return 0;
    if (strcmp(name, "tomato") == 0) return VOICE_CLIP_TOMATO;
    if (strcmp(name, "lajiao") == 0) return VOICE_CLIP_PEPPER;
    if (strcmp(name, "nangua") == 0) return VOICE_CLIP_PUMPKIN;
    if (strcmp(name, "onion")  == 0) return VOICE_CLIP_EGGPLANT;
    if (strcmp(name, "apple")  == 0) return VOICE_CLIP_APPLE;
    if (strcmp(name, "pear")   == 0) return VOICE_CLIP_PEAR;
    if (strcmp(name, "bad")    == 0) return VOICE_CLIP_BAD;
    return 0;
}

VoiceClip Voice_LabelToStateClip(uint8_t lable)
{
    /* 坏蔬菜可能同时置 OBJ_RIPE 和 OBJ_GOOFF，必须优先播报“坏果”。 */
    if (lable & OBJ_GOOFF) return VOICE_CLIP_BAD;
    if (lable & OBJ_RIPE)  return VOICE_CLIP_MATURE;
    if (lable == 0x00)     return VOICE_CLIP_INMATURE;
    return 0;
}

/* ---- DTM 轮询 ---- */
static volatile uint8_t announce_sub   = 0;   /* 0=空闲等队列, 1=等水果名播完, 2=等成熟度播完 */
static volatile uint8_t voice_play_done = 0;  /* ISR 置1: DTM 返回停止状态 */
static uint8_t  voice_rx_byte;                /* HAL_UART_Receive_IT 单字节目标 */
static uint8_t  voice_rx_state = 0;           /* 帧解析: 0=等0xAA, 1=收CMD, 2=收LEN, 3=收数据, 4=收CHKSUM */
static uint8_t  voice_rx_cmd;                 /* 应答命令码 */
static uint8_t  voice_rx_len;                 /* 应答数据长度 */
static uint8_t  voice_rx_idx;                 /* 已收数据字节数 */
static uint8_t  voice_rx_buf[4];              /* 数据缓冲 */

/* ---- DTM 状态查询命令 ---- */
static void Voice_QueryStatus(void)
{
    /* 帧: 0xAA 0x01 0x00 CHKSUM */
    uint8_t frame[4];
    frame[0] = 0xAAU;
    frame[1] = 0x01U;                        /* CMD: 查询状态 */
    frame[2] = 0x00U;                        /* LEN: 无数据 */
    frame[3] = frame[0] + frame[1] + frame[2]; /* CHKSUM */
    (void)HAL_UART_Transmit(&huart5, frame, 4, HAL_MAX_DELAY);
}

/* 直接播放一段语音，并用 DTM 状态查询等待它真正结束。二维码顺序播报
 * 发生在 C 区抓取开始前，此时水果识别播报队列尚未工作。 */
static bool Voice_PlayClipAndWait(VoiceClip clip)
{
    const char *path = Voice_Path(clip);
    TickType_t start_tick;

    if (path == NULL) {
        return false;
    }

    voice_play_done = 0;
    Voice_PlayPath(path);
    start_tick = xTaskGetTickCount();
    vTaskDelay(pdMS_TO_TICKS(150U));

    while (!voice_play_done) {
        Voice_QueryStatus();
        vTaskDelay(pdMS_TO_TICKS(50U));

        uint32_t elapsed_ms =
            (uint32_t)((xTaskGetTickCount() - start_tick) * portTICK_PERIOD_MS);
        if (elapsed_ms >= VOICE_CLIP_TIMEOUT_MS) {
            Voice_SendCommand(0x03U, NULL, 0U);
            return false;
        }
    }
    return true;
}

bool Voice_AnnounceCOrder(const uint8_t *positions, const uint8_t *types,
                          uint8_t count)
{
    if (positions == NULL || types == NULL || count == 0U || count > 8U) {
        return false;
    }

    for (uint8_t index = 0U; index < count; ++index) {
        uint8_t point = positions[index];
        uint8_t type = types[index];

        if (point < 1U || point > 12U || type < 11U || type > 16U) {
            return false;
        }

        VoiceClip point_clip =
            (VoiceClip)(VOICE_CLIP_NAV_1 + point - 1U);
        if (!Voice_PlayClipAndWait(point_clip) ||
            !Voice_PlayClipAndWait((VoiceClip)type)) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(100U));
    }
    return true;
}

bool Voice_AnnounceHarvestSummary(const uint8_t *counts, uint8_t count_len)
{
    bool announced = false;

    if (counts == NULL || count_len != 6U) {
        return false;
    }

    for (uint8_t index = 0U; index < count_len; ++index) {
        uint8_t quantity = counts[index];
        if (quantity == 0U) {
            continue;
        }
        /* 不增加音频文件：11~19 由现有“十”+“一~九”组合。 */
        if (quantity > 19U) {
            return false;
        }

        VoiceClip produce_clip = (VoiceClip)(VOICE_CLIP_APPLE + index);
        if (!Voice_PlayClipAndWait(produce_clip)) {
            return false;
        }
        if (quantity <= 10U) {
            VoiceClip quantity_clip =
                (VoiceClip)(VOICE_CLIP_NUM_1 + quantity - 1U);
            if (!Voice_PlayClipAndWait(quantity_clip)) {
                return false;
            }
        } else {
            VoiceClip ones_clip =
                (VoiceClip)(VOICE_CLIP_NUM_1 + quantity - 11U);
            if (!Voice_PlayClipAndWait(VOICE_CLIP_NUM_10) ||
                !Voice_PlayClipAndWait(ones_clip)) {
                return false;
            }
        }
        announced = true;
        vTaskDelay(pdMS_TO_TICKS(150U));
    }

    return announced;
}

/* ---- UART5 接收中断回调 ---- */
static void Voice_RxISR(void)
{
    uint8_t byte = voice_rx_byte;

    switch (voice_rx_state) {
    case 0:  /* 等帧头 */
        if (byte == 0xAAU) {
            voice_rx_state = 1;
        }
        break;

    case 1:  /* CMD */
        voice_rx_cmd = byte;
        voice_rx_state = 2;
        break;

    case 2:  /* LEN */
        voice_rx_len = byte;
        voice_rx_idx = 0;
        if (voice_rx_len == 0) {
            voice_rx_state = 4;  /* 无数据，直接等校验和 */
        } else if (voice_rx_len <= sizeof(voice_rx_buf)) {
            voice_rx_state = 3;
        } else {
            voice_rx_state = 0;  /* 长度异常，重置 */
        }
        break;

    case 3:  /* DATA */
        voice_rx_buf[voice_rx_idx++] = byte;
        if (voice_rx_idx >= voice_rx_len) {
            voice_rx_state = 4;
        }
        break;

    case 4:  /* CHKSUM — 只关心 CMD=0x01 (查询状态应答) */
        {
            uint8_t calc = 0xAAU + voice_rx_cmd + voice_rx_len;
            for (uint8_t i = 0; i < voice_rx_len; i++) {
                calc += voice_rx_buf[i];
            }
            if (calc == byte && voice_rx_cmd == 0x01U && voice_rx_len == 1U) {
                /* 0x01 应答: DATA[0]=0x00 停止, 0x01 播放中 */
                if (voice_rx_buf[0] == 0x00U) {
                    voice_play_done = 1;  /* ISR 通知任务: 播放完成 */
                }
            }
        }
        voice_rx_state = 0;
        break;

    default:
        voice_rx_state = 0;
        break;
    }

    HAL_UART_Receive_IT(&huart5, &voice_rx_byte, 1);
}

/* ---- 播报任务（子状态机 + 50ms 轮询）---- */
static void Voice_AnnounceTask(void *argument)
{
    struct ObjMessage_t fruit;
    VoiceClip fruit_clip = 0, state_clip = 0;
    (void)argument;

    for (;;) {
        /* ============================================
         * SUB 0: 阻塞等待播报请求
         * ============================================ */
        if (announce_sub == 0) {
            if (xQueueReceive(grab_c_voice_queue, &fruit, portMAX_DELAY) != pdPASS) {
                continue;
                
            }

            fruit_clip = Voice_NameToClip(fruit.name);
            state_clip = Voice_LabelToStateClip(fruit.lable);

            if (fruit_clip != 0) {
                Voice_Play(fruit_clip);
                vTaskDelay(pdMS_TO_TICKS(150U));   /* 等 voice_queue → DTM 起播 */
                Voice_QueryStatus();
                voice_play_done = 0;
                announce_sub = 1;
            } else if (state_clip != 0) {
                /* 无水果名，直接播成熟度 */
                Voice_Play(state_clip);
                vTaskDelay(pdMS_TO_TICKS(150U));
                Voice_QueryStatus();
                voice_play_done = 0;
                announce_sub = 2;
            }
            /* 都没匹配 → 留 sub=0 */
        }

        /* ============================================
         * SUB 1: 轮询水果名播完 → 播成熟度
         * ============================================ */
        else if (announce_sub == 1) {
            if (voice_play_done) {
                if (state_clip != 0) {
                    Voice_Play(state_clip);
                    vTaskDelay(pdMS_TO_TICKS(150U));
                    Voice_QueryStatus();
                    voice_play_done = 0;
                    announce_sub = 2;
                } else {
                    announce_sub = 0;   /* 无成熟度，直接回空闲 */
                }
            } else {
                Voice_QueryStatus();
                vTaskDelay(pdMS_TO_TICKS(50U));
            }
        }

        /* ============================================
         * SUB 2: 轮询成熟度播完 → 回空闲
         * ============================================ */
        else {
            if (voice_play_done) {
                announce_sub = 0;
            } else {
                Voice_QueryStatus();
                vTaskDelay(pdMS_TO_TICKS(50U));
            }
        }
    }
}

bool Voice_IsAnnounceDone(void)
{
    return (announce_sub == 0);
}

void Voice_CreateAnnounceTask(UBaseType_t priority, uint16_t stack)
{
    grab_c_voice_queue = xQueueCreate(4, sizeof(struct ObjMessage_t));
    configASSERT(grab_c_voice_queue != NULL);
    configASSERT(xTaskCreate(Voice_AnnounceTask, "VoiceAnnc", stack, NULL,
                             priority, NULL) == pdPASS);
}

/* ---- 启用 UART5 轮询 ---- */
void Voice_EnablePolling(void)
{
    USART_EnableUARTx_RXIT_CB(&huart5, Voice_RxISR);
    HAL_UART_Receive_IT(&huart5, &voice_rx_byte, 1);
}
