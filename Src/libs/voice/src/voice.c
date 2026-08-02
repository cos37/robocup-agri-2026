#include "voice.h"

#include "stm32f4xx_hal.h"
#include "task.h"
#include "queue.h"
#include "usart.h"

#define VOICE_QUEUE_LENGTH  12U
#define VOICE_VOLUME        20U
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
