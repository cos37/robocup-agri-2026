#ifndef VOICE_H
#define VOICE_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"

/* Audio files stored in the JQ8x00 FLASH.  The numbers match /00001... */
typedef enum {
    VOICE_CLIP_NUM_1 = 1,
    VOICE_CLIP_NUM_2,
    VOICE_CLIP_NUM_3,
    VOICE_CLIP_NUM_4,
    VOICE_CLIP_NUM_5,
    VOICE_CLIP_NUM_6,
    VOICE_CLIP_NUM_7,
    VOICE_CLIP_NUM_8,
    VOICE_CLIP_NUM_9,
    VOICE_CLIP_NUM_10,
    VOICE_CLIP_APPLE,
    VOICE_CLIP_PEAR,
    VOICE_CLIP_PUMPKIN,
    VOICE_CLIP_PEPPER,
    VOICE_CLIP_TOMATO,
    VOICE_CLIP_EGGPLANT,
    VOICE_CLIP_TEAMINFOR,
    VOICE_CLIP_MATURE,
    VOICE_CLIP_INMATURE,
    VOICE_CLIP_BAD,
    VOICE_CLIP_MUSIC = 99,
} VoiceClip;

/* Call once before vTaskStartScheduler(). UART5 must already be initialized. */
void Voice_StartTask(UBaseType_t priority, uint16_t stack_depth_words);

/* Queue one clip for playback. Returns false when the queue is full. */
bool Voice_Play(VoiceClip clip);

/* Queue "fruit name + quantity". Quantity is limited to 1..10. */
bool Voice_PlayFruit(VoiceClip fruit, uint8_t quantity);

/* Queue a stop command. */
bool Voice_Stop(void);

#endif
