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
    /* 导航点播报数字 1~12（新语音 00021~00032） */
    VOICE_CLIP_NAV_1 = 21,
    VOICE_CLIP_NAV_2,
    VOICE_CLIP_NAV_3,
    VOICE_CLIP_NAV_4,
    VOICE_CLIP_NAV_5,
    VOICE_CLIP_NAV_6,
    VOICE_CLIP_NAV_7,
    VOICE_CLIP_NAV_8,
    VOICE_CLIP_NAV_9,
    VOICE_CLIP_NAV_10,
    VOICE_CLIP_NAV_11,
    VOICE_CLIP_NAV_12,
    VOICE_CLIP_MUSIC = 99,
} VoiceClip;

/* Call once before vTaskStartScheduler(). UART5 must already be initialized. */
void Voice_StartTask(UBaseType_t priority, uint16_t stack_depth_words);

/* Queue one clip for playback. Returns false when the queue is full. */
bool Voice_Play(VoiceClip clip);

/* Queue "fruit name + quantity". Quantity is limited to 1..10. */
bool Voice_PlayFruit(VoiceClip fruit, uint8_t quantity);

/* 播报导航点编号 (1~12)，对应语音 00021~00032 */
bool Voice_PlayNavPoint(uint8_t point);

/**
 * @brief 按二维码顺序完整播报 C 区任务。
 *
 * 每一项依次播报“点位号 + 目标蔬菜名称”，并等待每段音频播放完成；
 * 全部播报完成后函数才返回。
 *
 * @param positions C 区点位编号数组，范围 1~12
 * @param types      蔬菜类型数组，范围 11~16
 * @param count      有效任务数量，范围 1~8
 * @return true 全部播报完成；false 参数或播放异常
 */
bool Voice_AnnounceCOrder(const uint8_t *positions, const uint8_t *types,
                          uint8_t count);

/**
 * @brief 按种类逐项播报收获统计：“果蔬名称 + 数量”。
 * @param counts    类型 11~16 对应的数量数组
 * @param count_len 数组长度，必须为 6
 * @return true 至少播报一类且全部完成；false 无数据或播放异常
 */
bool Voice_AnnounceHarvestSummary(const uint8_t *counts, uint8_t count_len);

/* 播报数字 (1~10)，对应语音 00001~00010（抓取个数等） */
bool Voice_PlayNumber(uint8_t number);

/* Queue a stop command. */
bool Voice_Stop(void);

/* ================================================================
 * K230 水果播报接口
 * ================================================================ */

/**
 * @brief K230 CMD2 水果名称字符串 -> VoiceClip
 * @param name  ASCII 字符串: "tomato","lajiao","nangua","onion","apple","pear","bad"
 * @return VoiceClip 枚举值，未匹配返回 0
 */
VoiceClip Voice_NameToClip(const char *name);

/**
 * @brief K230 CMD2 lable -> 成熟度 VoiceClip
 * @param lable  OBJ_RIPE(0x80)/OBJ_GOOFF(0x40)/0x00
 * @return VOICE_CLIP_MATURE / VOICE_CLIP_BAD / VOICE_CLIP_INMATURE / 0
 */
VoiceClip Voice_LabelToStateClip(uint8_t lable);

/**
 * @brief 创建水果播报任务
 *
 * 内部创建 grab_c_voice_queue 并启动消费者任务。
 * 从队列收到 ObjMessage_t 后自动映射为语音片段播报：
 *   "水果名" + "成熟/未成熟/坏果"
 *
 * @param priority  FreeRTOS 任务优先级
 * @param stack     任务栈大小 (words)
 */
void Voice_CreateAnnounceTask(UBaseType_t priority, uint16_t stack);

/* ================================================================
 * DTM 播报完成轮询
 * ================================================================ */

/**
 * @brief 启用 DTM 模块播放完成轮询
 *
 * 注册 UART5 接收中断回调，此后 Voice_AnnounceTask 在每次播报后
 * 会通过 0x01 查询命令轮询 DTM 状态，确认播放完成才接收下一条。
 *
 * 必须在 Voice_StartTask / Voice_CreateAnnounceTask 之后调用。
 */
void Voice_EnablePolling(void);

/**
 * @brief 查询当前播报是否已完成（空闲状态）
 * @return true  播报完成，可接收下一条
 *         false 正在播报中
 *
 * 供 grab 服务等外部模块在结束状态机前确认播报已结束。
 */
bool Voice_IsAnnounceDone(void);

#endif
