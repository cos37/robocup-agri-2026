#ifndef _TOF_H_
#define _TOF_H_

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "usart.h"
#include "myqueuepack.h"

/* ================================================================
 * TOF200F 激光测距模块驱动
 *
 * 协议：Modbus-RTU（串口模式），115200 8N1，默认从机地址 0x01
 *  读距离：01 03 00 10 00 01 85 CF
 *  应答：  01 03 02 DH DL CRCL CRCH     （DH/DL 为距离值，单位 mm）
 * ================================================================ */

/* 连接 TOF200F 的串口（本工程 USART2 空闲，115200 8N1，PA2/PA3） */
#define TOF_HUART huart2

/* 寄存器 / 功能码 */
#define TOF_REG_DISTANCE    0x0010  /* 测量结果（距离 mm，只读） */
#define TOF_REG_XTALK_CAL   0x0021  /* xtalk 校准（只写，写实际距离；重启生效） */
#define TOF_FUNC_READ       0x03
#define TOF_FUNC_WRITE      0x06

/* 读取失败时返回的超时/错误哨兵值（正常距离 < 2000mm） */
#define TOF_DISTANCE_INVALID 0xFFFFu

/**
 * @brief 创建 TOF 测距服务任务
 *
 * 任务内部创建 tof_cmd_queue / tof_rx_queue，注册串口接收中断，
 * 从 tof_cmd_queue 收到从机地址 id 后发送读距离命令，收到应答后
 * 把 {id, distance} 压入 tof_rx_queue。
 *
 * @param priority  FreeRTOS 任务优先级
 * @param stack     任务栈大小 (words)
 */
void TofCreateTask(UBaseType_t priority, uint16_t stack_size);

/**
 * @brief 同步读取一次距离（阻塞，直到返回或超时）
 * @param id          从机地址（默认 0x01）
 * @param timeout_ms  超时时间（毫秒）
 * @return 距离值(mm)；超时/失败返回 TOF_DISTANCE_INVALID
 */
uint16_t TofGetDistance(uint8_t id, uint32_t timeout_ms);

/**
 * @brief 写单个寄存器（功能码 0x06），用于校准等配置
 *
 * 例如写 TOF_REG_XTALK_CAL(0x0021) 传入校准距离，模块内部自行完成 xtalk 校准。
 * 写完后等待并丢弃 8 字节应答回显，避免污染读距离状态机。
 *
 * @param id     从机地址
 * @param reg    寄存器地址
 * @param value  要写入的 16 位值
 */
void TofWriteRegister(uint8_t id, uint16_t reg, uint16_t value);

/**
 * @brief CRC-16/MODBUS (X16+X15+X2+1)
 */
uint16_t TOF_CRC(uint8_t *data, uint8_t len);

/**
 * @brief 读取自动测距结果（无需手动触发）
 *
 * TofTask 每 TOF_COOLDOWN_MS 自动向 TOF_AUTO_ADDR(0x01) 发一次读距离命令，
 * 有效应答到达后更新内部值，本函数直接返回最近一次测量值(mm)。
 *
 * @return 距离值(mm)；尚无任何有效应答时为 0
 */
uint16_t TofGetAutoDistance(void);

/* ================================================================
 * 调试统计（shell 里 `tofdbg` 查看，用于定位"没返回消息"卡在哪层）
 * ================================================================ */
#define TOF_RAW_LEN 16
extern volatile uint16_t g_tof_rx_byte_cnt;   /* 中断收到的总字节数 */
extern volatile uint16_t g_tof_frame_cnt;     /* 通过 CRC 校验的有效帧数 */
extern volatile uint16_t g_tof_tx_cnt;        /* 已发送的读命令次数（>0 说明 TofTask 在轮询） */
extern volatile uint8_t  g_tof_raw[TOF_RAW_LEN]; /* 最近收到的原始字节(环形) */
extern volatile uint8_t  g_tof_last_reply;    /* 1=上次收到应答(可能超量程), 0=超时无应答 */

#endif
