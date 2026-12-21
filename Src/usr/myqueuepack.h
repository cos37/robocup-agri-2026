#ifndef _MYQUEUE_PACK_H_
#define _MYQUEUE_PACK_H_

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include <string.h>

/**
 * @brief 给arm_target_queue用的OBJ目标点包
 * 
 */
struct ObjPositionMessage_t
{
    uint8_t type; //1是float的三维数据,2是uint16_t的二维数据

    union
    {
        float fposition[3];

        int16_t pixel[2];

    };

};

/**
 * @brief 用于描述OBJ信息的消息包,包含名字和成熟或是损坏的标签
 * 
 */
struct ObjMessage_t
{
    char name[12];
    uint8_t lable; // OBJ_RIPE|OBJ_GOOFF 成熟但是坏了, OBJ_RIPE代表OBJ成熟无害
};

/**
 * @brief 单片机给k230发对应的指令，如果要发的话通过队列k230_cmd_tx_queue发
 * 
 */
enum K230SendCmd_e
{
    K230_GET_DXDY = 1,     // 返回obj中心点和图像中心点的距离
    K230_GET_TYPE = 2,     // 获取水果种类,并且返回标签(好坏/成熟和不成熟)
    K230_GET_XYZ = 3,      // 返回obj相对于相机的x,y,z坐标
    K230_GET_QR = 4,       // 获取二维码信息
    K230_GET_DECISION = 5, // 获取抓取决策
    K230_GET_AREA = 6,     // 获取目标框面积 w*h（int32），用于面积反解抓取半径
};

#define OBJ_RIPE 0b10000000  //用一位描述是否成熟
#define OBJ_GOOFF 0b01000000 //第二位描述水果是否损坏
#define OBJ_NO_TARGET 0xFF   //无目标（K230 CMD2 无目标标志，不播报）

/* ===== 水果种类编号（与 K230 一致）：CMD2 ASCII 名 ↔ 编号，二维码 types[] 也用这些值 ===== */
#define FRUIT_APPLE   11   // 苹果
#define FRUIT_PEAR    12   // 梨
#define FRUIT_NANGUA  13   // 南瓜
#define FRUIT_LAJIAO  14   // 辣椒
#define FRUIT_TOMATO  15   // 西红柿
#define FRUIT_ONION   16   // 洋葱
#define FRUIT_BAD     20   // 坏果

/* CMD2 返回的水果 ASCII 名 → 水果编号；未知返回 0 */
static inline uint8_t FruitNameToCode(const char* name)
{
    if (name == NULL) return 0;
    if (strcmp(name, "apple")  == 0) return FRUIT_APPLE;
    if (strcmp(name, "pear")   == 0) return FRUIT_PEAR;
    if (strcmp(name, "nangua") == 0) return FRUIT_NANGUA;
    if (strcmp(name, "lajiao") == 0) return FRUIT_LAJIAO;
    if (strcmp(name, "tomato") == 0) return FRUIT_TOMATO;
    if (strcmp(name, "onion")  == 0) return FRUIT_ONION;
    if (strcmp(name, "bad")    == 0) return FRUIT_BAD;
    return 0;
}

/* ===== CMD5 决策码 ===== */
#define DECISION_SKIP         0x00  // 通用跳过/不抓
#define DECISION_GRAB         0x01  // 正常成熟 -> 抓取
#define DECISION_BAD_GRAB     0x02  // 坏果 -> 也要抓取
#define DECISION_IMMATURE     0x03  // 未成熟 -> 不抓
#define DECISION_WRONG_TYPE   0x04  // 与二维码要求不符 -> 不抓
#define DECISION_QR_NOT_READY 0x05  // 二维码尚未解析完成
#define DECISION_TASK_DONE    0x06  // 当前QR任务全部完成
#define DECISION_NO_TARGET    0xFF  // 当前没有有效视觉目标

typedef enum K230SendCmd_e K230ReceveMessageType_e;

/**
 * @brief CMD4 二维码位置顺序响应
 *
 * 新协议固定 16 字节：8 位置 + 8 种类（无 count 字节）。
 * 帧 = 0x25 0x04 [位置0..7][种类0..7]；STM32 固定收满 16 字节才解析，
 * 扫码失败靠 AppC 侧 10s 超时判定，不再有 0x25 0x04 0x00 失败帧。
 */
struct QRPositionMessage_t
{
    uint8_t count;              // 水果数量（固定 8），仅供上层 count>0 判读，解析后恒为 8
    uint8_t positions[8];       // 位置编号 (C区1~12, B区1~8)
    uint8_t types[8];           // 水果种类: 11苹果 12梨 13南瓜 14辣椒 15西红柿 16洋葱
};

/**
 * @brief CMD5 抓取决策响应
 */
struct DecisionMessage_t
{
    uint8_t decision;           // DECISION_GRAB / DECISION_BAD_GRAB / ...
};

/**
 * @brief K230数据包格式
 *
 */
struct K230Message_t
{
    K230ReceveMessageType_e type;

    union k230pack
    {
        struct ObjPositionMessage_t position;
        struct ObjMessage_t name_state;
        struct QRPositionMessage_t qr_positions;
        struct DecisionMessage_t decision;
        int32_t area;               // CMD6 面积 (w*h)
    }k230pack;

};

struct TofMessage_t{
    
    uint8_t id;

    uint16_t distance;

};


/**
 * @brief 抓取请求（统一 A/C 区）
 *
 * need_decision=0：直接抓（A区，不做种类匹配）
 * need_decision=1：按 fruit_type 匹配检测到的水果种类，能抓才抓（C区）
 */
struct GrabReq_t
{
    float x;
    float y;
    uint8_t need_decision;   // 1=C区按种类匹配，0=A区直接抓
    uint8_t fruit_type;      // 期望水果种类 (FRUIT_*)，仅 C区 (need_decision=1) 有效
    uint8_t mature_only;     // 1=只抓成熟(ripe)，跳过坏果；0=成熟+坏果都抓（默认）
};

/**
 * @brief B 区抓取请求（观测位分左右，由外界确定）
 *
 * dir        观测方向：+1 右观测，-1 左观测（决定底座方位角）。
 * fruit_type 期望水果种类 (FRUIT_*)，暂留，将来用于按树匹配。
 */
struct GrabBReq_t
{
    int8_t  dir;
    uint8_t fruit_type;
    uint8_t recog_only;   /* 1=只识别+播报，不伸爪抓取（B区：树干脆弱 / 抓错扣分） */
};

extern QueueHandle_t k230_message_rx_queue;
extern QueueHandle_t k230_cmd_tx_queue;
extern QueueHandle_t arm_target_queue;
extern QueueHandle_t area_queue;
extern QueueHandle_t language_queue;
extern QueueHandle_t grab_ac_req;
extern QueueHandle_t grab_b_req;
extern QueueHandle_t tof_cmd_queue;
extern QueueHandle_t tof_rx_queue;

extern QueueHandle_t qr_position_queue;
extern QueueHandle_t decision_queue;
extern QueueHandle_t obj_type_queue;
extern QueueHandle_t grab_c_voice_queue;

#endif // !_MYQUEUE_PACK_H_

