#ifndef _MYQUEUE_PACK_H_
#define _MYQUEUE_PACK_H_

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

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
    K230_GET_DXDY = 1, //返回obj中心点和图像中心点的距离
    K230_GET_TYPE = 2, //获取水果种类,并且返回标签(好坏/成熟和不成熟)
    K230_GET_XYZ = 3, //返回obj相对于相机的x,y,z坐标
};

#define OBJ_RIPE 0b10000000  //用一位描述是否成熟
#define OBJ_GOOFF 0b01000000 //第二位描述水果是否损坏

typedef enum K230SendCmd_e K230ReceveMessageType_e;  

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
    }k230pack;
    
};

extern QueueHandle_t k230_message_rx_queue;
extern QueueHandle_t k230_cmd_tx_queue;
extern QueueHandle_t arm_target_queue;
extern QueueHandle_t language_queue;
extern QueueHandle_t grab_ac_req; 
#endif // !_MYQUEUE_PACK_H_

