#ifndef __UPBROAD_H__
#define __UPBROAD_H__
// 定义协议固定值
#define FRAME_HEADER     0x37
#define FRAME_TAIL       0x6B
#include <stdint.h>
#include <stdbool.h>
// 状态机状态
typedef enum {
    STATE_WAIT_HEADER,   // 等待包头
    STATE_READ_LEN,      // 读取包长
    STATE_READ_DATA,     // 读取数据域
    STATE_WAIT_TAIL      // 等待包尾
} parse_state_t;

// 解析结果存放结构体
typedef struct {
    int32_t left_wheel_rpm;   // 左轮转速 (rpm)
    int32_t right_wheel_rpm;  // 右轮转速      
    bool frame_received;      // 标志位，表示新帧已收到，主循环处理完后应手动清零
} motor_cmd_t;

typedef struct {
    int32_t angle[4];         // 机械臂四个关节的目标角度 (单位：0.01度)
} arm_cmd_t;

void Chass_Send(int32_t left_pulse, int32_t right_pulse, float yaw, float omega_vel,
                  int32_t left_rpm, int32_t right_rpm);
void Chass_Receive_IT_Start(void);
bool get_motor_command(motor_cmd_t *cmd);

void Arm_Send(int32_t angle1, int32_t angle2, int32_t angle3, int32_t angle4);
void Arm_Receive_IT_Start(void);
bool get_arm_command(arm_cmd_t *cmd);
#endif
