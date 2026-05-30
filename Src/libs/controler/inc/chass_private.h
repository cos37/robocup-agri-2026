/**
 * @brief 这个文件不要被外部引用进去
 */
#ifndef _CHASS_PRIVATE_H
#define _CHASS_PRIVATE_H

#include "emm42_motor.h"
#include "chass.h"

typedef struct {
    // 融合后的全局坐标
    float x;     // 米
    float y;     // 米
    float yaw;   // 弧度 (rad)
    
    // 传感器历史状态
    int32_t last_pulse_left;
    int32_t last_pulse_right;
    uint32_t last_tick;
    
    float last_gyro_z; // 陀螺仪 Z 轴零偏
    uint8_t is_initialized;

} Ext_Robot_Pos_t;

int32_t Chass_LeftPulse(void);
int32_t Chass_RightPulse(void);
void Chass_SetSpeed(uint16_t speed_rpm,uint8_t dir,uint8_t acc, uint8_t left_right);

extern Emm42_Motor_t motor_left1;
extern Emm42_Motor_t motor_right1;
extern Emm42_Motor_t motor_left2;
extern Emm42_Motor_t motor_right2;
extern Ext_Robot_Pos_t g_robot_pos;

#endif
