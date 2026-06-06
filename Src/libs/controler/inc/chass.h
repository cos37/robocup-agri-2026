#ifndef _CHASS_H_
#define _CHASS_H_
#include <stdint.h>
#define PI 3.14159265f
#define EMM42_PULSE_PER_ROUND 65536.0f
#define Wheel_R 0.0415f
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

extern Ext_Robot_Pos_t g_robot_pos;

void Chass_BaseInit(void);
void Chass_SensorQuery(void);
void Chass_Clear(void);
void Chass_NavigationControl(void);
void Robot_Pos_Fusion_Update(Ext_Robot_Pos_t *pos, int32_t pulse_l, int32_t pulse_r, 
                             float raw_gyro_z, float acc_x, float acc_y, float acc_z);

int32_t Chass_LeftPulse(void);
int32_t Chass_RightPulse(void);
int32_t Chass_LeftSpeed(void);
int32_t Chass_RightSpeed(void);
void Chass_SetSpeed(uint16_t speed_rpm,uint8_t dir,uint8_t acc, uint8_t left_right);

#endif
