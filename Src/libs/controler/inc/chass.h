#ifndef _CHASS_H_
#define _CHASS_H_
#include <stdint.h>
#include <stdbool.h>

#define PI 3.14159265f
#define TWO_PI 6.2831853f
#define EMM42_PULSE_PER_ROUND 65536.0f
#define Wheel_R 0.0475f
#define Wheel_L 0.177f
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
void Robot_OdometryUpdate(Ext_Robot_Pos_t *pos, int32_t pulse_l, int32_t pulse_r, 
                             float raw_gyro_z);
/* 对当前地图位置施加一次性校正；不清编码器，也不改变 yaw。 */
void Robot_ApplyPositionCorrection(float delta_x, float delta_y);

int32_t Chass_LeftPulse(void);
int32_t Chass_RightPulse(void);
int32_t Chass_LeftSpeed(void);
int32_t Chass_RightSpeed(void);
void Chass_SetSpeed(float liner,float angler);
uint8_t Navigation_Req(float aimX,float aimY,float yaw);
/* 只校正车体航向，不改变 X/Y；完成后可用 NavigationWaitDone 等待。 */
uint8_t Navigation_AlignYaw(float yaw);
bool NavigationISFree(void);
void NavigationWaitDone(uint32_t timeout_ms);
void ChassNavigationInit(void);
#endif
