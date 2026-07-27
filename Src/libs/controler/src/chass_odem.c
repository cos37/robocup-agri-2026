#include "chass.h"
#include "emm42_motor.h"
#include "chass_private.h"
#include <math.h>
#include "tim.h"



Ext_Robot_Pos_t g_robot_pos = {0};
static float pulse_to_meter =0;

void Robot_OdometryUpdate(Ext_Robot_Pos_t *pos, int32_t pulse_l, int32_t pulse_r, 
                             float raw_gyro_z)
{
    uint32_t current_tick = UsGetTick();
    
    // 1. 首次进入初始化
    if (!pos->is_initialized) {
        pos->last_pulse_left = pulse_l;
        pos->last_pulse_right = pulse_r;
        pos->last_tick = current_tick;
        pos->yaw =0.0f; // 初始朝向设为 0
        pos->is_initialized = 1;
        pulse_to_meter =(2*PI * Wheel_R) / EMM42_PULSE_PER_ROUND;
        pos->last_gyro_z = raw_gyro_z;
        return;
    }

    float dt =(current_tick-pos->last_tick)/1000000.f;
    if(dt<=0) return; //保护检测

    //估计odom坐标
    int32_t delta_p_l = pulse_l - pos->last_pulse_left;
    int32_t delta_p_r = pulse_r - pos->last_pulse_right;

    float delta_s_l = (float)delta_p_l * pulse_to_meter;
    float delta_s_r = (float)delta_p_r * pulse_to_meter;

    float delta_s = (delta_s_r + delta_s_l) / 2.0f;

    
    // 利用高精度陀螺仪算出的 yaw 角，将中心位移投影到全局 X, Y 坐标
    pos->x += delta_s * cosf(pos->yaw);
    pos->y += delta_s * sinf(pos->yaw);

    pos->last_tick = current_tick;
    pos->last_pulse_left = pulse_l;
    pos->last_pulse_right = pulse_r;
    pos->yaw =pos->last_gyro_z+raw_gyro_z; 
    // pos->last_gyro_z

}


