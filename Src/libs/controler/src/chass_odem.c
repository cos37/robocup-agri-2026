#include "chass.h"
#include "emm42_motor.h"
#include "chass_private.h"
#include <math.h>




Ext_Robot_Pos_t g_robot_pos = {0};

void Robot_Pos_Fusion_Update(Ext_Robot_Pos_t *pos, int32_t pulse_l, int32_t pulse_r, 
                             float raw_gyro_z, float acc_x, float acc_y, float acc_z)
{
    uint32_t current_tick = HAL_GetTick();
    
    // 1. 首次进入初始化
    if (!pos->is_initialized) {
        pos->last_pulse_left = pulse_l;
        pos->last_pulse_right = pulse_r;
        pos->last_tick = current_tick;
        pos->yaw = 0.0f; // 初始朝向设为 0
        pos->is_initialized = 1;
        return;
    }

    float dt =(current_tick-pos->last_tick)/1000.f;
    if(dt<=0) return; //保护检测


    float acc_total = sqrtf(acc_x*acc_x+acc_y*acc_y+acc_z*acc_z);
    //检查是否静止
    uint8_t is_static = (fabsf(acc_total - 9.81f) < 0.1f) && (fabsf(raw_gyro_z - pos->last_gyro_z) < 0.01f);

    float actual_gryo_z = raw_gyro_z;

    if(is_static)
    {

    }else
    {
        pos->yaw = actual_gryo_z;
    }

    //估计odom坐标

    int32_t delta_p_l = pulse_l - pos->last_pulse_left;
    int32_t delta_p_r = pulse_r - pos->last_pulse_right;
    //
    float pulse_to_meter = (2*PI * Wheel_R) / EMM42_PULSE_PER_ROUND;
    float delta_s_l = (float)delta_p_l * pulse_to_meter;
    float delta_s_r = (float)delta_p_r * pulse_to_meter;

    float delta_s = (delta_s_r + delta_s_l) / 2.0f;

    
    // 利用高精度陀螺仪算出的 yaw 角，将中心位移投影到全局 X, Y 坐标
    pos->x += delta_s * cosf(pos->yaw);
    pos->y += delta_s * sinf(pos->yaw);

    pos->last_tick = current_tick;
    pos->last_pulse_left = pulse_l;
    pos->last_pulse_right = pulse_r;
    pos->yaw = raw_gyro_z; // 直接使用陀螺仪的角度，替代传统里程计中通过差速计算的角度（更准确）
    // pos->last_gyro_z

}

