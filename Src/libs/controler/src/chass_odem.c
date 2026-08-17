#include "chass.h"
#include "emm42_motor.h"
#include "chass_private.h"
#include <math.h>
#include "tim.h"
#include "FreeRTOS.h"
#include "task.h"



Ext_Robot_Pos_t g_robot_pos = {0};
static float pulse_to_meter =0;

/* 上电后留出时间等待 HWT101 输出稳定数据，并在小车静止时采集软件零点。 */
#define GYRO_ZERO_SETTLE_US 500000U

static uint32_t gyro_zero_start_tick = 0U;
static uint8_t gyro_zero_ready = 0U;

static float NormalizeYaw(float yaw)
{
    while (yaw > PI) {
        yaw -= TWO_PI;
    }
    while (yaw < -PI) {
        yaw += TWO_PI;
    }
    return yaw;
}

void Robot_ApplyPositionCorrection(float delta_x, float delta_y)
{
    /* 与里程计更新互斥，避免在 x/y 写入中间插入一次编码器增量。 */
    taskENTER_CRITICAL();
    g_robot_pos.x += delta_x;
    g_robot_pos.y += delta_y;
    taskEXIT_CRITICAL();
}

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
        gyro_zero_start_tick = current_tick;
        gyro_zero_ready = 0U;
        return;
    }

    /*
     * 原代码使用 last_gyro_z + raw_gyro_z，会把开机安装偏角叠加两次。
     * 在最初 500ms 持续刷新零点，同时刷新编码器基准；这段时间车辆应保持静止。
     */
    if (!gyro_zero_ready) {
        pos->last_gyro_z = raw_gyro_z;
        pos->last_pulse_left = pulse_l;
        pos->last_pulse_right = pulse_r;
        pos->last_tick = current_tick;
        pos->yaw = 0.0f;

        if ((uint32_t)(current_tick - gyro_zero_start_tick) >= GYRO_ZERO_SETTLE_US) {
            gyro_zero_ready = 1U;
        }
        return;
    }

    float dt =(current_tick-pos->last_tick)/1000000.f;
    if(dt<=0) return; //保护检测

    /* 当前航向 = 当前陀螺仪角度 - 上电静止零点，并归一化到 [-PI, PI]。 */
    float corrected_yaw = NormalizeYaw(raw_gyro_z - pos->last_gyro_z);

    //估计odom坐标
    int32_t delta_p_l = pulse_l - pos->last_pulse_left;
    int32_t delta_p_r = pulse_r - pos->last_pulse_right;

    float delta_s_l = (float)delta_p_l * pulse_to_meter;
    float delta_s_r = (float)delta_p_r * pulse_to_meter;

    float delta_s = (delta_s_r + delta_s_l) / 2.0f;

    
    // 利用高精度陀螺仪算出的 yaw 角，将中心位移投影到全局 X, Y 坐标
    pos->x += delta_s * cosf(corrected_yaw);
    pos->y += delta_s * sinf(corrected_yaw);

    pos->last_tick = current_tick;
    pos->last_pulse_left = pulse_l;
    pos->last_pulse_right = pulse_r;
    pos->yaw = corrected_yaw;

}


