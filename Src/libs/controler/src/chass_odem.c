#include "chass.h"
#include "emm42_motor.h"
#include "chass_private.h"
#include <math.h>
#include "tim.h"
#include "FreeRTOS.h"
#include "semphr.h"

Ext_Robot_Pos_t g_robot_pos = {0};
static float pulse_to_meter =0;

/* 保护 g_robot_pos 的互斥锁：里程计任务(Sensor_Collect)与激光校准任务都会写它 */
static SemaphoreHandle_t g_robot_pos_mutex = NULL;

void Robot_OdometryInit(void)
{
    g_robot_pos_mutex = xSemaphoreCreateMutex();
    configASSERT(g_robot_pos_mutex != NULL);
}

/* 线程安全读取全局位姿快照（x/y/yaw 保证一致） */
void Robot_PosGet(Ext_Robot_Pos_t *out)
{
    if (out == NULL || g_robot_pos_mutex == NULL) return;
    xSemaphoreTake(g_robot_pos_mutex, portMAX_DELAY);
    *out = g_robot_pos;
    xSemaphoreGive(g_robot_pos_mutex);
}

/* 线程安全按轴修正全局坐标（激光校准用：只覆盖实际测到的那一维） */
void Robot_PosCorrectAxis(Robot_PosAxis_t axis, float value)
{
    if (g_robot_pos_mutex == NULL) return;
    xSemaphoreTake(g_robot_pos_mutex, portMAX_DELAY);
    if (axis == POS_AXIS_X) {
        g_robot_pos.x = value;
    } else {
        g_robot_pos.y = value;
    }
    xSemaphoreGive(g_robot_pos_mutex);
}

/* 线程安全整体设定全局坐标（初始定位用：x/y 一次到位，
 * 避免按轴修正时中间态（如先校 x 后 y 仍贴墙）越界被误拒） */
void Robot_PosSet(float x, float y)
{
    if (g_robot_pos_mutex == NULL) return;
    xSemaphoreTake(g_robot_pos_mutex, portMAX_DELAY);
    g_robot_pos.x = x;
    g_robot_pos.y = y;
    xSemaphoreGive(g_robot_pos_mutex);
}

void Robot_OdometryUpdate(Ext_Robot_Pos_t *pos, int32_t pulse_l, int32_t pulse_r,
                             float raw_gyro_z)
{
    /* 加锁：保护全局位姿，避免与激光校准任务并发写 */
    if (g_robot_pos_mutex != NULL) {
        xSemaphoreTake(g_robot_pos_mutex, portMAX_DELAY);
    }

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
    }
    else {
        float dt =(current_tick-pos->last_tick)/1000000.f;
        if(dt > 0) { //保护检测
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
            /* 绝对航向减去初始朝向偏移，得到相对初始方向的航向（初始为 0） */
            pos->yaw = raw_gyro_z - pos->last_gyro_z;
        }
    }

    if (g_robot_pos_mutex != NULL) {
        xSemaphoreGive(g_robot_pos_mutex);
    }
}


