#ifndef _CHASS_H_
#define _CHASS_H_
#include <stdint.h>
#include <stdbool.h>

/* 起始区定位方式：=1 用激光校准；=0 备用方案直接设初始坐标 (0.20,-0.51) */
#define _USE_CALIBRATE 1

#define PI 3.14159265f
#define TWO_PI 6.2831853f
#define EMM42_PULSE_PER_ROUND 65536.0f
#define EMM42_MOVE_PER_PLUSE 3200.0f   //这里用在电机的位置控制模式里，3200脉冲一圈
#define Wheel_R 0.047935f  // Wheel diameter: 95.87 mm; radius in meters
#define Wheel_L 0.185
typedef struct {
    // 融合后的全局坐标
    float x;     // 米
    float y;     // 米
    float yaw;   // 弧度 (rad)
    
    // 传感器历史状态
    int32_t last_pulse_left;
    int32_t last_pulse_right;
    uint32_t last_tick;
    
    float last_gyro_z; // 初始朝向偏移（绝对角度，用来把航向归零到初始方向）
    uint8_t is_initialized;

} Ext_Robot_Pos_t;

/* 坐标轴（按轴校准用） */
typedef enum {
    POS_AXIS_X = 0,
    POS_AXIS_Y = 1,
} Robot_PosAxis_t;

extern Ext_Robot_Pos_t g_robot_pos;

void Chass_BaseInit(void);
void Chass_SensorQuery(void);
void Chass_Clear(void);
void Chass_NavigationControl(void);
void Robot_OdometryInit(void);
void Robot_PosGet(Ext_Robot_Pos_t *out);
void Robot_PosCorrectAxis(Robot_PosAxis_t axis, float value);
void Robot_PosSet(float x, float y);
void ChassCalibrate(float x, float y, float yaw);
void ChassCalibrateStart(void);
void ChassCalibrateLeftY(void);
void ChassCalibrateTailX(void);
void ChassCalibrateRightY(void);
bool ChassCalibrateStartArea(void);
void Robot_OdometryUpdate(Ext_Robot_Pos_t *pos, int32_t pulse_l, int32_t pulse_r,
                             float raw_gyro_z);

int32_t Chass_LeftPulse(void);
int32_t Chass_RightPulse(void);
int32_t Chass_LeftSpeed(void);
int32_t Chass_RightSpeed(void);
uint8_t Chass_PosFresh(void);
/* 同侧两轮滑移检测：阈值（脉冲，shell 可改）与当前滑移标志 */
extern int32_t g_chass_slip_thresh;
extern uint8_t g_chass_left_slip;
extern uint8_t g_chass_right_slip;
void Chass_SetSpeed(float liner,float angler);
void ChassPositioMove(float distance);
void Chass_SetSpeedSync(int32_t left_rpm, int32_t right_rpm, uint8_t acc);
void Chass_SyncTrigger(void);
uint8_t Navigation_Req(float aimX,float aimY,float yaw);
bool NavigationISFree(void);
/* 阻塞等待导航完成，返回 true 表示到达，false 表示超时 */
bool NavigationWaitDone(uint32_t timeout_ms);
/* 清掉残留的完成信号，供一次运行开始前复位 */
void NavigationResetNotify(void);
void ChassNavigationInit(void);
#endif
