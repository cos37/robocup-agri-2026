#include "FreeRTOS.h"
#include "task.h"
#include "chass.h"
#include "chass_map.h"
#include "tof.h"
#include <math.h>
#include <stdio.h>

/* 传感器到机械臂中心的安装偏移（米） */
#define LEFT_OFFENCE 0.1f    /* 左侧激光传感器 → 机械臂中心 */
#define TAIL_OFFENCE 0.20f   /* 尾侧激光传感器 → 机械臂中心 */

/* 场地边界（与 chass_map 的 MAP_ORIGIN / MAP_WIDTH / MAP_HEIGHT 保持一致） */
#define FIELD_X_MIN  MAP_ORIGIN_X
#define FIELD_X_MAX  (MAP_ORIGIN_X + MAP_WIDTH  * MAP_RESOLUTION)
#define FIELD_Y_MIN  MAP_ORIGIN_Y
#define FIELD_Y_MAX  (MAP_ORIGIN_Y + MAP_HEIGHT * MAP_RESOLUTION)

/* 从机地址 */
static uint8_t left_tof_id = 0x01;   /* 左 TOF */
static uint8_t tail_tof_id = 0x03;   /* 尾 TOF */

/* 连续采样取平均：TOF 单点抖动较大，校准用多次采样平均抑制噪声 */
#define TOF_CALIB_SAMPLES 5

static int TofReadAverage(uint8_t id, uint16_t *avg_mm)
{
    uint32_t sum = 0;
    int cnt = 0;
    for (int i = 0; i < TOF_CALIB_SAMPLES; i++) {
        uint16_t d = TofGetDistance(id, 500);
        if (d != TOF_DISTANCE_INVALID) {
            sum += d;
            cnt++;
        }
    }
    *avg_mm = (cnt > 0) ? (uint16_t)(sum / cnt) : TOF_DISTANCE_INVALID;
    return cnt;
}

/**
 * @brief 由射线方向与中心到墙距离，解出撞到的那面墙对应的轴真值
 *
 * 传感器方向 (dx,dy) 为世界系单位向量，D 为机械臂中心沿该方向到墙的距离，
 * 命中点 = (x,y) + D·(dx,dy) 落在某面墙上：
 *   左墙 x=FIELD_X_MIN → x = -D·dx
 *   右墙 x=FIELD_X_MAX → x = FIELD_X_MAX - D·dx
 *   上墙 y=FIELD_Y_MAX → y = -D·dy
 *   下墙 y=FIELD_Y_MIN → y = FIELD_Y_MIN - D·dy
 *
 * 用 |dx| 与 |dy| 判断主方向（校准位姿下传感器垂直于墙面，分量接近 ±1/0）。
 */
static void SolveWallHit(float dx, float dy, float D,
                         Robot_PosAxis_t *axis, float *value)
{
    if (fabsf(dx) >= fabsf(dy)) {
        *axis = POS_AXIS_X;
        *value = (dx < 0.0f) ? (-D * dx) : (FIELD_X_MAX - D * dx);
    } else {
        *axis = POS_AXIS_Y;
        *value = (dy < 0.0f) ? (FIELD_Y_MIN - D * dy) : (-D * dy);
    }
}

/**
 * @brief 根据当前位姿(x,y,yaw)测 TOF 并校准全局坐标
 *
 * 左 TOF 朝车体 +y（左）、尾 TOF 朝车体 -x（尾），用 yaw 旋转到世界系后，
 * 判断各传感器撞到哪面墙，解出对应轴真值，走 TryCalibrateAxis 校验再修正。
 *
 * 适用于车体与场地坐标轴对齐的位姿（yaw ≈ 0 / ±π/2 / π），此时传感器正对墙面；
 * 斜向位姿下单点激光无法唯一确定轴，解出的值会被 TryCalibrateAxis 的越界/格距护栏拒绝。
 *
 * @param x / y / yaw  当前里程计位姿与航向（yaw 用于确定传感器朝向；x/y 仅用于记录）
 */
void ChassCalibrate(float x, float y, float yaw)
{
    float cos_y = cosf(yaw);
    float sin_y = sinf(yaw);

    uint16_t l_mm, t_mm;
    int n_l = TofReadAverage(left_tof_id, &l_mm);
    int n_t = TofReadAverage(tail_tof_id, &t_mm);
    if (n_l == 0 || n_t == 0) {
        printf("[CALIB] 测距失败 left=%u(%d) tail=%u(%d)\r\n",
               l_mm, n_l, t_mm, n_t);
        return;
    }

    /* 机械臂中心到墙的距离 = 传感器读数 + 安装偏移 */
    float left = (float)l_mm / 1000.0f + LEFT_OFFENCE;
    float tail = (float)t_mm / 1000.0f + TAIL_OFFENCE;

    /* 传感器方向（世界系）：左 = 车体 +y，尾 = 车体 -x */
    float dlx = -sin_y, dly =  cos_y;
    float dtx = -cos_y, dty = -sin_y;

    Robot_PosAxis_t ax_l, ax_t;
    float val_l, val_t;
    SolveWallHit(dlx, dly, left, &ax_l, &val_l);
    SolveWallHit(dtx, dty, tail, &ax_t, &val_t);

    printf("[CALIB] before x=%.3f y=%.3f yaw=%.2f | left=%.3f tail=%.3f\r\n",
           x, y, yaw, left, tail);

    bool ok_l = TryCalibrateAxis(ax_l, val_l);
    bool ok_t = TryCalibrateAxis(ax_t, val_t);

    Ext_Robot_Pos_t after = {0};
    Robot_PosGet(&after);
    printf("[CALIB] after  x=%.3f y=%.3f | %c=%.3f(%s) %c=%.3f(%s)\r\n",
           after.x, after.y,
           (ax_l == POS_AXIS_X) ? 'x' : 'y', val_l, ok_l ? "ok" : "rej",
           (ax_t == POS_AXIS_X) ? 'x' : 'y', val_t, ok_t ? "ok" : "rej");
}

/**
 * @brief 便捷入口：读当前位姿后调用 ChassCalibrate（shell 用）
 */
void ChassCalibrateStart(void)
{
    Ext_Robot_Pos_t pos = {0};
    Robot_PosGet(&pos);
    ChassCalibrate(pos.x, pos.y, pos.yaw);
}

/**
 * @brief 简单校准：车头朝 +x（yaw=0）时，用左传感器校准 Y 轴
 *
 * 左 TOF 朝 +y，照到上墙 y=0，故 y = -(读数 + LEFT_OFFENCE)。
 * 不读 yaw，调用方需保证车头已朝 +x。
 */
void ChassCalibrateLeftY(void)
{
    uint16_t l_mm;
    if (TofReadAverage(left_tof_id, &l_mm) == 0) {
        printf("[CALIB] 左传感器测距失败\r\n");
        return;
    }
    float y = -((float)l_mm / 1000.0f + LEFT_OFFENCE);
    bool ok = TryCalibrateAxis(POS_AXIS_Y, y);
    printf("[CALIB] LeftY: y=%.3f %s\r\n", y, ok ? "ok" : "rej");
}

/**
 * @brief 简单校准：车头朝 +x（yaw=0）时，用尾传感器校准 X 轴
 *
 * 尾 TOF 朝 -x，照到左墙 x=0，故 x = 读数 + TAIL_OFFENCE。
 * 不读 yaw，调用方需保证车头已朝 +x。
 */
void ChassCalibrateTailX(void)
{
    uint16_t t_mm;
    if (TofReadAverage(tail_tof_id, &t_mm) == 0) {
        printf("[CALIB] 尾传感器测距失败\r\n");
        return;
    }
    float x = (float)t_mm / 1000.0f + TAIL_OFFENCE;
    bool ok = TryCalibrateAxis(POS_AXIS_X, x);
    printf("[CALIB] TailX: x=%.3f %s\r\n", x, ok ? "ok" : "rej");
}

/**
 * @brief 简单校准：车头朝右边（yaw=-π/2）时，用尾传感器校准 Y 轴
 *
 * yaw=-π/2 时车体 -x（尾）旋转到世界 +y，尾 TOF 照到上墙 y=0，
 * 故 y = -(读数 + TAIL_OFFENCE)。
 * 不读 yaw，调用方需保证车头已朝 -π/2。
 */
void ChassCalibrateRightY(void)
{
    uint16_t t_mm;
    if (TofReadAverage(tail_tof_id, &t_mm) == 0) {
        printf("[CALIB] 尾传感器测距失败\r\n");
        return;
    }
    float y = -((float)t_mm / 1000.0f + TAIL_OFFENCE);
    bool ok = TryCalibrateAxis(POS_AXIS_Y, y);
    printf("[CALIB] RightY: y=%.3f %s\r\n", y, ok ? "ok" : "rej");
}

/**
 * @brief 起始区定位：只读左传感器定 Y，X 直接取 TAIL_OFFENCE
 *
 * 场景：车头朝 +x（yaw=0），车尾几乎贴死 x=0 墙，尾读数≈0 不可信，
 * 因此不读尾传感器，直接 x = TAIL_OFFENCE（墙在中心后方一个安装偏移处）。
 * 左传感器照 y=0 墙，y = -(读数 + LEFT_OFFENCE)。
 */
bool ChassCalibrateStartArea(void)
{
#if !_USE_CALIBRATE
    /* 备用方案：不激光校准，直接设固定初始坐标（传感器不可用 / 现场调试用） */
    Robot_PosSet(0.20f, -0.51f);
    printf("[CALIB] StartArea(备用): x=0.20 y=-0.51\r\n");
    return true;
#else
    /* X：尾部贴墙，直接取安装偏移 */
    float x = TAIL_OFFENCE;

    /* Y：只读左传感器 */
    uint16_t l_mm;
    if (TofReadAverage(left_tof_id, &l_mm) == 0) {
        printf("[CALIB] StartArea 校准失败：左传感器测距失败\r\n");
        return false;
    }
    float y = -((float)l_mm / 1000.0f + LEFT_OFFENCE);

    bool ok = TryCalibrateFull(x, y);
    printf("[CALIB] StartArea: x=%.3f y=%.3f (%s)\r\n",
           x, y, ok ? "ok" : "rej");
    if (!ok) {
        printf("[CALIB] StartArea 校准失败：定位被拒\r\n");
    }
    return ok;
#endif
}
