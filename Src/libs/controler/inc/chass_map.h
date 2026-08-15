#ifndef _CHASS_MAP_H_
#define _CHASS_MAP_H_

#include <stdint.h>
#include <stdbool.h>
#include "chass.h"   /* Ext_Robot_Pos_t / Robot_PosAxis_t / Robot_PosCorrectAxis */

/* ================================================================
 * 栅格地图（occupancy grid）
 *
 * 分辨率 0.1m，30×53 格 = 3.0m × 5.3m（自由区，不含墙）。uint8_t 存占用状态：
 *   0 = 空闲，1 = 占用（障碍）
 * 墙 = 场地边界，不存进栅格（越界即墙）；以后上激光雷达往格内填障碍即可避障。
 *
 * 坐标约定：cell (cx, cy)，cx 沿世界 +x，cy 沿世界 +y；
 *           cy=0 对应世界 y = MAP_ORIGIN_Y（最低行），无行列翻转。
 * ================================================================ */

#define MAP_RESOLUTION    0.1f      /* 每格 0.1m */
#define MAP_WIDTH         30        /* 列数（x 方向）：3.0m */
#define MAP_HEIGHT        53        /* 行数（y 方向）：5.3m */

/* 地图原点：格子 (0,0) 左下角的世界坐标 = 场地最小角。
 * 场地：起点 (0,0)，远角 (3,-5.3)，即 x∈[0,3]、y∈[-5.3,0]。
 * 原点 = (min_x, min_y) = (0, -5.3)。
 * 注意：y=0（A 区顶边）floor 后落 cy=53 正好越界；若 A 区也要校准，把点内移或 MAP_HEIGHT+1。 */
#define MAP_ORIGIN_X      0.0f
#define MAP_ORIGIN_Y     -5.3f

/* 占用值 */
#define MAP_CELL_FREE      0u
#define MAP_CELL_OCCUPIED  1u

/* 校准拒修正阈值：校准落格与里程计落格的曼哈顿距离超过该值则拒（单位：格，1 格 = 0.1m） */
#define MAP_CALIB_REJECT_CELLS  5

/* ---- 初始化 / 占用 ---- */
void    MapInit(void);
uint8_t MapCellGet(int16_t cx, int16_t cy);
void    MapCellSet(int16_t cx, int16_t cy, uint8_t val);
bool    MapCellValid(int16_t cx, int16_t cy);

/* ---- 坐标 <-> 格子 ---- */
bool MapCoordToCell(float x, float y, int16_t *cx, int16_t *cy);
void MapCellToCoord(int16_t cx, int16_t cy, float *x, float *y);

/* ---- 校准 ---- */
bool TryCalibrateAxis(Robot_PosAxis_t axis, float value);
bool TryCalibrateFull(float x, float y);

/* ---- 调试 ---- */
void MapPrint(void);

#endif
