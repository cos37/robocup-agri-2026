#include "chass_map.h"
#include <math.h>     /* floorf */
#include <stdlib.h>   /* abs */
#include <stdio.h>    /* printf */

/* 栅格本体：map_grid[cy][cx]，cy=0 对应世界 y=MAP_ORIGIN_Y */
static uint8_t map_grid[MAP_HEIGHT][MAP_WIDTH];

void MapInit(void)
{
    /* 全部置空闲。栅格只存自由区（x∈[0,3]、y∈[-5.3,0]），
     * 墙 = 场地边界，不存进栅格：越界即墙（由 MapCoordToCell 返回 false 拦截）。
     * 以后激光雷达障碍物再往格内填 MAP_CELL_OCCUPIED。 */
    for (int cy = 0; cy < MAP_HEIGHT; cy++) {
        for (int cx = 0; cx < MAP_WIDTH; cx++) {
            map_grid[cy][cx] = MAP_CELL_FREE;
        }
    }
}

bool MapCellValid(int16_t cx, int16_t cy)
{
    return (cx >= 0 && cx < MAP_WIDTH && cy >= 0 && cy < MAP_HEIGHT);
}

uint8_t MapCellGet(int16_t cx, int16_t cy)
{
    if (!MapCellValid(cx, cy)) return MAP_CELL_OCCUPIED; /* 越界视作占用 */
    return map_grid[cy][cx];
}

void MapCellSet(int16_t cx, int16_t cy, uint8_t val)
{
    if (!MapCellValid(cx, cy)) return;
    map_grid[cy][cx] = val;
}

bool MapCoordToCell(float x, float y, int16_t *cx, int16_t *cy)
{
    int ix = (int)floorf((x - MAP_ORIGIN_X) / MAP_RESOLUTION);
    int iy = (int)floorf((y - MAP_ORIGIN_Y) / MAP_RESOLUTION);
    if (ix < 0 || ix >= MAP_WIDTH || iy < 0 || iy >= MAP_HEIGHT) {
        return false;
    }
    *cx = (int16_t)ix;
    *cy = (int16_t)iy;
    return true;
}

void MapCellToCoord(int16_t cx, int16_t cy, float *x, float *y)
{
    *x = MAP_ORIGIN_X + (cx + 0.5f) * MAP_RESOLUTION;
    *y = MAP_ORIGIN_Y + (cy + 0.5f) * MAP_RESOLUTION;
}

bool TryCalibrateAxis(Robot_PosAxis_t axis, float value)
{
    /* 1. 取当前位姿快照（线程安全） */
    Ext_Robot_Pos_t cur;
    Robot_PosGet(&cur);

    /* 2. 用校准值替换对应轴，另一轴保持里程计值 */
    float new_x = cur.x;
    float new_y = cur.y;
    if (axis == POS_AXIS_X) new_x = value;
    else                     new_y = value;

    /* 3. 校准落格必须落在栅格内（越界=墙，拒） */
    int16_t new_cx, new_cy;
    if (!MapCoordToCell(new_x, new_y, &new_cx, &new_cy)) {
        printf("[CALIB] %c reject: (%.2f,%.2f) out of grid\r\n",
               (axis == POS_AXIS_X) ? 'x' : 'y', new_x, new_y);
        return false;
    }

    /* 4. 校准落格不能是障碍（墙在栅格外，由步骤 3 越界拦截；此检查留给以后激光雷达障碍） */
    if (MapCellGet(new_cx, new_cy) == MAP_CELL_OCCUPIED) {
        printf("[CALIB] %c reject: cell(%d,%d) occupied\r\n",
               (axis == POS_AXIS_X) ? 'x' : 'y', new_cx, new_cy);
        return false;
    }

    /* 5. 当前位姿在栅格内才做"曼哈顿距离"护栏（坏读数 / 漂移过大）。
     *    若当前位姿越界（如刚上电 odometry 在 (0,0) 墙角，y=0 落 cy=53 越界），
     *    说明无有效先验，跳过护栏，只信任新位置自身的越界/障碍检查。 */
    int16_t cur_cx, cur_cy;
    if (MapCoordToCell(cur.x, cur.y, &cur_cx, &cur_cy)) {
        int d = abs(new_cx - cur_cx) + abs(new_cy - cur_cy);
        if (d > MAP_CALIB_REJECT_CELLS) {
            printf("[CALIB] %c reject: jump %d cells cur(%d,%d)->new(%d,%d)\r\n",
                   (axis == POS_AXIS_X) ? 'x' : 'y', d,
                   cur_cx, cur_cy, new_cx, new_cy);
            return false;
        }
    }

    /* 6. 采纳：按轴修正全局坐标（带锁） */
    Robot_PosCorrectAxis(axis, value);
    return true;
}

/**
 * @brief 整体设定全局坐标（初始定位用）
 *
 * 与 TryCalibrateAxis 不同：x/y 一次到位并整体校验落格，不做距离护栏。
 * 用于起始区定位这类"墙贴死、双轴都可信"的场景——按轴逐个修正会让中间态
 * （如先校 x 后 y 仍贴墙）越界被误拒。
 */
bool TryCalibrateFull(float x, float y)
{
    int16_t cx, cy;
    if (!MapCoordToCell(x, y, &cx, &cy)) {
        return false;
    }
    if (MapCellGet(cx, cy) == MAP_CELL_OCCUPIED) {
        return false;
    }

    Robot_PosSet(x, y);
    return true;
}

void MapPrint(void)
{
    printf("   ");
    for (int cx = 0; cx < MAP_WIDTH; cx++) printf("%d", cx % 10);
    printf("\r\n");
    for (int cy = MAP_HEIGHT - 1; cy >= 0; cy--) {   /* cy 大在上（世界 +y 在上） */
        printf("%2d ", cy);
        for (int cx = 0; cx < MAP_WIDTH; cx++) {
            printf("%c", map_grid[cy][cx] == MAP_CELL_OCCUPIED ? '#' : '.');
        }
        printf("\r\n");
    }
}
