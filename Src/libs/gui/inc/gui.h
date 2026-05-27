#ifndef __GUI_H
#define __GUI_H

#include "lvgl.h"

// 声明这两个函数，供 main.c 调用
void GUI_KeyInit(void);      // 初始化按键驱动和 LVGL 输入设备
void GUI_Create(void);   // 创建并显示主菜单界面
#endif
