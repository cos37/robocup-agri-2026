#ifndef APP_DATA_H
#define APP_DATA_H

#include <stdint.h>

// 定义一个纯粹的数据结构体
typedef struct {
    uint32_t tick;
    float accX;
    float accY;
    float yaw;
    float odem_X;
    float odem_Y;
    float odem_Z;
} SensorData_t;

// 声明全局数据变量
extern SensorData_t g_sensor_data;

#endif
