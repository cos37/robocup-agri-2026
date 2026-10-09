#ifndef _OLED_MARCO_H_
#define _OLED_MARCO_H_

#include <stdint.h>
#include <stddef.h>

#define PIXEL_TYPE uint8_t

#define OLED_SCREEN_WIDTH  128
#define OLED_SCREEN_HEIGHT 64
#define OLED_MEMORY_FRAME_BUFF 8
/* 单色屏 1 bit/像素：一帧 = 128*64/8 = 1024 字节；池子放 OLED_MEMORY_FRAME_BUFF 帧 */
#define OLED_MEMORY_POOL_SIZE (OLED_SCREEN_WIDTH * OLED_SCREEN_HEIGHT / 8 * OLED_MEMORY_FRAME_BUFF)

#define OLED_LOG_BUFFER_SIZE 256

#endif
