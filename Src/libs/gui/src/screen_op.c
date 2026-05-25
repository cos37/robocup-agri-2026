#include "screen_op.h"
#include "st7735.h"
#include "fonts.h"
#include "image.h"
#include <string.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 128

static uint16_t screen_buffer[SCREEN_WIDTH * SCREEN_HEIGHT];

void Screen_Init(void) {
    memset(screen_buffer, 0, sizeof(screen_buffer)); // 初始化屏幕缓冲区为全黑
    ST7735_PortInit();
    ST7735_Init();
    ST7735_FillRectangle(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, 0x0000); // 清屏

}

void Screen_BackgroundColor(uint16_t color) {
    memset(screen_buffer, color, sizeof(screen_buffer)); // 将屏幕缓冲区设置为指定颜色
}

void Screen_DrawImage(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t* data) {
    if((x >= SCREEN_WIDTH) || (y >= SCREEN_HEIGHT)) return;
    if((x + w - 1) >= SCREEN_WIDTH) return;
    if((y + h - 1) >= SCREEN_HEIGHT) return;

    // 将图像数据复制到屏幕缓冲区
    for(uint16_t j = 0; j < h; j++) {
        for(uint16_t i = 0; i < w; i++) {
            screen_buffer[(y + j) * SCREEN_WIDTH + (x + i)] = data[j * w + i];
        }
    }

}

void Screen_Update(void) {
    // 将屏幕缓冲区的数据写入显示器
    ST7735_DrawImage(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT, screen_buffer);
}
