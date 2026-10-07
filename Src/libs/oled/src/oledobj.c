#include "oledobj.h"


static void OledRender8BitPixel(const struct OledHandle* handle, uint8_t x, uint8_t y, PIXEL_TYPE pixel)
{
    if (handle == NULL || handle->buffer == NULL) {
        return;
    }

    if (x >= handle->width || y >= handle->height) {
        return; // 越界检查
    }

    uint8_t  page = y / 8;
    uint8_t  bit  = y % 8;
    uint16_t byte_index = (uint16_t)page * handle->width + x;

    // 页对齐：这 8 个像素刚好落在一个字节上
    if (bit == 0) {
        handle->buffer[byte_index] = pixel;
        return;
    }

    // 跨页：低 (8-bit) 位写本页高位，高 bit 位写下一页同一列的低位
    handle->buffer[byte_index] &= (0xFF >> (8 - bit));
    handle->buffer[byte_index] |= (pixel << bit);

    // 下一页存在才写剩余部分，否则裁剪掉超出屏幕的部分
    if (page + 1 < handle->height / 8) {
        uint16_t next_index = byte_index + handle->width;
        handle->buffer[next_index] &= (0xFF << bit);
        handle->buffer[next_index] |= (pixel >> (8 - bit));
    }
}


void OledLoadObj(struct OledHandle* handle, const struct OledObj* obj)
{
    if (handle == NULL || obj == NULL) {
        return;
    }

    // 对象完全在屏幕外，直接返回
    if (obj->x >= handle->width || obj->y >= handle->height) {
        return;
    }

    // 计算渲染区域的长宽（裁剪到屏幕边界内）
    uint8_t render_width  = (obj->x + obj->width  > handle->width)  ? (handle->width  - obj->x) : obj->width;
    uint8_t render_height = (obj->y + obj->height > handle->height) ? (handle->height - obj->y) : obj->height;

    for (uint8_t x = 0; x < render_width; x++) {
        for (uint8_t y = 0; y < render_height; y += 8) { // 每次处理 8 个像素（一页）
            // 精灵数据按页存储：data[page * width + x]
            PIXEL_TYPE pixel = obj->data[(y / 8) * obj->width + x];
            OledRender8BitPixel(handle, obj->x + x, obj->y + y, pixel);
        }
    }
}
