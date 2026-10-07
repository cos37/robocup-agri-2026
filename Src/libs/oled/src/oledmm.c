#include "oledmm.h"

static PIXEL_TYPE MemoryPool[OLED_MEMORY_POOL_SIZE] = {0};
static uint8_t MemoryPoolUsed[OLED_MEMORY_FRAME_BUFF] = {0};

/**
 * @brief 申请一帧的缓存
 *
 * @param buff 输出：指向分配到的帧缓冲
 * @return 1 成功，0 内存池已满
 */
uint8_t OledMallocFrame(PIXEL_TYPE** buff)
{
    if (buff == NULL) {
        return 0;
    }

    for (uint8_t i = 0; i < OLED_MEMORY_FRAME_BUFF; i++) {
        if (MemoryPoolUsed[i] == 0) {
            MemoryPoolUsed[i] = 1;
            *buff = MemoryPool + i * (OLED_MEMORY_POOL_SIZE / OLED_MEMORY_FRAME_BUFF);
            return 1;
        }
    }
    return 0; // 内存池已满，分配失败
}

/**
 * @brief 释放一帧的缓存
 *
 * @param buffer 要释放的帧缓冲指针
 */
void OledFreeFrame(PIXEL_TYPE* buffer)
{
    for (uint8_t i = 0; i < OLED_MEMORY_FRAME_BUFF; i++) {
        if (buffer == MemoryPool + i * (OLED_MEMORY_POOL_SIZE / OLED_MEMORY_FRAME_BUFF)) {
            MemoryPoolUsed[i] = 0;
            break;
        }
    }
}
