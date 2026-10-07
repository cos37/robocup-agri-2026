#ifndef _OLED_OBJ_H_
#define _OLED_OBJ_H_

#include "oledmarco.h"


struct OledHandle{
    uint8_t width;
    uint8_t height;
    PIXEL_TYPE* buffer;
};

struct OledObj {
    uint8_t x;
    uint8_t y;
    uint8_t width;
    uint8_t height;
    const PIXEL_TYPE* data;
};

void OledLoadObj(struct OledHandle* handle, const struct OledObj* obj);

#endif
