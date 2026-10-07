#ifndef _OLED_MM_H_
#define _OLED_MM_H_

#include "oledmarco.h"


uint8_t OledMallocFrame(PIXEL_TYPE** buff);
void OledFreeFrame(PIXEL_TYPE* buffer);

#endif
