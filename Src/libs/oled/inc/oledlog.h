#ifndef _OLED_LOG_H_
#define _OLED_LOG_H_

#include "oledmarco.h"


void OledLogWrite(const char* str);
char OledLogRead(char* out_buffer, uint16_t max_len, uint16_t* len);

#endif
