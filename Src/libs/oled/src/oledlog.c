#include "oledlog.h"

static uint8_t log_buffer[OLED_LOG_BUFFER_SIZE] = {0};
static uint8_t* head = log_buffer;
static uint8_t* tail = log_buffer;

void OledLogWrite(const char* str)
{
    while (*str) {
        *head = (uint8_t)(*str);
        head++;
        if (head >= log_buffer + OLED_LOG_BUFFER_SIZE) {
            head = log_buffer; // 回绕
        }
        if (head == tail) {
            // 缓冲区满，覆盖最旧的数据
            tail++;
            if (tail >= log_buffer + OLED_LOG_BUFFER_SIZE) {
                tail = log_buffer; // 回绕
            }
        }
        str++;
    }
}

char OledLogRead(char* out_buffer, uint16_t max_len, uint16_t* len)
{
    if (out_buffer == NULL || len == NULL) {
        return 0;
    }

    if (tail == head) {
        *len = 0;
        return 0; // 缓冲区为空
    }

    uint16_t raw_len = 0;
    while (tail != head && raw_len < max_len) {
        out_buffer[raw_len] = (char)(*tail);
        raw_len++;
        tail++;
        if (tail >= log_buffer + OLED_LOG_BUFFER_SIZE) {
            tail = log_buffer; // 回绕
        }
    }

    *len = raw_len;
    return 1; // 成功读取数据
}
