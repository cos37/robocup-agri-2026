#include "lvgl.h"
#include "st7735.h"

static lv_disp_draw_buf_t draw_buf;
static lv_color_t buf1[128 * 32];
static lv_color_t buf2[128 * 32];

static void disp_flush(lv_disp_drv_t * drv, const lv_area_t * area, lv_color_t * color_p)
{
    uint16_t w = area->x2 - area->x1 + 1;
    uint16_t h = area->y2 - area->y1 + 1;
    uint32_t size = w * h * sizeof(lv_color_t);


    ST7735_DrawImage(area->x1, area->y1, w, h, (const uint16_t*)color_p);

    lv_disp_flush_ready(drv);

    
}

void lv_port_disp_init(void)
{

    ST7735_PortInit();
    ST7735_Init();
    /* 双缓冲：buf2 传入缓冲区 */
    lv_disp_draw_buf_init(&draw_buf, buf1, buf2, 128 * 128);

    static lv_disp_drv_t disp_drv;
    lv_disp_drv_init(&disp_drv);
    disp_drv.hor_res = 128;
    disp_drv.ver_res = 128;
    disp_drv.flush_cb = disp_flush;
    disp_drv.draw_buf = &draw_buf;
    lv_disp_drv_register(&disp_drv);
}

