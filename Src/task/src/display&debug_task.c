#include "display&debug_task.h"
#include "stm32f4xx_hal.h"
#include "stm32f407xx.h"
#include "st7735.h"
#include "FreeRTOS.h"
#include "task.h"
#include "fonts.h"
#include "image.h"
#include "lvgl.h"
#include "lv_port_disp.h"  

void DisplayDebugTask(void* parameters);

static void btn_event_cb(lv_event_t * e)
{
    lv_obj_t * label = lv_event_get_user_data(e);
    lv_label_set_text(label, "Pressed!");
}

void DisplayDebugTaskCreate(void) {

    xTaskCreate(DisplayDebugTask, "DisplayDebug", 2048, NULL, tskIDLE_PRIORITY + 1, NULL);
}

void DisplayDebugTask(void* parameters) {

    lv_init();
    lv_port_disp_init();

    /* 创建测试界面 */
    lv_obj_t * label = lv_label_create(lv_scr_act());
    lv_label_set_text(label, "LVGL OK!");
    lv_obj_set_style_text_color(label, lv_color_hex(0x00FF00), 0);  /* 绿色 */
    lv_obj_align(label, LV_ALIGN_TOP_MID, 0, 10);

    lv_obj_t * btn = lv_btn_create(lv_scr_act());
    lv_obj_set_size(btn, 80, 30);
    lv_obj_align(btn, LV_ALIGN_CENTER, 0, 10);

    lv_obj_t * btn_label = lv_label_create(btn);
    lv_label_set_text(btn_label, "Click");
    lv_obj_add_event_cb(btn, btn_event_cb, LV_EVENT_CLICKED, btn_label);



    /* 主循环 */
    for(;;) {
        lv_timer_handler();
        vTaskDelay(pdMS_TO_TICKS(5));   /* 延时 5ms */
    }
}

