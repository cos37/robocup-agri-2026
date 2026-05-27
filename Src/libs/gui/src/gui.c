#include "gui.h"
#include "lvgl.h"
#include "key.h"
#include "pin_def.h"
#include "app_date.h"
//#include "stm32f4xx_hal.h"

// 1. 页面指针（用于后续切换屏幕）
static lv_obj_t* page_Menu;
static lv_obj_t* page_Start;
static lv_obj_t* page_Sensor;
static lv_obj_t* page_Display;
static lv_obj_t* page_Option;

// 2. 完美的全局页面堆栈管理（已剔除重复定义）
static lv_obj_t* page_stack[16] = {0};
static int8_t page_stack_top = -1; // -1 表示栈空

// 3. 菜单里的按钮指针
static lv_obj_t* btn_start;
static lv_obj_t* btn_sensor;
static lv_obj_t* btn_display;
static lv_obj_t* btn_option;

static lv_indev_drv_t indev_drv;
static lv_indev_t * keypad_indev; // 保存输入设备句柄
Key_t* key0;
Key_t* key1;
Key_t* key2;
Key_t* key3;


static lv_obj_t* page_Sensor;

// 批量创建 7 个按钮指针（作为外壳）
static lv_obj_t* btn_tick;
static lv_obj_t* btn_accX;
static lv_obj_t* btn_accY;
static lv_obj_t* btn_yaw;
static lv_obj_t* btn_odomX;
static lv_obj_t* btn_odomY;
static lv_obj_t* btn_odomZ;

// 对应的 7 个文本指针（真正显示文字）
static lv_obj_t* label_tick;
static lv_obj_t* label_accX;
static lv_obj_t* label_accY;
static lv_obj_t* label_yaw;
static lv_obj_t* label_odomX;
static lv_obj_t* label_odomY;
static lv_obj_t* label_odomZ;


/**
 * @brief   将当前页面压入堆栈，并加载新页面
 * @param   new_page: 准备进入的新页面指针
 * @return  true: 压栈成功; false: 栈满失败
 */
bool push_page_stack(lv_obj_t* new_page)
{
    if (new_page == NULL) return false;
    if (page_stack_top >= 15) return false;

    lv_obj_t* current_scr = lv_scr_act();
    lv_group_t * g = lv_group_get_default();
    
    // 1. 离场清空旧焦点
    if (g) {
        lv_group_remove_all_objs(g); 
    }

    // 2. 加载新页面
    page_stack_top++;
    page_stack[page_stack_top] = current_scr;
    lv_scr_load(new_page);

    // 3. ✨【核心注入】如果是 Sensor 页面，把 7 个数据按钮注入组中
    if (g) {
        if (new_page == page_Sensor) {
            extern lv_obj_t* btn_tick; extern lv_obj_t* btn_accX; extern lv_obj_t* btn_accY;
            extern lv_obj_t* btn_yaw; extern lv_obj_t* btn_odomX; extern lv_obj_t* btn_odomY; extern lv_obj_t* btn_odomZ;

            lv_group_add_obj(g, btn_tick);
            lv_group_add_obj(g, btn_accX);
            lv_group_add_obj(g, btn_accY);
            lv_group_add_obj(g, btn_yaw);
            lv_group_add_obj(g, btn_odomX);
            lv_group_add_obj(g, btn_odomY);
            lv_group_add_obj(g, btn_odomZ);

            // 默认聚焦到第一个“Sys Tick”按钮上
            lv_group_focus_obj(btn_tick); 
        } else {
            // 普通页面维持原样
            lv_group_add_obj(g, new_page); 
            lv_group_focus_obj(new_page);
        }
    }
    return true;
}

/**
 * @brief   弹出栈顶页面（即上一个页面），并回切回去
 * @return  返回切回之后的页面指针。如果已经是主菜单(栈空)，返回 NULL
 */
lv_obj_t* pop_page_stack(void)
{
    // 边界检查：如果栈空，说明已经退到最顶级的主菜单了
    if (page_stack_top < 0) {
        LV_LOG_INFO("Page stack is empty, already at home menu.");
        return NULL;
    }

    lv_obj_t* current_scr = lv_scr_act();
    lv_group_t * g = lv_group_get_default();
    
    if (g) {
        // 离开当前子页面时，将其彻底移出按键控制组
        lv_group_remove_obj(current_scr);
    }

    // 从栈顶取出上一个页面的指针
    lv_obj_t* previous_page = page_stack[page_stack_top];
    page_stack[page_stack_top] = NULL; // 清空该位置
    page_stack_top--;

    // 切回上一个页面
    lv_scr_load(previous_page);

    if (g) {
        // 【物理按键优化】如果安全退回到主菜单，重新将主菜单的 4 个基础按钮注入物理控制组
        if (previous_page == page_Menu) {
            lv_group_add_obj(g, btn_start);
            lv_group_add_obj(g, btn_sensor);
            lv_group_add_obj(g, btn_display);
            lv_group_add_obj(g, btn_option);
            lv_group_focus_obj(btn_start); // 默认高亮停留到第一个“START”按钮上
        } else {
            // 如果退回到的是其他层级的子页面，则把那个页面加入
            lv_group_add_obj(g, previous_page);
            lv_group_focus_obj(previous_page);
        }
    }

    LV_LOG_USER("Popped from stack. Current depth: %d", page_stack_top + 1);
    return previous_page;
}

// 4. 物理按键读取回调函数
static void keypad_read(lv_indev_drv_t * drv, lv_indev_data_t * data)
{
    data->state = LV_INDEV_STATE_REL;

    // 读取底层按键状态
    if (key0->read(key0) != KEY_EVENT_NONE) {
        data->key = LV_KEY_PREV;
        data->state = LV_INDEV_STATE_PR;
        key0->private_data.last_even = KEY_EVENT_NONE; 
    }
    else if (key1->read(key1) != KEY_EVENT_NONE) {
        data->key = LV_KEY_NEXT;
        data->state = LV_INDEV_STATE_PR;
        key1->private_data.last_even = KEY_EVENT_NONE;
    }
    else if (key2->read(key2) != KEY_EVENT_NONE) {
        data->key = LV_KEY_ENTER;
        data->state = LV_INDEV_STATE_PR;
        key2->private_data.last_even = KEY_EVENT_NONE;
    }
    else if (key3->read(key3) != KEY_EVENT_NONE) {
        data->key = LV_KEY_ESC;
        data->state = LV_INDEV_STATE_PR;
        key3->private_data.last_even = KEY_EVENT_NONE;
    }
}

// 5. 主菜单按钮点击事件回调
static void menu_btn_event_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t * btn = lv_event_get_target(e);
    
    if(code == LV_EVENT_CLICKED) {
        if(btn == btn_start)
        {
            push_page_stack(page_Start);   // 压栈当前页面，并加载 Start 页面
        }
        else if (btn == btn_sensor)
        {
            push_page_stack(page_Sensor);  // 压栈当前页面，并加载 Sensor 页面
        }
        else if (btn == btn_display)
        {
            push_page_stack(page_Display); // 压栈当前页面，并加载 Display 页面
        }
        else if (btn == btn_option)
        {
            push_page_stack(page_Option);  // 压栈当前页面，并加载 Option 页面
        }
    }
}

// /**
//  * @brief   所有子页面通用的物理按键事件回调（主要用于捕获 ESC 退出）
//  */
// static void global_subpage_key_handler(lv_event_t * e) {
//     lv_event_code_t code = lv_event_get_code(e);
    
//     // 如果触发了按键事件
//     if(code == LV_EVENT_KEY) {
//         lv_key_t key = lv_event_get_key(e);
        
//         // 如果按下的是物理 ESC 键，直接调用 pop 返回上一级
//         if(key == LV_KEY_ESC) {
//             pop_page_stack();
//         }
//     }
// }

/**
 * @brief   所有子页面通用的物理按键事件回调（主要用于捕获 ESC 退出与上下滚动）
 */
static void global_subpage_key_handler(lv_event_t * e) {
    lv_event_code_t code = lv_event_get_code(e);
    
    if(code == LV_EVENT_KEY) {
        lv_key_t key = lv_event_get_key(e);
        
        // 无论停在哪一个数据按钮上，只要按下 ESC，统一弹栈返回主菜单
        if(key == LV_KEY_ESC) {
            pop_page_stack();
        }
    }
}


void GUI_KeyInit(void)
{
    // 初始化物理按键底层驱动
    key0 = Key_New(KEY0_PORT, KEY0_PIN);
    key1 = Key_New(KEY1_PORT, KEY1_PIN);
    key2 = Key_New(KEY2_PORT, KEY2_PIN);
    key3 = Key_New(KEY3_PORT, KEY3_PIN);

    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_KEYPAD;
    indev_drv.read_cb = keypad_read;
    
    keypad_indev = lv_indev_drv_register(&indev_drv); 

    // 创建按键编组 (Group)
    lv_group_t * g = lv_group_create();
    lv_group_set_default(g);
    lv_indev_set_group(keypad_indev, g);
}

void GUI_CreateMenu(void) {
    // 1. 创建菜单页面（全屏容器）
    page_Menu = lv_obj_create(NULL);
    lv_obj_set_size(page_Menu, LV_HOR_RES, LV_VER_RES); 
    lv_obj_set_style_pad_all(page_Menu, 20, 0);         
    lv_obj_set_style_bg_color(page_Menu, lv_color_hex(0x1E1E1E), 0);

    lv_obj_set_flex_flow(page_Menu, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(page_Menu, 15, 0);
    lv_obj_set_style_pad_column(page_Menu, 15, 0);

    // 3. 定义按钮名称数组
    const char * btn_names[] = {"START", "SenSor", "DISPLAY", "OPTION"};

    // 4. 循环创建 4 个按钮
    for(int i = 0; i < 4; i++) {
        lv_obj_t * btn = lv_btn_create(page_Menu);
        int btn_width = 80; 
        lv_obj_set_size(btn, btn_width, 30); 
        
        lv_obj_add_event_cb(btn, menu_btn_event_handler, LV_EVENT_CLICKED, NULL);
        
        lv_obj_t * label = lv_label_create(btn);
        lv_label_set_text(label, btn_names[i]);
        lv_obj_center(label); 

        // 5. 保存指针到全局变量
        if (i == 0) btn_start = btn;
        else if (i == 1) btn_sensor = btn;
        else if (i == 2) btn_display = btn;
        else if (i == 3) btn_option = btn;
    }

    // 6. 获取默认的按键编组，把创建好的按钮加进去
    lv_group_t * g = lv_group_get_default();
    if (g) {
        lv_group_add_obj(g, btn_start);
        lv_group_add_obj(g, btn_sensor);
        lv_group_add_obj(g, btn_display);
        lv_group_add_obj(g, btn_option);
    }

    // 7. 默认加载并显示菜单页
    lv_scr_load(page_Menu);
}

void GUI_CreateStartPage(void) {
    page_Start = lv_obj_create(NULL); 
    lv_obj_set_size(page_Start, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_style_bg_color(page_Start, lv_color_hex(0x222222), 0);

    lv_obj_t * label = lv_label_create(page_Start);
    lv_label_set_text(label, "Welcome to START Page!\nPress ESC to return.");
    lv_obj_center(label);

    lv_obj_add_event_cb(page_Start, global_subpage_key_handler, LV_EVENT_KEY, NULL);
}












/**
 * @brief 传感器页面显示
 */


// 👈 新增：你需要刷新的标签指针（根据需要增删）
// static lv_obj_t* label_tick;
// static lv_obj_t* label_temp;
// static lv_obj_t* label_humi;

/**
 * @brief  传感器数据定周期刷新定时器回调函数
 */
static void sensor_data_update_timer_cb(lv_timer_t * timer) {
    if(lv_scr_act() == page_Sensor) {
        // 1. 刷新系统 Tick
        lv_label_set_text_fmt(label_tick, "Sys Tick: %u", (unsigned int)g_sensor_data.tick);
        
        // 2. 刷新三轴加速度 (Acc) - 拆分为整数和 2 位小数
        float ax = g_sensor_data.accX;
        float ay = g_sensor_data.accY;
        float az = g_sensor_data.accZ;
        // 巧妙运用：(int)(ax) 提取整数，(int)((ax - (int)ax) * 100) 提取2位小数。用 __builtin_abs 防止负数的小数部分变成负的
        lv_label_set_text_fmt(label_accX, "Acc X: %d.%02d g", (int)ax, __builtin_abs((int)((ax - (int)ax) * 100)));
        lv_label_set_text_fmt(label_accY, "Acc Y: %d.%02d g", (int)ay, __builtin_abs((int)((ay - (int)ay) * 100)));
        lv_label_set_text_fmt(label_yaw, "yaw: %d.%02d g", (int)az, __builtin_abs((int)((az - (int)az) * 100)));
        
        // 3. 刷新里程计数据 (Odom) - 拆分为整数和 3 位小数
        float ox = g_sensor_data.odem_X;
        float oy = g_sensor_data.odem_Y;
        float oz = g_sensor_data.odem_Z;
        lv_label_set_text_fmt(label_odomX, "Odom X: %d.%03d m", (int)ox, __builtin_abs((int)((ox - (int)ox) * 1000)));
        lv_label_set_text_fmt(label_odomY, "Odom Y: %d.%03d m", (int)oy, __builtin_abs((int)((oy - (int)oy) * 1000)));
        lv_label_set_text_fmt(label_odomZ, "Odom Z: %d.%03d rad", (int)oz, __builtin_abs((int)((oz - (int)oz) * 1000)));
    }
}
// ⚠️ 记得在 gui.c 顶部静态变量区加上这一行：static lv_obj_t* sensor_scroll_box;

void GUI_CreateSensorPage(void) {
    // 1. 创建子页面基础容器（并开启自带的纵向 Flex 布局）
    page_Sensor = lv_obj_create(NULL); 
    lv_obj_set_size(page_Sensor, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_style_bg_color(page_Sensor, lv_color_hex(0x222222), 0);
    
    lv_obj_set_flex_flow(page_Sensor, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(page_Sensor, 8, 0);     // 边距
    lv_obj_set_style_pad_row(page_Sensor, 6, 0);     // 行间距

    // 2. 批量创建 7 个按钮，宽度撑满屏幕 (100%)，高度固定为 28
    btn_tick  = lv_btn_create(page_Sensor);
    btn_accX  = lv_btn_create(page_Sensor);
    btn_accY  = lv_btn_create(page_Sensor);
    btn_yaw  = lv_btn_create(page_Sensor);
    btn_odomX = lv_btn_create(page_Sensor);
    btn_odomY = lv_btn_create(page_Sensor);
    btn_odomZ = lv_btn_create(page_Sensor);

    lv_obj_t* btns[] = {btn_tick, btn_accX, btn_accY, btn_yaw, btn_odomX, btn_odomY, btn_odomZ};
    
    // 统一配置按钮样式：宽度铺满，去掉默认花哨的圆角和点击手感，当做纯展示格
    for(int i = 0; i < 7; i++) {
        lv_obj_set_size(btns[i], LV_PCT(100), 28);
        lv_obj_set_style_bg_color(btns[i], lv_color_hex(0x333333), 0); // 默认暗灰色
        lv_obj_set_style_bg_color(btns[i], lv_color_hex(0x0055AA), LV_STATE_FOCUSED); // 被选中时变成酷炫蓝色
        lv_obj_set_style_radius(btns[i], 4, 0); // 微圆角
        
        // 关键：把物理按键监听绑定到每一个按钮上，用来捕获统一的 ESC 退出键
        lv_obj_add_event_cb(btns[i], global_subpage_key_handler, LV_EVENT_KEY, NULL);
    }

    // 3. 在每个按钮肚子内部创建对应的文字 Label
    label_tick  = lv_label_create(btn_tick);
    label_accX  = lv_label_create(btn_accX);
    label_accY  = lv_label_create(btn_accY);
    label_yaw  = lv_label_create(btn_yaw);
    label_odomX = lv_label_create(btn_odomX);
    label_odomY = lv_label_create(btn_odomY);
    label_odomZ = lv_label_create(btn_odomZ);

    lv_obj_t* labels[] = {label_tick, label_accX, label_accY, label_yaw, label_odomX, label_odomY, label_odomZ};
    const char* init_texts[] = {"Sys Tick: --", "Acc X: --", "Acc Y: --", "Acc Z: --", "odomX: --", "odomY: --", "odomZ: --"};
    
    // 统一居中并设置文字初始值
    for(int i = 0; i < 7; i++) {
        lv_label_set_text(labels[i], init_texts[i]);
        lv_obj_align(labels[i], LV_ALIGN_BOTTOM_LEFT, -10, 0); // 文字靠左居中对齐，留 5px 边距
        lv_obj_set_style_text_color(labels[i], lv_color_hex(0xFFFFFF), 0); // 白色文字
    }

    // 4. 定时器雷打不动，每 100ms 刷新文字内容
    lv_timer_create(sensor_data_update_timer_cb, 100, NULL);
}




/**
 * 
 * 
 */
void GUI_CreateDisplayPage(void) {
    page_Display = lv_obj_create(NULL); 
    lv_obj_set_size(page_Display, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_style_bg_color(page_Display, lv_color_hex(0x222222), 0);

    lv_obj_t * label = lv_label_create(page_Display);
    lv_label_set_text(label, "Welcome to Display Page!\nPress ESC to return.");
    lv_obj_center(label);

    lv_obj_add_event_cb(page_Display, global_subpage_key_handler, LV_EVENT_KEY, NULL);
}

void GUI_CreateOptionPage(void) {
    page_Option = lv_obj_create(NULL); 
    lv_obj_set_size(page_Option, LV_HOR_RES, LV_VER_RES);
    lv_obj_set_style_bg_color(page_Option, lv_color_hex(0x222222), 0);

    lv_obj_t * label = lv_label_create(page_Option);
    lv_label_set_text(label, "Welcome to Option Page!\nPress ESC to return.");
    lv_obj_center(label);

    lv_obj_add_event_cb(page_Option, global_subpage_key_handler, LV_EVENT_KEY, NULL);
}

void GUI_Create(void)
{
    GUI_CreateMenu();
    GUI_CreateDisplayPage();
    GUI_CreateOptionPage();
    GUI_CreateSensorPage();
    GUI_CreateStartPage();
}
