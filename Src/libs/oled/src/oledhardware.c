/**
 * @file   oledhardware.c
 * @brief  SSD1309 OLED 硬件平台层 —— 对接 LibDriver driver_ssd1309
 *
 * 本文件只负责把 SPI1 + 引脚(CS/DC/RST) 提供给 driver_ssd1309 使用，
 * 寄存器操作与绘图逻辑都在 driver_ssd1309.c 里。
 */

#include "oledhardware.h"
#include "stm32f4xx_hal.h"

/* ============ 引脚定义（SPI1） ============ */
#define OLED_SPI_SCK_PIN   GPIO_PIN_5   /* PA5  - SPI1_SCK */
#define OLED_SPI_MOSI_PIN  GPIO_PIN_7   /* PA7  - SPI1_MOSI(SDIN) */
#define OLED_CS_PORT       GPIOA
#define OLED_CS_PIN        GPIO_PIN_4   /* PA4  - 片选 */
#define OLED_DC_PORT       GPIOD
#define OLED_DC_PIN        GPIO_PIN_3   /* PD3  - 数据/命令 */
#define OLED_RST_PORT      GPIOD
#define OLED_RST_PIN       GPIO_PIN_4   /* PD4  - 复位 */

static SPI_HandleTypeDef hspi1;
static ssd1309_handle_t g_ssd1309;

/* ============ 底层平台函数（供 driver_ssd1309 回调） ============ */

static uint8_t platform_spi_init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};

    /* SCK + MOSI：复用推挽，AF5 */
    gpio.Pin       = OLED_SPI_SCK_PIN | OLED_SPI_MOSI_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* CS：普通推挽输出，初始高（不选中） */
    gpio.Pin       = OLED_CS_PIN;
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0;
    HAL_GPIO_Init(OLED_CS_PORT, &gpio);
    HAL_GPIO_WritePin(OLED_CS_PORT, OLED_CS_PIN, GPIO_PIN_SET);

    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;   /* SPI mode 0 */
    hspi1.Init.NSS               = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; /* 84M/16 = 5.25M */
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial     = 10;

    return (HAL_SPI_Init(&hspi1) == HAL_OK) ? 0 : 1;
}

static uint8_t platform_spi_deinit(void)
{
    HAL_SPI_DeInit(&hspi1);
    return 0;
}

/* DC 需在 CS 拉低前就绪，SSD1309 在每第 8 个时钟采样 D/C# */
static uint8_t platform_dc_gpio_init(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin       = OLED_DC_PIN;
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0;
    HAL_GPIO_Init(OLED_DC_PORT, &gpio);
    HAL_GPIO_WritePin(OLED_DC_PORT, OLED_DC_PIN, GPIO_PIN_RESET);

    return 0;
}

static uint8_t platform_dc_gpio_deinit(void)
{
    return 0;
}

static uint8_t platform_dc_gpio_write(uint8_t value)
{
    HAL_GPIO_WritePin(OLED_DC_PORT, OLED_DC_PIN, value ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return 0;
}

static uint8_t platform_reset_gpio_init(void)
{
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin       = OLED_RST_PIN;
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0;
    HAL_GPIO_Init(OLED_RST_PORT, &gpio);
    HAL_GPIO_WritePin(OLED_RST_PORT, OLED_RST_PIN, GPIO_PIN_SET);

    return 0;
}

static uint8_t platform_reset_gpio_deinit(void)
{
    return 0;
}

static uint8_t platform_reset_gpio_write(uint8_t value)
{
    HAL_GPIO_WritePin(OLED_RST_PORT, OLED_RST_PIN, value ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return 0;
}

/* 写字节：CS 拉低 -> 发送 -> CS 拉高。每字节拉高 CS 保证字节边界被正确锁存。 */
static uint8_t platform_spi_write_cmd(uint8_t *buf, uint16_t len)
{
    HAL_GPIO_WritePin(OLED_CS_PORT, OLED_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef st = HAL_SPI_Transmit(&hspi1, buf, len, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(OLED_CS_PORT, OLED_CS_PIN, GPIO_PIN_SET);
    return (st == HAL_OK) ? 0 : 1;
}

static void platform_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

static void platform_debug_print(const char *const fmt, ...)
{
    (void)fmt; /* 错误信息暂不输出 */
}

/* IIC 接口未使用，但 ssd1309_init 要求所有 link 函数非空，给空实现 */
static uint8_t platform_iic_init(void)
{
    return 0;
}

static uint8_t platform_iic_deinit(void)
{
    return 0;
}

static uint8_t platform_iic_write(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    (void)addr;
    (void)reg;
    (void)buf;
    (void)len;
    return 0;
}

/* ============ 对外接口 ============ */

void OledHW_Init(void)
{
    DRIVER_SSD1309_LINK_INIT(&g_ssd1309, ssd1309_handle_t);

    DRIVER_SSD1309_LINK_SPI_INIT(&g_ssd1309, platform_spi_init);
    DRIVER_SSD1309_LINK_SPI_DEINIT(&g_ssd1309, platform_spi_deinit);
    DRIVER_SSD1309_LINK_SPI_WRITE_COMMAND(&g_ssd1309, platform_spi_write_cmd);
    DRIVER_SSD1309_LINK_SPI_COMMAND_DATA_GPIO_INIT(&g_ssd1309, platform_dc_gpio_init);
    DRIVER_SSD1309_LINK_SPI_COMMAND_DATA_GPIO_DEINIT(&g_ssd1309, platform_dc_gpio_deinit);
    DRIVER_SSD1309_LINK_SPI_COMMAND_DATA_GPIO_WRITE(&g_ssd1309, platform_dc_gpio_write);
    DRIVER_SSD1309_LINK_RESET_GPIO_INIT(&g_ssd1309, platform_reset_gpio_init);
    DRIVER_SSD1309_LINK_RESET_GPIO_DEINIT(&g_ssd1309, platform_reset_gpio_deinit);
    DRIVER_SSD1309_LINK_RESET_GPIO_WRITE(&g_ssd1309, platform_reset_gpio_write);
    DRIVER_SSD1309_LINK_DELAY_MS(&g_ssd1309, platform_delay_ms);
    DRIVER_SSD1309_LINK_DEBUG_PRINT(&g_ssd1309, platform_debug_print);
    DRIVER_SSD1309_LINK_IIC_INIT(&g_ssd1309, platform_iic_init);
    DRIVER_SSD1309_LINK_IIC_DEINIT(&g_ssd1309, platform_iic_deinit);
    DRIVER_SSD1309_LINK_IIC_WRITE(&g_ssd1309, platform_iic_write);

    ssd1309_set_interface(&g_ssd1309, SSD1309_INTERFACE_SPI);
    ssd1309_init(&g_ssd1309);   /* 复位 + SPI 初始化 */
    platform_delay_ms(100);     /* 复位后留足稳定时间，再发命令 */

    /* 初始化命令序列（与 datasheet / 商家驱动一致，0xFD 0x12 解锁为关键） */
    ssd1309_set_mcu_interface_lock(&g_ssd1309, SSD1309_BOOL_FALSE);      /* 0xFD 0x12 解锁命令锁 */
    ssd1309_set_memory_addressing_mode(&g_ssd1309, SSD1309_MEMORY_ADDRESSING_MODE_PAGE);
    ssd1309_set_display_clock(&g_ssd1309, 0x0A, 0x00);                   /* 0xD5 0xA0 */
    ssd1309_set_multiplex_ratio(&g_ssd1309, 0x3F);                       /* 0xA8 0x3F */
    ssd1309_set_display_offset(&g_ssd1309, 0x00);                        /* 0xD3 0x00 */
    ssd1309_set_display_start_line(&g_ssd1309, 0x00);                    /* 0x40 */
    ssd1309_set_segment_remap(&g_ssd1309, SSD1309_SEGMENT_COLUMN_ADDRESS_127); /* 0xA1 */
    ssd1309_set_scan_direction(&g_ssd1309, SSD1309_SCAN_DIRECTION_COMN_1_START); /* 0xC8 */
    ssd1309_set_com_pins_hardware_conf(&g_ssd1309, SSD1309_PIN_CONF_ALTERNATIVE,
                                       SSD1309_LEFT_RIGHT_REMAP_DISABLE);       /* 0xDA 0x12 */
    ssd1309_set_contrast(&g_ssd1309, 0xBF);                              /* 0x81 0xBF */
    ssd1309_set_precharge_period(&g_ssd1309, 0x05, 0x02);                /* 0xD9 0x25 */
    ssd1309_set_deselect_level(&g_ssd1309, SSD1309_DESELECT_LEVEL_0P78); /* 0xDB 0x34 */
    ssd1309_set_entire_display(&g_ssd1309, SSD1309_ENTIRE_DISPLAY_OFF);  /* 0xA4 */
    ssd1309_set_display_mode(&g_ssd1309, SSD1309_DISPLAY_MODE_NORMAL);   /* 0xA6 */
    ssd1309_clear(&g_ssd1309);                                          /* 先清屏 */
    ssd1309_set_display(&g_ssd1309, SSD1309_DISPLAY_ON);                /* 0xAF 最后点亮 */
}

void OledHW_Refresh(void)
{
    ssd1309_gram_update(&g_ssd1309);
}

void OledHW_Clear(void)
{
    ssd1309_clear(&g_ssd1309);
}

ssd1309_handle_t *OledHW_GetHandle(void)
{
    return &g_ssd1309;
}
