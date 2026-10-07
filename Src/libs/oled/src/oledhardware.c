#include "oledhardware.h"
#include "stm32f4xx_hal.h"

/* ============ 引脚定义（沿用 ST7735S 留下的 SPI1 外设） ============ */
#define OLED_SPI_SCK_PIN   GPIO_PIN_5   /* PA5  - SPI1_SCK */
#define OLED_SPI_MOSI_PIN  GPIO_PIN_7   /* PA7  - SPI1_MOSI(SDIN) */
#define OLED_CS_PORT       GPIOA
#define OLED_CS_PIN        GPIO_PIN_4   /* PA4  - 片选 */
#define OLED_DC_PORT       GPIOD
#define OLED_DC_PIN        GPIO_PIN_3   /* PD3  - 数据/命令 */
#define OLED_RST_PORT      GPIOD
#define OLED_RST_PIN       GPIO_PIN_4   /* PD4  - 复位 */

static SPI_HandleTypeDef hspi1;

/* ============ 底层传输 ============ */

static void OledHW_CS(uint8_t level)
{
    HAL_GPIO_WritePin(OLED_CS_PORT, OLED_CS_PIN, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void OledHW_WriteCommand(uint8_t cmd)
{
    OledHW_CS(0);
    HAL_GPIO_WritePin(OLED_DC_PORT, OLED_DC_PIN, GPIO_PIN_RESET); /* DC=0 命令 */
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    OledHW_CS(1);
}

static void OledHW_WriteDataBuf(const uint8_t* buff, uint16_t len)
{
    OledHW_CS(0);
    HAL_GPIO_WritePin(OLED_DC_PORT, OLED_DC_PIN, GPIO_PIN_SET);   /* DC=1 数据 */
    HAL_SPI_Transmit(&hspi1, (uint8_t*)buff, len, HAL_MAX_DELAY);
    OledHW_CS(1);
}

static void OledHW_Reset(void)
{
    HAL_GPIO_WritePin(OLED_RST_PORT, OLED_RST_PIN, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(OLED_RST_PORT, OLED_RST_PIN, GPIO_PIN_SET);
    HAL_Delay(10);
}

/* ============ SPI1 + GPIO 初始化 ============ */

static void OledHW_SPI_Init(void)
{
    __HAL_RCC_SPI1_CLK_ENABLE();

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
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        while (1) { }
    }
}

static void OledHW_GPIO_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /* SCK + MOSI：复用推挽，AF5 */
    gpio.Pin       = OLED_SPI_SCK_PIN | OLED_SPI_MOSI_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF5_SPI1;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* CS / DC / RST：普通推挽输出 */
    gpio.Pin       = OLED_CS_PIN;
    gpio.Mode      = GPIO_MODE_OUTPUT_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = 0;
    HAL_GPIO_Init(OLED_CS_PORT, &gpio);

    gpio.Pin = OLED_DC_PIN;
    HAL_GPIO_Init(OLED_DC_PORT, &gpio);

    gpio.Pin = OLED_RST_PIN;
    HAL_GPIO_Init(OLED_RST_PORT, &gpio);

    OledHW_CS(1); /* 初始不选中 */
}

/* ============ SSD1309 初始化序列 ============ */

static void OledHW_Config(void)
{
    static const uint8_t init_cmds[] = {
        0xAE,        /* 关闭显示 */
        0x20, 0x02,  /* 内存寻址模式：页寻址 */
        0xD5, 0x80,  /* 时钟分频比 + 振荡频率 */
        0xA8, 0x3F,  /* 复用比 1/64 */
        0xD3, 0x00,  /* 显示偏移 */
        0x40,        /* 显示起始行 0 */
        0xAD, 0x8B,  /* SSD1309 专用：内部 DC-DC 使能（替代 SSD1306 的 0x8D 电荷泵） */
        0xA1,        /* 段重映射 */
        0xC8,        /* COM 扫描方向 */
        0xDA, 0x12,  /* COM 引脚配置 */
        0x81, 0x7F,  /* 对比度 */
        0xD9, 0x22,  /* 预充电周期 */
        0xDB, 0x40,  /* VCOMH 去选电平 */
        0xA4,        /* 输出 RAM 内容 */
        0xA6,        /* 正常显示（不反色） */
        0xAF,        /* 打开显示 */
    };

    for (size_t i = 0; i < sizeof(init_cmds); i++) {
        OledHW_WriteCommand(init_cmds[i]);
    }
}

/* ============ 对外接口 ============ */

void OledHW_Init(void)
{
    OledHW_SPI_Init();
    OledHW_GPIO_Init();
    OledHW_Reset();
    OledHW_Config();
    HAL_Delay(100); /* 上电稳定 */
    OledHW_Clear();
}

void OledHW_Refresh(const PIXEL_TYPE* buffer)
{
    if (buffer == NULL) {
        return;
    }

    for (uint8_t page = 0; page < OLED_SCREEN_HEIGHT / 8; page++) {
        OledHW_WriteCommand(0xB0 + page);                         /* 页地址 */
        OledHW_WriteCommand(0x00);                               /* 列地址低 4 位 */
        OledHW_WriteCommand(0x10);                               /* 列地址高 4 位 */
        OledHW_WriteDataBuf(&buffer[page * OLED_SCREEN_WIDTH], OLED_SCREEN_WIDTH);
    }
}

void OledHW_Clear(void)
{
    static uint8_t zero[OLED_SCREEN_WIDTH] = {0};

    for (uint8_t page = 0; page < OLED_SCREEN_HEIGHT / 8; page++) {
        OledHW_WriteCommand(0xB0 + page);
        OledHW_WriteCommand(0x00);
        OledHW_WriteCommand(0x10);
        OledHW_WriteDataBuf(zero, OLED_SCREEN_WIDTH);
    }
}
