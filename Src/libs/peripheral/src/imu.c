#include "imu.h"
#include "usart.h"

#define ACC_IMU_HUART huart2
#define HEAD1 0x7E
#define HEAD2 0x23
#define ACC_SCALE 0.0004882961516159551f

static uint8_t rx_buff = 0;


/**
 * @brief 计算数据帧的校验位（Sum Check）
 * @param frame_buf 指向整个数据帧缓冲区的指针（此时帧内的“长度”字段必须已正确填充）
 * @ * @note 核心逻辑：从包头1(下标0)累加到校验位前一位(下标 len-2)。利用 uint8_t 自动截断高位，天然保留最低一个字节。
 * @return uint8_t 计算得到的 1 字节校验值
 */
uint8_t Calculate_Checksum(const uint8_t *frame_buf) {
    // 1. 获取当前帧的总长度（根据原则4，长度字段存储在下标2的位置）
    uint8_t total_len = frame_buf[2]; 
    
    uint8_t checksum = 0;

    // 2. 从包头1（下标0）累加到校验位的前一位（下标 total_len - 2）
    for (uint8_t i = 0; i < (total_len - 1); i++) {
        checksum += frame_buf[i];
    }

    return checksum;
}


void IMU_Call(void)
{
    uint8_t buff[7] = {0};
    buff[0] = HEAD1;
    buff[1] = HEAD2;
    buff[2] = 0x07;
    buff[3] = 0x70;
    buff[4] = 0x01;
    buff[5] = 0x5F;
    buff[6] = Calculate_Checksum(buff);

    HAL_UART_Transmit(&ACC_IMU_HUART,buff,7,HAL_MAX_DELAY);
}

void IMU_SetFrequence(uint8_t frequence)
{
    uint8_t buff[7] = {0};
    buff[0] = HEAD1;
    buff[1] = HEAD2;
    buff[2] = 0x07;
    buff[3] = 0x60;
    buff[4] = frequence;
    buff[5] = 0x5F;
    buff[6] = Calculate_Checksum(buff);

    HAL_UART_Transmit(&ACC_IMU_HUART,buff,7,HAL_MAX_DELAY);

}

int16_t accX = 0;
int16_t accY = 0;
int16_t accZ = 0;

void IMU_Receive_CB(void)
{
    static uint8_t imu_state = 1;
    static uint8_t date_len = 0;
    static uint8_t cmd_word = 0;
    static uint8_t data_cnt = 0;
    static uint8_t data_payload[64]; // 缓冲区，大小需大于最大可能的数据长度

    switch (imu_state)
    {
    case 1: // 检测帧头1
        if(rx_buff == HEAD1)
        {
            imu_state = 2;
        }
        else
        {
            imu_state = 1;
        }
        break;

    case 2: // 检测帧头2
        if(rx_buff == HEAD2)
        {
            imu_state = 3;
        }
        else
        {
            imu_state = 1;
        }
        break;

    case 3: // 解析数据长度
        date_len = rx_buff;
        imu_state = 4;
        break;

    case 4: // 解析功能字
        cmd_word = rx_buff;
        if (cmd_word == 0x04)
        {
            data_cnt = 0; // 清空计数器，准备接收后续数据
            imu_state = 5;
        }
        else
        {
            // 如果不是0x04，可以选择丢弃，回到状态1重新寻找帧头
            imu_state = 1; 
        }
        break;

    case 5: // 循环接收数据载荷 (Payload)
        if (data_cnt < date_len)
        {
            data_payload[data_cnt] = rx_buff;
            data_cnt++;
        }

        // 当接收到指定长度的数据后，进入解析
        if (data_cnt >= date_len)
        {
            // 确保是 0x04 且长度符合预期 (23字节)
            if (cmd_word == 0x04 && date_len >= 23)
            {
                /* * 核心解析逻辑：低位在前 (Little-Endian)
                 * data_payload[0]: accX 低字节, data_payload[1]: accX 高字节
                 * data_payload[2]: accY 低字节, data_payload[3]: accY 高字节
                 * data_payload[4]: accZ 低字节, data_payload[5]: accZ 高字节
                 */
                accX = (int16_t)((data_payload[1] << 8) | data_payload[0]);
                accY = (int16_t)((data_payload[3] << 8) | data_payload[2]);
                accZ = (int16_t)((data_payload[5] << 8) | data_payload[4]);

                // TODO: 在这里可以添加数据校验（如和校验/CRC），或者触发数据更新标志
            }

            // 接收并解析完毕，重置状态机
            imu_state = 1;
        }
        break;

    default:
        imu_state = 1;
        break;
    }
    HAL_UART_Receive_IT(&ACC_IMU_HUART, &rx_buff, 1);
}

void IMU_GetAccValue(float* Accx,float* Accy,float*Accz)
{
    *Accx = (float)accX*ACC_SCALE;
    *Accy = (float)accY*ACC_SCALE;
    *Accz = (float)accZ*ACC_SCALE;
}
void IMU_Init(void)
{
    IMU_Call();
    IMU_SetFrequence(100);

}

void IMU_Recev_Start(void)
{
    USART_EnableUARTx_RXIT_CB(&ACC_IMU_HUART,IMU_Receive_CB);
    HAL_UART_Receive_IT(&ACC_IMU_HUART, &rx_buff, 1);

}