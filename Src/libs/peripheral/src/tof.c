// #include "tof.h"

// #define MAX_TOF_POOL 4
// QueueHandle_t tof_cmd_queue;
// QueueHandle_t tof_rx_queue;

// /**
//  * @brief CRC校验规则为CRC-16/MODBUS X16+X15+X2+1
//  * 
//  * @param uint8_t* date
//  * @param uint8_t len 
//  * @return uint16_t 
//  */
// uint16_t TOF_CRC(uint8_t* date, uint8_t len)
// {
//     uint16_t crc = 0xFFFF;
//     for (uint8_t i = 0; i < len; i++)
//     {
//         crc ^= date[i];
//         for (uint8_t j = 0; j < 8; j++)
//         {
//             if (crc & 0x0001)
//             {
//                 crc >>= 1;
//                 crc ^= 0xA001;
//             }
//             else
//             {
//                 crc >>= 1;
//             }
//         }
//     }
//     return crc;
// }




// void TofTask(void* parm)
// {
//     tof_cmd_queue = xQueueCreate(4,sizeof(uint8_t id));
//     tof_rx_queue = xQueueCreate(4,sizeof (struct TofMessage_t)));
//     static uint8_t tof_state = 0;
//     for(;;)
//     {
//         if(xQueueReceive(tof_cmd_queue,&tof_state,portMAX_DELAY)==pdTRUE)
//         {
            
//         }
//     }
// }

