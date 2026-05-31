#ifndef _IMU_USART_H_
#define _IMU_USART_H_

void IMU_Init(void);
void IMU_Recev_Start(void);
void IMU_GetAccValue(float* Accx,float* Accy,float* Accz);
#endif
