#ifndef _CHASS_H_
#define _CHASS_H_

#define PI 3.14159265f
#define EMM42_PULSE_PER_ROUND 65536.0f
#define Wheel_R 0.039125f

void Chass_BaseInit(void);
void Chass_SensorQuery(void);
void Chass_Clear(void);
void Chass_NavigationControl(void);
#endif
