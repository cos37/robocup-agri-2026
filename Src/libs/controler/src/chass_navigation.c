#include "chass.h"
#include "chass_private.h"

typedef enum
{
    NAVIGATION_STATE_IDLE = 0; //未接收到导航任务
    NAVIGATION_STATE_TARGET_ALIGN = 1; //车头对准
    NAVIGATION_STATE_MOVING = 2; //导航巡航，直线行走
    NAVIGATION_STATE_ARRIVED = 3;//到达目的地，这时后会进行微调，调整车头
}Navigation_State_t;

Navigation_State_t navigation_state = NAVIGATION_STATE_IDLE;

void Navigation_IDLE_Func(void);
void Navigation_TALIGN_Func(void);
void Navigation_MOVING_Func(void);
void Navigation_ARRIVED_Func(void);

void Chass_NavigationControl(void)
{
    switch (navigation_state)
    {
    case NAVIGATION_STATE_IDLE:
        Navigation_IDLE_Func();
        break;
    case NAVIGATION_STATE_TARGET_ALIGN:
        Navigation_TALIGN_Func();
        break;
    case NAVIGATION_STATE_MOVING:
        Navigation_MOVING_Func();
        break;
    case NAVIGATION_STATE_ARRIVED:
        Navigation_ARRIVED_Func();
        break;
    default:
        break;
    }
}

void Navigation_IDLE_Func(void)
{
    return;
}

void Navigation_TALIGN_Func(void)
{

}

void Navigation_MOVING_Func(void)
{

}

void Navigation_ARRIVED_Func(void)
{
    
}