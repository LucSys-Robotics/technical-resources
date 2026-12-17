#ifndef __TIMER_H
#define __TIMER_H
#include <sys.h>	 
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
void Timer1_Init(u16 arr,u16 psc);  
void TIM2_Cap_Init(u16 arr,u16 psc);
extern u32 val,val2;//
float Get_Position(u16 times);
#endif
