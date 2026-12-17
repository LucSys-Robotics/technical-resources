#ifndef __TIMER_H
#define __TIMER_H
#include <sys.h>	 
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
void Timer1_Init(u16 arr,u16 psc);  
void Timer3_Init(u16 arr,u16 psc);
void TIM2_Cap_Init(u16 arr,u16 psc);
extern u32 val,val2;//
#endif
