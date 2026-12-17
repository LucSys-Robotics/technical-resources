#ifndef __EXTI_H
#define __EXIT_H	 
#include "sys.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/

void EXTI_Init(void);	//Initialize external interrupts		 					    
#endif
void EXTI9_5_IRQHandler(void);
void EXTI15_10_IRQHandler(void);
extern u8 Swing_up;
































