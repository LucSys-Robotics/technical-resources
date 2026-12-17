#ifndef __ENCODER_H
#define __ENCODER_H
#include <sys.h>	 
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
#define ENCODER_TIM_PERIOD (u16)(65535)   //Must not exceed 65535; F103 timers are 16-bit
void Encoder_Init_TIM2(void);
void Encoder_Init_TIM4(void);
int Read_Encoder(u8 TIMX);
void TIM4_IRQHandler(void);
void TIM2_IRQHandler(void);
#endif
