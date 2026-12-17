/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update£º2021-12-09

All rights reserved
***********************************************/
#include "timer.h"
#include "led.h"
/**************************************************************************
Function: initialize the timer interrupt
Parameters: arr = auto-reload value; psc = clock prescaler 
Returns: none
**************************************************************************/
void Timer1_Init(u16 arr,u16 psc)  
{  
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;
	NVIC_InitTypeDef NVIC_InitStruct;
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1,ENABLE);
	
	TIM_TimeBaseInitStruct.TIM_Period = arr;               //Reload value
	TIM_TimeBaseInitStruct.TIM_Prescaler = psc;            //Prescaler
	TIM_TimeBaseInitStruct.TIM_ClockDivision =0;           //Clock division
	TIM_TimeBaseInitStruct.TIM_CounterMode = TIM_CounterMode_Up;//TIM up-counting mode
	TIM_TimeBaseInit(TIM1,&TIM_TimeBaseInitStruct);
	
	TIM_ITConfig(TIM1,TIM_IT_Update,ENABLE);               //Enable the timer interrupt
	
	NVIC_InitStruct.NVIC_IRQChannel = TIM1_UP_IRQn;        //Enable the external interrupt channel for the key
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;           //Enable the external interrupt channel
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 1; //Preemption priority 1
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 3;        //Subpriority 3
	NVIC_Init(&NVIC_InitStruct);
	
	TIM_Cmd(TIM1,ENABLE);
}  
