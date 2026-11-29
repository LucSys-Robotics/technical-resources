#include "TIMER.h"


void TIM2_Int_Init(u16 arr, u16 psc)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStrue; // Declare timer interrupt initialization structure
	NVIC_InitTypeDef NVIC_InitStrue; // Declare interrupt priority initialization structure
	
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE); 
	
	TIM_TimeBaseInitStrue.TIM_Period=arr; // Up-counting mode starts at zero; an update event occurs on overflow past ARR
	TIM_TimeBaseInitStrue.TIM_Prescaler=psc; // Prescaler determines counter tick duration
	TIM_TimeBaseInitStrue.TIM_CounterMode=TIM_CounterMode_Up; // Up-counting mode
	TIM_TimeBaseInitStrue.TIM_ClockDivision=TIM_CKD_DIV1; // Default clock division TIM_CKD_DIV1
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStrue); // Initialize TIM2 from the time-base structure
	
	TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE); 
	
	NVIC_InitStrue.NVIC_IRQChannel=TIM2_IRQn; 
	NVIC_InitStrue.NVIC_IRQChannelCmd=ENABLE; // Enable interrupt
	NVIC_InitStrue.NVIC_IRQChannelPreemptionPriority=1; // Preemption priority 1; lower value means higher priority
	NVIC_InitStrue.NVIC_IRQChannelSubPriority=1; // Subpriority 1; lower value means higher priority
	NVIC_Init(&NVIC_InitStrue); 
	
	TIM_Cmd(TIM2, ENABLE); // Enable timer
}

void TIM2_IRQHandler()
{
  if(TIM_GetITStatus(TIM2, TIM_IT_Update)==1) 
	{
	  PAout(4)=!PAout(4); 
		TIM_ClearITPendingBit(TIM2, TIM_IT_Update); 
	}
}
