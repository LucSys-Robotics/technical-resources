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

void TIM2_PWM_Init(u16 arr, u16 psc)
{
	GPIO_InitTypeDef GPIO_InitStructure; // Declare GPIO initialization structure
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStrue; // Declare timer interrupt initialization structure
	TIM_OCInitTypeDef TIM_OCInitTypeStrue; 
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); 
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE); 
	
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_0;
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_AF_PP; // Alternate-function push-pull output
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz; // 50 MHz GPIO output speed
  GPIO_Init(GPIOA, &GPIO_InitStructure); 
	 
	TIM_TimeBaseInitStrue.TIM_Period=arr; // Up-counting mode starts at zero; an update event occurs on overflow past ARR
	TIM_TimeBaseInitStrue.TIM_Prescaler=psc; // Prescaler determines counter tick duration
	TIM_TimeBaseInitStrue.TIM_CounterMode=TIM_CounterMode_Up; // Up-counting mode
	TIM_TimeBaseInitStrue.TIM_ClockDivision=TIM_CKD_DIV1; // Default clock division TIM_CKD_DIV1
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStrue); // Initialize TIM2 from the time-base structure
	
	TIM_OCInitTypeStrue.TIM_OCMode=TIM_OCMode_PWM2; 
	TIM_OCInitTypeStrue.TIM_OCPolarity=TIM_OCNPolarity_High; 
	TIM_OCInitTypeStrue.TIM_OutputState=TIM_OutputState_Enable; 
	TIM_OCInitTypeStrue.TIM_Pulse = 0; 
	TIM_OC1Init(TIM2, &TIM_OCInitTypeStrue); 

	TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Disable); // Enable CH1 preload
	
	TIM_ARRPreloadConfig(TIM2, ENABLE); // Enable CH1 preload
	
	TIM_Cmd(TIM2, ENABLE); // Enable timer
}
