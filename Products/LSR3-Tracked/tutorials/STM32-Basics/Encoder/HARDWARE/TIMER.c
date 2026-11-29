#include "TIMER.h"
#include "usart.h"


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

//void TIM2_IRQHandler()
//{

//	{


//	}
//}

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
TIM_ICInitTypeDef  TIM3_ICInitStructure; 
// Initialize TIM3 channel 3 input capture
void TIM3_Cap_Init(u16 arr,u16 psc)
{	 
	
	GPIO_InitTypeDef GPIO_InitStructure; 
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure; 
	TIM_ICInitTypeDef  TIM3_ICInitStructure; 
 	NVIC_InitTypeDef NVIC_InitStructure; // Declare interrupt priority initialization structure

	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);	// Enable TIM3 clock
 	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);  // Enable GPIOB clock
	
	
	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0;  //PB0 
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; 
	GPIO_Init(GPIOB, &GPIO_InitStructure); 
	GPIO_ResetBits(GPIOB,GPIO_Pin_0); 
	
	
	TIM_TimeBaseStructure.TIM_Period = arr; // Set timer auto-reload value
	TIM_TimeBaseStructure.TIM_Prescaler =psc; // Prescaler
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; 
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure); 
  
	
	TIM3_ICInitStructure.TIM_Channel = TIM_Channel_3; // Input capture channel 3
  TIM3_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;	// Rising edge capture
	TIM3_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI; 
	TIM3_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;	 
	TIM3_ICInitStructure.TIM_ICFilter = 0x00;
	TIM_ICInit(TIM3, &TIM3_ICInitStructure); 
	
	
	NVIC_InitStructure.NVIC_IRQChannel = TIM3_IRQn;  
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;  
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;  
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; // Enable interrupt
	NVIC_Init(&NVIC_InitStructure);  
	
	TIM_ITConfig(TIM3,TIM_IT_Update|TIM_IT_CC3,ENABLE);
  TIM_Cmd(TIM3, ENABLE ); 	// Enable timer
}

u8 falling_flag=0; // Falling edge capture
u16	TIM3CH3_CAPTURE_VAL; 


//void TIM3_IRQHandler(void)
//{ 

//		{			
// Falling edge capture


// Clear interrupt flag
//		}	

//  	{		


// Rising edge capture


// Clear interrupt flag
//	  }
//}
