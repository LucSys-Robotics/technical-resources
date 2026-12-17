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
u32 val,val2;//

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
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 3; //Preemption priority 1
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 3;        //Subpriority 3
	NVIC_Init(&NVIC_InitStruct);
	
	TIM_Cmd(TIM1,ENABLE);
}  


void Timer3_Init(u16 arr,u16 psc)  
{  
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;
	NVIC_InitTypeDef NVIC_InitStruct;
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);
	
	TIM_TimeBaseInitStruct.TIM_Period = arr;               //Reload value
	TIM_TimeBaseInitStruct.TIM_Prescaler = psc;            //Prescaler
	TIM_TimeBaseInitStruct.TIM_ClockDivision =0;           //Clock division
	TIM_TimeBaseInitStruct.TIM_CounterMode = TIM_CounterMode_Up;//TIM up-counting mode
	TIM_TimeBaseInit(TIM3,&TIM_TimeBaseInitStruct);
	
	TIM_ITConfig(TIM3,TIM_IT_Update,ENABLE);               //Enable the timer interrupt
	
	NVIC_InitStruct.NVIC_IRQChannel = TIM3_IRQn;        //Enable the external interrupt channel for the key
	NVIC_InitStruct.NVIC_IRQChannelCmd = ENABLE;           //Enable the external interrupt channel
	NVIC_InitStruct.NVIC_IRQChannelPreemptionPriority = 3; //Preemption priority 1
	NVIC_InitStruct.NVIC_IRQChannelSubPriority = 3;        //Subpriority 3
	NVIC_Init(&NVIC_InitStruct);
	
	TIM_Cmd(TIM3,ENABLE);
}  


//PWM capture and angle-sensor alignment
void TIM2_Cap_Init(u16 arr,u16 psc)//PA3
{	 
	//Define the required structures
	GPIO_InitTypeDef GPIO_InitStructure; //GPIO initialization structure
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure; //Timer initialization structure
	TIM_ICInitTypeDef  TIM2_ICInitStructure; //Timer input-capture initialization structure
 	NVIC_InitTypeDef NVIC_InitStructure; //Interrupt-priority initialization structure

	//Enable the required clocks
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);	//Enable the TIM3 clock
 	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);  //Enable the GPIOB clock
	
	//Initialize GPIOB0
	GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_3;  //PB0
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD; //Pull-down input
	GPIO_Init(GPIOA, &GPIO_InitStructure); //Initialize GPIOB0 using GPIO_InitStructure
	
	//Initialize TIM3
	TIM_TimeBaseStructure.TIM_Period = arr; //Set the counter auto-reload value 
	TIM_TimeBaseStructure.TIM_Prescaler =psc; //Prescaler   
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; //Set clock division: TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  //TIM up-counting mode
	TIM_TimeBaseStructure.TIM_RepetitionCounter=0;	
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure); //Initialize TIM3 using TIM_TimeBaseInitStruct
  
	//Initialize TIM3 input-capture parameters
	TIM2_ICInitStructure.TIM_Channel = TIM_Channel_4; //Input-capture channel 4
	TIM2_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;	//Capture rising edges
	TIM2_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI; //
	TIM2_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;	 //No input prescaling; the prescaler controls how many capture events trigger an interrupt
	TIM2_ICInitStructure.TIM_ICFilter = 0x00;//IC1F=0000: disable the input filter
	TIM_ICInit(TIM2, &TIM2_ICInitStructure);
	
	TIM_ITConfig(TIM2, TIM_IT_CC4|TIM_IT_Update, ENABLE);	
	
	//Initialize interrupt grouping
	NVIC_InitStructure.NVIC_IRQChannel = TIM2_IRQn;  //TIM3 interrupt
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;  //Preemption priority 3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;  //Subpriority 3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE; //Enable interrupts
	NVIC_Init(&NVIC_InitStructure);  //Initialize NVIC registers using NVIC_InitStruct
	
	TIM_Cmd(TIM2, ENABLE ); 	//Enable TIM2
}

//TIM2 interrupt handler	 
void TIM2_IRQHandler(void)
{ 
	static u8 state = 0;
	static u8 cnt = 0;
	static u16 cnt_period = 0;
	
//	u32 temp = 0;
	if(cnt_period < 300 )///For the first 600 cycles, average the counts per period; this takes approximately 0.72 s
	{
		if(TIM_GetITStatus(TIM2, TIM_IT_CC4) != RESET)//Enter the capture interrupt
		{
			switch(state)
			{
				case 0://Start counting
					state++;
					TIM2->CNT = 0;
					//temp = TIM3->CCR3;
					break;
				case 1:
					//val += ((int)(TIM3->CCR3 - temp) + cnt*65536); // Read the count
					val += (TIM2->CCR4 + cnt*65536);//Read the counter
					if(++cnt_period == 300)
						val = val/300;
					cnt = 0;
					state = 0;
					break;
				default:break;
			}
		}
		if((TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)&& state == 1)//Count overflow interrupts after capturing the first rising edge
			cnt++;
	}
	
	else//Start measuring the high-level duration
	{
		if(TIM_GetITStatus(TIM2, TIM_IT_CC4) != RESET)//Enter the capture interrupt
		{
			switch(state)
			{
				case 0://Rising edge captured
					state++;
					TIM2->CNT = 0;
					TIM_OC4PolarityConfig(TIM2,TIM_ICPolarity_Falling); //CC4P=1: capture falling edges
					break;
				case 1:
					//state++;//
					val2 = TIM2->CCR4 + cnt*65536;//Read the high-level duration count
					cnt = 0;
					state = 0;
					TIM_OC4PolarityConfig(TIM2,TIM_ICPolarity_Rising);///Select rising edges
					break;
				default:break;
			}
		}
		if((TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)&& state == 1)//Count overflow interrupts after capturing the first rising edge
			cnt++;
	}
	TIM_ClearITPendingBit(TIM2, TIM_IT_CC4|TIM_IT_Update); //Clear the interrupt flag
	
}
