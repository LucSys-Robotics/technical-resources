/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update：2021-12-09

All rights reserved
***********************************************/
#include "encoder.h"
/**************************************************************************
Function: initialize TIM4 in encoder interface mode
Parameters: none
Returns: none
**************************************************************************/
void Encoder_Init_TIM4(void)
{
  TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;  
	TIM_ICInitTypeDef TIM_ICInitStructure;  
	GPIO_InitTypeDef GPIO_InitStructure;
	
	//Enable the TIM4 clock 
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
	//Enable the PORTB clock
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	//Configure PB6 and PB7
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;
  //Floating input	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; 
	//Initialize GPIOB using the specified parameters
	GPIO_Init(GPIOB, &GPIO_InitStructure);					      
  
	TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
	//Set the prescaler 
	TIM_TimeBaseStructure.TIM_Prescaler = 0x0; 
	//Set the counter auto-reload value
	TIM_TimeBaseStructure.TIM_Period = ENCODER_TIM_PERIOD; 
	//Clock division: no division	
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	//Up-counting mode 
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
	//Initialize TIM4
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
	
	//Use encoder mode 3
	TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
	
	//Fill in each parameter in the TIM_ICInitStruct with the default value
	//Initialize all TIM_ICInitStruct fields to their defaults
	TIM_ICStructInit(&TIM_ICInitStructure);
	//Set the filter length
	TIM_ICInitStructure.TIM_ICFilter = 10;
	//Initialize TIMx using TIM_ICInitStruct	
	TIM_ICInit(TIM4, &TIM_ICInitStructure);
	
	//Clear the timer update flag
	TIM_ClearFlag(TIM4, TIM_FLAG_Update);
	//Enable timer interrupts
	TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
	//Initialize the encoder counter using the shared macro
	TIM_SetCounter(TIM4,(u16)ENCODER_START_COUNT);
	//Enable TIM4
	TIM_Cmd(TIM4, ENABLE); 
}
/**************************************************************************
Function: read encoder counts per interval
Parameter: timer
Returns: speed
**************************************************************************/
int Read_Encoder(u8 TIMX)
{
    int Encoder_TIM;    
   switch(TIMX)
	 {
	   case 2:  Encoder_TIM= (short)TIM2 -> CNT; break;
		 case 3:  Encoder_TIM= (short)TIM3 -> CNT; break;	
		 case 4:  Encoder_TIM= (short)TIM4 -> CNT; break;	
		 default:  Encoder_TIM=0;
	 }
		return Encoder_TIM;
}

void TIM4_IRQHandler(void)
{ 		    		  			    
	if(TIM4->SR&0X0001)//Overflow interrupt
	{
			    				   				     	    	
	}				   
	TIM4->SR&=~(1<<0);//Clear the interrupt flag 	    
}
