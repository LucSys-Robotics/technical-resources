#include "motor.h"

/**************************************************************************
Function: Initialize Motor Interface
Input   : none
Output  : none
Function: initialize the motor interface
Parameters: none
Returns: none
**************************************************************************/
void MiniBalance_Motor_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
	
	//Enable the port clock
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	
	//Configure the port
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12|GPIO_Pin_13;
	//Push-pull output	
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz; //50M
	//Initialize GPIO using the specified parameters
  GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	//Drive the I/O low to prevent unintended motor motion
  GPIO_ResetBits(GPIOB,GPIO_Pin_12|GPIO_Pin_13);
}

/**************************************************************************
Function: Initialize PWM to drive motor
Input   : arr£ºAuto reload value£»psc£ºPrescaler coefficient
Output  : none
Function: initialize motor PWM 
Parameters: arr = auto-reload value; psc = prescaler
Returns: none
**************************************************************************/
void MiniBalance_PWM_Init(u16 arr,u16 psc)
{		 					 
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef  TIM_TimeBaseStructure;
	TIM_OCInitTypeDef  TIM_OCInitStructure;
	
	//Initialize the motor interface
	MiniBalance_Motor_Init();
	//Enable TIM3 
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
  //Enable the GPIO peripheral clock
 	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	//Configure the port
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; 
	//Alternate-function push-pull output 
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP; 
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz; //50M
	//Initialize GPIO using the specified parameters
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	//Sets the value of the auto-reload register cycle for the next update event load activity
	//Set the auto-reload period loaded at the next update event	 
	TIM_TimeBaseStructure.TIM_Period = arr; 
	//Sets the pre-divider value used as the TIMX clock frequency divisor
	//Set the TIMx clock prescaler
	TIM_TimeBaseStructure.TIM_Prescaler =psc; 
	//Set the clock split :TDTS = Tck_tim
	//Set clock division: TDTS = Tck_tim
	TIM_TimeBaseStructure.TIM_ClockDivision = 1; 
	//Up counting mode 
	//Up-counting mode  
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;  
	//Initializes the timebase unit for TIMX based on the parameter specified in TIM_TIMEBASEINITSTRUCT
	//Initialize the TIMx time base using TIM_TimeBaseInitStruct
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure); 

  //Select Timer mode :TIM Pulse Width Modulation mode 1
  //Select timer PWM mode 1
 	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1; 
	//Compare output enablement
	//Enable compare output
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable; 
	//Set the pulse value of the capture comparison register to be loaded
	//Set the pulse value for the capture/compare register
	TIM_OCInitStructure.TIM_Pulse = 0; 
  //Output polarity :TIM output polarity is higher	
  //Output compare polarity: high	
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;     
	TIM_OCInitStructure.TIM_OCNIdleState = TIM_OCNIdleState_Set;
	//Initialize the peripheral TIMX based on the parameter specified in TIM_OCINITSTRUCT
  //Initialize TIMx using TIM_OCInitStruct
	TIM_OC4Init(TIM3, &TIM_OCInitStructure);  
	//Channel preload enable
	//Enable channel preload
	TIM_OC4PreloadConfig(TIM3, TIM_OCPreload_Enable);  

  // Enable the TIMX preloaded register on the ARR
  //Enable TIMx ARR preload	
	TIM_ARRPreloadConfig(TIM3, ENABLE); 
	
	//Enable TIM3
	//Enable TIM3
	TIM_Cmd(TIM3, ENABLE);  
} 

