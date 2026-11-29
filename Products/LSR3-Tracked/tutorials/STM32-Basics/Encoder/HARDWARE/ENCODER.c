#include "ENCODER.h"

/* Initialize encoder interface */
void Encoder_Init_TIM4(u16 arr,u16 psc)
{
	GPIO_InitTypeDef GPIO_InitStructure; // Declare GPIO initialization structure
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
  TIM_ICInitTypeDef TIM_ICInitStructure; 
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE); // Enable TIM4 clock
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE); 
 
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;	//PB6、PB7
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING; // Floating input
	GPIO_Init(GPIOB, &GPIO_InitStructure);	

	TIM_TimeBaseStructure.TIM_Period = arr; // Set timer auto-reload value
	TIM_TimeBaseStructure.TIM_Prescaler = psc; // Prescaler
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1; // Clock division: none
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up; 
	TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure); 
	
	TIM_EncoderInterfaceConfig(TIM4, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
	TIM_ICStructInit(&TIM_ICInitStructure); 
	TIM_ICInitStructure.TIM_ICFilter = 10;  
	TIM_ICInit(TIM4, &TIM_ICInitStructure); 

	TIM_Cmd(TIM4, ENABLE); // Enable timer
}

// Read encoder count
int Read_Encoder_TIM4(void)
{
	int Encoder_TIM;
	Encoder_TIM=TIM4->CNT; // Read count
	if(Encoder_TIM>0xefff)Encoder_TIM=Encoder_TIM-0xffff; // Convert count to signed direction: positive forward, negative reverse
	                                                      
	TIM4->CNT=0; // Reset count after reading
	return Encoder_TIM; 
}







