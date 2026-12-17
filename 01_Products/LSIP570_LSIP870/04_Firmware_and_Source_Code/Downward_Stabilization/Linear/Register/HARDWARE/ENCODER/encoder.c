#include "encoder.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
/**************************************************************************
Function: initialize TIM2 in encoder interface mode
Parameters: none
Returns: none
**************************************************************************/
void Encoder_Init_TIM2(void)
{
	RCC->APB1ENR|=1<<0;     //Enable the TIM2 clock
	RCC->APB2ENR|=1<<2;    //Enable the PORTA clock
	GPIOA->CRL&=0XFFFFFF00;//PA0 PA1
	GPIOA->CRL|=0X00000044;//Floating input
	/* Initialize the timer in encoder mode */ 
	TIM2->DIER|=1<<0;   //Enable update interrupts				
	TIM2->DIER|=1<<6;   //Enable trigger interrupts
	MY_NVIC_Init(1,3,TIM2_IRQn,1);

	/* Timer configuration in Encoder mode */ 
	TIM2->PSC = 0x0;//Prescaler
	TIM2->ARR = ENCODER_TIM_PERIOD;//Set the counter auto-reload value 
	TIM2->CR1 &=~(3<<8);// Clock division: no division
	TIM2->CR1 &=~(3<<5);// Counting mode: edge aligned
		
	TIM2->CCMR1 |= 1<<0; //CC1S='01': map IC1FP1 to TI1
	TIM2->CCMR1 |= 1<<8; //CC2S='01': map IC2FP2 to TI2
	TIM2->CCER &= ~(1<<1);	 //CC1P='0': IC1FP1 is not inverted; IC1FP1=TI1
	TIM2->CCER &= ~(1<<5);	 //CC2P='0': IC2FP2 is not inverted; IC2FP2=TI2
	TIM2->CCMR1 |= 3<<4; //	IC1F='1000': input capture 1 filter
	TIM2->SMCR |= 3<<0;	 //SMS='011': count rising and falling edges on both inputs
	TIM2->CNT = 10000;
	TIM2->CR1 |= 0x01;    //CEN=1: enable the timer
}
/**************************************************************************
Function: initialize TIM4 in encoder interface mode
Parameters: none
Returns: none
**************************************************************************/
void Encoder_Init_TIM4(void)
{
	RCC->APB1ENR|=1<<2;     //Enable the TIM4 clock
	RCC->APB2ENR|=1<<3;     //Enable the PORTB clock
	GPIOB->CRL&=0X00FFFFFF; //PB6 PB7
	GPIOB->CRL|=0X44000000; //Floating input
	
		/* Enable the TIM3 Update Interrupt */
	//Both settings are required to enable interrupts
	TIM4->DIER|=1<<0;   //Enable update interrupts				
	TIM4->DIER|=1<<6;   //Enable trigger interrupts
	MY_NVIC_Init(1,3,TIM4_IRQn,1);

	/* Timer configuration in Encoder mode */ 
	/* Initialize the timer in encoder mode */ 
	TIM4->PSC = 0x0;//Prescaler
	TIM4->ARR = ENCODER_TIM_PERIOD;//Set the counter auto-reload value 
	TIM4->CR1 &=~(3<<8);// Clock division: no division
	TIM4->CR1 &=~(3<<5);// Counting mode: edge aligned
		
	TIM4->CCMR1 |= 1<<0; //CC1S='01': map IC1FP1 to TI1
	TIM4->CCMR1 |= 1<<8; //CC2S='01': map IC2FP2 to TI2
	TIM4->CCER &= ~(1<<1);	 //CC1P='0': IC1FP1 is not inverted; IC1FP1=TI1
	TIM4->CCER &= ~(1<<5);	 //CC2P='0': IC2FP2 is not inverted; IC2FP2=TI2
	TIM4->CCMR1 |= 3<<4; //	IC1F='1000': input capture 1 filter
	TIM4->SMCR |= 3<<0;	 //SMS='011': count rising and falling edges on both inputs
	TIM4->CNT = 10000;
	TIM4->CR1 |= 0x01;    //CEN=1: enable the timer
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
		 case 3:  Encoder_TIM= (short)TIM3 -> CNT;  TIM3 -> CNT=0;break;	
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
void TIM2_IRQHandler(void)
{ 		    		  			    
	if(TIM2->SR&0X0001)//Overflow interrupt
	{
			    				   				     	    	
	}				   
	TIM2->SR&=~(1<<0);//Clear the interrupt flag 	    
}
