#include "encoder.h"
  /* Documentation maintained by LucSys Robotics. */
/* Configure TIM2 as a quadrature encoder interface. */
void Encoder_Init_TIM2(void)
{
	RCC->APB1ENR|=1<<0;     // Enable TIM2 clock
	RCC->APB2ENR|=1<<2;     // Enable PORTA clock
	GPIOA->CRL&=0XFFFFFF00; //PA0 PA1
	GPIOA->CRL|=0X00000044; // Floating input
	TIM2->DIER|=1<<0;   // Enable update interrupt
	TIM2->DIER|=1<<6;   // Enable trigger interrupt
	MY_NVIC_Init(1,3,TIM2_IRQn,1);
	TIM2->PSC = 0x0;// Prescaler
	TIM2->ARR = ENCODER_TIM_PERIOD;// Set timer auto-reload value
	TIM2->CR1 &=~(3<<8);// Clock division: none
	TIM2->CR1 &=~(3<<5);// Edge-aligned counting mode
		
	TIM2->CCMR1 |= 1<<0; // CC1S='01' IC1FP1 mapped to TI1
	TIM2->CCMR1 |= 1<<8; // CC2S='01' IC2FP2 mapped to TI2
	TIM2->CCER &= ~(1<<1);	 // CC1P='0'	 IC1FP1 non-inverted ，IC1FP1=TI1
	TIM2->CCER &= ~(1<<5);	 // CC2P='0'	 IC2FP2 non-inverted ，IC2FP2=TI2
	TIM2->CCMR1 |= 3<<4; // IC1F='1000'  input capture 1 filter
	TIM2->SMCR |= 3<<0;	 // SMS=011: encoder mode counts both inputs on transitions
	TIM2->CR1 |= 0x01;    // Enable timer
}
/* Configure TIM3 as a quadrature encoder interface. */
void Encoder_Init_TIM3(void)
{
	RCC->APB1ENR|=1<<1;     // Enable TIM3 clock
	RCC->APB2ENR|=1<<2;     // Enable PORTA clock
	GPIOA->CRL&=0X00FFFFFF; //PA6 PA7
	GPIOA->CRL|=0X44000000; // Floating input
	TIM3->DIER|=1<<0;   // Enable update interrupt
	TIM3->DIER|=1<<6;   // Enable trigger interrupt
	MY_NVIC_Init(1,3,TIM3_IRQn,1);
	TIM3->PSC = 0x0;// Prescaler
	TIM3->ARR = ENCODER_TIM_PERIOD;// Set timer auto-reload value
	TIM3->CR1 &=~(3<<8);// Clock division: none
	TIM3->CR1 &=~(3<<5);// Edge-aligned counting mode
		
	TIM3->CCMR1 |= 1<<0; // CC1S='01' IC1FP1 mapped to TI1
	TIM3->CCMR1 |= 1<<8; // CC2S='01' IC2FP2 mapped to TI2
	TIM3->CCER &= ~(1<<1);	 // CC1P='0'	 IC1FP1 non-inverted ，IC1FP1=TI1
	TIM3->CCER &= ~(1<<5);	 // CC2P='0'	 IC2FP2 non-inverted ，IC2FP2=TI2
	TIM3->CCMR1 |= 3<<4; // IC1F='1000'  input capture 1 filter
	TIM3->SMCR |= 3<<0;	 // SMS=011: encoder mode counts both inputs on transitions
	TIM3->CR1 |= 0x01;    // Enable timer
}
/* Read and reset the selected timer encoder count. */
int Read_Encoder(u8 TIMX)
{
    int Encoder_TIM;    
   switch(TIMX)
	 {
	   case 2:  Encoder_TIM= (short)TIM2 -> CNT;  TIM2 -> CNT=0;break;	
		 case 3:  Encoder_TIM= (short)TIM3 -> CNT;  TIM3 -> CNT=0;break;	
		 case 4:  Encoder_TIM= (short)TIM4 -> CNT;  TIM4 -> CNT=0;break;	
		 default:  Encoder_TIM=0;
	 }
		return Encoder_TIM;
}
/* Routine: TIM3 IRQHandler. */
void TIM3_IRQHandler(void)
{ 		    		  			    
	if(TIM3->SR&0X0001)// Overflow interrupt
	{    				   				     	    	
	}				   
	TIM3->SR&=~(1<<0);// Clear interrupt flag
}
/* Routine: TIM2 IRQHandler. */
void TIM2_IRQHandler(void)
{ 		    		  			    
	if(TIM2->SR&0X0001)// Overflow interrupt
	{    				   				     	    	
	}				   
	TIM2->SR&=~(1<<0);// Clear interrupt flag
}
