#include "timer.h"

/* Configure periodic timer interrupt. */
void Timer_Init(u16 arr,u16 psc)  
{  
	RCC->APB2ENR|=1<<11;// Enable TIM1 clock
 	TIM1->ARR=arr;      // Set timer auto-reload value
	TIM1->PSC=psc;      // Prescaler 7200 gives 10 kHz counter clock
	TIM1->DIER|=1<<0;   // Enable update interrupt
	TIM1->DIER|=1<<6;   // Enable trigger interrupt
	TIM1->CR1|=0x01;    // Enable timer
	MY_NVIC_Init(1,3,TIM1_UP_IRQn,2);
}  
