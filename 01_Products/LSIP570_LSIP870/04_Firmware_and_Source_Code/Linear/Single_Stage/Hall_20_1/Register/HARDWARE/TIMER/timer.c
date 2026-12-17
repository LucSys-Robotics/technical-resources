#include "timer.h"
#include "led.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
/**************************************************************************
Function: initialize the timer interrupt
Parameters: arr = auto-reload value; psc = clock prescaler 
Returns: none
**************************************************************************/
void Timer1_Init(u16 arr,u16 psc)  
{  
	RCC->APB2ENR|=1<<11;//Enable the TIM1 clock    
 	TIM1->ARR=arr;      //Set the counter auto-reload value   
	TIM1->PSC=psc;      //Prescaler 7200 gives a 10 kHz counter clock
	TIM1->DIER|=1<<0;   //Enable update interrupts				
	TIM1->DIER|=1<<6;   //Enable trigger interrupts	   
	TIM1->CR1|=0x01;    //Enable the timer
	MY_NVIC_Init(1,3,TIM1_UP_IRQn,2);
}  
