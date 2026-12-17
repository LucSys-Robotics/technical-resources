#include "motor.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
void MiniBalance_Motor_Init(void)
{
	RCC->APB2ENR|=1<<3;       //Enable the PORTB clock   
	GPIOB->CRH&=0X0000FFFF;   //PORTB12/13/14/15: push-pull outputs
	GPIOB->CRH|=0X22220000;   //PORTB12/13/14/15: push-pull outputs
}
void MiniBalance_PWM_Init(u16 arr,u16 psc)
{		 					 
  MiniBalance_Motor_Init(); //Initialize the motor-control I/O
	RCC->APB1ENR|=1<<1;       //Enable the TIM3 clock    
	RCC->APB2ENR|=1<<3;       //Enable the PORTB clock     
	GPIOB->CRL&=0XFFFFFF00;   //PORTB0/1: alternate-function outputs
	GPIOB->CRL|=0X000000BB;   //PORTB0/1: alternate-function outputs
	TIM3->ARR=arr;//Set the counter auto-reload value 
	TIM3->PSC=psc;//No prescaling
	TIM3->CCMR2|=6<<12;//CH4 PWM mode 1	
	TIM3->CCMR2|=6<<4; //CH3 PWM mode 1	
	TIM3->CCMR2|=1<<11;//Enable CH4 preload	 
	TIM3->CCMR2|=1<<3; //Enable CH3 preload	  
	TIM3->CCER|=1<<12; //Enable CH4 output	   
	TIM3->CCER|=1<<8;  //Enable CH3 output	
	TIM3->CR1=0x80;  //Enable ARPE 
	TIM3->CR1|=0x01;   //Enable TIM3 	
} 

