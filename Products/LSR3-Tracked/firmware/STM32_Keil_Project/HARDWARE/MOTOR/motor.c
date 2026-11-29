#include "motor.h"
  /* Documentation maintained by LucSys Robotics. */
void Motor_PWM_Init(u16 arr,u16 psc)
{		 
	RCC->APB1ENR|=1<<2;       // Enable TIM4 clock
	RCC->APB2ENR|=1<<3;       // Enable PORTB clock
	GPIOB->CRL&=0X00FFFFFF;   // PORTB6 7  8 9 push-pull output 
	GPIOB->CRL|=0XBB000000;   // PORTB6 7  8 9 push-pull output 
	GPIOB->CRH&=0XFFFFFF00;   // PORTB6 7  8 9 push-pull output 
	GPIOB->CRH|=0X000000BB;   // PORTB6 7  8 9 push-pull output 
	TIM4->ARR=arr;// Set timer auto-reload value
	TIM4->PSC=psc;// No timer prescaling when PSC is zero
	TIM4->CCMR1|=6<<4;// CH1 PWM mode 1
	TIM4->CCMR1|=6<<12; // CH2 PWM mode 1
	TIM4->CCMR2|=6<<4;// CH3 PWM mode 1
	TIM4->CCMR2|=6<<12; // CH4 PWM mode 1
	
	TIM4->CCMR1|=1<<3; // Enable CH1 preload
	TIM4->CCMR1|=1<<11;// Enable CH2 preload
	TIM4->CCMR2|=1<<3; // Enable CH3 preload
	TIM4->CCMR2|=1<<11;// Enable CH4 preload
	TIM4->CCER|=1<<0;  // Enable CH1 output
	TIM4->CCER|=1<<4;  // Enable CH2 output
	TIM4->CCER|=1<<8;  // Enable CH3 output
	TIM4->CCER|=1<<12; // Enable CH4 output
	TIM4->CR1=0x80;  // Enable ARPE
	TIM4->CR1|=0x01;   // Enable timer
} 

/* Configure servo PWM output (not enabled by main). */
void Servo_PWM_Init(u16 arr,u16 psc)	
{	 
	RCC->APB2ENR|=1<<11;       // Enable TIM1 clock
	RCC->APB2ENR|=1<<2;        // Enable PORTA clock
	GPIOA->CRH&=0XFFFF0FFF;    // PORTA11 alternate-function output 
	GPIOA->CRH|=0X0000B000;    // PORTA11 alternate-function output 
	TIM1->ARR=arr;             // Set timer auto-reload value
	TIM1->PSC=psc;             // No timer prescaling when PSC is zero
	TIM1->CCMR2|=6<<12;        // CH4 PWM mode 1
	TIM1->CCMR2|=1<<11;        // Enable CH4 preload
	TIM1->CCER|=1<<12;         // Enable CH4 output
  TIM1->BDTR |= 1<<15;       
	TIM1->CR1 = 0x80;           // Enable ARPE
	TIM1->CR1|=0x01;          // Enable timer
  TIM1->CCR4=750;	
}
