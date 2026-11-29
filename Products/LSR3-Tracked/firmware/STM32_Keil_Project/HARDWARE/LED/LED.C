#include "led.h"
/* Routine: LED Init. */
void LED_Init(void)
{
RCC->APB2ENR|=1<<2; // Enable PORTA clock
GPIOA->CRL&=0XFFF00FFF;
GPIOA->CRL|=0X00033000;// PA4  push-pull output 
GPIOA->ODR|=1<<4; 
}

/* Routine: Led Flash. */
void Led_Flash(u16 time)
{
	  static int temp;
	  if(0==time) LED=0;
	  else		if(++temp==time)	LED=~LED,temp=0;
}
