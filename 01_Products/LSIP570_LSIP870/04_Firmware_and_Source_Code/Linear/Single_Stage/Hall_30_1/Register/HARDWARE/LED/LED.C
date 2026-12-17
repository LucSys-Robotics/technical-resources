#include "led.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
/**************************************************************************
Function: initialize the LED interface
Parameters: none 
Returns: none
**************************************************************************/
void LED_Init(void)
{
RCC->APB2ENR|=1<<2;      //Enable the PORTA clock  
GPIOA->CRL&=0XFFF0FFFF;
GPIOA->CRL|=0X00030000;  //PA4 push-pull output
GPIOA->ODR|=1<<4;        //Drive PA4 high
}

/**************************************************************************
Function: blink the LED
Parameter: blink frequency 
Returns: none
**************************************************************************/
void Led_Flash(u16 time)
{
	  static int temp;
	  if(0==time) LED=0;
	  else		if(++temp==time)	LED=~LED,temp=0;
}
