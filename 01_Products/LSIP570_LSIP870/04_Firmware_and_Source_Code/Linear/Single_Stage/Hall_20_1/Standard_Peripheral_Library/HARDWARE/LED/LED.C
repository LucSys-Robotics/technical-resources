/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update£º2021-12-09

All rights reserved
***********************************************/
#include "led.h"
/**************************************************************************
Function: Led initialization
Input   : none
Output  : none
Function: initialize the LED interface
Parameters: none 
Returns: none
**************************************************************************/
void LED_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStructure;
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); //Enable the port clock
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4;	            //Configure the port
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;      //Push-pull output
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;     //50M
  GPIO_Init(GPIOA, &GPIO_InitStructure);					      //Initialize GPIOA using the specified parameters 
	
	GPIO_SetBits(GPIOA,GPIO_Pin_4);                       //Drive low to turn off the LED
}

/**************************************************************************
Function: Led flashing
Input   : time£ºFlicker frequency
Output  : none
Function: blink the LED
Parameter: blink frequency 
Returns: none
**************************************************************************/
void Led_Flash(u16 time)
{
	 static int temp;
	 if(0==time) LED=0;
	 else 	if(++temp==time)	LED=~LED,temp=0;
}
