/*
 * led.c
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */
#include "led.h"

void Led_Flash(u16 time)
{
	 static int temp;
	 if(0==time) LED_ON;
	 else 	if(++temp==time)	{ToggleLED;temp=0;}

}
