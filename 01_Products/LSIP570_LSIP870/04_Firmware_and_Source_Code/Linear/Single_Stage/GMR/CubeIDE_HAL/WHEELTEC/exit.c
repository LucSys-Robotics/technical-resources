/*
 * exit.c
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */
#include "exti.h"

u8 KeyDelay = 0;
u8 KeyDelayTIme = 0;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{

	//Debounce function
	if(KeyDelay)
	{
		if(GPIO_Pin==User_key_Pin) 		__HAL_GPIO_EXTI_CLEAR_IT(User_key_Pin);
		else if(GPIO_Pin==Menu_key_Pin) __HAL_GPIO_EXTI_CLEAR_IT(Menu_key_Pin);
		else if(GPIO_Pin==PID_A12_Pin)  __HAL_GPIO_EXTI_CLEAR_IT(PID_A12_Pin);
		else if(GPIO_Pin==PID__Pin)		__HAL_GPIO_EXTI_CLEAR_IT(PID__Pin);
		return;
	}

	KeyDelay = 1; //Start debounce

	//User key
	if(GPIO_Pin==User_key_Pin)
	{
	  Flag_Stop=!Flag_Stop;
	  __HAL_GPIO_EXTI_CLEAR_IT(User_key_Pin);
	}

    //Menu key
	else if(GPIO_Pin==Menu_key_Pin)
	{
		if(Menu++==4) Menu=1;
		 __HAL_GPIO_EXTI_CLEAR_IT(Menu_key_Pin);
	}

	//PID- key
    else if(GPIO_Pin==PID_A12_Pin)
	{
		if(Menu==1)        Balance_KP-=Amplitude1;
	    else	if(Menu==2)  Balance_KD-=Amplitude2;
		else  if(Menu==3)  Position_KP-=Amplitude3;
		else  if(Menu==4)  Position_KD-=Amplitude4;
		 __HAL_GPIO_EXTI_CLEAR_IT(PID_A12_Pin);
	 }

    //PID+ key
	else if(GPIO_Pin==PID__Pin)
	{
	  if(Menu==1)  Balance_KP+=Amplitude1;
	  else	if(Menu==2)  Balance_KD+=Amplitude2;
	  else  if(Menu==3)  Position_KP+=Amplitude3;
	  else  if(Menu==4)  Position_KD+=Amplitude4;
	  __HAL_GPIO_EXTI_CLEAR_IT(PID__Pin);
	}

	if(Balance_KP<=0) Balance_KP=0;
	if(Balance_KD<=0) Balance_KD=0;
	if(Position_KP<=0) Position_KP=0;
	if(Position_KD<=0) Position_KD=0;
}
