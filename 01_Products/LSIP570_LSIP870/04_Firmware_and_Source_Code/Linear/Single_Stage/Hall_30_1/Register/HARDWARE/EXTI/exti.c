#include "exti.h"
#include "key.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
/**************************************************************************
Function: initialize external interrupts
Parameters: none
Returns: none 
**************************************************************************/
void EXTI_Init(void)
{
	KEY_Init();	
	Ex_NVIC_Config(GPIO_A,7,FTIR);		//Trigger on the falling edge
	Ex_NVIC_Config(GPIO_A,5,FTIR);		//Trigger on the falling edge
	Ex_NVIC_Config(GPIO_A,11,FTIR);		//Trigger on the falling edge
	Ex_NVIC_Config(GPIO_A,12,FTIR);		//Trigger on the falling edge

	MY_NVIC_Init(2,2,EXTI9_5_IRQn,2);  	//Preemption priority 2, subpriority 2, group 2
	MY_NVIC_Init(2,2,EXTI15_10_IRQn,2);	//Preemption priority 2, subpriority 2, group 2	  
}


//External interrupt service routine for lines 9-5
void EXTI9_5_IRQHandler(void)
{
   if((EXTI->PR & (1U << 5)) && KEY5==0)	// 
	{
		Start_Stop_Request=1;
	}		
	if((EXTI->PR & (1U << 7)) && KEY7==0)	///Menu 
	{
		if(Menu++==4) Menu=1;
	}		
 		EXTI->PR=1<<5;     //Clear the LINE5 interrupt flag  
		EXTI->PR=1<<7;     //Clear the LINE7 interrupt flag
}
//External interrupt service routine for lines 15-10
void EXTI15_10_IRQHandler(void)
{

  if((EXTI->PR & (1U << 12)) && KEY12==0)	//PID-
	{
		if(Menu==1)        Balance_KP-=Amplitude1;
	  else	if(Menu==2)  Balance_KD-=Amplitude2;
		else  if(Menu==3)  Position_KP-=Amplitude3;
		else  if(Menu==4)  Position_KD-=Amplitude4;
	}		
	 if((EXTI->PR & (1U << 11)) && KEY11==0)	//PID+ 
	{
			    if(Menu==1)  Balance_KP+=Amplitude1;
	  else	if(Menu==2)  Balance_KD+=Amplitude2;
		else  if(Menu==3)  Position_KP+=Amplitude3;
		else  if(Menu==4)  Position_KD+=Amplitude4;
	}		
	if(Balance_KP<=0) Balance_KP=0;
	if(Balance_KD<=0) Balance_KD=0;
	if(Position_KP<=0) Position_KP=0;
	if(Position_KD<=0) Position_KD=0;
  EXTI->PR=1<<11; //Clear the LINE11 interrupt flag  
	EXTI->PR=1<<12; //Clear the LINE12 interrupt flag 
}





