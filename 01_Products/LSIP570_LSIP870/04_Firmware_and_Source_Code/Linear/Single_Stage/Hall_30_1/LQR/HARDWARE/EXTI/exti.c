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
	delay_ms(5);   //Debounce			 
   if(KEY5==0)	// 
	{
		Flag_Stop=!Flag_Stop;
	}		
	if(KEY7==0)	///Menu 
	{
		
	}		
 		EXTI->PR=1<<5;     //Clear the LINE5 interrupt flag  
		EXTI->PR=1<<7;     //Clear the LINE7 interrupt flag
}
//External interrupt service routine for lines 15-10
void EXTI15_10_IRQHandler(void)
{			
	delay_ms(5);   //Debounce

  if(KEY12==0)	//PID-
	{

	}		
	 if(KEY11==0)	//PID+ 
	{

	}		

  EXTI->PR=1<<11; //Clear the LINE11 interrupt flag  
	EXTI->PR=1<<12; //Clear the LINE12 interrupt flag 
}





