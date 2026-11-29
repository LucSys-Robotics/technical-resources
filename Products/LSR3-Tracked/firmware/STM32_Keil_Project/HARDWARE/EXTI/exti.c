#include "exti.h"
  /* Documentation maintained by LucSys Robotics. */
/* Routine: EXTI Init. */
void EXTI_Init(void)
{
	RCC->APB2ENR|=1<<2;    // Enable PORTA clock
	GPIOA->CRH&=0XFFF0FFFF; 
	GPIOA->CRH|=0X00080000;
  GPIOA->ODR|=1<<12;     
	Ex_NVIC_Config(GPIO_A,5,FTIR);		
	MY_NVIC_Init(2,1,EXTI9_5_IRQn,2);  	
}



int EXTI9_5_IRQHandler(void) 
{    
	 if(KEY==0)		
	{   
		  EXTI->PR=1<<5;   
		  Flag_Next=1;
	}
}






