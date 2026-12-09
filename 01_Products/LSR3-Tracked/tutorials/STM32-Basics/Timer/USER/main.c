#include "led.h" 
#include "TIMER.h"

int main(void)
{
	
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); 
	                                                
	                                                
	LED_Init(); 
  TIM2_Int_Init(9999, 7199); 
	                           
	
  while(1)
	{
		
	}
}
