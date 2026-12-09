#include "led.h" 
#include "TIMER.h"
#include "delay.h"

int main(void)
{
	delay_init();
	LED_Init(); 
  TIM2_PWM_Init(999, 71); 
	                        
	u16 PWM;
	u8  Direction;
  while(1)
	{
		delay_ms(1);
		if(Direction)PWM++;
		else PWM--;
		if (PWM>1000) Direction=0;
		if (PWM<1)    Direction=1;
		TIM_SetCompare1(TIM2, PWM); 
		                            
		                            
	}
}
