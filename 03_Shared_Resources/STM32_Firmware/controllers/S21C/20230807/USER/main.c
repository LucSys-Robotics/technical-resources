/***********************************************
Company attribution: WHEELTEC Technology (Dongguan) Co., Ltd.



Version V1.0.
Modification date: 2020-06-30.
Allrightsreserved
***********************************************/
#include "sys.h" 

/**************************************************************************
Function: main entry point.
Inputs: none.
Returns: none.
**************************************************************************/
int main(void)
{
	//Configure interrupt priority grouping.
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); 
	//Initialize delay timing.
	delay_init();       
	//Disable JTAG to release the OLED pins. 	
	JTAG_Set(JTAG_SWD_DISABLE);
	//Enable SWD debugging through the controller header.
	JTAG_Set(SWD_ENABLE);           
	//Initialize the infrared output pins.
	RedMake_Init();
	//Wait for initialization to complete.
	delay_ms(2000); 
	//Initialize the OLED.
	OLED_Init(); 
	//Watchdog: 40 kHz / 4 = 10 kHz (0.1 ms); reload 3000 requires servicing within 300 ms.
	IWDG_Init(IWDG_Prescaler_4,3000);
	while(1)
	{		
		Oled_Show();
		Red_1_send_cycle_26us(250); //250 cycles x 26 us = 6.5 ms; 26 us is the period.
		Red_1_send_cycle_26us(250); //6.5ms
		Red_1_send_cycle_26us(250); //6.5ms
		Red_1_send_cycle_26us(250); //6.5ms
		Red_1_send_cycle_26us(250); //6.5ms
		Red_1_send_cycle_26us(250); //6.5 ms; six bursts total 39 ms.
		
		
		delay_ms(10);//Signal gap; the timing comment specifies a minimum of 35 ms. Preserve the actual delay value below.
		
		Red_2_send_cycle_26us(250); //6.5ms   
		Red_2_send_cycle_26us(250); //6.5ms
		Red_2_send_cycle_26us(250); //6.5ms
		Red_2_send_cycle_26us(250); //6.5ms
		Red_2_send_cycle_26us(250); //6.5ms
		Red_2_send_cycle_26us(250); //6.5ms
		Red_2_send_cycle_26us(250); //6.5ms
		Red_2_send_cycle_26us(250); //6.5 ms; eight bursts total 52 ms.
		
		
		delay_ms(10);//Signal gap; the timing comment specifies a minimum of 35 ms. Preserve the actual delay value below.
		
		delay_ms(40);//Signal gap; the timing comment specifies a minimum of 35 ms. Preserve the actual delay value below.
		
		IWDG_ReloadCounter();//Reload the watchdog.
	}
}

