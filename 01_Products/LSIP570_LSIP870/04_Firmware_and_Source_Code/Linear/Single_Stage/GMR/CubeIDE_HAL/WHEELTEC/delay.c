#include "delay.h"

//Use DWT for HAL delay functions to free SysTick//
//Use this method to reconfigure HAL delays when SysTick is occupied//
/*
	DWT setup:
a. Enable DWT with DEM_CR bit 24; DEM_CR address 0xE000EDFC
b. Clear CYCCNT before enabling it; address recorded here: 0xE001004
c. Enable CYCCNT with DWT_CTRL bit 0; DWT_CTRL address 0xE0001000
*/

//After overriding HAL delays, update HAL_MAX_DELAY to the expression below //
//Comment out the following statement after updating it to prevent a conflict
//#define HAL_MAX_DELAY  4294967295/(HAL_RCC_GetSysClockFreq()/1000)

//DWT microsecond-delay factor
uint32_t dwt_us;

//Override HAL_InitTick(); initialization calls it automatically, so no additional user call is required
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
	//1. Enable debug system tracing before using DWT; see The Definitive Guide to the ARM Cortex-M3
	DEM_CR |= 1<<24;

	//2. Clear the 32-bit CYCCNT counter before enabling it
	DWT_CYCCNT = (uint32_t)0u;

	//3. Enable CYCCNT to start timing
	DWT_CTRL |= 1<<0;

	//4. Calculate the DWT microsecond-delay factor
	dwt_us = HAL_RCC_GetSysClockFreq()/1000000;

	return HAL_OK;
}

//Override HAL_GetTick()
uint32_t HAL_GetTick(void)
{
	//Divide the count by one thousandth of the core clock frequency to return milliseconds
	//For C8T6 at 72 MHz, 72 counts equal one microsecond
	//Maximum returned milliseconds: (2^32-1)/72000 = 59652, truncated to an integer
	return ((uint32_t)DWT_CYCCNT/(HAL_RCC_GetSysClockFreq()/1000));
}

//Override HAL_Delay()
//Delay range: 0 to (2^32-1)/(system_clock/1000)
//72 MHz: 0-59652
//84 MHz: 0-51130
//180 MHz: 0-23860
//400 MHz: 0-10737
void HAL_Delay(uint32_t Delay)
{
  uint32_t tickstart = HAL_GetTick();
  uint32_t wait = Delay;

  /* Add a freq to guarantee minimum wait */
  if (wait < __HAL_MAX_DELAY)
  {
    wait += (uint32_t)(uwTickFreq);
  }

  //Handle overflow after overriding HAL_Delay(); the earlier function is commented out
//  while ((HAL_GetTick() - tickstart) < wait)
//  {
//  }

  wait += tickstart;   	   																 //Calculate the required interval
  if(wait>__HAL_MAX_DELAY) wait = wait - __HAL_MAX_DELAY;  //If the count exceeds the maximum, calculate the overflow portion

  //Without counter overflow, wait until the requested delay elapses
   if(wait>tickstart)
  {
	while(HAL_GetTick()<wait);
  }
  //Counter overflow
  else
  {
	while(HAL_GetTick()>wait); //Timing before overflow
	while(HAL_GetTick()<wait); //Timing after overflow
  }
}

//Return the 32-bit CYCCNT value
uint32_t DWT_CNT_GET(void)
{
	return((uint32_t)DWT_CYCCNT);
}

//Provide microsecond delays using DWT
void HAL_Delay_us(uint32_t us)
{
	uint32_t BeginTime,EndTime,delaytime;

	//Read the current timestamp
	BeginTime = DWT_CNT_GET();

	//Calculate the microsecond delay
	delaytime = us*dwt_us;

	//Start plus delay gives the time to wait until
	EndTime = BeginTime+delaytime;

	//Without counter overflow, wait until the requested delay elapses
	if(EndTime>BeginTime)
	{
		while(DWT_CNT_GET()<EndTime){__NOP();}
	}

	//Counter overflow
	else
	{
		while(DWT_CNT_GET()>EndTime){__NOP();} //Timing before overflow
		while(DWT_CNT_GET()<EndTime){__NOP();} //Timing after overflow
	}
}

////Provide microsecond delays using DWT, method 2
//void HAL_Delay_us(uint32_t us)
//{
//	//Store the previous and current counter values
//	uint32_t last_count,count,WaitTime;
//
//	//Calculate the required one-microsecond intervals
//	uint32_t delaytime = us*dwt_us;
//
//	last_count = DWT_CNT_GET(); // Read the current count
//	WaitTime = 0;
//
//	//Wait in a loop for the delay
//	while(WaitTime<delaytime)
//	{
//		count = DWT_CNT_GET();
//		//No counter overflow
//		if(count>last_count) WaitTime = count-last_count;
//
//		//Counter overflow; include the 32-bit wraparound difference
//		else				 WaitTime = count+0xffffffff - last_count;
//	}
//}


//SysTick is available again; reconfigure it below//

u16 i_us;  //Microsecond factor
u16 i_ms;  //Millisecond factor

//Use the available SysTick timer for delay functions
void delay_init(void)
{
	SysTick->CTRL &= ~(1<<2); 				   //Select the SysTick clock source, HCLK/8
	SysTick->CTRL &= ~(1<<1);				     //Disable the HAL SysTick interrupt to reduce overhead
	i_us = HAL_RCC_GetSysClockFreq()/8000000;  //Calculate the microsecond factor from HCLK and the oscillator
	i_ms = i_us * 1000 ; 					   //Calculate the millisecond factor
}

// i_us * us must not exceed 2^24-1 = 16777215
// For F103C8T6 at 72 MHz: i_us=9 and us=0-1864135
void delay_us(u32 us)
{
	u32 temp;
	SysTick -> LOAD = i_us * us; //Calculate the required auto-reload value
	SysTick -> VAL = 0 ;         //Clear the counter
	SysTick -> CTRL |= 1<<0 ;    //Start timing
	do{
		temp = SysTick -> CTRL; 		  			//Read CTRL status, particularly bit 0 and the highest bit
	}while((temp&0x01)&&!(temp&(1<<16))); //While the counter is enabled and the interval has not elapsed
	SysTick->CTRL &= ~(1<<0);  			  		//Interval complete; stop the countdown
	SysTick -> VAL = 0 ;       		      	//Clear the counter
}

// i_ms * ms must not exceed 2^24-1 = 16777215
// For F103C8T6 at 72 MHz: i_ms=9000 and the recorded delay range is 0-1864
void delay_ms(u16 ms)
{
	u32 temp;
	SysTick -> LOAD = i_ms * ms; //Calculate the required auto-reload value
	SysTick -> VAL = 0 ;         //Clear the counter
	SysTick -> CTRL |= 1<<0 ;    //Start timing
	do{
		temp = SysTick -> CTRL; 		  			//Read CTRL status, particularly bit 0 and the highest bit
	}while((temp&0x01)&&!(temp&(1<<16))); //Loop while the counter is enabled and the countdown has not finished
	SysTick->CTRL &= ~(1<<0);  			  		//Interval complete; stop the countdown
	SysTick -> VAL = 0 ;       		      	//Clear the counter
}
