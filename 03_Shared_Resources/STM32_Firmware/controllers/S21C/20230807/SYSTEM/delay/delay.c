#include "delay.h"
////////////////////////////////////////////////////////////////////////////////// 	 
//Include the OS header when OS support is enabled.
#if SYSTEM_SUPPORT_OS
#include "includes.h"					//uC/OS support.	  
#endif

static u8  fac_us=0;							//Microsecond delay multiplier.			   
static u16 fac_ms=0;							//Millisecond multiplier; with uC/OS, milliseconds per tick.
	
	
#if SYSTEM_SUPPORT_OS							//OS support is enabled when SYSTEM_SUPPORT_OS is set; not limited to uC/OS.
//OS-aware delay_us and delay_ms require three OS macros and three functions.
//Required macros:
//    delay_osrunning indicates whether the OS is running and its functions may be used.
//delay_ostickspersec is the OS tick rate used by delay_init to configure SysTick.
// delay_osintnesting is the interrupt nesting level; delay_ms must not schedule inside an interrupt.
//Required functions:
//  delay_osschedlock locks task scheduling.
//delay_osschedunlock unlocks task scheduling.
//    delay_ostimedly delays through the OS and may schedule tasks.

//This implementation supports uC/OS-II and uC/OS-III; other operating systems require a port.
//uC/OS-II support.
#ifdef 	OS_CRITICAL_METHOD						//OS_CRITICAL_METHOD selects uC/OS-II support.				
#define delay_osrunning		OSRunning			//OS running flag: 0 stopped, 1 running.
#define delay_ostickspersec	OS_TICKS_PER_SEC	//OS tick frequency in ticks per second.
#define delay_osintnesting 	OSIntNesting		//Interrupt nesting level.
#endif

//uC/OS-III support.
#ifdef 	CPU_CFG_CRITICAL_METHOD					//CPU_CFG_CRITICAL_METHOD selects uC/OS-III support.	
#define delay_osrunning		OSRunning			//OS running flag: 0 stopped, 1 running.
#define delay_ostickspersec	OSCfg_TickRate_Hz	//OS tick frequency in ticks per second.
#define delay_osintnesting 	OSIntNestingCtr		//Interrupt nesting level.
#endif


//Suspend task scheduling during microsecond delays.
void delay_osschedlock(void)
{
#ifdef CPU_CFG_CRITICAL_METHOD   				//uC/OS-III.
	OS_ERR err; 
	OSSchedLock(&err);							//Lock uC/OS-III scheduling to avoid interrupting the microsecond delay.
#else											//Otherwise, uC/OS-II.
	OSSchedLock();								//Lock uC/OS-II scheduling to avoid interrupting the microsecond delay.
#endif
}

//Restore scheduling after the microsecond delay.
void delay_osschedunlock(void)
{	
#ifdef CPU_CFG_CRITICAL_METHOD   				//uC/OS-III.
	OS_ERR err; 
	OSSchedUnlock(&err);						//Unlock uC/OS-III scheduling.
#else											//Otherwise, uC/OS-II.
	OSSchedUnlock();							//Unlock uC/OS-II scheduling.
#endif
}

//Delay using the OS service.
//ticks: number of ticks to delay.
void delay_ostimedly(u32 ticks)
{
#ifdef CPU_CFG_CRITICAL_METHOD
	OS_ERR err; 
	OSTimeDly(ticks,OS_OPT_TIME_PERIODIC,&err);	//uC/OS-III delay in periodic mode.
#else
	OSTimeDly(ticks);							//uC/OS-II delay.
#endif 
}
 
//SysTick interrupt handler used with uC/OS.
void SysTick_Handler(void)
{	
	if(delay_osrunning==1)						//Run the scheduler tick only after the OS starts.
	{
		OSIntEnter();							//Enter the interrupt.
		OSTimeTick();       					//Call the uC/OS tick service.               
		OSIntExit();       	 					//Exit the interrupt and allow a task switch.
	}
}
#endif

			   
//Initialize delay timing.
//With an OS, initialize the OS tick.
//SysTick uses HCLK divided by eight.
//SYSCLK: system clock.
void delay_init()
{
#if SYSTEM_SUPPORT_OS  							//OS support enabled.
	u32 reload;
#endif
	SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);	//Select HCLK/8 as the SysTick clock.
	fac_us=SystemCoreClock/8000000;				//One eighth of the system clock.  
#if SYSTEM_SUPPORT_OS  							//OS support enabled.
	reload=SystemCoreClock/8000000;				//Counter frequency in millions of counts per second.  
	reload*=1000000/delay_ostickspersec;		//Set the reload interval using delay_ostickspersec.
												//The reload register is 24-bit, maximum 16777216; about 1.86 seconds at 72 MHz with HCLK/8.	
	fac_ms=1000/delay_ostickspersec;			//Minimum delay unit available from the OS.	   

	SysTick->CTRL|=SysTick_CTRL_TICKINT_Msk;   	//Enable the SysTick interrupt.
	SysTick->LOAD=reload; 						//Interrupt once per 1/delay_ostickspersec seconds.	
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk;   	//Enable SysTick.    

#else
	fac_ms=(u16)fac_us*1000;					//Without an OS, SysTick clock counts per millisecond.   
#endif
}								    

#if SYSTEM_SUPPORT_OS  							//OS support enabled.
//Delay for nus microseconds.
//nus: requested microsecond delay.		    								   
void delay_us(u32 nus)
{		
	u32 ticks;
	u32 told,tnow,tcnt=0;
	u32 reload=SysTick->LOAD;					//SysTick LOAD value.	    	 
	ticks=nus*fac_us; 							//Required tick count.	  		 
	tcnt=0;
	delay_osschedlock();						//Lock OS scheduling to avoid interrupting the microsecond delay.
	told=SysTick->VAL;        					//Counter value at entry.
	while(1)
	{
		tnow=SysTick->VAL;	
		if(tnow!=told)
		{	    
			if(tnow<told)tcnt+=told-tnow;		//SysTick is a down counter.
			else tcnt+=reload-tnow+told;	    
			told=tnow;
			if(tcnt>=ticks)break;				//Exit when the elapsed ticks reach the requested delay.
		}  
	};
	delay_osschedunlock();						//Restore OS scheduling.									    
}
//Delay for nms milliseconds.
//nms: requested millisecond delay.
void delay_ms(u16 nms)
{	
	if(delay_osrunning&&delay_osintnesting==0)	//The OS is running and execution is outside an interrupt; scheduling is forbidden in interrupts.	    
	{		 
		if(nms>=fac_ms)							//Requested delay is at least one OS tick. 
		{ 
   			delay_ostimedly(nms/fac_ms);		//OS-managed delay.
		}
		nms%=fac_ms;							//Use a busy wait for the remaining fraction of an OS tick.    
	}
	delay_us((u32)(nms*1000));					//Busy-wait delay.  
}
#else //Without an OS.
//Delay for nus microseconds.
//nus: requested microsecond delay.		    								   
void delay_us(u32 nus)
{		
	u32 temp;	    	 
	SysTick->LOAD=nus*fac_us; 					//Load the delay count.	  		 
	SysTick->VAL=0x00;        					//Clear the counter.
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;	//Start counting down.	  
	do
	{
		temp=SysTick->CTRL;
	}while((temp&0x01)&&!(temp&(1<<16)));		//Wait for the delay to expire.   
	SysTick->CTRL&=~SysTick_CTRL_ENABLE_Msk;	//Disable the counter.
	SysTick->VAL =0X00;      					 //Clear the counter.	 
}
//Delay for nms milliseconds.
//Observe the allowed nms range.
//SysTick LOAD is a 24-bit register, which limits the maximum delay.
//nms<=0xffffff*8*1000/SYSCLK
//SYSCLK is in Hz; nms is in milliseconds.
//At 72 MHz, nms must not exceed 1864. 
void delay_ms(u16 nms)
{	 		  	  
	u32 temp;		   
	SysTick->LOAD=(u32)nms*fac_ms;				//Load the delay count into the 24-bit SysTick LOAD register.
	SysTick->VAL =0x00;							//Clear the counter.
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;	//Start counting down.  
	do
	{
		temp=SysTick->CTRL;
	}while((temp&0x01)&&!(temp&(1<<16)));		//Wait for the delay to expire.   
	SysTick->CTRL&=~SysTick_CTRL_ENABLE_Msk;	//Disable the counter.
	SysTick->VAL =0X00;       					//Clear the counter.	  	    
} 
#endif 








































