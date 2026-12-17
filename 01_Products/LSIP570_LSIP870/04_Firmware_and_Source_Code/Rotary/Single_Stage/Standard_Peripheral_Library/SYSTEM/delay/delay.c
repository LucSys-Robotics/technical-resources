#include "delay.h"
////////////////////////////////////////////////////////////////////////////////// 	 
//Include the following header for OS support
#if SYSTEM_SUPPORT_OS
#include "includes.h"					//uC/OS support	  
#endif

static u8  fac_us=0;							//Microsecond-delay multiplier			   
static u16 fac_ms=0;							//Millisecond-delay multiplier; under uC/OS, milliseconds per tick
	
	
#if SYSTEM_SUPPORT_OS							//SYSTEM_SUPPORT_OS enables OS support, not limited to uC/OS
//OS-aware delay_us/delay_ms require three OS macros and three functions
//The three macros are:
//    delay_osrunning: whether the OS is running and OS functions may be used
//delay_ostickspersec: OS tick frequency used by delay_init to initialize SysTick
// delay_osintnesting: interrupt nesting level; delay_ms uses it because scheduling is not allowed in interrupts
//The three functions are:
//  delay_osschedlock: lock task scheduling
//delay_osschedunlock: unlock and resume task scheduling
//    delay_ostimedly: OS delay that may schedule another task

//This example supports uC/OS-II and uC/OS-III; other operating systems require adaptation
//Support uC/OS-II
#ifdef 	OS_CRITICAL_METHOD						//OS_CRITICAL_METHOD indicates uC/OS-II support				
#define delay_osrunning		OSRunning			//OS running flag: 0 = stopped, 1 = running
#define delay_ostickspersec	OS_TICKS_PER_SEC	//OS tick rate: scheduling intervals per second
#define delay_osintnesting 	OSIntNesting		//Interrupt nesting level
#endif

//Support uC/OS-III
#ifdef 	CPU_CFG_CRITICAL_METHOD					//CPU_CFG_CRITICAL_METHOD indicates uC/OS-III support	
#define delay_osrunning		OSRunning			//OS running flag: 0 = stopped, 1 = running
#define delay_ostickspersec	OSCfg_TickRate_Hz	//OS tick rate: scheduling intervals per second
#define delay_osintnesting 	OSIntNestingCtr		//Interrupt nesting level
#endif


//Disable scheduling during microsecond delays to prevent interruption
void delay_osschedlock(void)
{
#ifdef CPU_CFG_CRITICAL_METHOD   				//Use uC/OS-III
	OS_ERR err; 
	OSSchedLock(&err);							//uC/OS-III: disable scheduling during microsecond delays
#else											//Otherwise use uC/OS-II
	OSSchedLock();								//uC/OS-II: disable scheduling during microsecond delays
#endif
}

//Restore scheduling after microsecond delays
void delay_osschedunlock(void)
{	
#ifdef CPU_CFG_CRITICAL_METHOD   				//Use uC/OS-III
	OS_ERR err; 
	OSSchedUnlock(&err);						//uC/OS-III: restore scheduling
#else											//Otherwise use uC/OS-II
	OSSchedUnlock();							//uC/OS-II: restore scheduling
#endif
}

//Use the OS delay function
//ticks: number of ticks to delay
void delay_ostimedly(u32 ticks)
{
#ifdef CPU_CFG_CRITICAL_METHOD
	OS_ERR err; 
	OSTimeDly(ticks,OS_OPT_TIME_PERIODIC,&err);	//uC/OS-III delay in periodic mode
#else
	OSTimeDly(ticks);							//uC/OS-II delay
#endif 
}
 
//SysTick interrupt handler used with uC/OS
void SysTick_Handler(void)
{	
	if(delay_osrunning==1)						//Run scheduling logic only after the OS starts
	{
		OSIntEnter();							//Enter the interrupt
		OSTimeTick();       					//Call the uC/OS tick handler               
		OSIntExit();       	 					//Trigger the task-switch software interrupt
	}
}
#endif

			   
//Initialize delay functions
//When using an OS, initialize its tick timing here
//SysTick clock is fixed at HCLK/8
//SYSCLK: system clock
void delay_init()
{
#if SYSTEM_SUPPORT_OS  							//If OS support is required
	u32 reload;
#endif
	SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);	//Select the external clock, HCLK/8
	fac_us=SystemCoreClock/8000000;				//One eighth of the system clock  
#if SYSTEM_SUPPORT_OS  							//If OS support is required
	reload=SystemCoreClock/8000000;				//Counter frequency in millions of ticks per second  
	reload*=1000000/delay_ostickspersec;		//Set the overflow interval using delay_ostickspersec
												//reload is 24-bit; maximum 16777216, approximately 1.86 s at 72 MHz	
	fac_ms=1000/delay_ostickspersec;			//Minimum OS delay interval	   

	SysTick->CTRL|=SysTick_CTRL_TICKINT_Msk;   	//Enable the SysTick interrupt
	SysTick->LOAD=reload; 						//Interrupt every 1/delay_ostickspersec seconds	
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk;   	//Enable SysTick    

#else
	fac_ms=(u16)fac_us*1000;					//Without an OS, SysTick clock counts per millisecond   
#endif
}								    

#if SYSTEM_SUPPORT_OS  							//If OS support is required
//Delay for nus microseconds
//nus: delay in microseconds		    								   
void delay_us(u32 nus)
{		
	u32 ticks;
	u32 told,tnow,tcnt=0;
	u32 reload=SysTick->LOAD;					//LOAD value	    	 
	ticks=nus*fac_us; 							//Required tick count	  		 
	tcnt=0;
	delay_osschedlock();						//Suspend scheduling to prevent interruption of a microsecond delay
	told=SysTick->VAL;        					//Counter value on entry
	while(1)
	{
		tnow=SysTick->VAL;	
		if(tnow!=told)
		{	    
			if(tnow<told)tcnt+=told-tnow;		//SysTick is a down counter
			else tcnt+=reload-tnow+told;	    
			told=tnow;
			if(tcnt>=ticks)break;				//Exit when elapsed time reaches or exceeds the requested delay
		}  
	};
	delay_osschedunlock();						//Restore OS scheduling									    
}
//Delay for nms milliseconds
//nms: delay in milliseconds
void delay_ms(u16 nms)
{	
	if(delay_osrunning&&delay_osintnesting==0)	//If the OS is running and execution is outside an interrupt	    
	{		 
		if(nms>=fac_ms)							//The requested delay exceeds the minimum OS interval 
		{ 
   			delay_ostimedly(nms/fac_ms);		//Use the OS delay
		}
		nms%=fac_ms;							//Use a busy-wait delay for intervals below the OS resolution    
	}
	delay_us((u32)(nms*1000));					//Use a busy-wait delay  
}
#else //Without an OS
//Delay for nus microseconds
//nus: delay in microseconds		    								   
void delay_us(u32 nus)
{		
	u32 temp;	    	 
	SysTick->LOAD=nus*fac_us; 					//Load the interval	  		 
	SysTick->VAL=0x00;        					//Clear the counter
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;	//Start the countdown	  
	do
	{
		temp=SysTick->CTRL;
	}while((temp&0x01)&&!(temp&(1<<16)));		//Wait for the interval to elapse   
	SysTick->CTRL&=~SysTick_CTRL_ENABLE_Msk;	//Disable the counter
	SysTick->VAL =0X00;      					 //Clear the counter	 
}
//Delay for nms milliseconds
//Check the range of nms
//SysTick->LOAD is 24-bit; the maximum delay is:
//nms<=0xffffff*8*1000/SYSCLK
//SYSCLK in Hz; nms in milliseconds
//At 72 MHz, nms<=1864 
void delay_ms(u16 nms)
{	 		  	  
	u32 temp;		   
	SysTick->LOAD=(u32)nms*fac_ms;				//Load the interval into the 24-bit SysTick->LOAD register
	SysTick->VAL =0x00;							//Clear the counter
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;	//Start the countdown  
	do
	{
		temp=SysTick->CTRL;
	}while((temp&0x01)&&!(temp&(1<<16)));		//Wait for the interval to elapse   
	SysTick->CTRL&=~SysTick_CTRL_ENABLE_Msk;	//Disable the counter
	SysTick->VAL =0X00;       					//Clear the counter	  	    
} 
#endif 








































