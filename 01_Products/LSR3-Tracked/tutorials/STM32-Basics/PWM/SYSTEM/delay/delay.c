#include "delay.h"
////////////////////////////////////////////////////////////////////////////////// 	 
// Include the header below for OS support
#if SYSTEM_SUPPORT_OS
#include "includes.h"					// Used with uC/OS
#endif

static u8  fac_us=0;							// Microsecond delay multiplier
static u16 fac_ms=0;							// Millisecond delay multiplier; with uC/OS, milliseconds per tick
	
	
#if SYSTEM_SUPPORT_OS							// SYSTEM_SUPPORT_OS enables OS support (not limited to uC/OS)
// OS-aware delay requires three macros and three support functions
// Three OS macros
// delay_osrunning indicates whether the OS is running
// delay_ostickspersec sets the OS tick frequency for SysTick initialization
// delay_osintnesting identifies interrupt nesting; scheduling is not allowed inside an ISR
// Three OS support functions
// delay_osschedlock locks task scheduling
// delay_osschedunlock resumes task scheduling
// delay_ostimedly delays using OS scheduling

// This example supports uC/OS-II and uC/OS-III; adapt the hooks for other operating systems
// Support uC/OS-II
#ifdef 	OS_CRITICAL_METHOD						// OS_CRITICAL_METHOD indicates uC/OS-II
#define delay_osrunning		OSRunning			// OS running flag: 0 stopped, 1 running
#define delay_ostickspersec	OS_TICKS_PER_SEC	// OS clock ticks per second
#define delay_osintnesting 	OSIntNesting		// Interrupt nesting level
#endif

// Support uC/OS-III
#ifdef 	CPU_CFG_CRITICAL_METHOD					// CPU_CFG_CRITICAL_METHOD indicates uC/OS-III
#define delay_osrunning		OSRunning			// OS running flag: 0 stopped, 1 running
#define delay_ostickspersec	OSCfg_TickRate_Hz	// OS clock ticks per second
#define delay_osintnesting 	OSIntNestingCtr		// Interrupt nesting level
#endif


// Lock task scheduling during microsecond delays
void delay_osschedlock(void)
{
#ifdef CPU_CFG_CRITICAL_METHOD   				// Use uC/OS-III
	OS_ERR err; 
	OSSchedLock(&err);							// uC/OS-III: lock scheduling during microsecond delay
#else											// Otherwise use uC/OS-II
	OSSchedLock();								// uC/OS-II: lock scheduling during microsecond delay
#endif
}

// Resume task scheduling after microsecond delay
void delay_osschedunlock(void)
{	
#ifdef CPU_CFG_CRITICAL_METHOD   				// Use uC/OS-III
	OS_ERR err; 
	OSSchedUnlock(&err);						// uC/OS-III: resume scheduling
#else											// Otherwise use uC/OS-II
	OSSchedUnlock();							// uC/OS-II: resume scheduling
#endif
}

// Use the operating system delay function
// ticks: number of delay ticks
void delay_ostimedly(u32 ticks)
{
#ifdef CPU_CFG_CRITICAL_METHOD
	OS_ERR err; 
	OSTimeDly(ticks,OS_OPT_TIME_PERIODIC,&err);	// uC/OS-III periodic delay
#else
	OSTimeDly(ticks);							// uC/OS-II delay
#endif 
}
 
// SysTick handler used with uC/OS
void SysTick_Handler(void)
{	
	if(delay_osrunning==1)						// Handle scheduling only after OS startup
	{
		OSIntEnter();							// Enter interrupt
		OSTimeTick();       					// Call uC/OS tick service
		OSIntExit();       	 					// Trigger task-switch software interrupt
	}
}
#endif

			   
// Initialize delay routines
// Initialize OS clock tick when OS support is enabled
// SysTick clock uses HCLK divided by 8
// SYSCLK: system clock
void delay_init()
{
#if SYSTEM_SUPPORT_OS  							// If OS support is needed
	u32 reload;
#endif
	SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);	// Select HCLK/8 clock source
	fac_us=SystemCoreClock/8000000;				// One eighth of system clock
#if SYSTEM_SUPPORT_OS  							// If OS support is needed
	reload=SystemCoreClock/8000000;				// Counter frequency in MHz
	reload*=1000000/delay_ostickspersec;		// Set overflow interval from OS tick frequency
												// 24-bit reload register; about 1.86 s with 72 MHz HCLK divided by 8
	fac_ms=1000/delay_ostickspersec;			// Minimum OS delay unit

	SysTick->CTRL|=SysTick_CTRL_TICKINT_Msk;   	// Enable SysTick interrupt
	SysTick->LOAD=reload; 						// Interrupt once per OS tick
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk;   	// Enable SysTick

#else
	fac_ms=(u16)fac_us*1000;					// Without OS, SysTick counts per millisecond
#endif
}								    

#if SYSTEM_SUPPORT_OS  							// If OS support is needed
// Delay for nus microseconds
// nus specifies the delay in microseconds
void delay_us(u32 nus)
{		
	u32 ticks;
	u32 told,tnow,tcnt=0;
	u32 reload=SysTick->LOAD;					// LOAD register value
	ticks=nus*fac_us; 							// Required ticks
	tcnt=0;
	delay_osschedlock();						// Prevent OS scheduling during microsecond delay
	told=SysTick->VAL;        					// Initial counter value
	while(1)
	{
		tnow=SysTick->VAL;	
		if(tnow!=told)
		{	    
			if(tnow<told)tcnt+=told-tnow;		// SysTick counts downward
			else tcnt+=reload-tnow+told;	    
			told=tnow;
			if(tcnt>=ticks)break;				// Exit once the requested delay elapses
		}  
	};
	delay_osschedunlock();						// Resume OS scheduling
}
// Delay for nms milliseconds
// nms: delay in milliseconds
void delay_ms(u16 nms)
{	
	if(delay_osrunning&&delay_osintnesting==0)	// If OS is running and execution is outside an ISR
	{		 
		if(nms>=fac_ms)							// Delay exceeds minimum OS tick interval
		{ 
   			delay_ostimedly(nms/fac_ms);		// OS delay
		}
		nms%=fac_ms;							// Use polling delay for sub-tick intervals
	}
	delay_us((u32)(nms*1000));					// Polling delay
}
#else // Without OS support
// Delay for nus microseconds
// nus specifies the delay in microseconds
void delay_us(u32 nus)
{		
	u32 temp;	    	 
	SysTick->LOAD=nus*fac_us; 					// Load delay value
	SysTick->VAL=0x00;        					// Clear counter
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;	// Start countdown
	do
	{
		temp=SysTick->CTRL;
	}while((temp&0x01)&&!(temp&(1<<16)));		// Wait for timeout
	SysTick->CTRL&=~SysTick_CTRL_ENABLE_Msk;	// Disable counter
	SysTick->VAL =0X00;      					 // Clear counter
}
// Delay for nms milliseconds
// Check the allowed nms range
// SysTick LOAD is a 24-bit register; check maximum delay
//nms<=0xffffff*8*1000/SYSCLK
// SYSCLK in Hz; nms in milliseconds
// At 72 MHz HCLK and HCLK/8, nms <= 1864
void delay_ms(u16 nms)
{	 		  	  
	u32 temp;		   
	SysTick->LOAD=(u32)nms*fac_ms;				// Load delay value (24-bit SysTick LOAD)
	SysTick->VAL =0x00;							// Clear counter
	SysTick->CTRL|=SysTick_CTRL_ENABLE_Msk ;	// Start countdown
	do
	{
		temp=SysTick->CTRL;
	}while((temp&0x01)&&!(temp&(1<<16)));		// Wait for timeout
	SysTick->CTRL&=~SysTick_CTRL_ENABLE_Msk;	// Disable counter
	SysTick->VAL =0X00;       					// Clear counter
} 
#endif 








































