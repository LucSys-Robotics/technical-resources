#include "delay.h"
////////////////////////////////////////////////////////////////////////////////// 	 
// Include the header below when using uC/OS
#if SYSTEM_SUPPORT_UCOS
#include "includes.h"					// Used with uC/OS
#endif

////////////////////////////////////////////////////////////////////////////////// 	 

static u8  fac_us=0;// Microsecond delay multiplier
static u16 fac_ms=0;// Millisecond delay multiplier; with uC/OS, milliseconds per tick

#ifdef OS_CRITICAL_METHOD 	// OS_CRITICAL_METHOD indicates uC/OS-II support
// SysTick handler used with uC/OS
void SysTick_Handler(void)
{				   
	OSIntEnter();		// Enter interrupt
    OSTimeTick();       // Call uC/OS tick service
    OSIntExit();        // Trigger task-switch software interrupt
}
#endif
			   
// Initialize delay routines

// SysTick clock uses HCLK divided by 8
// SYSCLK: system clock
void delay_init(u8 SYSCLK)
{
#ifdef OS_CRITICAL_METHOD 	// OS_CRITICAL_METHOD indicates uC/OS-II support
	u32 reload;
#endif
 	SysTick->CTRL&=~(1<<2);	
	fac_us=SYSCLK/8;		
	    
#ifdef OS_CRITICAL_METHOD 	// OS_CRITICAL_METHOD indicates uC/OS-II support
	reload=SYSCLK/8;		
	reload*=1000000/OS_TICKS_PER_SEC;
							// 24-bit reload register; about 1.86 s with 72 MHz HCLK divided by 8
	fac_ms=1000/OS_TICKS_PER_SEC;
	SysTick->CTRL|=1<<1;   	// Enable SysTick interrupt
	SysTick->LOAD=reload; 	
	SysTick->CTRL|=1<<0;   	// Enable SysTick
#else
	fac_ms=(u16)fac_us*1000;
#endif
}								    

#ifdef OS_CRITICAL_METHOD 	// OS_CRITICAL_METHOD indicates uC/OS-II support
// Delay for nus microseconds
// nus specifies the delay in microseconds
void delay_us(u32 nus)
{		
	u32 ticks;
	u32 told,tnow,tcnt=0;
	u32 reload=SysTick->LOAD;	// LOAD register value
	ticks=nus*fac_us; 			// Required ticks
	tcnt=0;
	OSSchedLock();				
	told=SysTick->VAL;        	// Initial counter value
	while(1)
	{
		tnow=SysTick->VAL;	
		if(tnow!=told)
		{	    
			if(tnow<told)tcnt+=told-tnow;// SysTick counts downward
			else tcnt+=reload-tnow+told;	    
			told=tnow;
			if(tcnt>=ticks)break;// Exit once the requested delay elapses
		}  
	};
	OSSchedUnlock();			
}
// Delay for nms milliseconds
// nms: delay in milliseconds
void delay_ms(u16 nms)
{	
	if(OSRunning==OS_TRUE)
	{		  
		if(nms>=fac_ms)
		{
   			OSTimeDly(nms/fac_ms);
		}
		nms%=fac_ms;			// Polling delay
	}
	delay_us((u32)(nms*1000));	// Polling delay
}
#else
// Delay for nus microseconds
// nus specifies the delay in microseconds
void delay_us(u32 nus)
{		
	u32 temp;	    	 
	SysTick->LOAD=nus*fac_us; // Load delay value
	SysTick->VAL=0x00;        // Clear counter
	SysTick->CTRL=0x01 ;      // Start countdown
	do
	{
		temp=SysTick->CTRL;
	}
	while((temp&0x01)&&!(temp&(1<<16)));// Wait for timeout
	SysTick->CTRL=0x00;       // Disable counter
	SysTick->VAL =0X00;       // Clear counter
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
	SysTick->LOAD=(u32)nms*fac_ms;// Load delay value (24-bit SysTick LOAD)
	SysTick->VAL =0x00;           // Clear counter
	SysTick->CTRL=0x01 ;          // Start countdown
	do
	{
		temp=SysTick->CTRL;
	}
	while((temp&0x01)&&!(temp&(1<<16)));// Wait for timeout
	SysTick->CTRL=0x00;       // Disable counter
	SysTick->VAL =0X00;       // Clear counter
} 
#endif
			 



































