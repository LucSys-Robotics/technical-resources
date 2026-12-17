#include "delay.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
#if SYSTEM_SUPPORT_UCOS
#include "includes.h"					//uC/OS support	  
#endif

////////////////////////////////////////////////////////////////////////////////// 	 

static u8  fac_us=0;//Microsecond-delay multiplier			   
static u16 fac_ms=0;//Millisecond-delay multiplier; under uC/OS, milliseconds per tick

#ifdef OS_CRITICAL_METHOD 	//OS_CRITICAL_METHOD indicates that uC/OS-II is in use
//SysTick interrupt handler used with uC/OS
void SysTick_Handler(void)
{				   
	OSIntEnter();		//Enter the interrupt
    OSTimeTick();       //Call the uC/OS tick handler               
    OSIntExit();        //Trigger the task-switch software interrupt
}
#endif
			   
//Initialize delay functions
//When using uC/OS, this function initializes its tick timing
//SysTick clock is fixed at HCLK/8
//SYSCLK: system clock
void delay_init(u8 SYSCLK)
{
#ifdef OS_CRITICAL_METHOD 	//OS_CRITICAL_METHOD indicates that uC/OS-II is in use
	u32 reload;
#endif
 	SysTick->CTRL&=~(1<<2);	//SysTick uses the external clock source	 
	fac_us=SYSCLK/8;		//fac_us is required with or without uC/OS
	    
#ifdef OS_CRITICAL_METHOD 	//OS_CRITICAL_METHOD indicates that uC/OS-II is in use
	reload=SYSCLK/8;		//Counter frequency in thousands of ticks per second	   
	reload*=1000000/OS_TICKS_PER_SEC;//Set the overflow interval using OS_TICKS_PER_SEC
							//reload is 24-bit; maximum 16777216, approximately 1.86 s at 72 MHz	
	fac_ms=1000/OS_TICKS_PER_SEC;//Minimum uC/OS delay interval	   
	SysTick->CTRL|=1<<1;   	//Enable the SysTick interrupt
	SysTick->LOAD=reload; 	//Interrupt every 1/OS_TICKS_PER_SEC seconds	
	SysTick->CTRL|=1<<0;   	//Enable SysTick    
#else
	fac_ms=(u16)fac_us*1000;//Without uC/OS, SysTick clock counts per millisecond   
#endif
}								    

#ifdef OS_CRITICAL_METHOD 	//OS_CRITICAL_METHOD indicates that uC/OS-II is in use
//Delay for nus microseconds
//nus: delay in microseconds		    								   
void delay_us(u32 nus)
{		
	u32 ticks;
	u32 told,tnow,tcnt=0;
	u32 reload=SysTick->LOAD;	//LOAD value	    	 
	ticks=nus*fac_us; 			//Required tick count	  		 
	tcnt=0;
	OSSchedLock();				//Suspend uC/OS scheduling to prevent interruption of the microsecond delay
	told=SysTick->VAL;        	//Counter value on entry
	while(1)
	{
		tnow=SysTick->VAL;	
		if(tnow!=told)
		{	    
			if(tnow<told)tcnt+=told-tnow;//SysTick is a down counter
			else tcnt+=reload-tnow+told;	    
			told=tnow;
			if(tcnt>=ticks)break;//Exit when elapsed time reaches or exceeds the requested delay
		}  
	};
	OSSchedUnlock();			//Resume uC/OS scheduling 									    
}
//Delay for nms milliseconds
//nms: delay in milliseconds
void delay_ms(u16 nms)
{	
	if(OSRunning==OS_TRUE)//If the OS is running	    
	{		  
		if(nms>=fac_ms)//The requested delay exceeds the minimum uC/OS interval 
		{
   			OSTimeDly(nms/fac_ms);//Use the uC/OS delay
		}
		nms%=fac_ms;			//For intervals below the uC/OS resolution, use a busy-wait delay    
	}
	delay_us((u32)(nms*1000));	//Use a busy-wait delay 
}
#else//Without uC/OS
//Delay for nus microseconds
//nus: delay in microseconds		    								   
void delay_us(u32 nus)
{		
	u32 temp;	    	 
	SysTick->LOAD=nus*fac_us; //Load the interval	  		 
	SysTick->VAL=0x00;        //Clear the counter
	SysTick->CTRL=0x01 ;      //Start the countdown 	 
	do
	{
		temp=SysTick->CTRL;
	}
	while((temp&0x01)&&!(temp&(1<<16)));//Wait for the interval to elapse   
	SysTick->CTRL=0x00;       //Disable the counter
	SysTick->VAL =0X00;       //Clear the counter	 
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
	SysTick->LOAD=(u32)nms*fac_ms;//Load the interval into the 24-bit SysTick->LOAD register
	SysTick->VAL =0x00;           //Clear the counter
	SysTick->CTRL=0x01 ;          //Start the countdown  
	do
	{
		temp=SysTick->CTRL;
	}
	while((temp&0x01)&&!(temp&(1<<16)));//Wait for the interval to elapse   
	SysTick->CTRL=0x00;       //Disable the counter
	SysTick->VAL =0X00;       //Clear the counter	  	    
} 
#endif
			 



































