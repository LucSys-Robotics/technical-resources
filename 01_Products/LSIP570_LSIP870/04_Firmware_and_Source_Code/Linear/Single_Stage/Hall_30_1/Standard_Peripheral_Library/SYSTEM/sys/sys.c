#include "sys.h"

//THUMB instructions do not support inline assembly here
//Use the following implementation to execute WFI  
void WFI_SET(void)
{
	__ASM volatile("wfi");		  
}
//Disable all interrupts
void INTX_DISABLE(void)
{		  
	__ASM volatile("cpsid i");
}
//Enable all interrupts
void INTX_ENABLE(void)
{
	__ASM volatile("cpsie i");		  
}
//Set the stack-top address
//addr: stack-top address
__asm void MSR_MSP(u32 addr) 
{
    MSR MSP, r0 			//set Main Stack value
    BX r14
}

void JTAG_Set(u8 mode)
{
	u32 temp;
	temp=mode;
	temp<<=25;
	RCC->APB2ENR|=1<<0;     //Enable the alternate-function clock	   
	AFIO->MAPR&=0XF8FFFFFF; //Clear MAPR bits 26:24
	AFIO->MAPR|=temp;       //Set JTAG mode
} 

