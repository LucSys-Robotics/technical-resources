#include "sys.h"

//Use separate assembly functions for Thumb instructions.
//Execute WFI using the assembly function below.  
void WFI_SET(void)
{
	__ASM volatile("wfi");		  
}
//Disable all interrupts.
void INTX_DISABLE(void)
{		  
	__ASM volatile("cpsid i");
}
//Enable all interrupts.
void INTX_ENABLE(void)
{
	__ASM volatile("cpsie i");		  
}
//Set the main stack pointer.
//addr: initial stack pointer.
__asm void MSR_MSP(u32 addr) 
{
    MSR MSP, r0 			//set Main Stack value
    BX r14
}

//System-clock initialization.
//pll: multiplication factor, from 2 to 16.		 
//void Stm32_Clock_Init(u8 PLL)
//{
//	unsigned char temp=0;   
//	MYRCC_DeInit(); // Reset and configure the vector table.
// 	RCC->CR|=0x00010000; // Enable HSE.
//	while(!(RCC->CR>>17)); // Wait for the external oscillator.
//	RCC->CFGR=0X00000400; //APB1=DIV2;APB2=DIV1;AHB=DIV1;
//	PLL-=2; // Remove the encoding offset of two.
//	RCC->CFGR|=PLL<<18; // Set PLL multiplication, 2-16.
//	RCC->CFGR|=1<<16;	  //PLLSRC ON 
//	FLASH->ACR|=0x32; // Two Flash wait states.

//	RCC->CR|=0x01000000;  //PLLON
//	while(!(RCC->CR>>25)); // Wait for PLL lock.
//	RCC->CFGR|=0x00000002; // Select PLL as the system clock.	 
//	while(temp!=0x02) // Wait for the system-clock switch to complete.
//	{   
//		temp=RCC->CFGR>>2;
//		temp&=0x03;
//	}    
//}	
void JTAG_Set(u8 mode)
{
	u32 temp;
	temp=mode;
	temp<<=25;
	RCC->APB2ENR|=1<<0;     //Enable the alternate-function clock.	   
	AFIO->MAPR&=0XF8FFFFFF; //Clear MAPR bits 26:24.
	AFIO->MAPR|=temp;       //Set the JTAG mode.
} 

