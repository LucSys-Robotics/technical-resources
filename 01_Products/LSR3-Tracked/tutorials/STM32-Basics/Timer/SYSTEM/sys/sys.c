#include "sys.h"

// Inline assembly is not supported in this Thumb configuration
// Use the following assembly routine to execute WFI
void WFI_SET(void)
{
	__ASM volatile("wfi");		  
}
// Disable all interrupts
void INTX_DISABLE(void)
{		  
	__ASM volatile("cpsid i");
}
// Enable all interrupts
void INTX_ENABLE(void)
{
	__ASM volatile("cpsie i");		  
}
// Set stack pointer
// addr: stack pointer address
__asm void MSR_MSP(u32 addr) 
{
    MSR MSP, r0 			//set Main Stack value
    BX r14
}
