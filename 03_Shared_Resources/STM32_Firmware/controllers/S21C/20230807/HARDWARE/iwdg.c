#include "iwdg.h"

void IWDG_Init(u8 prer,u16 rlr) 
{	
 	IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);  //Enable writes to IWDG_PR and IWDG_RLR.
	
	IWDG_SetPrescaler(prer);  //Set the watchdog prescaler.
	
	IWDG_SetReload(rlr);  //Set the watchdog reload value.
	
	IWDG_Enable();  //Enable the independent watchdog.
	
	IWDG_ReloadCounter();  //Reload the watchdog counter from its reload register.
}
