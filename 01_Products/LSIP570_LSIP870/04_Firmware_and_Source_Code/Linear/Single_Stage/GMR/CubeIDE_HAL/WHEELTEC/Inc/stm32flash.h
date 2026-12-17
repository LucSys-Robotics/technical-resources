#ifndef __STMFLASH_H__
#define __STMFLASH_H__
#include "main.h"


//////////////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////////////////////////////////
//Configure as required for the application
#define STM32_FLASH_SIZE 	64 	 			//Selected STM32 flash capacity in KB
#define STM32_FLASH_WREN 	1              		//Enable flash writes: 0 = disabled, 1 = enabled
//////////////////////////////////////////////////////////////////////////////////////////////////////

//Flash base address
#define STM32_FLASH_BASE 0x08000000 			//STM32 flash base address
//Flash unlock keys
#define FLASH_FOR_KEY1               0X45670123
#define FLASH_FOR_KEY2               0XCDEF89AB
void STMFLASH_Unlock(void);					  	//Unlock flash
void STMFLASH_Lock(void);					  	//Lock flash
u8 STMFLASH_GetStatus(void);				  	//Read status
u8 STMFLASH_WaitDone(u16 time);				  	//Wait for the operation to finish
u8 STMFLASH_ErasePage(u32 paddr);			  	//Erase a page
u8 STMFLASH_WriteHalfWord(u32 faddr, u16 dat);	//Write a halfword
u16 STMFLASH_ReadHalfWord(u32 faddr);		  	//Read a halfword
void STMFLASH_WriteLenByte(u32 WriteAddr,u32 DataToWrite,u16 Len);	//Write the specified length from the specified address
u32 STMFLASH_ReadLenByte(u32 ReadAddr,u16 Len);						//Read the specified length from the specified address
void STMFLASH_Write(u32 WriteAddr,u16 *pBuffer,u16 NumToWrite);		//Write the specified length from the specified address
void STMFLASH_Read(u32 ReadAddr,u16 *pBuffer,u16 NumToRead);   		//Read the specified length from the specified address

//Test write
void Test_Write(u32 WriteAddr,u16 WriteData);

void Flash_Read(void);
void Flash_Write(void);
#endif

















