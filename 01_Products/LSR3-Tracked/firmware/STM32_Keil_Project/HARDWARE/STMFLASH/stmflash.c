#include "stmflash.h"
#include "delay.h"

#define FLASH_SAVE_ADDR  0X0800E000 	// Flash parameter address must be halfword-aligned and outside the program image
// Unlock STM32 Flash
void STMFLASH_Unlock(void)
{
  FLASH->KEYR=FLASH_KEY1;// Write unlock sequence
  FLASH->KEYR=FLASH_KEY2;
}
// Lock Flash
void STMFLASH_Lock(void)
{
  FLASH->CR|=1<<7;// Lock Flash
}
// Read Flash status
u8 STMFLASH_GetStatus(void)
{	
	u32 res;		
	res=FLASH->SR; 
	if(res&(1<<0))return 1;		    // Busy
	else if(res&(1<<2))return 2;	// Programming error
	else if(res&(1<<4))return 3;	// Write-protection error
	return 0;						// Operation complete
}
// Wait for operation to complete
// time: timeout duration
// Return operation status
u8 STMFLASH_WaitDone(u16 time)
{
	u8 res;
	do
	{
		res=STMFLASH_GetStatus();
		if(res!=1)break;// Exit when no longer busy
		delay_us(1);
		time--;
	 }while(time);
	 if(time==0)res=0xff;//TIMEOUT
	 return res;
}
// Erase page
// paddr: page address
// Return operation status
u8 STMFLASH_ErasePage(u32 paddr)
{
	u8 res=0;
	res=STMFLASH_WaitDone(0X5FFF);// Wait for previous Flash operation to finish
	if(res==0)
	{ 
		FLASH->CR|=1<<1;// Page erase
		FLASH->AR=paddr;// Set page address
		FLASH->CR|=1<<6;// Start erase
		res=STMFLASH_WaitDone(0X5FFF);// Wait for Flash operation to finish
		if(res!=1)// Not busy
		{
			FLASH->CR&=~(1<<1);// Clear page erase flag
		}
	}
	return res;
}
// Program halfword at specified Flash address
// faddr: halfword-aligned target address
// dat: value to write
// Return programming status
u8 STMFLASH_WriteHalfWord(u32 faddr, u16 dat)
{
	u8 res;	   	    
	res=STMFLASH_WaitDone(0XFF);	 
	if(res==0)//OK
	{
		FLASH->CR|=1<<0;// Enable programming
		*(vu16*)faddr=dat;// Write  data
		res=STMFLASH_WaitDone(0XFF);// Wait for operation to complete
		if(res!=1)// Operation succeeded
		{
			FLASH->CR&=~(1<<0);// Clear PG bit
		}
	} 
	return res;
} 
// Read a 16-bit halfword at specified address
// faddr: read address
// Return the data at the address
u16 STMFLASH_ReadHalfWord(u32 faddr)
{
	return *(vu16*)faddr; 
}
#if STM32_FLASH_WREN	// If writes are enabled
// Write without checking erase status
// WriteAddr: start address
// pBuffer: data pointer
// NumToWrite: number of halfwords
void STMFLASH_Write_NoCheck(u32 WriteAddr,u16 *pBuffer,u16 NumToWrite)   
{ 			 		 
	u16 i;
	for(i=0;i<NumToWrite;i++)
	{
		STMFLASH_WriteHalfWord(WriteAddr,pBuffer[i]);
	    WriteAddr+=2;// Increment address by two bytes
	}  
} 
// Write specified length at start address
// WriteAddr: halfword-aligned start address
// pBuffer: data pointer
// NumToWrite: number of 16-bit values
#if STM32_FLASH_SIZE<256
#define STM_SECTOR_SIZE 1024 // Bytes
#else 
#define STM_SECTOR_SIZE	2048
#endif		 
u16 STMFLASH_BUF[STM_SECTOR_SIZE/2];// Up to 2 KB
void STMFLASH_Write(u32 WriteAddr,u16 *pBuffer,u16 NumToWrite)	
{
	u32 secpos;	   // Sector address
	u16 secoff;	   // Sector offset in halfwords
	u16 secremain; // Remaining sector capacity in halfwords
 	u16 i;    
	u32 offaddr;   // Address relative to Flash base
	if(WriteAddr<STM32_FLASH_BASE||(WriteAddr>=(STM32_FLASH_BASE+1024*STM32_FLASH_SIZE)))return;// Invalid address
	STMFLASH_Unlock();						// Unlock Flash
	offaddr=WriteAddr-STM32_FLASH_BASE;		// Actual offset from Flash base
	secpos=offaddr/STM_SECTOR_SIZE;			
	secoff=(offaddr%STM_SECTOR_SIZE)/2;		// Offset in sector in halfwords
	secremain=STM_SECTOR_SIZE/2-secoff;		// Remaining sector capacity
	if(NumToWrite<=secremain)secremain=NumToWrite;// Limit length to sector capacity
	while(1) 
	{	
		STMFLASH_Read(secpos*STM_SECTOR_SIZE+STM32_FLASH_BASE,STMFLASH_BUF,STM_SECTOR_SIZE/2);// Read entire sector
		for(i=0;i<secremain;i++)// Check data
		{
			if(STMFLASH_BUF[secoff+i]!=0XFFFF)break;// Erase required
		}
		if(i<secremain)// Erase required
		{
			STMFLASH_ErasePage(secpos*STM_SECTOR_SIZE+STM32_FLASH_BASE);// Erase sector
			for(i=0;i<secremain;i++)// Copy values
			{
				STMFLASH_BUF[i+secoff]=pBuffer[i];	  
			}
			STMFLASH_Write_NoCheck(secpos*STM_SECTOR_SIZE+STM32_FLASH_BASE,STMFLASH_BUF,STM_SECTOR_SIZE/2);// Write entire sector
		}else STMFLASH_Write_NoCheck(WriteAddr,pBuffer,secremain);// Write directly to erased region
		if(NumToWrite==secremain)break;// Write complete
		else// More data remains
		{
			secpos++;				// Advance to next sector
			secoff=0;				// Reset sector offset
		   	pBuffer+=secremain;  	// Advance data pointer
			WriteAddr+=secremain*2;	// Advance write address by two bytes per halfword
		   	NumToWrite-=secremain;	// Decrease remaining halfword count
			if(NumToWrite>(STM_SECTOR_SIZE/2))secremain=STM_SECTOR_SIZE/2;// More than one sector remains
			else secremain=NumToWrite;// Remaining data fits in next sector
		}	 
	};	
	STMFLASH_Lock();// Lock Flash
}
#endif
// Read specified length from start address
// ReadAddr: start address
// pBuffer: data pointer
// NumToWrite: number of halfwords
void STMFLASH_Read(u32 ReadAddr,u16 *pBuffer,u16 NumToRead)   	
{
	u16 i;
	for(i=0;i<NumToRead;i++)
	{
		pBuffer[i]=STMFLASH_ReadHalfWord(ReadAddr);// Read two bytes
		ReadAddr+=2;// Advance by two bytes
	}
}

// Test helper
// WriteAddr: start address
// WriteData: value to write
void Test_Write(u32 WriteAddr,u16 WriteData)   	
{
	STMFLASH_Write(WriteAddr,&WriteData,1);// Write one halfword
}
 
/* Read stored controller parameters. */
void Flash_Read(void)
{
	STMFLASH_Read(FLASH_SAVE_ADDR,(u16*)PID_Parameter,10);
	if(PID_Parameter[0]==65535&&PID_Parameter[1]==65535&&PID_Parameter[2]==65535&&PID_Parameter[3]==65535)
	{
	Bluetooth_Velocity=30;
	Velocity_KP=12;
	Velocity_KI=12;
	}
  else
	{		
	Bluetooth_Velocity=(float)PID_Parameter[0];
	Velocity_KP=(float)PID_Parameter[1];
	Velocity_KI=(float)PID_Parameter[2];
	}
}	
/* Store controller parameters in Flash. */
void Flash_Write(void)
{
Flash_Parameter[0]=Bluetooth_Velocity;	// Store controller parameter (verify actual scaling in code)
Flash_Parameter[1]=Velocity_KP;	// Store controller parameter (verify actual scaling in code)
Flash_Parameter[2]=Velocity_KI;	// Store controller parameter (verify actual scaling in code)
STMFLASH_Write(FLASH_SAVE_ADDR,(u16*)Flash_Parameter,10);	
}	



