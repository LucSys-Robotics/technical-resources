/*
 * stm32flash.c
 *
 *  Created on: 2022-07-11
 *      Author: lf
 */

#include "stm32flash.h"
#define FLASH_SAVE_ADDR  0X0800FE00 	//Flash storage address must be even and greater than the program flash size plus 0x08000000

u16 Angle_Parameter[10];
u16 Flash_Parameter[10];

//Unlock STM32 flash
void STMFLASH_Unlock(void)
{
  FLASH->KEYR=FLASH_FOR_KEY1;//Write the unlock sequence
  FLASH->KEYR=FLASH_FOR_KEY2;
}
//Lock flash
void STMFLASH_Lock(void)
{
  FLASH->CR|=1<<7;//Lock
}
//Read flash status
u8 STMFLASH_GetStatus(void)
{
	u32 res;
	res=FLASH->SR;
	if(res&(1<<0))return 1;		    //Busy
	else if(res&(1<<2))return 2;	//Programming error
	else if(res&(1<<4))return 3;	//Write-protection error
	return 0;						//Operation complete
}
//Wait for the operation to finish
//time: delay duration
//Returns: status
u8 STMFLASH_WaitDone(u16 time)
{
	u8 res;
	do
	{
		res=STMFLASH_GetStatus();
		if(res!=1)break;//Not busy; return immediately
		delay_us(1);
		time--;
	 }while(time);
	 if(time==0)res=0xff;//TIMEOUT
	 return res;
}
//Erase a page
//paddr: page address
//Returns: operation status
u8 STMFLASH_ErasePage(u32 paddr)
{
	u8 res=0;
	res=STMFLASH_WaitDone(0X5FFF);//Wait for the preceding operation to finish, more than 20 ms
	if(res==0)
	{
		FLASH->CR|=1<<1;//Page erase
		FLASH->AR=paddr;//Set the page address
		FLASH->CR|=1<<6;//Start erasing
		res=STMFLASH_WaitDone(0X5FFF);//Wait for completion, more than 20 ms
		if(res!=1)//Not busy
		{
			FLASH->CR&=~(1<<1);//Clear the page-erase flag
		}
	}
	return res;
}
//Write a halfword at the specified flash address
//faddr: address; must be aligned to two bytes
//dat: data to write
//Returns: write status
u8 STMFLASH_WriteHalfWord(u32 faddr, u16 dat)
{
	u8 res;
	res=STMFLASH_WaitDone(0XFF);
	if(res==0)//OK
	{
		FLASH->CR|=1<<0;//Enable programming
		*(vu16*)faddr=dat;//Write data
		res=STMFLASH_WaitDone(0XFF);//Wait for the operation to finish
		if(res!=1)//Operation successful
		{
			FLASH->CR&=~(1<<0);//Clear PG
		}
	}
	return res;
}
//Read a 16-bit halfword from the specified address
//faddr: read address
//Returns: data read
u16 STMFLASH_ReadHalfWord(u32 faddr)
{
	return *(vu16*)faddr;
}
#if STM32_FLASH_WREN	//If writes are enabled
//Write without checking
//WriteAddr: starting address
//pBuffer: data pointer
//NumToWrite: number of 16-bit halfwords
void STMFLASH_Write_NoCheck(u32 WriteAddr,u16 *pBuffer,u16 NumToWrite)
{
	u16 i;
	for(i=0;i<NumToWrite;i++)
	{
		STMFLASH_WriteHalfWord(WriteAddr,pBuffer[i]);
	    WriteAddr+=2;//Increment the address by two
	}
}
//Write the specified length from the specified address
//WriteAddr: starting address; must be aligned to two bytes
//pBuffer: data pointer
//NumToWrite: number of 16-bit halfwords to write
#if STM32_FLASH_SIZE<256
#define STM_SECTOR_SIZE 1024 //Bytes
#else
#define STM_SECTOR_SIZE	2048
#endif
u16 STMFLASH_BUF[STM_SECTOR_SIZE/2];//Maximum 2 KB
void STMFLASH_Write(u32 WriteAddr,u16 *pBuffer,u16 NumToWrite)
{
	u32 secpos;	   //Sector address
	u16 secoff;	   //Offset within the sector in 16-bit words
	u16 secremain; //Remaining sector space in 16-bit words
 	u16 i;
	u32 offaddr;   //Address relative to 0x08000000
	if(WriteAddr<STM32_FLASH_BASE||(WriteAddr>=(STM32_FLASH_BASE+1024*STM32_FLASH_SIZE)))return;//Invalid address
	STMFLASH_Unlock();						//Unlock
	offaddr=WriteAddr-STM32_FLASH_BASE;		//Actual offset address
	secpos=offaddr/STM_SECTOR_SIZE;			//Sector index: 0-127 for STM32F103RBT6
	secoff=(offaddr%STM_SECTOR_SIZE)/2;		//Offset within the sector in two-byte units
	secremain=STM_SECTOR_SIZE/2-secoff;		//Remaining sector capacity
	if(NumToWrite<=secremain)secremain=NumToWrite;//Do not exceed the sector boundary
	while(1)
	{
		STMFLASH_Read(secpos*STM_SECTOR_SIZE+STM32_FLASH_BASE,STMFLASH_BUF,STM_SECTOR_SIZE/2);//Read the entire sector
		for(i=0;i<secremain;i++)//Verify data
		{
			if(STMFLASH_BUF[secoff+i]!=0XFFFF)break;//Erase required
		}
		if(i<secremain)//Erase required
		{
			STMFLASH_ErasePage(secpos*STM_SECTOR_SIZE+STM32_FLASH_BASE);//Erase this sector
			for(i=0;i<secremain;i++)//Copy
			{
				STMFLASH_BUF[i+secoff]=pBuffer[i];
			}
			STMFLASH_Write_NoCheck(secpos*STM_SECTOR_SIZE+STM32_FLASH_BASE,STMFLASH_BUF,STM_SECTOR_SIZE/2);//Write the entire sector
		}else STMFLASH_Write_NoCheck(WriteAddr,pBuffer,secremain);//For erased storage, write directly into the remaining sector space
		if(NumToWrite==secremain)break;//Write complete
		else//Write incomplete
		{
			secpos++;				//Advance to the next sector
			secoff=0;				//Reset the offset to zero
		   	pBuffer+=secremain;  	//Advance the pointer
			WriteAddr+=secremain*2;	//Advance the byte address by twice the 16-bit word count
		   	NumToWrite-=secremain;	//Decrease the remaining halfword count
			if(NumToWrite>(STM_SECTOR_SIZE/2))secremain=STM_SECTOR_SIZE/2;//The next sector cannot hold all remaining data
			else secremain=NumToWrite;//The next sector can hold all remaining data
		}
	};
	STMFLASH_Lock();//Lock
}
#endif
//Read the specified length from the specified address
//ReadAddr: starting address
//pBuffer: data pointer
//NumToWrite: number of 16-bit halfwords
void STMFLASH_Read(u32 ReadAddr,u16 *pBuffer,u16 NumToRead)
{
	u16 i;
	for(i=0;i<NumToRead;i++)
	{
		pBuffer[i]=STMFLASH_ReadHalfWord(ReadAddr);//Read two bytes
		ReadAddr+=2;//Advance by two bytes
	}
}

//////////////////////////////////////////For testing///////////////////////////////////////////
//WriteAddr: starting address
//WriteData: data to write
void Test_Write(u32 WriteAddr,u16 WriteData)
{
	STMFLASH_Write(WriteAddr,&WriteData,1);//Write one word
}



void Flash_Read(void)
{
	STMFLASH_Read(FLASH_SAVE_ADDR,(u16*)Angle_Parameter,10);

	//No data stored in flash; use defaults
	if(Angle_Parameter[0]==0xffff&&Angle_Parameter[1]==0xffff)
	{
		//No calibration in flash; enter angle-sensor alignment mode
		Angle_adjust = 1;
	}

	//If flash contains data, read it
  else
	{
	    //Read the stored offset from flash
	    if(Angle_Parameter[1]==1)
	    {
	    	offset = Angle_Parameter[0];
	    }
	    else
	    {
	    	offset = -Angle_Parameter[0];
	    }


		printf("read:%.2d\r\n",offset);

	}
}

void Flash_Write(void)
{
	u16 temp;
	//Write the offset
	if(offset<0) temp = -offset,Flash_Parameter[1]=0;
	else temp = (u16)offset,Flash_Parameter[1]=1;

	Flash_Parameter[0]=temp;

	STMFLASH_Write(FLASH_SAVE_ADDR,(u16*)Flash_Parameter,10);
	printf("write:%.2d\r\n",temp);
}











