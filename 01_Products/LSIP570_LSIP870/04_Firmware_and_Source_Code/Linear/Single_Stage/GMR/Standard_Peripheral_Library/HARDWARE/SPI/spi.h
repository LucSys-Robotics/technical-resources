#ifndef __SPI_H
#define __SPI_H
#include "sys.h"
// Set the SPI bus speed 
#define SPI_SPEED_2   0
#define SPI_SPEED_8   1
#define SPI_SPEED_16  2
#define SPI_SPEED_256 3
						  	    													  
void SPIx_Init(void);			 //Initialize the SPI port
void SPIx_SetSpeed(u8 SpeedSet); //Set the SPI speed   
u8 SPIx_ReadWriteByte(u8 TxData);//Read/write one byte over SPI
		 
#endif

