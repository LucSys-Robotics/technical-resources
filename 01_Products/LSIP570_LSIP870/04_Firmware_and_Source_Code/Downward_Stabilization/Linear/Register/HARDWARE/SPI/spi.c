#include "spi.h"
//Initialize SPI in master mode for SD Card/W25X16/NRF24L01/JF24C access							  
//Initialize the SPI port
//This initializes SPI1
void SPIx_Init(void)
{	 
	RCC->APB2ENR|=1<<2;       //Enable the PORTA clock 	 
	RCC->APB2ENR|=1<<12;      //Enable the SPI1 clock 
		   
	//Initialize the SPI pins
	GPIOA->CRL&=0X000FFFFF; 
	GPIOA->CRL|=0XBBB00000;//PA5/6/7 alternate function 	    
	GPIOA->ODR|=0X7<<5;    //PA5/6/7 pull-ups
		
	SPI1->CR1|=0<<10;//Full-duplex mode	
	SPI1->CR1|=1<<9; //Software NSS management
	SPI1->CR1|=1<<8;  

	SPI1->CR1|=1<<2; //SPI master
	SPI1->CR1|=0<<11;//8-bit data format	
	//For NRF24L01, set CPHA=0 and CPOL=0
	SPI1->CR1|=0<<1; //CPOL=0: SCK is high in idle mode 
	//SPI1->CR1|=1<<1; // SCK high in idle mode, CPOL=1			   
	SPI1->CR1|=0<<0; //First falling clock edge, CPHA=1 and CPOL=1	   
	SPI1->CR1|=7<<3; //Fsck=Fcpu/256
	SPI1->CR1|=0<<7; //MSBfirst   
	SPI1->CR1|=1<<6; //Enable the SPI device
	SPIx_ReadWriteByte(0xff);//Start transmission		 
}   
//Set the SPI clock rate
//SpeedSet:
//SPI_SPEED_2: divide by 2 (36 MHz SPI at 72 MHz system clock)
//SPI_SPEED_8: divide by 8 (9 MHz SPI at 72 MHz system clock)
//SPI_SPEED_16: divide by 16 (4.5 MHz SPI at 72 MHz system clock)
//SPI_SPEED_256: divide by 256 (281.25 kHz SPI at 72 MHz system clock)
void SPIx_SetSpeed(u8 SpeedSet)
{
	SPI1->CR1&=0XFFC7;//Fsck=Fcpu/256
	if(SpeedSet==SPI_SPEED_2)//Divide by 2
	{
		SPI1->CR1|=0<<3;//Fsck=Fpclk/2=36Mhz	
	}else if(SpeedSet==SPI_SPEED_8)//Divide by 8 
	{
		SPI1->CR1|=2<<3;//Fsck=Fpclk/8=9Mhz	
	}else if(SpeedSet==SPI_SPEED_16)//Divide by 16
	{
		SPI1->CR1|=3<<3;//Fsck=Fpclk/16=4.5Mhz
	}else			 	 //Divide by 256
	{
		SPI1->CR1|=7<<3; //Fsck=Fpclk/256=281.25 kHz, low-speed mode
	}
	SPI1->CR1|=1<<6; //Enable the SPI device	  
} 
//Read/write one byte over SPIx
//TxData: byte to write
//Returns: byte read
u8 SPIx_ReadWriteByte(u8 TxData)
{		
	u8 retry=0;				 
	while((SPI1->SR&1<<1)==0)//Wait for the transmit buffer to become empty	
	{
		retry++;
		if(retry>200)return 0;
	}			  
	SPI1->DR=TxData;	 	  //Send one byte 
	retry=0;
	while((SPI1->SR&1<<0)==0) //Wait for one byte to be received  
	{
		retry++;
		if(retry>200)return 0;
	}	  						    
	return SPI1->DR;          //Return received data				    
}






























