#include "24l01.h"
#include "delay.h"
#include "spi.h"
const u8 TX_ADDRESS[TX_ADR_WIDTH]={0x34,0x43,0x10,0x10,0x01}; //Send the address
const u8 RX_ADDRESS[RX_ADR_WIDTH]={0x34,0x43,0x10,0x10,0x01}; //Send the address
							    
//Initialize the NRF24L01 I/O
void NRF24L01_Init(void)
{
  RCC->APB2ENR|=1<<2;    //Enable the PORTA clock 
	RCC->APB2ENR|=1<<3;    //Enable the PORTB clock 
	GPIOB->CRL&=0XFFFF0FFF;//PB3 output
	GPIOB->CRL|=0X00003000;//PB3 output  
	GPIOA->CRL&=0XFFFF00FF;//PA3 input
	GPIOA->CRL|=0X00008300;//PA2 output
	GPIOA->ODR|=1<<2;	   //Set PA2 high	
	GPIOB->ODR|=1<<3;	   //Set PB3 high	
	SPIx_Init();    //Initialize SPI
	NRF24L01_CE=0; 	//Enable NRF24L01
	NRF24L01_CSN=1;	//Deassert SPI chip select	  		 		  
}
//Check whether NRF24L01 is present
//Returns: 0 = success, 1 = failure	
u8 NRF24L01_Check(void)
{
	u8 buf[5]={0XA5,0XA5,0XA5,0XA5,0XA5};
	u8 i;
	SPIx_SetSpeed(SPI_SPEED_8); //SPI clock: 9 MHz (NRF24L01 maximum SPI clock: 10 MHz)   	 
	NRF24L01_Write_Buf(WRITE_REG2+TX_ADDR,buf,5);//Write a five-byte address	
	NRF24L01_Read_Buf(TX_ADDR,buf,5); //Read back the address  
	for(i=0;i<5;i++)if(buf[i]!=0XA5)break;	 							   
	if(i!=5)return 1;//NRF24L01 detection failed	
	return 0;		 //NRF24L01 detected
}	 	 
//Write an SPI register
//reg: register address
//value: value to write
u8 NRF24L01_Write_Reg(u8 reg,u8 value)
{
	u8 status;	
   	NRF24L01_CSN=0;                 //Enable SPI transfer
  	status =SPIx_ReadWriteByte(reg);//Send the register number 
  	SPIx_ReadWriteByte(value);      //Write the register value
  	NRF24L01_CSN=1;                 //Disable SPI transfer	   
  	return(status);       			//Return the status
}
//Read an SPI register
//reg: register to read
u8 NRF24L01_Read_Reg(u8 reg)
{
	u8 reg_val;	    
 	NRF24L01_CSN = 0;          //Enable SPI transfer		
  	SPIx_ReadWriteByte(reg);   //Send the register number
  	reg_val=SPIx_ReadWriteByte(0XFF);//Read the register contents
  	NRF24L01_CSN = 1;          //Disable SPI transfer		    
  	return(reg_val);           //Return the status
}	
//Read the specified number of bytes from the specified address
//reg: register address
//*pBuf: data pointer
//len: data length
//Return the status register value read in this transaction 
u8 NRF24L01_Read_Buf(u8 reg,u8 *pBuf,u8 len)
{
	u8 status,u8_ctr;	       
  	NRF24L01_CSN = 0;           //Enable SPI transfer
  	status=SPIx_ReadWriteByte(reg);//Send the register address and read the status   	   
 	for(u8_ctr=0;u8_ctr<len;u8_ctr++)pBuf[u8_ctr]=SPIx_ReadWriteByte(0XFF);//Read data
  	NRF24L01_CSN=1;       //Disable SPI transfer
  	return status;        //Return the status read
}
//Write the specified number of bytes at the specified address
//reg: register address
//*pBuf: data pointer
//len: data length
//Return the status register value read in this transaction
u8 NRF24L01_Write_Buf(u8 reg, u8 *pBuf, u8 len)
{
	u8 status,u8_ctr;	    
 	NRF24L01_CSN = 0;          //Enable SPI transfer
  	status = SPIx_ReadWriteByte(reg);//Send the register address and read the status
  	for(u8_ctr=0; u8_ctr<len; u8_ctr++)SPIx_ReadWriteByte(*pBuf++); //Write data	 
  	NRF24L01_CSN = 1;       //Disable SPI transfer
  	return status;          //Return the status read
}				   
//Start one NRF24L01 transmission
//txbuf: start address of transmit data
//Returns: transmission status
u8 NRF24L01_TxPacket(u8 *txbuf)
{
	u8 sta;
 	SPIx_SetSpeed(SPI_SPEED_8);//SPI clock: 9 MHz (NRF24L01 maximum SPI clock: 10 MHz)   
	NRF24L01_CE=0;
  	NRF24L01_Write_Buf(WR_TX_PLOAD,txbuf,TX_PLOAD_WIDTH);//Write 32 bytes to the TX buffer
 	NRF24L01_CE=1;//Start transmission	   
	while(NRF24L01_IRQ!=0);//Wait for transmission to finish
	sta=NRF24L01_Read_Reg(STATUS);  //Read the status register	   
	NRF24L01_Write_Reg(WRITE_REG2+STATUS,sta); //Clear the TX_DS or MAX_RT interrupt flag
	if(sta&MAX_TX)//Maximum retransmission count reached
	{
		NRF24L01_Write_Reg(FLUSH_TX,0xff);//Flush the TX FIFO 
		return MAX_TX; 
	}
	if(sta&TX_OK)//Transmission complete
	{
		return TX_OK;
	}
	return 0xff;//Transmission failed for another reason
}
//Start one NRF24L01 transmission
//txbuf: start address of transmit data
//Returns: 0 = reception complete; otherwise an error code
u8 NRF24L01_RxPacket(u8 *rxbuf)
{
	u8 sta;		    							   
	SPIx_SetSpeed(SPI_SPEED_8); //SPI clock: 9 MHz (NRF24L01 maximum SPI clock: 10 MHz)   
	sta=NRF24L01_Read_Reg(STATUS);  //Read the status register    	 
	NRF24L01_Write_Reg(WRITE_REG2+STATUS,sta); //Clear the TX_DS or MAX_RT interrupt flag
	if(sta&RX_OK)//Data received
	{
		NRF24L01_Read_Buf(RD_RX_PLOAD,rxbuf,RX_PLOAD_WIDTH);//Read data
		NRF24L01_Write_Reg(FLUSH_RX,0xff);//Flush the RX FIFO 
		return 0; 
	}	   
	return 1;//No data received
}					    
//Initialize NRF24L01 in RX mode
//Set the RX address, payload width, RF channel, bit rate and LNA HCURR
//Setting CE high enters RX mode and enables reception		   
void RX_Mode(void)
{
	NRF24L01_CE=0;	  
  	NRF24L01_Write_Buf(WRITE_REG2+RX_ADDR_P0,(u8*)RX_ADDRESS,RX_ADR_WIDTH);//Write the RX node address
	  
  	NRF24L01_Write_Reg(WRITE_REG2+EN_AA,0x01);    //Enable automatic acknowledgment on channel 0    
  	NRF24L01_Write_Reg(WRITE_REG2+EN_RXADDR,0x01);//Enable the receive address on channel 0  	 
  	NRF24L01_Write_Reg(WRITE_REG2+RF_CH,40);	     //Set the RF frequency		  
  	NRF24L01_Write_Reg(WRITE_REG2+RX_PW_P0,RX_PLOAD_WIDTH);//Select the channel 0 payload width 	    
  	NRF24L01_Write_Reg(WRITE_REG2+RF_SETUP,0x0f);//Set TX parameters: 0 dB gain, 2 Mbps, low-noise gain enabled   
  	NRF24L01_Write_Reg(WRITE_REG2+CONFIG, 0x0f);//Configure PWR_UP, EN_CRC, 16BIT_CRC and receive mode 
  	NRF24L01_CE = 1; //Set CE high to enter receive mode 
}						 
//Initialize NRF24L01 in TX mode
//Set the TX address and payload width, RX auto-acknowledge address, transmit data, RF channel, bit rate and LNA HCURR
//Enable PWR_UP and CRC
//Setting CE high enters RX mode and enables reception		   
//Hold CE high for more than 10 us to start transmission	 
void TX_Mode(void)
{														 
	NRF24L01_CE=0;	    
  	NRF24L01_Write_Buf(WRITE_REG2+TX_ADDR,(u8*)TX_ADDRESS,TX_ADR_WIDTH);//Write the TX node address 
  	NRF24L01_Write_Buf(WRITE_REG2+RX_ADDR_P0,(u8*)RX_ADDRESS,RX_ADR_WIDTH); //Set the TX node address for acknowledgment	  

  	NRF24L01_Write_Reg(WRITE_REG2+EN_AA,0x01);     //Enable automatic acknowledgment on channel 0    
  	NRF24L01_Write_Reg(WRITE_REG2+EN_RXADDR,0x01); //Enable the receive address on channel 0  
  	NRF24L01_Write_Reg(WRITE_REG2+SETUP_RETR,0x1a);//Automatic retransmission interval: 500 us + 86 us; maximum 10 retries
  	NRF24L01_Write_Reg(WRITE_REG2+RF_CH,40);       //Set RF channel 40
  	NRF24L01_Write_Reg(WRITE_REG2+RF_SETUP,0x0f);  //Set TX parameters: 0 dB gain, 2 Mbps, low-noise gain enabled   
  	NRF24L01_Write_Reg(WRITE_REG2+CONFIG,0x0e);    //Configure PWR_UP, EN_CRC, 16BIT_CRC and receive mode; enable all interrupts
	NRF24L01_CE=1;//Hold CE high; transmission starts after 10 us
}		  

/**************************************************************************
Function: wireless-module self-test
Parameters: none
Returns: none
**************************************************************************/
void NRF24L01_FindMyself(void)
{
		while(NRF24L01_Check())//NRF24L01 not detected
	{
		LED=!LED;//Blink DS0
		delay_ms(100); 
	}
	printf("24L01 Ready!");
}

