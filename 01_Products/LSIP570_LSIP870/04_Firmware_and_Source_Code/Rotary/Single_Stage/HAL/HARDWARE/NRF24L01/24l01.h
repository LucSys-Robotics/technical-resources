#ifndef __24L01_H
#define __24L01_H	 		  
#include "sys.h"   
  
//////////////////////////////////////////////////////////////////////////////////////////////////////////
//NRF24L01 register commands
#define READ_REG2        0x00  //Read configuration register; low five bits contain the address
#define WRITE_REG2       0x20  //Write configuration register; low five bits contain the address
#define RD_RX_PLOAD     0x61  //Read RX payload, 1-32 bytes
#define WR_TX_PLOAD     0xA0  //Write TX payload, 1-32 bytes
#define FLUSH_TX        0xE1  //Flush TX FIFO in transmit mode
#define FLUSH_RX        0xE2  //Flush RX FIFO in receive mode
#define REUSE_TX_PL     0xE3  //Reuse the previous payload; continuously transmit it while CE is high
#define NOP             0xFF  //No operation; can read the status register	 
//SPI/NRF24L01 register addresses
#define CONFIG          0x00  //Configuration: bit 0 RX=1/TX=0; bit 1 power selection; bit 2 CRC mode; bit 3 CRC enable
                              //Interrupt enables: bit 4 MAX_RT, bit 5 TX_DS, bit 6 RX_DR
#define EN_AA           0x01  //Enable auto-acknowledgment; bits 0-5 correspond to channels 0-5
#define EN_RXADDR       0x02  //Enable receive addresses; bits 0-5 correspond to channels 0-5
#define SETUP_AW        0x03  //Address width for all channels; bits 1:0: 00 = 3 bytes, 01 = 4 bytes, 02 = 5 bytes
#define SETUP_RETR      0x04  //Automatic retries: bits 3:0 retry count; bits 7:4 retry delay, 250*x+86 us
#define RF_CH           0x05  //RF channel: bits 6:0 select the channel frequency
#define RF_SETUP        0x06  //RF setup: bit 3 rate (0=1 Mbps, 1=2 Mbps); bits 2:1 transmit power; bit 0 LNA gain
#define STATUS          0x07  //Status: bit 0 TX FIFO full; bits 3:1 received channel number (maximum 6); bit 4 maximum retries reached
                              //Bit 5 transmission-complete interrupt; bit 6 received-data interrupt
#define MAX_TX  	0x10  //Maximum-retry interrupt
#define TX_OK   	0x20  //TX-complete interrupt
#define RX_OK   	0x40  //RX-data interrupt

#define OBSERVE_TX      0x08  //Transmit observation: bits 7:4 lost-packet count; bits 3:0 retry count
#define CD              0x09  //Carrier detection: bit 0
#define RX_ADDR_P0      0x0A  //Channel 0 receive address, up to five bytes, least significant byte first
#define RX_ADDR_P1      0x0B  //Channel 1 receive address, up to five bytes, least significant byte first
#define RX_ADDR_P2      0x0C  //Channel 2 receive address: configure the low byte; upper bytes must match RX_ADDR_P1[39:8]
#define RX_ADDR_P3      0x0D  //Channel 3 receive address: configure the low byte; upper bytes must match RX_ADDR_P1[39:8]
#define RX_ADDR_P4      0x0E  //Channel 4 receive address: configure the low byte; upper bytes must match RX_ADDR_P1[39:8]
#define RX_ADDR_P5      0x0F  //Channel 5 receive address: configure the low byte; upper bytes must match RX_ADDR_P1[39:8]
#define TX_ADDR         0x10  //Transmit address, least significant byte first; RX_ADDR_P0 must match in ShockBurst mode
#define RX_PW_P0        0x11  //Channel 0 receive payload width: 1-32 bytes; zero is invalid
#define RX_PW_P1        0x12  //Channel 1 receive payload width: 1-32 bytes; zero is invalid
#define RX_PW_P2        0x13  //Channel 2 receive payload width: 1-32 bytes; zero is invalid
#define RX_PW_P3        0x14  //Channel 3 receive payload width: 1-32 bytes; zero is invalid
#define RX_PW_P4        0x15  //Channel 4 receive payload width: 1-32 bytes; zero is invalid
#define RX_PW_P5        0x16  //Channel 5 receive payload width: 1-32 bytes; zero is invalid
#define FIFO_STATUS     0x17  //FIFO status: bit 0 RX empty, bit 1 RX full, bits 2-3 reserved
                              //Bit 4 TX empty, bit 5 TX full, bit 6 reuse last payload (1=yes, 0=no)
//////////////////////////////////////////////////////////////////////////////////////////////////////////
//NRF24L01 control signals
#define NRF24L01_CE   PBout(3) //NRF24L01 chip-enable signal
#define NRF24L01_CSN  PAout(2) //SPI chip-select signal	   
#define NRF24L01_IRQ  PAin(3)  //IRQ input to the host
//NRF24L01 transmit/receive payload width
#define TX_ADR_WIDTH    5   //5-byte address width
#define RX_ADR_WIDTH    5   //5-byte address width
#define TX_PLOAD_WIDTH  32  //20-byte payload width
#define RX_PLOAD_WIDTH  32  //20-byte payload width
									   	   
void NRF24L01(void);
void NRF24L01_Init(void);//Initialize
void RX_Mode(void);//Configure receive mode
void TX_Mode(void);//Configure transmit mode
u8 NRF24L01_Write_Buf(u8 reg, u8 *pBuf, u8 u8s);//Write the data buffer
u8 NRF24L01_Read_Buf(u8 reg, u8 *pBuf, u8 u8s);//Read the data buffer		  
u8 NRF24L01_Read_Reg(u8 reg);			//Read a register
u8 NRF24L01_Write_Reg(u8 reg, u8 value);//Write a register
u8 NRF24L01_Check(void);//Check whether NRF24L01 is present
u8 NRF24L01_TxPacket(u8 *txbuf);//Transmit one packet
u8 NRF24L01_RxPacket(u8 *rxbuf);//Receive one packet
void NRF24L01_FindMyself(void);
#endif





