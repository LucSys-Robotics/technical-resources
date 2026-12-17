#ifndef __USART_H
#define __USART_H
#include "stdio.h"	
#include "sys.h" 

#define USART_REC_LEN  			200  	//Maximum receive length: 200 bytes
#define EN_USART1_RX 			1		//Enable (1) or disable (0) USART1 reception
	  	
extern u8  USART_RX_BUF[USART_REC_LEN]; //Receive buffer, up to USART_REC_LEN bytes; final byte is a newline 
extern u16 USART_RX_STA;         		//Receive-status flag	
//Keep the following macro enabled for interrupt-driven serial reception
void uart_init(u32 bound);
#endif


