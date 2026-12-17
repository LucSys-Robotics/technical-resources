#include "usart.h"	  
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
//Support printf without selecting Use MicroLIB	  
#if 1
#pragma import(__use_no_semihosting)             
//Support functions required by the standard library                 
struct __FILE 
{ 
	int handle; 
	/* Whatever you require here. If the only file you are using is */ 
	/* standard output using printf() for debugging, no file handling */ 
	/* is required. */ 
}; 
/* FILE is typedef’ d in stdio.h. */ 
FILE __stdout;       
//Define _sys_exit() to avoid semihosting    
void _sys_exit(int x) 
{ 
	x = x; 
} 
//Override fputc 
int fputc(int ch, FILE *f)
{      
	
	while((USART1->SR&0X40)==0);//Flag_Show!=0 selects USART1   
	USART1->DR = (u8) ch;      

	return ch;
}
#endif 
//end
//////////////////////////////////////////////////////////////////
/**************************Implementation**********************************************
*Function: transmit one byte over USART1
*********************************************************************************/
void usart1_send(u8 data)
{
	USART1->DR = data;
	while((USART1->SR&0x40)==0);	
}
void uart_init(u32 pclk2,u32 bound)
{  	 
	float temp;
	u16 mantissa;
	u16 fraction;	   
	temp=(float)(pclk2*1000000)/(bound*16);//Calculate USARTDIV
	mantissa=temp;				 //Get the integer part
	fraction=(temp-mantissa)*16; //Get the fractional part	 
    mantissa<<=4;
	mantissa+=fraction; 
	RCC->APB2ENR|=1<<2;   //Enable the PORTA clock  
	RCC->APB2ENR|=1<<14;  //Enable the USART clock 
	GPIOA->CRH&=0XFFFFF00F;//Configure the I/O state
	GPIOA->CRH|=0X000008B0;//Configure the I/O state
		  
	RCC->APB2RSTR|=1<<14;   //Reset USART1
	RCC->APB2RSTR&=~(1<<14);//Release reset	   	   
	//Set the baud rate
 	USART1->BRR=mantissa; // Set the baud rate	 
	USART1->CR1|=0X200C;  //One stop bit, no parity

}
