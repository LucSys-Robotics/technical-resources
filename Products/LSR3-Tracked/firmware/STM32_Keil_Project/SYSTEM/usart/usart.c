#include "usart.h"	  
// Retarget printf without selecting MicroLIB
#if 1
#pragma import(__use_no_semihosting)             
// Support functions required by the standard library
struct __FILE 
{ 
	int handle; 
	/* Whatever you require here. If the only file you are using is */ 
	/* standard output using printf() for debugging, no file handling */ 
	/* is required. */ 
}; 
/* FILE is typedef’ d in stdio.h. */ 
FILE __stdout;       
// Define _sys_exit to avoid semihosting
_sys_exit(int x) 
{ 
	x = x; 
} 
// Retarget fputc
int fputc(int ch, FILE *f)
{ 
  if(Flag_Show==0)	
	{
	while((USART3->SR&0X40)==0);//    
	USART3->DR = (u8) ch;    
	}
	  if(Flag_Show==1)	
	{
	while((USART1->SR&0X40)==0);
	USART1->DR = (u8) ch;    
	}
	
	return ch;
}
#endif 
//end
//////////////////////////////////////////////////////////////////
 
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
	temp=(float)(pclk2*1000000)/(bound*16);// Calculate USARTDIV
	mantissa=temp;				 // Extract integer part
	fraction=(temp-mantissa)*16; // Extract fractional part
    mantissa<<=4;
	mantissa+=fraction; 
	RCC->APB2ENR|=1<<2;   // Enable GPIOA clock
	RCC->APB2ENR|=1<<14;  // Enable USART clock
	GPIOA->CRH&=0XFFFFF00F;// Configure GPIO mode
	GPIOA->CRH|=0X000008B0;// Configure GPIO mode
		  
	RCC->APB2RSTR|=1<<14;   // Reset USART peripheral
	RCC->APB2RSTR&=~(1<<14);// Release reset
	// Set baud rate
 	USART1->BRR=mantissa; // Set baud rate
	USART1->CR1|=0X200C;  // One stop bit, no parity

}
