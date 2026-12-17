
#include "usart3.h"
u8 Usart3_Receive;
 u8 mode_data[8];
 u8 six_data_stop[3]={0X59,0X59,0X59};  //Stop data sampling
 u8 six_data_start[3]={0X58,0X58,0X58};  //Start data sampling

/**************************************************************************
Function: initialize USART3
Parameters: pclk2 = PCLK2 frequency in MHz; bound = baud rate
Returns: none
**************************************************************************/
void uart3_init(u32 pclk2,u32 bound)
{  	 
	float temp;
	u16 mantissa;
	u16 fraction;	   
	temp=(float)(pclk2*1000000)/(bound*16);//Calculate USARTDIV
	mantissa=temp;				 //Get the integer part
	fraction=(temp-mantissa)*16; //Get the fractional part	 
  mantissa<<=4;
	mantissa+=fraction; 
	RCC->APB2ENR|=1<<3;   //Enable the PORTB clock  
	RCC->APB1ENR|=1<<18;  //Enable the USART clock 
	GPIOB->CRH&=0XFFFF00FF; 
	GPIOB->CRH|=0X00008B00;//Configure the I/O state
	GPIOB->ODR|=1<<10;	  
	RCC->APB1RSTR|=1<<18;   //Reset USART1
	RCC->APB1RSTR&=~(1<<18);//Release reset	   	   
	//Set the baud rate
 	USART3->BRR=mantissa; // Set the baud rate	 
	USART3->CR1|=0X200C;  //One stop bit, no parity
	//Enable receive interrupts
	USART3->CR1|=1<<8;    //Enable parity-error interrupts
	USART3->CR1|=1<<5;    //Enable receive-buffer-not-empty interrupts	    	
	MY_NVIC_Init(2,1,USART3_IRQn,2);//Priority group 2, lowest priority 
}

/**************************************************************************
Function: USART3 receive interrupt
Parameters: none
Returns: none
**************************************************************************/
void USART3_IRQHandler(void)
{	
	if(USART3->SR&(1<<5))//Data received
	{	  
	 static	int uart_receive=0;//Bluetooth receive variables
	 uart_receive=USART3->DR; 
	 mode_data[0]=uart_receive;
//			if(mode_data[0]==six_data_start[0]			&&mode_data[1]==six_data_start[1]			&&mode_data[2]==six_data_start[2]			)
//		{	
//			Flag_Stop=0; // Triple-click low-speed mode: stop the motor
//			mode_data[0]=0;	mode_data[1]=0;	mode_data[2]=0;	
//		}
//			if(mode_data[0]==six_data_stop[0]			&&mode_data[1]==six_data_stop[1]			&&mode_data[2]==six_data_stop[2]			)
//		{	
//			Flag_Stop=1; // Triple-click high-speed mode: start the motor
//			mode_data[0]=0;	mode_data[1]=0;	mode_data[2]=0;	
//		}
	
		
		
//	  if(uart_receive>10) // MiniBalanceV3.5 commands A-H have hexadecimal values greater than 10
//    {			
//			if(uart_receive==0x5A) Flag_Qian=0,Flag_Hou=0,Flag_Left=0,Flag_Right=0; // Brake
//			else if(uart_receive==0x41) Flag_Qian=1,Flag_Hou=0,Flag_Left=0,Flag_Right=0; // Forward
//			else if(uart_receive==0x45) Flag_Qian=0,Flag_Hou=1,Flag_Left=0,Flag_Right=0; // Reverse
//			else if(uart_receive==0x42||uart_receive==0x43||uart_receive==0x44)	
//														Flag_Qian=0,Flag_Hou=0,Flag_Left=0,Flag_Right=1;  // Left
//			else if(uart_receive==0x46||uart_receive==0x47||uart_receive==0x48) // Right
//														Flag_Qian=0,Flag_Hou=0,Flag_Left=1,Flag_Right=0;
//			else Flag_Qian=0,Flag_Hou=0,Flag_Left=0,Flag_Right=0; // Brake
//  	}
//		if(uart_receive<10) // Alternative MiniBalanceV1.0 commands have hexadecimal values below 10
//		{			
//			Flag_sudu=1; // Select high-speed mode
//			if(uart_receive==0x00) Flag_Qian=0,Flag_Hou=0,Flag_Left=0,Flag_Right=0; // Brake
//			else if(uart_receive==0x01) Flag_Qian=1,Flag_Hou=0,Flag_Left=0,Flag_Right=0; // Forward
//			else if(uart_receive==0x05) Flag_Qian=0,Flag_Hou=1,Flag_Left=0,Flag_Right=0; // Reverse
//			else if(uart_receive==0x02||uart_receive==0x03||uart_receive==0x04)	
//														Flag_Qian=0,Flag_Hou=0,Flag_Left=0,Flag_Right=1;  // Left
//			else if(uart_receive==0x06||uart_receive==0x07||uart_receive==0x08) // Right
//														Flag_Qian=0,Flag_Hou=0,Flag_Left=1,Flag_Right=0;
//			else Flag_Qian=0,Flag_Hou=0,Flag_Left=0,Flag_Right=0; // Brake
//  	}	
		mode_data[2]=mode_data[1];
		mode_data[1]=mode_data[0];
	}  											 
} 


