
#include "usart3.h"
u8 Usart3_Receive;

/* Configure USART3 for Bluetooth communication. */
void uart3_init(u32 pclk2,u32 bound)
{  	 
	float temp;
	u16 mantissa;
	u16 fraction;	   
	temp=(float)(pclk2*1000000)/(bound*16);// Calculate USARTDIV
	mantissa=temp;				 // Extract integer part
	fraction=(temp-mantissa)*16; // Extract fractional part
  mantissa<<=4;
	mantissa+=fraction; 
	RCC->APB2ENR|=1<<3;   // Enable GPIOB clock
	RCC->APB1ENR|=1<<18;  // Enable USART clock
	GPIOB->CRH&=0XFFFF00FF; 
	GPIOB->CRH|=0X00008B00;// Configure GPIO mode
	GPIOB->ODR|=1<<10;	  
	RCC->APB1RSTR|=1<<18;   // Reset USART peripheral
	RCC->APB1RSTR&=~(1<<18);// Release reset
	// Set baud rate
 	USART3->BRR=mantissa; // Set baud rate
	USART3->CR1|=0X200C;  // One stop bit, no parity
	// Enable receive interrupt
	USART3->CR1|=1<<8;    // Enable parity-error interrupt
	USART3->CR1|=1<<5;    // Enable RXNE interrupt
	MY_NVIC_Init(0,0,USART3_IRQn,2);// Priority group 2
}

/* Parse received direction bytes and parameter frames. */
void USART3_IRQHandler(void)
{	
		if(USART3->SR&(1<<5))// Received data
	{	  
			static u8 Flag_PID,i,j,Receive[50];
			static float Data;
  	  Usart3_Receive=USART3->DR; 
			APP_RX=Usart3_Receive;
			if(Usart3_Receive>=0x41&&Usart3_Receive<=0x48)  
			Flag_Direction=Usart3_Receive-0x40;
			else 	if(Usart3_Receive<10)  
			Flag_Direction=Usart3_Receive;	
			else 	if(Usart3_Receive==0X5A)  
			Flag_Direction=0;	
			
				// App parameter communication
		if(Usart3_Receive==0x7B) Flag_PID=1;   // App parameter frame start
		if(Usart3_Receive==0x7D) Flag_PID=2;   // App parameter frame end

		 if(Flag_PID==1)  // Collect data
		 {
			Receive[i]=Usart3_Receive;
			i++;
		 }
		 if(Flag_PID==2)  // Parse data
		 {
					 if(Receive[3]==0x50) 	 PID_Send=1;
					 else  if(Receive[3]==0x57) 	 Flash_Send=1;
					 else  if(Receive[1]!=0x23) 
					 {								
						for(j=i;j>=4;j--)
						{
						  Data+=(Receive[j-1]-48)*pow(10,i-j);
						}
						switch(Receive[1])
						 {
							 case 0x30:  Bluetooth_Velocity=Data;break;
							 case 0x31:  Velocity_KP=Data;break;
							 case 0x32:  Velocity_KI=Data;break;
							 case 0x33:  break;
							 case 0x34:  break;
							 case 0x35:  break;
							 case 0x36:  break;
							 case 0x37:  break; // Reserved
							 case 0x38:  break; // Reserved
						 }
					 }				 
					 Flag_PID=0;// Clear related flags
					 i=0;
					 j=0;
					 Data=0;
					 memset(Receive, 0, sizeof(u8)*50);// Clear array
		 } 	 			
	}  											 
} 


