#include "sys.h"
#include "usart.h"	  
////////////////////////////////////////////////////////////////////////////////// 	 
// Include the header below when using uC/OS
#if SYSTEM_SUPPORT_OS
#include "includes.h"					// Used with uC/OS
#endif  
 
//////////////////////////////////////////////////////////////////
// Retarget printf without selecting MicroLIB
#if 1
#pragma import(__use_no_semihosting)             
// Support functions required by the standard library
struct __FILE 
{ 
	int handle; 

}; 

FILE __stdout;       
// Define _sys_exit to avoid semihosting
void _sys_exit(int x) 
{ 
	x = x; 
} 
// Retarget fputc
int fputc(int ch, FILE *f)
{      
	while((USART1->SR&0X40)==0);// Transmit until complete
    USART1->DR = (u8) ch;      
	return ch;
}
#endif 

 
 
#if EN_USART1_RX   // If receive is enabled
// USART1 interrupt service routine

u8 USART_RX_BUF[USART_REC_LEN];     // Receive buffer of up to USART_REC_LEN bytes
// Receive state
// Bit 15: receive complete
// Bit 14: carriage return received
// Bits 13:0: number of valid received bytes
u16 USART_RX_STA=0;       // Receive status flag
  
void uart_init(u32 bound){
  // Configure GPIO
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	 
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1|RCC_APB2Periph_GPIOA, ENABLE);	// Enable USART1 and GPIOA clocks
  
	//USART1_TX   GPIOA.9
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; //PA.9
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	// Alternate-function push-pull output
  GPIO_Init(GPIOA, &GPIO_InitStructure);// Initialize PA9
   
  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;//PA10
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;// Floating input
  GPIO_Init(GPIOA, &GPIO_InitStructure);// Initialize PA10

  // Configure USART1 NVIC
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=3 ;// Preemption priority 3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;		// Subpriority 3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			// Enable IRQ channel
	NVIC_Init(&NVIC_InitStructure);	// Initialize NVIC with specified parameters
  
   // USART initialization settings

	USART_InitStructure.USART_BaudRate = bound;// USART baud rate
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;// 8 data bits
	USART_InitStructure.USART_StopBits = USART_StopBits_1;// One stop bit
	USART_InitStructure.USART_Parity = USART_Parity_No;// No parity
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;// No hardware flow control
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	// Transmit and receive mode

  USART_Init(USART1, &USART_InitStructure); // Initialize USART1
  USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);// Enable USART receive interrupt
  USART_Cmd(USART1, ENABLE);                    // Enable USART1

}

void USART1_IRQHandler(void)                	// USART1 interrupt service routine
	{
	u8 Res;
#if SYSTEM_SUPPORT_OS 		// Enable OS support when SYSTEM_SUPPORT_OS is true
	OSIntEnter();    
#endif
	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)  // Receive interrupt; frames terminate with CR LF
		{
		Res =USART_ReceiveData(USART1);	// Read received data
		
		if((USART_RX_STA&0x8000)==0)// Receive not complete
			{
			if(USART_RX_STA&0x4000)// Received carriage return
				{
				if(Res!=0x0a)USART_RX_STA=0;// Receive error; restart reception
				else USART_RX_STA|=0x8000;	// Receive complete
				}
			else // Carriage return not yet received
				{	
				if(Res==0x0d)USART_RX_STA|=0x4000;
				else
					{
					USART_RX_BUF[USART_RX_STA&0X3FFF]=Res ;
					USART_RX_STA++;
					if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;// Receive error; restart reception
					}		 
				}
			}   		 
     } 
#if SYSTEM_SUPPORT_OS 	// Enable OS support when SYSTEM_SUPPORT_OS is true
	OSIntExit();  											 
#endif
} 
#endif	

