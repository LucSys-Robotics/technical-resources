#include "sys.h"
#include "usart.h"	  
////////////////////////////////////////////////////////////////////////////////// 	 
//Include the following header when using uC/OS
#if SYSTEM_SUPPORT_OS
#include "includes.h"					//uC/OS support	  
#endif  
 
//////////////////////////////////////////////////////////////////
//Support printf without selecting Use MicroLIB	  
#if 1
#pragma import(__use_no_semihosting)             
//Support functions required by the standard library                 
struct __FILE 
{ 
	int handle; 

}; 

FILE __stdout;       
//Define _sys_exit() to avoid semihosting    
void _sys_exit(int x) 
{ 
	x = x; 
} 
//Override fputc 
int fputc(int ch, FILE *f)
{      
	while((USART1->SR&0X40)==0);//Send in a loop until transmission finishes   
    USART1->DR = (u8) ch;      
	return ch;
}
#endif 

 
 
#if EN_USART1_RX   //If reception is enabled
//USART1 interrupt handler
//Read USARTx->SR to avoid unexpected errors   	
u8 USART_RX_BUF[USART_REC_LEN];     //Receive buffer, up to USART_REC_LEN bytes
//Receive status
//Bit 15: reception-complete flag
//Bit 14: 0x0D received
//Bits 13:0: number of valid bytes received
u16 USART_RX_STA=0;       //Receive-status flag	  
  
void uart_init(u32 bound){
  //Configure GPIO pins
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	 
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1|RCC_APB2Periph_GPIOA, ENABLE);	//Enable USART1 and GPIOA clocks
  
	//USART1_TX   GPIOA.9
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; //PA.9
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//Alternate-function push-pull output
  GPIO_Init(GPIOA, &GPIO_InitStructure);//Initialize GPIOA.9
   
  //Initialize USART1_RX on GPIOA.10
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;//PA10
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//Floating input
  GPIO_Init(GPIOA, &GPIO_InitStructure);//Initialize GPIOA.10  

  //Configure USART1 NVIC
  NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=3 ;//Preemption priority 3
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 3;		//Subpriority 3
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//Enable the IRQ channel
	NVIC_Init(&NVIC_InitStructure);	//Initialize interrupt-controller registers using the specified parameters
  
  //Configure USART initialization
	USART_InitStructure.USART_BaudRate = bound;//Serial baud rate
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//8-bit word length
	USART_InitStructure.USART_StopBits = USART_StopBits_1;//One stop bit
	USART_InitStructure.USART_Parity = USART_Parity_No;//No parity
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//No hardware flow control
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Transmit/receive mode

  USART_Init(USART1, &USART_InitStructure); //Initialize USART1
  USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);//Enable serial receive interrupts
  USART_Cmd(USART1, ENABLE);                    //Enable USART1 

}

void USART1_IRQHandler(void)                	//USART1 interrupt handler
	{
	u8 Res;
#if SYSTEM_SUPPORT_OS 		//Enable OS support when SYSTEM_SUPPORT_OS is true
	OSIntEnter();    
#endif
	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)  //Receive interrupt; data must end with 0x0D 0x0A
		{
		Res =USART_ReceiveData(USART1);	//Read the received data
		
		if((USART_RX_STA&0x8000)==0)//Reception incomplete
			{
			if(USART_RX_STA&0x4000)//0x0D received
				{
				if(Res!=0x0a)USART_RX_STA=0;//Receive error; restart
				else USART_RX_STA|=0x8000;	//Reception complete 
				}
			else //0x0D not yet received
				{	
				if(Res==0x0d)USART_RX_STA|=0x4000;
				else
					{
					USART_RX_BUF[USART_RX_STA&0X3FFF]=Res ;
					USART_RX_STA++;
					if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//Invalid receive data; restart reception	  
					}		 
				}
			}   		 
     } 
#if SYSTEM_SUPPORT_OS 	//Enable OS support when SYSTEM_SUPPORT_OS is true
	OSIntExit();  											 
#endif
} 
#endif	

