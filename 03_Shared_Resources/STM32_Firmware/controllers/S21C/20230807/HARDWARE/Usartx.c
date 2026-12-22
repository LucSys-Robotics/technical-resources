#include "Usartx.h" 

/**************************************************************************
Function: Serial port 1 initialization
Input   : none
Output  : none
Function: initialize USART1.
Inputs: none.
Returns: none.
**************************************************************************/
void uart1_init(u32 bound)
{  	 
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	 //Enable the gpio clock
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE); //Enable the Usart clock

	//USART_TX  
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9; //PA9
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	 //Reuse push-pull output
	GPIO_Init(GPIOA, &GPIO_InitStructure);  
	
  //USART_RX	  
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;//PA10
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; //Input mode; see the configured GPIO_Mode value.
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
  //UsartNVIC configuration
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	//Preempt priority
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=1 ;
	//Subpriority
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
	//Enable the IRQ channel
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
	//Initialize the NVIC with the specified parameters.	
	NVIC_Init(&NVIC_InitStructure);	
	
  //USART initialization.
	USART_InitStructure.USART_BaudRate = bound; //Port rate
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format
	USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit
	USART_InitStructure.USART_Parity = USART_Parity_No; //No parity.
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode
	USART_Init(USART1, &USART_InitStructure); //Initialize serial port 1
	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts
	USART_Cmd(USART1, ENABLE);                     //Enable serial port 1
}

/**************************************************************************
Function: Serial port 3 initialization
Input   : none
Output  : none
Function: initialize USART3.
Inputs: none.
Returns: none.
**************************************************************************/
void uart3_init(u32 bound)
{  	 
  GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);	 //Enable the gpio clock
  RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE); //Enable the Usart clock
	
	//USART_TX  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10; //C10
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//Reuse push-pull output
  GPIO_Init(GPIOB, &GPIO_InitStructure); 
  
  //USART_RX	  
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11; //PC11
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU; //Pull up input
  GPIO_Init(GPIOB, &GPIO_InitStructure);
	
  //UsartNVIC configuration
  NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	//Preempt priority
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;
	//Preempt priority
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;		
	//Enable the IRQ channel	
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
  //Initialize the VIC register with the specified parameters 
	//Initialize the NVIC with the specified parameters.		
	NVIC_Init(&NVIC_InitStructure);
	
  //USART initialization.
	USART_InitStructure.USART_BaudRate = bound; //Port rate
	USART_InitStructure.USART_WordLength = USART_WordLength_8b; //The word length is 8 bit data format
	USART_InitStructure.USART_StopBits = USART_StopBits_1; //A stop bit
	USART_InitStructure.USART_Parity = USART_Parity_No; //No parity.
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None; //No hardware data flow control
	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//Sending and receiving mode
  USART_Init(USART3, &USART_InitStructure);      //Initialize serial port 3
	
  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE); //Open the serial port to accept interrupts
  USART_Cmd(USART3, ENABLE);                     //Enable serial port 3 
}

/**************************************************************************
Function: Serial port 1 sends data
Input   : The data to send
Output  : none
Function: transmit data through USART1.
Input: data to transmit.
Returns: none.
**************************************************************************/
void usart1_send(u8 data)
{
	USART1->DR = data;
	while((USART1->SR&0x40)==0);	
}
/**************************************************************************
Function: Serial port 3 sends data
Input   : The data to send
Output  : none
Function: transmit data through USART3.
Input: data to transmit.
Returns: none.
**************************************************************************/
void usart3_send(u8 data)
{
	USART3->DR = data;
	while((USART3->SR&0x40)==0);	
}
