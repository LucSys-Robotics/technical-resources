#include "stm32f10x_gpio.h"
#include "stm32f10x_usart.h"

void USART1_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStrue; // Declare GPIO initialization structure
	USART_InitTypeDef USART_InitStrue; 
	NVIC_InitTypeDef NVIC_InitStrue; // Declare interrupt priority initialization structure
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE); // Enable GPIOA clock
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1,ENABLE); 
	
	GPIO_InitStrue.GPIO_Mode=GPIO_Mode_AF_PP; 
	GPIO_InitStrue.GPIO_Pin=GPIO_Pin_9; 
	GPIO_InitStrue.GPIO_Speed=GPIO_Speed_10MHz; 
  GPIO_Init(GPIOA,&GPIO_InitStrue); 
	
	GPIO_InitStrue.GPIO_Mode=GPIO_Mode_IN_FLOATING; 
	GPIO_InitStrue.GPIO_Pin=GPIO_Pin_10; 
	GPIO_InitStrue.GPIO_Speed=GPIO_Speed_10MHz; 
  GPIO_Init(GPIOA,&GPIO_InitStrue); 
	
	USART_InitStrue.USART_BaudRate=9600; // USART baud rate
	USART_InitStrue.USART_HardwareFlowControl=USART_HardwareFlowControl_None; // No hardware flow control
	USART_InitStrue.USART_Mode=USART_Mode_Tx|USART_Mode_Rx; 
	USART_InitStrue.USART_Parity=USART_Parity_No; // No parity
	USART_InitStrue.USART_StopBits=USART_StopBits_1; // One stop bit
	USART_InitStrue.USART_WordLength=USART_WordLength_8b; // 8 data bits
	USART_Init(USART1,&USART_InitStrue);// Initialize USART1
	
	USART_Cmd(USART1,ENABLE); // Enable USART1
	
	USART_ITConfig(USART1,USART_IT_RXNE,ENABLE); // Enable receive interrupt
	
	NVIC_InitStrue.NVIC_IRQChannel=USART1_IRQn; 
	NVIC_InitStrue.NVIC_IRQChannelCmd=ENABLE; // Enable interrupt
	NVIC_InitStrue.NVIC_IRQChannelPreemptionPriority=1; // Preemption priority 1; lower value means higher priority
	NVIC_InitStrue.NVIC_IRQChannelSubPriority=1; // Subpriority 1; lower value means higher priority
	NVIC_Init(&NVIC_InitStrue); 
}



void USART1_IRQHandler(void)
{
	  u8 Res; 
		if(USART_GetITStatus(USART1, USART_IT_RXNE)) 
		{
		 Res =USART_ReceiveData(USART1);	// Read received data
		 USART_SendData(USART1, Res);  
		 while(USART_GetFlagStatus(USART1, USART_FLAG_TC)!=SET); 
	   
		 
    } 
}

int main(void)
{	
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); 
	                                                
	                                                
	USART1_Init(); 
	while(1)
	{
	  
	}
}

