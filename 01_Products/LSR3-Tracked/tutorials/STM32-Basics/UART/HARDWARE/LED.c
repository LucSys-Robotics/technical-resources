#include "led.h" 
#include "stm32f10x_gpio.h" 

// Initialize LED GPIO
void LED_Init(void)
{
	
	GPIO_InitTypeDef GPIO_InitStructure; // Declare GPIO initialization structure
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); // Enable GPIOA APB2 peripheral clock before GPIO use
	
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_4; // Pin 4
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP; // Push-pull output mode
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz; // 50 MHz GPIO output speed
	GPIO_Init(GPIOA, &GPIO_InitStructure); // Initialize PA4 using the GPIO structure
	
	GPIO_SetBits(GPIOA, GPIO_Pin_4); // Initialize PA4 high
}
