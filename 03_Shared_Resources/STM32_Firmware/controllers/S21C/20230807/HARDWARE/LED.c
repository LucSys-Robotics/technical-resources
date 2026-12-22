#include "led.h" 

//Initialize the LED GPIO.
void LED_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure; //GPIO initialization structure.
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE); //Enable the GPIO clock before using the port; the peripheral is on APB2.
	
	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_10; 
	GPIO_InitStructure.GPIO_Mode=GPIO_Mode_Out_PP; //Push-pull output mode.
	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz; //GPIO output speed: 50 MHz.
	GPIO_Init(GPIOA, &GPIO_InitStructure); //Initialize the GPIO using the configuration above.
	
	GPIO_SetBits(GPIOA, GPIO_Pin_0|GPIO_Pin_1|GPIO_Pin_10); 
}

void LED_Cotrol(float vx, float vz)
{
	if(vx!=0 || vz!=0)
	{
		LED1=0;
		if(vx>=0) LED2=0;
		else      LED2=1;
		
		if(vz>=0) LED3=0;
		else      LED3=1;
		
	}
	else
	{
		LED1=1;
	}
}
