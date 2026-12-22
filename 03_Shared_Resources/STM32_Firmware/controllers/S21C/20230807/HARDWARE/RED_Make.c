#include "RED_Make.h" 

void RedMake_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE); 

	//Infrared emitter output.
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0; //Port configuration
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;	//Push-pull output
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz; //50M
  GPIO_Init(GPIOA, &GPIO_InitStructure);	//Initialize GPIO with the specified parameters
	
	//Infrared emitter output.
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1; //Port configuration
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;	//Push-pull output
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz; //50M
  GPIO_Init(GPIOA, &GPIO_InitStructure);	//Initialize GPIO with the specified parameters

}

/**************************************************************************
Function: Infrared mission
Input   : none
Output  : none
Function: activate the infrared emitter.
Input: active duration.
Returns: none.
**************************************************************************/
void Red_1_ON_us(int time)
{
	RED_put_1=RED_ON;
	delay_us(time);
}
void Red_2_ON_us(int time)
{
	RED_put_2=RED_ON;
	delay_us(time);
}
void Red_3_ON_us(int time)
{
	RED_put_3=RED_ON;
	delay_us(time);
}
/**************************************************************************
Function: Infrared mission
Input   : none
Output  : none
Function: deactivate the infrared emitter.
Input: inactive duration.
Returns: none.
**************************************************************************/
void Red_1_OFF_us(int time)
{
	RED_put_1=!RED_ON;
	delay_us(time);
}
void Red_2_OFF_us(int time)
{
	RED_put_2=!RED_ON;
	delay_us(time);
}
void Red_3_OFF_us(int time)
{
	RED_put_3=!RED_ON;
	delay_us(time);
}

/**************************************************************************
Function: Infrared mission
Input   : none
Output  : none
Function: emit infrared cycles; 38 kHz is approximately 26.3158 us per cycle.
Input: number of cycles.
Returns: none.
**************************************************************************/
void Red_1_send_cycle_26us(int time)
{
	u8 i=0;
	for(i=0;i<time;i++)
	{
		Red_1_ON_us(13);
		Red_1_OFF_us(13);
	}
}
void Red_2_send_cycle_26us(int time)
{
	u8 i=0;
	for(i=0;i<time;i++)
	{
		Red_2_ON_us(13);
		Red_2_OFF_us(13);
	}
}void Red_3_send_cycle_26us(int time)
{
	u8 i=0;
	for(i=0;i<time;i++)
	{
		Red_3_ON_us(13);
		Red_3_OFF_us(13);
	}
}
