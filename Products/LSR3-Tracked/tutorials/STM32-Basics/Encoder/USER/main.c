#include "ENCODER.h"
#include "usart.h"   				
#include "delay.h"

int main(void)
{
	delay_init();
	uart_init(9600);
	Encoder_Init_TIM4(0xffff,0);
  while(1)
	{		 
		delay_ms(200); // Read encoder count every 200 ms as a speed proxy
		               // Use a periodic interrupt for more consistent speed sampling
    printf("Encoder=%d\r\n", Read_Encoder_TIM4());
	}
}
