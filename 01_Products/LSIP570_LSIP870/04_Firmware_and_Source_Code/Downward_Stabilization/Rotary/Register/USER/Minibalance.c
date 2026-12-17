#include "sys.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
u8 Flag_Stop=1,delay_50,delay_flag;         //Stop flag and precise 50 ms timing flag
int Encoder,Position_Zero=10000;            //Encoder pulse count
int Moto;                                   //Motor PWM command	
int Voltage;                                //Battery-voltage sampling variables
float Angle_Balance;                        //Angular displacement sensor data
float Balance_KP=50,Balance_KD=244,Position_KP=25,Position_KD=600;  //PID coefficients
float Menu=1,Amplitude1=1,Amplitude2=10,Amplitude3=1,Amplitude4=10; //PID tuning parameters
int main(void)
{ 
	Stm32_Clock_Init(9);            //Configure the system clock
	delay_init(72);                 //Initialize delays
	JTAG_Set(JTAG_SWD_DISABLE);     //Disable JTAG
	JTAG_Set(SWD_ENABLE);           //Enable SWD for debugging through the controller SWD connector
	delay_ms(1000);                 //Delay startup until the system settles
	delay_ms(1000);                 //Delay startup for 2 s until the system settles
	LED_Init();                     //Initialize the LED hardware interface
	EXTI_Init();                    //Initialize keys using external interrupts
	OLED_Init();                    //Initialize the OLED
	uart_init(72,128000);           //Initialize USART1
  MiniBalance_PWM_Init(7199,0);   //Initialize 10 kHz motor PWM 
	Encoder_Init_TIM4();            //Initialize the encoder using the TIM2 encoder interface 
	Angle_Adc_Init();               //Initialize analog sampling for the angle sensor
	Baterry_Adc_Init();             //Initialize analog battery-voltage sampling
	Timer1_Init(49,7199);           //Initialize the timer interrupt 
	while(1)
		{      
				DataScope();	            //PC telemetry
				delay_flag=1;	            //Precise 50 ms interrupt timing flag
				oled_show();              //Enable the display	  	
				while(delay_flag);        //Precise 50 ms transmission interval required by the PC waveform viewer   							
		} 
}
