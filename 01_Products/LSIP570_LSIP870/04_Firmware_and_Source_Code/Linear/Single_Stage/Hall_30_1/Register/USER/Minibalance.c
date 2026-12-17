#include "sys.h"
#include "control.h"

volatile u8 Flag_Stop=1, delay_50=0, delay_flag=0;
volatile u8 Start_Stop_Request=0;
u8 system_start=0, tips_flag=0;
volatile int Encoder=0, Position_Zero=(int)ENCODER_START_COUNT;
int Moto=0;
volatile int Voltage=0;
volatile float Angle_Balance=0.0f;
/* Match the reference main.c runtime gains (475/640), not its unused defaults. */
volatile float Balance_KP=475.0f, Balance_KD=640.0f;
volatile float Position_KP=15.0f, Position_KD=220.0f;
float Menu=1, Amplitude1=5, Amplitude2=20, Amplitude3=1, Amplitude4=10;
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
	Adc_Init();                     //Initialize analog sampling for the angle sensor
	Timer1_Init(49,7199);           //Initialize the timer interrupt 
	while(1)
		{      
				DataScope();	            //PC telemetry
		   	Tips();                   //OLED display and prompts
				delay_flag=1;	            //Precise 50 ms interrupt timing flag		  
				while(delay_flag);        //Precise 50 ms transmission interval required by the PC waveform viewer
		} 
}
