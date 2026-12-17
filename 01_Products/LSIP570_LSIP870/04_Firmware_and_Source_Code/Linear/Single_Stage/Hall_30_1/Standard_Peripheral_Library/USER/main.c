/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update：2021-12-09

All rights reserved
***********************************************/
#include "stm32f10x.h"
#include "sys.h"
#include "control.h"

/*
 * These variables are accessed by the main loop and interrupts and must be volatile
 * volatile tells the compiler that an interrupt may change the variable at any time; reread it on every access
 */
volatile u8 Flag_Stop=1,delay_50,delay_flag; //Stop flag and precise 50 ms timing flag
volatile u8 Start_Stop_Request=0;            //Start/stop request from the User key
u8 system_start=0;                          //Alignment-check function flag
u8 tips_flag = 0;                           //OLED prompt-function flag
volatile int Encoder=0;                     //Current encoder position
volatile int Position_Zero=(int)ENCODER_START_COUNT; //Position-loop target
int Moto;                                   //Motor PWM command	
volatile int Voltage;                       //Battery-voltage ADC sample
volatile float Angle_Balance;               //Angle-sensor ADC sample

/* Preserve the PID values used by this application; encoder positions and distances are scaled separately in control.h */
//volatile float Balance_KP=BALANCE_KP_DEFAULT;
//volatile float Balance_KD=BALANCE_KD_DEFAULT;
//volatile float Position_KP=POSITION_KP_DEFAULT;
//volatile float Position_KD=POSITION_KD_DEFAULT;
volatile float Balance_KP=475;
volatile float Balance_KD=640;
/* Normal balance position-loop gains displayed on the OLED and adjusted with the keys */
volatile float Position_KP=15;
volatile float Position_KD=220;
float Menu=1,Amplitude1=5,Amplitude2=20,Amplitude3=1,Amplitude4=10; //PID tuning parameters
int main(void)
{
  JTAG_Set(JTAG_SWD_DISABLE);                     //Disable JTAG to allow OLED operation
	JTAG_Set(SWD_ENABLE);                           //Enable the SWD debug interface
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2); //Interrupt priority group 2
	delay_init();                   //Initialize delays
	delay_ms(1000);                 //Delay startup until the system settles
	delay_ms(1000);                 //Delay startup for 2 s until the system settles
  LED_Init();                     //Initialize the LED hardware interface
	MiniBalance_EXTI_Init();        //Initialize keys using external interrupts
	OLED_Init();                    //Initialize the OLED
	uart_init(128000);              //Initialize USART1
  MiniBalance_PWM_Init(7199,0);   //Initialize 10 kHz motor PWM 
	Encoder_Init_TIM4();            //Initialize the encoder using the TIM4 encoder interface 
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

