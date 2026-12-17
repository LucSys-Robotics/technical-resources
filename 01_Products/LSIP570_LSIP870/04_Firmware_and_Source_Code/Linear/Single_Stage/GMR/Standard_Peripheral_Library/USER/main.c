/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update£º2021-12-09

All rights reserved
***********************************************/
#include "stm32f10x.h"
#include "sys.h"
u8 Flag_Stop=1,delay_50,delay_flag;         //Stop flag and precise 50 ms timing flag
int Encoder,Position_Zero=10000;            //Encoder pulse count
int Moto;                                   //Motor PWM command	
int Voltage;                                //Battery-voltage sampling variables
float Angle_Balance;                        //Angular displacement sensor data
float Balance_KP=400,Balance_KD=400,Position_KP=20,Position_KD=300;  //PID coefficients
float Menu=1,Amplitude1=5,Amplitude2=20,Amplitude3=1,Amplitude4=10; //PID tuning parameters

int offset = 0;  //Angle-sensor offset
u8 Angle_adjust = 0; //Flag for angle-sensor alignment mode
u8 flashflag=0; //Flag indicating that the offset must be written to flash

int main(void)
{
  JTAG_Set(JTAG_SWD_DISABLE);                    //Disable JTAG to allow OLED operation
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
	Adc_Init();                     //Initialize analog sampling
	
	//Read flash; if no calibration is stored, enter angle-sensor alignment mode
  Flash_Read();
	
	TIM2_Cap_Init(0xffff,8);        //PWM capture
	delay_ms(1000);
	Timer1_Init(49,7199);           //Initialize the timer interrupt 
  while(1)
	{
		DataScope();	            //PC telemetry
		oled_show();  						//Enable the display
		delay_flag=1;	            //Precise 50 ms interrupt timing flag		  
		while(delay_flag);        //Precise 50 ms transmission interval required by the PC waveform viewer
		
		if(flashflag)Flash_Write(),flashflag=0; //Write the angle-sensor offset to flash
	}
}

