#include "sys.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
u8 Flag_Stop=1,delay_50,delay_flag;         //Stop flag and precise 50 ms timing flag
u8 system_start=0;                          //Alignment-check function flag
u8 tips_flag = 0;                           //OLED prompt-function flag
int Encoder;                                 //Encoder pulse count
int Moto;                                   //Motor PWM command	
int Voltage;                                //Battery-voltage sampling variables
float Angle_Balance;                        //Angular displacement sensor data

int offset = -765;  //Angle-sensor offset
u8 Angle_adjust = 0; //Flag for angle-sensor alignment mode
u8 flashflag=0; //Flag indicating that the offset must be written to flash

int main(void)
{ 
	Stm32_Clock_Init(9);            //Configure the system clock
	delay_init(72);                 //Initialize delays
	JTAG_Set(JTAG_SWD_DISABLE);     //Disable JTAG
	JTAG_Set(SWD_ENABLE);           //Enable SWD for debugging through the controller SWD connector
	LED_Init();                     //Initialize the LED hardware interface
	EXTI_Init();                    //Initialize keys using external interrupts
	OLED_Init();                    //Initialize the OLED
	uart_init(72,128000);           //Initialize USART1
  MiniBalance_PWM_Init(7199,0);   //Initialize 10 kHz motor PWM 
	Encoder_Init_TIM4();            //Initialize the encoder using the TIM2 encoder interface 
	Adc_Init();                     //Initialize analog sampling
	
	//Read flash; if no calibration is stored, enter angle-sensor alignment mode
//  Flash_Read();
	
	TIM2_Cap_Init(0xffff,8);        //PWM capture
	
	delay_ms(1000);
	delay_ms(1000);
	delay_ms(1000); //Wait for PWM-period capture
	
	Timer1_Init(199,7199);					//Initialize the timer interrupt 
	while(1)
		{
		   	oled_show();  						//Enable the display
				delay_flag=1;	            //Precise 80 ms interrupt timing flag		  
				while(delay_flag);        //Precise 80 ms interval to reduce the OLED refresh rate
				if(flashflag)Flash_Write(),flashflag=0; //Write the angle-sensor offset to flash
		} 
}
