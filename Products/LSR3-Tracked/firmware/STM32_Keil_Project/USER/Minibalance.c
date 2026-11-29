#include "sys.h"
  /* Documentation maintained by LucSys Robotics. */

u8 Flag_Way=0,Flag_Show=0,Flag_Stop=1,Flag_Next;                 // Stop and display flags; stopped and display enabled at startup
int Encoder_Left,Encoder_Right;             // Left and right encoder pulse counts
int Encoder_A_EXTI,Flag_Direction;  
int Encoder_Temp;
float Velocity,Velocity_Set,Turn,Angle_Set;
int Motor_A,Motor_B,Servo,Target_A,Target_B;  // Motor and servo control variables
int Voltage;                                // Battery voltage sampling variables
float Show_Data_Mb;                         // Global variable for display data
u8 delay_50,delay_flag; 										// Delay variables
float Velocity_KP=62,Velocity_KI=62;	       // Speed controller gain variables
int PS2_LX=128,PS2_LY=128,PS2_RX=128,PS2_RY=128,PS2_KEY;     // PS2 remote control variables
u16 ADV[128]={0};              
u8 Bluetooth_Velocity=30,APP_RX;                 // Bluetooth speed setting and received app byte
u8 CCD_Zhongzhi,CCD_Yuzhi,PID_Send,Flash_Send;   // Linear CCD and Flash-related variables
int Sensor_Left,Sensor_Middle,Sensor_Right,Sensor;// Inductive line-following variables
u16 PID_Parameter[10],Flash_Parameter[10];  // Flash parameter arrays
int main(void)
{ 
	Stm32_Clock_Init(9);            // Configure system clock
	delay_init(72);                 // Initialize delay routines
	JTAG_Set(JTAG_SWD_DISABLE);     // Disable JTAG/SWD as configured
	LED_Init();                     // Initialize LED hardware interface
	KEY_Init();                     // Initialize user button
	OLED_Init();                    // Initialize OLED
	Encoder_Init_TIM2();            // Initialize encoder interface
	Encoder_Init_TIM3();            // Initialize encoder
	EXTI_Init();                    // External interrupt
	while(select())	{	}	            // Select operating mode
	delay_ms(300);                  // Startup delay
	uart_init(72,128000);           // Initialize USART1
  Motor_PWM_Init(7199,0);  				// Initialize 10 kHz motor PWM
	Adc_Init();                     // Initialize battery voltage ADC
	uart3_init(36,9600); 						// Initialize USART3 for Bluetooth
	 if(Flag_Way==1)
	{
		PS2_Init();											// Initialize PS2 gamepad
		PS2_SetInit();									// Configure PS2 controller mode and mode lock
	}
	else if(Flag_Way==2)ccd_Init();  // Initialize CCD sensor
	else if(Flag_Way==3)ele_Init();  // Initialize inductive sensor
	Flash_Read();	                   // Read controller parameters
	Timer_Init(49,7199);             // Initialize timer interrupt
	while(1)
		{     
			   if(Flag_Way==1)
			   {
						PS2_LX=PS2_AnologData(PSS_LX);    // Read PS2 controller data
						PS2_LY=PS2_AnologData(PSS_LY);
						PS2_RX=PS2_AnologData(PSS_RX);
						PS2_RY=PS2_AnologData(PSS_RY);
						PS2_KEY=PS2_DataKey();	
			   }
				 	if(Flash_Send==1)        // Save controller parameters to Flash on app request
					{
          	Flash_Write();	
						Flash_Send=0;	
					}	
					if(Flag_Show==0)         // Enable app telemetry and OLED display
					{
  						APP_Show();	
							oled_show();          // Refresh OLED display
					}
					else                      // PC waveform mode requires strict timing; disable app telemetry and OLED updates
					{
				      DataScope();          // Send PC waveform data
					}	
				  delay_flag=1;	
					delay_50=0;
	 	    	while(delay_flag);	     // 50 ms delay using timer interrupt
	}
}
