#include "control.h"	
  /* Documentation maintained by LucSys Robotics. */
#define T 0.156f
#define L 0.1445f
#define K 311.4f
u8 Flag_Target;
int Voltage_Temp,Voltage_Count,Voltage_All,sum;
/* Calculate left and right differential drive targets. */
void Kinematic_Analysis(float velocity,float turn)
{
		Target_A=(velocity+turn)*1.0; 
		Target_B=(velocity-turn);      // Differential track-speed target
}
/* Timer ISR; alternate sensor acquisition and speed-control updates. */
void TIM1_UP_IRQHandler(void)  
{    
	if(TIM1->SR&0X0001)// Timer interrupt
	{   
		  TIM1->SR&=~(1<<0);                                       							// Clear timer interrupt flag
		  Flag_Target=!Flag_Target;
		  if(delay_flag==1)
			 {
				 if(++delay_50==10)	 delay_50=0,delay_flag=0;                      // Provide a 50 ms delay for the main loop
			 }
				 if(Flag_Target==1)                                                  
				{
					 Key();                                       // Scan button state to change operating status
					 if(Flag_Way==2)
					 {	 
								RD_TSL();                           		 // Read linear CCD samples
						 	  Find_CCD_Zhongzhi();			          		 // Extract line center
					 }
					 if(Flag_Way==3)		
					 {
					 			Sensor_Left=Get_Adc(3);                // Sample left inductive sensor
								Sensor_Right=Get_Adc(8);               // Sample right inductive sensor
								Sensor_Middle=Get_Adc(2);              // Sample center inductive sensor
					  	  sum=Sensor_Left*1+Sensor_Middle*100+Sensor_Right*199;  // Normalize sensor values
								Sensor=sum/(Sensor_Left+Sensor_Middle+Sensor_Right);   // Calculate deviation
					 }						 
				}
				 if(Flag_Target==0) 
			 { 
						Encoder_Left=Read_Encoder(2);                                       // Read encoders first to preserve the count-based speed sampling interval
						Encoder_Right=-Read_Encoder(3);                                      // Read encoder count
						Get_RC();
						Kinematic_Analysis(Velocity,Turn);     															// Calculate chassis kinematics
						if(Turn_Off(Voltage)==0)                              							 // If no stop condition is active
						{
							Motor_A=Incremental_PI_A(Encoder_Left,Target_A);                   // Compute motor A PWM using closed-loop speed control
							Motor_B=Incremental_PI_B(Encoder_Right,Target_B);                  // Compute motor B PWM using closed-loop speed control
							Xianfu_Pwm();                                                      // Limit PWM magnitude
							Set_Pwm(-Motor_A,-Motor_B,Servo);                                 	 // Write PWM registers
						}
						else
						Set_Pwm(0,0,SERVO_INIT);                                 						 // Write PWM registers
						Voltage_Temp=Get_battery_volt();		                                 // Read battery voltage
						Voltage_Count++;                                                     // Sample averaging counter
						Voltage_All+=Voltage_Temp;                                           // Accumulate samples
						if(Voltage_Count==100) Voltage=Voltage_All/100,Voltage_All=0,Voltage_Count=0;// Calculate mean
			 }   
					 if(Flag_Show==0)				Led_Flash(100);
					 else if(Flag_Show==1)	Led_Flash(0);
	}		 
} 


/* Write motor PWM compare registers; servo output is disabled. */
void Set_Pwm(int motor_a,int motor_b,int servo)
{
// In line-following mode, permit forward motor rotation only (disabled code)
//			{
//			  if(motor_a>0)motor_a=0;
//				if(motor_b>0)motor_b=0;
//			}
    	if(motor_a<0)			PWMA2=7200,PWMA1=7200+motor_a;
			else 	            PWMA1=7200,PWMA2=7200-motor_a;
		
		  if(motor_b<0)			PWMB2=7200,PWMB1=7200+motor_b;
			else 	            PWMB1=7200,PWMB2=7200-motor_b;
     //SERVO=servo;	
}

/* Clamp motor commands to the configured PWM limit. */
void Xianfu_Pwm(void)
{	
	  int Amplitude=6900;    // Full PWM range is 7200; limit command to 6900
    if(Motor_A<-Amplitude) Motor_A=-Amplitude;	
		if(Motor_A>Amplitude)  Motor_A=Amplitude;	
	  if(Motor_B<-Amplitude) Motor_B=-Amplitude;	
		if(Motor_B>Amplitude)  Motor_B=Amplitude;		


}
/* Handle single and long user-button presses. */
void Key(void)
{	
	u8 tmp,tmp2;
	tmp=click(); 
	if(tmp==1)Flag_Stop=!Flag_Stop;// Single press toggles motor enable
	// Double press toggles display mode (disabled code)
	tmp2=Long_Press();          
  if(tmp2==1)Flag_Show=!Flag_Show;// Toggle display mode
}

/* Return nonzero when voltage is below the threshold or motors are disabled. */
u8 Turn_Off( int voltage)
{
	    u8 temp;
			if(voltage<740||Flag_Stop==1)// Disable motors below 7.4 V
			{	                                                
      temp=1;                                            
      }
			else
      temp=0;
      return temp;			
}
/* Return integer absolute value. */
int myabs(int a)
{ 		   
	  int temp;
		if(a<0)  temp=-a;  
	  else temp=a;
	  return temp;
}
/* Incremental PI controller for motor A: target minus measured encoder count. */
int Incremental_PI_A (int Encoder,int Target)
{ 	
	 static int Bias,Pwm,Last_bias;
	 Bias=Target-Encoder;                // Calculate error
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;   // Incremental PI controller
	 Last_bias=Bias;	                   // Store previous error
	 return Pwm;                         // Incremental output
}
int Incremental_PI_B (int Encoder,int Target)
{ 	
	 static int Bias,Pwm,Last_bias;
	 Bias=Target-Encoder;                // Calculate error
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;   // Incremental PI controller
	 Last_bias=Bias;	                   // Store previous error
	 return Pwm;                         // Incremental output
}
/* Convert active control-mode input to velocity and turn targets. */
void Get_RC(void)
{
	int Yuzhi=2;
	static float Bias,Last_Bias;
  float LY,RX;
	if(Flag_Way==0)// Bluetooth control
	{
		if(Flag_Direction==0) Velocity=0,Turn=0;   // Stop
		else if(Flag_Direction==1) Velocity=Bluetooth_Velocity,Turn=0;  // Forward
		else if(Flag_Direction==2) Velocity=Bluetooth_Velocity,Turn=20;  // Forward-right
		else if(Flag_Direction==3) Velocity=0,Turn=20;   // Right turn command
		else if(Flag_Direction==4) Velocity=-Bluetooth_Velocity,Turn=-20;  // Reverse-right
		else if(Flag_Direction==5) Velocity=-Bluetooth_Velocity,Turn=0;    // Reverse
		else if(Flag_Direction==6) Velocity=-Bluetooth_Velocity,Turn=20;  // Reverse-left
		else if(Flag_Direction==7) Velocity=0,Turn=-20;                       // Left turn command
		else if(Flag_Direction==8) Velocity=Bluetooth_Velocity,Turn=-20;  // Forward-left
	}
	else	if(Flag_Way==1)// PS2 control
	{
  	LY=PS2_LY-128;     // Calculate error
		RX=PS2_RX-128;
		if(LY>-Yuzhi&&LY<Yuzhi)LY=0;   // Apply joystick deadband to reduce jitter
	  if(RX>-Yuzhi&&RX<Yuzhi)RX=0;
		 Velocity=-LY/2;	  // Speed depends on joystick deflection
		 Turn=RX/6; 
	}
		else	if(Flag_Way==2)// CCD line following
	{
		 Velocity=45;	   // CCD line-following speed setting
		 Bias=CCD_Zhongzhi-64;   // Calculate deviation
		 Turn=Bias*0.4+(Bias-Last_Bias)*2; // PD control
		 Last_Bias=Bias;   // Store previous error
	}
		else	if(Flag_Way==3)// Inductive line following
	{
		 Velocity=45;	  // Inductive line-following speed setting
		 Bias=100-Sensor;  // Calculate deviation
		 Turn=abs(Bias)*Bias*0.01+Bias*0.05+(Bias-Last_Bias)*2; //
		 Last_Bias=Bias;   // Previous error
	}
}
/* Extract the line center using a dynamic threshold. */
void  Find_CCD_Zhongzhi(void)
{ 
	 static u16 i,j,Left,Right,Last_CCD_Zhongzhi;
	 static u16 value1_max,value1_min;
	
	   value1_max=ADV[0];  // Dynamic threshold: obtain maximum and minimum samples
     for(i=5;i<123;i++)   // Exclude five samples at each edge
     {
        if(value1_max<=ADV[i])
        value1_max=ADV[i];
     }
	   value1_min=ADV[0];  // Minimum value
     for(i=5;i<123;i++) 
     {
        if(value1_min>=ADV[i])
        value1_min=ADV[i];
     }
   CCD_Yuzhi=(value1_max+value1_min)/2;	  // Calculate threshold for line-center extraction
	 for(i = 5;i<118; i++)   // Find left transition edge
	{
		if(ADV[i]>CCD_Yuzhi&&ADV[i+1]>CCD_Yuzhi&&ADV[i+2]>CCD_Yuzhi&&ADV[i+3]<CCD_Yuzhi&&ADV[i+4]<CCD_Yuzhi&&ADV[i+5]<CCD_Yuzhi)
		{	
			Left=i;
			break;	
		}
	}
	 for(j = 118;j>5; j--)// Find right transition edge
  {
		if(ADV[j]<CCD_Yuzhi&&ADV[j+1]<CCD_Yuzhi&&ADV[j+2]<CCD_Yuzhi&&ADV[j+3]>CCD_Yuzhi&&ADV[j+4]>CCD_Yuzhi&&ADV[j+5]>CCD_Yuzhi)
		{	
		  Right=j;
		  break;	
		}
  }
	CCD_Zhongzhi=(Right+Left)/2;// Calculate line center
	if(myabs(CCD_Zhongzhi-Last_CCD_Zhongzhi)>90)   // Check whether the line-center change is excessive
	CCD_Zhongzhi=Last_CCD_Zhongzhi;    // Reuse previous value
	Last_CCD_Zhongzhi=CCD_Zhongzhi;  // Store previous error
}
