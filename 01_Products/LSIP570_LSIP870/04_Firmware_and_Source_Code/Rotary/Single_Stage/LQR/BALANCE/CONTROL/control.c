#include "control.h"	
#include "math.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
int Balance_Pwm,Position_Pwm; //Target-angle PWM and target-position PWM
u8 Position_Target;//Position-control timing marker
u8 step1_flag=0;//Track whether automatic swing-up is in its first step
u16 step1_target=10000;//Swing-up target position determines the rod swing amplitude
u16 success_count=0; //Count detections at the balance position to determine when to enter balance
u8 hand_start=0,auto_start=0; //Select automatic or manual swing-up mode
u8 fail_count=0;//Count swing-up failures to determine when to check for success
u8 hand_flag=0; //Manual swing-up flag: record the current encoder value as the balance target
int Last_Encoder=10000;//Save the previous encoder reading to calculate the count difference
int abnormal_motor;//Encoder count difference used to determine whether to stop the motor

//PID variables
float Last_Bias;    
float Last_Position;

//
float theta=0, theta_dot, alpha=0, alpha_dot, last_alpha=0;//Arm angle, arm angular velocity, rod tilt and rod angular velocity
float offset=0;
float k1=-1.6349, k2=-1.7563, k3=26.8000, k4=2.3682;//Feedback coefficients
float t = 0.020;//Sampling interval (interrupt interval)
float u;//Voltage
/**************************************************************************
Function: control-loop implementation
          TIM1 control interrupt every 5 ms 
**************************************************************************/
int TIM1_UP_IRQHandler(void)  
{    
	if(TIM1->SR&0X0001)//5 ms timer interrupt
	{   
		  TIM1->SR&=~(1<<0);                                       //Clear the TIM1 interrupt flag	                     
	     if(delay_flag==1)
			 {
				 if(++delay_50==3)	 delay_50=0,delay_flag=0;          //Provide the main loop with a precise 50 ms interval: 10 x 5 ms = 50 ms
			 }	
			 
    	Encoder=Read_Encoder(4);             	                   //Update encoder position	 
			theta_dot = ( ( (Last_Encoder - Encoder) / 1040.0f )*2*PI ) / t;
			theta += theta_dot*t;
			Last_Encoder = Encoder;
			
			Angle_Balance=Get_Adc_Average(3,15);                     //Update the attitude
			alpha = angle_count(Angle_Balance) /180.0f * PI;
			alpha = -alpha;
			alpha_dot = (alpha - last_alpha) / t;
			last_alpha = alpha;
			
			 //Control
			 if (alpha>-0.7854 && alpha<0.7854)
				 {
					 u = -(k1*(theta+offset) + k2*theta_dot + k3*alpha + k4*alpha_dot); //Stabilization
					 }
				 else
					 {
						 u=0;
						}
			Moto = (int)(7200*(u/12.0f));
			Xianfu_Pwm();
			if(Flag_Stop==0)
			{
				Set_Pwm(Moto);
			}
			else
			{
				Set_Pwm(0);
			}
      if(Flag_Stop==1)	
			Set_Pwm(0);
	}
		
  if(Flag_Stop==0)	Led_Flash(100);      //Blink the LED to indicate normal operation 
	Voltage=Get_battery_volt();           //Read the battery voltage	      
	Key();                                //Scan key changes    	
	return 0;
}
/**************************************************************************
Function: sign function
**************************************************************************/
int Sign(float value)
{
	if (value>0)
	{
		return 1;
	}
	else if (value<0)
	{
		return -1;
	}
	else
	{
		return 0;
	}
}
/**************************************************************************
Function: calculate the angle
Parameter: ADC value
Returns: angle
作    者：平衡小车之家
**************************************************************************/
float angle_count(int angle_adc)
{
	long int angle_int;
	float angle;

	angle_int = 3100 - angle_adc;
	angle = angle_int*0.0879f;
	
	if(angle_adc>=0&&angle_adc<=1052)
	{
		angle -=360;
	}

	return angle;
}
/**************************************************************************
Function: tilt PD control
Parameter: angle
Returns: tilt-control PWM
作    者：平衡小车之家
**************************************************************************/
int Balance(float Angle)
{  
   float Bias;                       //Tilt error
	 static float D_Bias;    //PID variables
	 int balance;                      //PWM return value 
	 Bias=Angle-ZHONGZHI;              //Calculate the balance reference angle; this depends on the mechanism
	 D_Bias=Bias-Last_Bias;            //Calculate the error difference for derivative control
	 balance=-Balance_KP*Bias-D_Bias*Balance_KD;   //Calculate motor PWM for tilt PD control
   Last_Bias=Bias;                   //Save the previous error
	 return balance;
}

/**************************************************************************
Function: position PD control 
Parameter: encoder
Returns: position-control PWM
作    者：平衡小车之家
**************************************************************************/
int Position(int Encoder)
{  
   static float Position_PWM,Position_Bias,Position_Differential;
	 static float Position_Least;
  	Position_Least =Encoder-Position_Zero;             //===
    Position_Bias *=0.8;		   
    Position_Bias += Position_Least*0.2;	             //First-order low-pass filter  
	  Position_Differential=Position_Bias-Last_Position;
	  Last_Position=Position_Bias;
		Position_PWM=Position_Bias*Position_KP+Position_Differential*Position_KD; //Speed control		
	  return Position_PWM;
}

/**************************************************************************
Function: write the PWM registers
Parameter: PWM
Returns: none
**************************************************************************/
void Set_Pwm(int moto)
{
    	if(moto<0)			BIN2=1,			BIN1=0;
			else 	          BIN2=0,			BIN1=1;
			PWMB=myabs(moto);
}

/**************************************************************************
Function: limit the PWM command 
Parameters: none
Returns: none
**************************************************************************/
void Xianfu_Pwm(void)
{	
	  int Amplitude=7000;    //PWM full scale is 7200; limit to 7000
	  if(Moto<-Amplitude) Moto=-Amplitude;	
		if(Moto>Amplitude)  Moto=Amplitude;		
}
/**************************************************************************
Function: change the pendulum target position with the keys
Parameters: none
Returns: none
**************************************************************************/
void Key(void)
{	

	static int tmp,flag,count;

	tmp=click_N_Double(20); 
	if(tmp==1)flag=1;//++
  if(tmp==2)flag=2;//--
	
	if(flag==1) //Rod rotating clockwise
	{
		offset+=0.035;
		count++;	
		if(count==367) 	flag=0,count=0;   //Add 2080 to the target position
	}	
		if(flag==2) //Rod rotating counterclockwise
	{
		offset-=0.035;
		count++;	
		if(count==367) 	flag=0,count=0;   //Add 2080 to the target position
	}


}

/**************************************************************************
Function: stop the motor on a fault
Parameter: voltage
Returns: 1 = fault, 0 = normal
**************************************************************************/
u8 Turn_Off(int voltage)
{
	    u8 temp; 
			if(1==Flag_Stop||Angle_Balance<(ZHONGZHI-800)||Angle_Balance>(ZHONGZHI+800)||voltage<1110) //Stop the motor when battery voltage is too low
			{	      
      Flag_Stop=1;				
      temp=1;                                            
			AIN1=0;                                            
			AIN2=0;
      }
			else
      temp=0;
      return temp;			
}
	

/**************************************************************************
Function: absolute value
Parameter: int
Returns: unsigned int
**************************************************************************/
int myabs(int a)
{ 		   
	  int temp;
		if(a<0)  temp=-a;  
	  else temp=a;
	  return temp;
}


