#include "control.h"		
#include "math.h"		
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
float t=0.020;
float last_angle=0;
float x=0, x_speed, angle, angle_speed, u; //Displacement, velocity, angle, angular velocity and voltage
float last_x_speed, last_angle_speed;
float k1 = -74.4393f, k2 = -61.1380f, k3 = -123.8668f, k4 = -16.1074f;//LQR state-feedback coefficients
int last_Encoder=10000; //Encoder value
float offset=0;           //Change the pendulum motion target with the keys

//Other variables
u8 count_0 = 0;
u8 label = 1;
u8 step_one = 1;
u8 step_two = 0;
int direction = 1;
float k = 5.0f; // Swing-up gain in V/rad, consistent with Simscape
float a = 1.0;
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
			 //Read the encoder; initialized to 10000
			 Encoder=Read_Encoder(4); 
			 
			 //Speed 
			 x_speed = ( ( (last_Encoder - Encoder) / 1560.0f )*0.036* PI ) / t; //Distance divided by time
			 x_speed = a*x_speed + (1-a)*last_x_speed;
			 last_x_speed = x_speed;
			 
			 
			 //Calculate the actual displacement
			 x += ( ( (last_Encoder - Encoder) / 1560.0f )*0.036* PI );
			 
			 last_Encoder = Encoder; //Save the previous encoder value
			 
			 //Read the raw angle value 
       Angle_Balance=Get_Adc_Average(3,10); 
			 
			 //Calculate the angle 
		   angle = angle_count(Angle_Balance) /180.0f * PI; //Calculate the angle
			 
			 //Calculate angular velocity
			 angle_speed = angle - last_angle;
			 if (angle_speed > PI) angle_speed -= 2.0f * PI;
			 else if (angle_speed < -PI) angle_speed += 2.0f * PI;
			 angle_speed /= t; // Correct the angle difference when crossing +/-180 degrees
			 angle_speed = a*angle_speed + (1-a)*last_angle_speed;
			 last_angle_speed = angle_speed;
			 last_angle = angle ;//Save the previous angle
			 
			 //Control
			 if (fabsf(angle) < 0.2618f && (count_0 != 0 || fabsf(angle_speed) < 3.0f))
			 {
				 if (count_0<100) count_0 += 1;
				 if (count_0==100) a = 0.4, count_0++;
				 u = -(k1* (x+offset) + k2 * x_speed + k3* angle +  k4 * angle_speed);  //Stabilization
				 Moto = (int)(7200*(u/12.0f));
			 }
			 else
			 {
				 a = 1.0;
				 count_0 = 0;
				 if (step_one)
					{
						if (x>0.1)
						{
							direction=-1;
						}
						else if (x<-0.1)
						{
							label = 0;
							direction=1;
						}
						if (label==0 & x>0)
						{
							direction=0;
							step_one = 0;
							step_two = 1;
						}
						Moto = direction*3600;
					}
				 else if(step_two)
					{
						// Energy control takes over after the initial back-and-forth motion
						float q = angle < 0.0f ? angle + 2.0f * (float)PI : angle;
						float c = cosf(q);
						float E = 0.0023f * angle_speed * angle_speed + 0.1764f * (c - 1.0f);

						u = 0.0f;
						if (E < 0.0f && c < 0.0f) u = -k * ((float)PI - q);
						Moto = (int)(7200.0f * u / 12.0f);
					}
			 }
			 if ((step_two || count_0 != 0) && fabsf(x) >= 0.18f) Flag_Stop = 1;
			 Xianfu_Pwm();
			 if(Flag_Stop==0)
			 {
				 Set_Pwm(Moto);
			 }
			 else
			 {
				 step_one = 1; // After a stop, execute the initial back-and-forth motion again on the next enable
				 step_two = 0;
				 label = 1;
				 direction = 1;
				 count_0 = 0;
				 a = 1.0f;
				 Set_Pwm(0);
			 }
       if(Flag_Stop==1)	
			 Set_Pwm(0);

		}
		
		Key();
    if(Flag_Stop==0)	Led_Flash(100);      //Blink the LED to indicate normal operation 
		Voltage=Get_battery_volt();           //Read the battery voltage	                 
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
float angle_count(float angle_adc)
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
Function: change the pendulum target position with the keys
Parameters: none
Returns: none
**************************************************************************/
void Key(void)
{
	static u8 tmp;
	tmp = click_N_Double(50);
	if(tmp == 1)
	{
		offset+=0.1;
	}
	if(tmp == 2)
	{
		offset-=0.1;
	}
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
	  int Amplitude=6900;    //PWM full scale is 7200; limit to 6900
	  if(Moto<-Amplitude) Moto=-Amplitude;	
		if(Moto>Amplitude)  Moto=Amplitude;		
}

/**************************************************************************
Function: stop the motor on a fault
Parameter: voltage
Returns: 1 = fault, 0 = normal
**************************************************************************/
u8 Turn_Off(int voltage)
{
	    u8 temp; 
			if(1==Flag_Stop) //Stop the motor when battery voltage is too low
			{	      
      Flag_Stop=1;				
      temp=1;                                            
			BIN1=0;                                            
			BIN2=0;
      }
			else
      temp=0;
				
			if(!(Angle_Balance>(ZHONGZHI-500)&&Angle_Balance<(ZHONGZHI+500))||(voltage<700))
			{
				Flag_Stop=1;
				temp=1;
			}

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

