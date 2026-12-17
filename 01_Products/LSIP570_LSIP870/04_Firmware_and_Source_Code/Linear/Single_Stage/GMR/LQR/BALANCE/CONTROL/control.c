#include "control.h"		
#include "math.h"		
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
float t=0.020;
float last_angle=0, last_angle_speed=0, last_x_speed=0;
float x=0, x_speed, accel, angle, angle_speed, u; //Displacement, velocity, acceleration, angle, angular velocity and voltage	
float k1 = -89.2509, k2 = -61.5194, k3 = -127.1996, k4 = -23.1623;			//LQR state-feedback coefficients
int last_Encoder=10000; //Encoder value
float x_target=0; //Move the pendulum target with the keys

//Other variables
u8 stop = 0;
u8 count_0 = 0;
u8 count_1 = 0;
u8 count_2 = 0;
u8 label = 1;
u8 step_one = 1;
u8 step_two = 0;
int direction = 1;
float k = 3.5;
float a = 1.0;

//Angle-sensor alignment variables
u8 clearoled=0;     //Flag indicating whether the display needs clearing
double getoffset=0; //Store the average error
u16 countoffset=0;  //Number of samples to average
u16 waitforstatic=0;//Filter variable for waiting until the rod is stable
u8 start_adjust=0;  //Track the adaptive-alignment step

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
				 if(++delay_50==2)	 delay_50=0,delay_flag=0;          //Provide the main loop with a precise 50 ms interval: 10 x 5 ms = 50 ms
			 }
			 //Read the encoder; initialized to 10000
			 Encoder=Read_Encoder(4); 
			 
			 //Speed 
			 x_speed = ( ( (last_Encoder - Encoder) / 1040.0f )*0.036* PI ) / t; //Distance divided by time
			 x_speed = a*x_speed + (1-a)*last_x_speed;//First-order low-pass filter
			 last_x_speed = x_speed;
			 
			 //Calculate the actual displacement
			 x += ( (last_Encoder - Encoder) / 1040.0f )*0.036* PI;
			 
			 last_Encoder = Encoder; //Save the previous encoder value
			 
			 //Read the raw angle value 
       Angle_Balance=Get_Position(60); 
			 
			 //Calculate the angle 
		   angle = angle_count(Angle_Balance) /180.0f * PI; //Calculate the angle
			 
			 //Calculate angular velocity
			 angle_speed = (angle - last_angle) / t;
			 if (angle*last_angle<0 && angle<PI/2 && last_angle<PI/2) stop=1;
			 angle_speed = a*angle_speed+(1-a)*last_angle_speed;//First-order low-pass filter
			 last_angle_speed = angle_speed;
			 last_angle = angle ;//Save the previous angle
			 
				//Angle-sensor alignment mode
	     if(Angle_adjust)
	     {
				 	Led_Flash(5);
					sensor_auto_adjustment();
				  return 0;
	     }
			 
			 //Control
			 if (angle>-0.3491 && angle<0.3491)
			 {
				 if (count_0<100) count_0 += 1;
				 if (count_0==100) a = 0.4, count_0++;
				 u = -(k1*(x+x_target) + k2 * x_speed + k3* angle +  k4 * angle_speed);  //Stabilization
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
						if (count_1<1) count_1 += 1;
						if (Angle_Balance>(ANGLE_MIDDLE-512) && Angle_Balance<(ANGLE_MIDDLE+512) && k==3.5) k = 2.5;
						if (Angle_Balance>0 && Angle_Balance<2048 && count_1==1)
						{
							if (count_2==50) stop=0, count_2=0;
							if (stop) count_2 += 1;
							else Moto = -k*(Angle_Balance-ANGLE_ORIGIN);
						}
						else
						{
							Moto = 0;
						}
					}	
			 }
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
		
    if(Flag_Stop==0)	Led_Flash(25);      //Blink the LED to indicate normal operation 
		Voltage=Get_battery_volt();           //Read the battery voltage
		Key(); 																//Scan the keys	
	  return 0;	  
}
/**************************************************************************
Function: calculate the angle
Parameter: ADC value
Returns: angle
作    者：平衡小车之家
**************************************************************************/
float angle_count(float angle_adc)
{
	float angle;
	angle = 0.0879f*(ANGLE_MIDDLE - angle_adc);
	return angle;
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


/**************************************************************************
Function: change the pendulum target position with the keys
Parameters: none
Returns: none
**************************************************************************/
void Key(void)
{	
	static int tmp,flag,count;
	static int adjust_count;
	
	tmp=click_N_Double(25); 
	
	if(tmp==1)flag=1;//++
  if(tmp==2)flag=2;//--
	
	if(flag==1) //Rod moving in the positive direction
	{
		x_target+=0.002f;
		count++;	
		if(count==50) 	flag=0,count=0;
	}	
		if(flag==2) //Rod moving in the negative direction
	{
		x_target-=0.002f;
		count++;	
		if(count==50) 	flag=0,count=0;
	}
	
	//User request to enter angle-sensor alignment mode
	if(Angle_adjust==0)
	{
			if(KEY7==0)
		{
			adjust_count++;
		}
			else
				adjust_count=0;

		if(adjust_count>100)
			{
				clearoled=1;
				Angle_adjust=1;
				offset=0;
			}
	}
}

//Adaptive angle-sensor alignment
void sensor_auto_adjustment(void)
{
	Set_Pwm(0);
	
	//Wait for the rod to remain stationary before entering alignment
	if(start_adjust==0&&(angle_speed<0.3&&angle_speed>-0.3))
		waitforstatic++;
	else
		waitforstatic=0;

	 if(waitforstatic>100) start_adjust=1;

		//If disturbed on entry, restart the alignment wait
		if(start_adjust==1)
		{
			if(!(angle_speed<0.3&&angle_speed>-0.3))
			{
				start_adjust=0;
				waitforstatic=0;
				getoffset=0;
				countoffset=0;
				clearoled=1;
			}
		}

		//After alignment, obtain the offset and write it to flash
		if(start_adjust==2)
		{
			offset = getoffset - 1020;
			waitforstatic = 0;start_adjust=0;getoffset=0;Angle_adjust=0;
			clearoled=1;
			flashflag=1;
			Flag_Stop=1;//Disable the motor to prevent automatic swing-up immediately after alignment
		}
}
