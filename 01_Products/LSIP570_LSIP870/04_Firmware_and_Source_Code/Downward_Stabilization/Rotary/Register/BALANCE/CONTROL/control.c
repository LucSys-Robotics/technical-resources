#include <stm32f10x.h>
#include "control.h"		
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
int Balance_Pwm,Position_Pwm;
u8 Flag_Target,Position_Target;

int Last_Encoder=10000;//Previous encoder reading
int D_Encoder;//Encoder count difference
u8 any_position=0;//Arbitrary-position flag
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
				 if(++delay_50==10)	 delay_50=0,delay_flag=0;          //Provide a precise 50 ms interval for the main loop
			 }		
    	Encoder=Read_Encoder(4);             	                   //Update encoder position
      Angle_Balance=Get_Adc_Average(3,15);                     //Update the attitude			 
			if(any_position==0) any_position=1,Position_Zero= Encoder; //Downward stabilization at an arbitrary position
			Balance_Pwm =Balance(Angle_Balance);                                          //Angle PD control	
			if(++Position_Target>4)	Position_Pwm=Position(Encoder),Position_Target=0;     //Position PD control runs every 25 ms
			Moto=Balance_Pwm-Position_Pwm;        //Calculate the final motor PWM
			Xianfu_Pwm();  //Limit PWM to avoid instability at 100% duty cycle		
                       
			//Motor overspeed protection 
			D_Encoder=Encoder-Last_Encoder;
			Last_Encoder=Encoder;
			if(myabs(D_Encoder)>10)
			{
				Set_Pwm(0);
				Flag_Stop=1;
			}
			
		  if(Turn_Off(Voltage)==0)              //Undervoltage and excessive-tilt protection
			Set_Pwm(Moto);                        //Write the PWM register
			else 	Flag_Stop=1,any_position=0;
	  	Led_Flash(100);                       //Blink the LED to indicate normal operation 
	    Voltage=Get_battery_volt();           //Read the battery voltage	      
			Key();                                //Scan key changes
	}       	
	 return 0;	  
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
	 static float Last_Bias,D_Bias;    //PID variables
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
   static float Position_PWM,Last_Position,Position_Bias,Position_Differential;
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
    	if(moto>0)			BIN2=1,			BIN1=0;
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
Function: use keys to change the carriage state and pendulum position
Parameters: none
Returns: none
**************************************************************************/
void Key(void)
{	
	int position=2080; //Target position: initial encoder count 10000; 1040 counts per revolution, depending on encoder resolution
	static int tmp,flag,count;
	tmp=click_N_Double(100); 
	
	if(tmp==1)flag=1;//++
  if(tmp==2)flag=2;//--
	
	if(flag==1) //Rod rotating clockwise
	{
		Position_Zero++;
		count++;	
		if(count==position) 	flag=0,count=0;
	}	
		if(flag==2) //Rod rotating counterclockwise
	{
		Position_Zero--;
		count++;	
		if(count==position) 	flag=0,count=0;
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
			if(1==Flag_Stop||voltage<1110) //Stop the motor when battery voltage is too low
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
