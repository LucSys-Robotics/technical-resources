/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update：2021-12-09

All rights reserved
***********************************************/
#include "control.h"		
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
/**************************************************************************
Function: control-loop implementation
          TIM1 control interrupt every 5 ms 
**************************************************************************/
int TIM1_UP_IRQHandler(void)  
{    
	if(TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET) //Check the TIM interrupt source: 5 ms timer interrupt
	{   
		 TIM_ClearITPendingBit(TIM1, TIM_IT_Update  );             //Clear the TIM1 interrupt flag	                     
	     if(delay_flag==1)
			 {
				 if(++delay_50==10)	 delay_50=0,delay_flag=0;          //Provide the main loop with a precise 50 ms interval: 10 x 5 ms = 50 ms
			 }		
    	Encoder=Read_Encoder(4);             	                   //Update encoder position	 
      Angle_Balance=Get_Adc_Average(3,15);                     //Update the attitude	
			 
		//Automatic swing-up can run once after power-up; manual swing-up is available at any time	  
     if(Flag_Stop==0&&auto_start==1&&hand_start==0)
		 {
			 Auto_run(); 	//Automatic swing-up: one attempt per power-up	 
		 }
		 
		 else if (Flag_Stop==0&&hand_start==1&&auto_start==0)//Manual swing-up mode
		 {
			 if(hand_flag==0) hand_flag=1,Position_Zero=Read_Encoder(4);//Before manual swing-up, record the current encoder position as the balance reference

			 Balance_Pwm =Balance(Angle_Balance);                                          //Angle PD control	
			 if(++Position_Target>4)  Position_Pwm=Position(Encoder),Position_Target=0;    //Position PD control runs every 25 ms
			  
			 if(Turn_Off(Voltage)) Flag_Stop=1;                                             //Undervoltage and excessive-tilt protection
			 else
			  Xianfu_Pwm(),                         //Limit PWM to avoid instability at 100% duty cycle
	    	Moto=Balance_Pwm-Position_Pwm,       //Calculate the final motor PWM
		    Set_Pwm(Moto);                      //Write the PWM register
		 }
		 
		 else if (Flag_Stop==1)
		 Set_Pwm (0),hand_flag=0;
		
    //Motor overspeed protection: set the stop flag if excessive motion is detected		 
		 abnormal_motor=Encoder-Last_Encoder; //Record the encoder difference
		 Last_Encoder=Encoder; //Save the previous encoder reading
		 if(myabs(abnormal_motor)>15)  //An absolute difference greater than 15 indicates abnormal high speed; stop the motor
		 {
			  Flag_Stop=1;
		 }
			 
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
	  int Amplitude=6900;    //PWM full scale is 7200; limit to 6900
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
	// 13-line Hall encoder, 20:1 reduction and quadrature x4: 13*4*20 = 1040 counts per output revolution 
	int position=2080; //Target position: initial encoder count 10000; 1040 counts per revolution, depending on encoder resolution
	static int tmp,flag,count;
	
		
	if(Flag_Stop==1) //Check only before balance starts
	{
		if(Angle_Balance>(ZHONGZHI-500)&&Angle_Balance<(ZHONGZHI+500))  //If the rod is at the balance position
	{
		hand_start=1;//Manual swing-up
		auto_start=0;//Clear the automatic swing-up flag
	}
	  else auto_start=1,hand_start=0; //  Not at the balance position; use automatic swing-up
	}

	tmp=click_N_Double(100); 
	if(tmp==1)flag=1;//++
  if(tmp==2)flag=2;//--
	
	if(flag==1) //Rod rotating clockwise
	{
		Position_Zero++;
		count++;	
		if(count==position) 	flag=0,count=0;   //Add 2080 to the target position
	}	
		if(flag==2) //Rod rotating counterclockwise
	{
		Position_Zero--;
		count++;	
		if(count==position) 	flag=0,count=0;//Subtract 2080 from the target position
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


/**************************************************************************
Function: positional PID controller
Parameters: measured encoder position and target position
Returns: motor PWM
Use the positional discrete PID equation 
pwm=Kp*e(k)+Ki*∑e(k)+Kd[e（k）-e(k-1)]
e(k) is the current error 
e(k-1) is the previous error  
Sum e(k) and all preceding errors, where k=1,2,...
pwm is the output
**************************************************************************/
int Position_PID (int Encoder,int Target)
{ 	
	 static float Bias,Pwm,Integral_bias,Last_Bias;
	 Bias=Encoder-Target;                                   //Calculate the error
	 Integral_bias+=Bias;	                                  //Integrate the error
	 Pwm=Position_KP_1*Bias+0*Integral_bias+Position_KD_1*(Bias-Last_Bias);       //Positional PID controller
	 Last_Bias=Bias;                                        //Save the previous error 
	 return Pwm;                                            //Incremental output
}


/**************************************************************************
Function: automatic swing-up
Parameters: none
Returns: none
**************************************************************************/
void Auto_run(void)
{
	static u16 try_count=0;  //Assist swing-up success detection
	static u16 stop_count=0; //Record the motor-stop duration
	
	if(step1_flag==0)  //Perform the swing motion once
	{
		fail_count++; //Count function entries; two entries without reaching the balance region indicate failure
		Moto=Position_PID(Encoder,step1_target);  //On the first run, step1_target=10000 records the startup position
	  step1_target=10341; //Set the target for the next swing; recorded usable values: 10334 and 10337
		Xianfu_Pwm();    //Limit PWM
		
		/*  Check the encoder position; an incorrect initial value can cause rapid motor motion  */
		if(fail_count==1&&(Encoder<9980||Encoder>10020))  //Before the first swing, inhibit automatic swing-up if the encoder differs too much from its initial value
		{
			fail_count=0,step1_target=10000,Flag_Stop=1;   //If the encoder is outside the allowed position, restore initial values and set the stop flag for the next attempt
		}
	  else Set_Pwm(Moto);	 //Swing the rod
		
	 }

if(++try_count&&(Angle_Balance>ZHONGZHI-350&&Angle_Balance<ZHONGZHI+350))   //  If the rod reaches the balance position
 {
	 try_count=0;//Failure after entering this function is swing-up failure case 2
//	 if(success_count==0) Balance_KP=60,Balance_KD=350,Position_KP=35,Position_KD=750; // Swing-up PID gains
	 if(success_count==0)  Balance_KP=30,Balance_KD=150,Position_KP=15,Position_KD=500; //Set the PID gains required for automatic swing-up
	 success_count++; //Count detections at the balance position
	 
	 if(success_count>10) //If the count exceeds 10
	 {
		 step1_flag=1; //Mark swing-up successful and prevent re-entry into the swing routine
		 //After successful swing-up, use PID to stabilize the rod
		 Balance_Pwm =Balance(Angle_Balance); 
		 if(success_count>109) //After a short interval, reduce the position-control frequency and restore the normal stabilization PID gains
		 {
			 if(success_count==110)  Balance_KP=50,Balance_KD=244,Position_KP=25,Position_KD=600;//After swing-up, restore the manual-start PID gains
			 success_count=115; //Saturate success_count to prevent wraparound
       if(++Position_Target>4)  Position_Pwm=Position(Encoder),Position_Target=0; //Position PD control runs every 25 ms
		 }
     else 	Position_Zero=step1_target+0, Position_Pwm=Position(Encoder);  //Engage position control immediately at capture; place the balance target beyond the swing distance to compensate for overshoot

		stop_count=0; //Reset the motor-stop timer while balancing to prevent accumulated time causing a false stop 
		Xianfu_Pwm(); //Limit PWM
		Moto=Balance_Pwm-Position_Pwm;  //Combine the data 
	  Set_Pwm(Moto);  //Send PWM
	 }
 }
	
 //Motor-stop cases: 1 = never reached balance; 2 = reached balance then failed; 3 = rod manually returned to the initial position
 if((!(Angle_Balance>ZHONGZHI-500&&Angle_Balance<ZHONGZHI+500))&&fail_count>2&&try_count==0) //Case 2: reached the balance position after swing-up but failed
 {
	step1_flag=1; //Swing-up flag: prevent swing-up entry
	Set_Pwm(0);	 //Stop the motor
	 
	 //Delay setting the motor-stop flag after stopping to avoid a false detection that removes control during balance
	 stop_count++; //Start timing the motor stop
	 if(stop_count>200) stop_count=0,Flag_Stop=1; //Set the flag
 }
 
 //Tilt and voltage protection
 if(((!(Angle_Balance>ZHONGZHI-500&&Angle_Balance<ZHONGZHI+500))&&fail_count>2&&try_count>120)||Voltage<1110)  //Cases 1 and 3: never reached balance after swing-up; try_count exceeds 100 during success/failure detection
 {
	try_count=150; //Saturate try_count to prevent wraparound
	step1_flag=1;  //Swing-up flag: prevent swing-up entry
	Set_Pwm(0);	 //Stop the motor
	 
	 //Delay setting the motor-stop flag after stopping to avoid a false detection that removes control during balance
	 stop_count++; //Start timing the motor stop
	 if(stop_count>200) stop_count=0,Flag_Stop=1; //Set the flag
 }
 
 
}

