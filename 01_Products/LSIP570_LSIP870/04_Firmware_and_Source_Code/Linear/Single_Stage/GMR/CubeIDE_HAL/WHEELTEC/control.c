/*
 * control.c
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */
#include "control.h"

int Balance_Pwm,Position_Pwm; //Target-angle PWM and target-position PWM
u8 Position_Target;//Position-control timing marker
u8 Swing_up=1; //Track the first entry into manual swing-up

//Tilt PD controller parameters
float Bias;                       //Tilt error
float Last_Bias,D_Bias;    //PID variables
int balance;                      //PWM return value

//Position PD controller parameters
float Position_PWM,Last_Position,Position_Bias,Position_Differential;
float Position_Least;

u8 auto_run=0; //Manual/automatic swing-up flag; defaults to manual
u8 autorun_step0=0; //Automatic swing-up step 0: find the midpoint and wait
u8 autorun_step1=1; //Automatic swing-up step 1
u8 autorun_step2=0; //Automatic swing-up step 2
long Target_Position;//Target position
float D_Angle_Balance; //Rod angular rate
long success_count=0;//Count successful detections of the rod at the balance position
u8 success_flag=0; //Flag indicating enough valid balance detections for swing-up capture
long wait_count=0; //Wait counter; record the successful swing-up position when the interval expires
long D_Count;//Intermediate variable for the rod angle rate
float Last_Angle_Balance; //Previous angle used to calculate angular rate

u8 left,right;

//Variables for calculating the angle-sensor PWM duty cycle
u8 state = 0;
u8 cnt = 0;
u16 cnt_period = 0;
u32 val,val2;
u8 clearoled=0;
//Angle-sensor alignment variables
double getoffset=0;
u16 countoffset=0;
u16 waitforstatic=0;
u8 start_adjust=0;

/**************************************************************************
Function: control-loop implementation
          TIM1 control interrupt every 5 ms
**************************************************************************/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	//PWM angle-sensor capture update interrupt
	if(htim==&htim2)
	{
		if(state==1) cnt++;
	}

	//Control interrupt
	else if(htim==&htim1)//5 ms timer interrupt
	{

	 if(KeyDelay)
	{
	  KeyDelayTIme++;
	  if(KeyDelayTIme==30) KeyDelay=0,KeyDelayTIme=0; //Non-blocking key processing
	}
	   if(delay_flag==1)
				 {
					 if(++delay_50==10)	 delay_50=0,delay_flag=0;          //Provide the main loop with a precise 50 ms interval: 10 x 5 ms = 50 ms
				 }
	      Encoder=Read_Encoder(4);             	                   //Update encoder position
	      //Read the angle
	      Angle_Balance = Get_Position(60);
	      Get_D_Angle_Balance();                                   //Calculate rod angular velocity

	      //Enter angle-sensor alignment mode
	      if(Angle_adjust)
	      {
	    	Led_Flash(20);
	    	Set_Pwm(0);

	    	//Wait for the rod to remain stationary before entering alignment
			if(start_adjust==0&&D_Angle_Balance==0)
				waitforstatic++;
			else
				waitforstatic=0;

	    	if(waitforstatic>400) start_adjust=1;

	    	//If disturbed on entry, restart the alignment wait
	    	if(start_adjust==1)
	    	{
	    		if(D_Angle_Balance>=2||D_Angle_Balance<=-2)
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
	    		return;
	    	}
	    	return;
	      }

	      if(auto_run==1) //Automatic swing-up mode
	      {
					if(Flag_Stop==0)
					{

						Find_Zero();//Step 0: return from the edge to the midpoint; execute once
						if(autorun_step0==1) Auto_run();//Run automatic swing-up
						Xianfu_Pwm();

						//Carriage-edge protection during swing-up step 1
						if(autorun_step1==0&&(Encoder>=9900||Encoder<=5900))
						Set_Pwm(0),Flag_Stop=1;


						//Angle and carriage-edge protection after swing-up
						if((success_flag==1)&&((!((Angle_Balance>ANGLE_MIDDLE-600)&&(Angle_Balance<ANGLE_MIDDLE+600))) ||(Encoder>=9900||Encoder<=5900)))
	          Set_Pwm(0),Flag_Stop=1;

						else
						Set_Pwm(Moto);
					}

				}
			  if(auto_run==0)
	      {
					Turn_Off(Voltage);//Tilt and voltage protection
					if(Swing_up==0) Position_Zero=Encoder,Last_Position=0,Last_Bias=0,Position_Target=0,Swing_up=1;

					if(Flag_Stop==0)
					{
						Balance_Pwm =Balance(Angle_Balance);                                          //Angle PD control
						if(++Position_Target>4) Position_Pwm=Position(Encoder),Position_Target=0;    //Position PD control runs every 25 ms
						Moto=Balance_Pwm-Position_Pwm;      //Calculate the final motor PWM
					  Xianfu_Pwm(),                         //Limit PWM to avoid instability at 100% duty cycle
			      Set_Pwm(Moto);                      //Write the PWM register
					}

				}
	       if(Flag_Stop==1)
				 Set_Pwm(0);
			}
			if(Flag_Stop==0)	Led_Flash(100);      //Blink the LED to indicate normal operation
			Voltage=Get_battery_volt();           //Read the battery voltage
			Key();                                //Scan key changes
		 return;
}


//Timer input-capture interrupt callback for PWM capture
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	if(htim==&htim2)
	{
		if(cnt_period < 300 )///For the first 600 cycles, average the counts per period; this takes approximately 0.72 s
		{
			if(htim->Channel==HAL_TIM_ACTIVE_CHANNEL_4)
			{
				switch(state)
				{
					case 0://Start counting
						state++;
						TIM2->CNT = 0;
						break;
					case 1:
						val += (TIM2->CCR4 + cnt*65536);//Read the counter
						if(++cnt_period == 300)
							val = val/300;
						cnt = 0;
						state = 0;
						break;
					default:break;
				}
			}
		}

		else//Start measuring the high-level duration
		{
			if(htim->Channel==HAL_TIM_ACTIVE_CHANNEL_4)
			{
				switch(state)
				{
					case 0://Rising edge captured
						state++;
						TIM2->CNT = 0;
						TIM_RESET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_4);	//Clear the previous configuration
						TIM_SET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_4,TIM_ICPOLARITY_FALLING);	//Capture rising edges
						break;
					case 1:
						//state++;//
						val2 = TIM2->CCR4 + cnt*65536;//Read the high-level duration count
						cnt = 0;
						state = 0;
						TIM_RESET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_4);	//Clear the previous configuration
						TIM_SET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_4,TIM_ICPOLARITY_RISING);	//Capture rising edges
						break;
					default:break;
				}
			}
		}
	}
}

//Calculate the angle
float Get_Position(u16 times)
{
	u16 temp_count = 0;
	float Position_Sum = 0;

	for(temp_count = 0;temp_count < times;temp_count++)
	{
		Position_Sum += ((float)val2/(float)val*4098-1);
		__NOP();//
		__NOP();//Short delay
	}
	Position_Sum = (4097-Position_Sum/times) - offset;
	if(Position_Sum<0)
		Position_Sum += 4097;
	else if(Position_Sum>4097)
		Position_Sum -= 4097;

	if(start_adjust==1)
	{
		getoffset+=Position_Sum;
		if(++countoffset==2000) getoffset = getoffset/2000.0f,countoffset=0,start_adjust=2;
	}

	return Position_Sum;

}

/**************************************************************************
Function: tilt PD control
Parameter: angle
Returns: tilt-control PWM
作    者：平衡小车之家
**************************************************************************/
int Balance(float Angle)
{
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
  	Position_Least =Encoder-Position_Zero;             //===
    Position_Bias *=0.8;
    Position_Bias += Position_Least*0.2;	             //First-order low-pass filter
	  Position_Differential=Position_Bias-Last_Position;
	  Last_Position=Position_Bias;
		Position_PWM=Position_Bias*Position_KP+Position_Differential*Position_KD; //Speed control
//    Position_PWM=Position_Bias*(Position_KP+Basics_Position_KP)/2+Position_Differential*(Position_KD+Basics_Position_KD)/2; // Position control
	  return Position_PWM;
}

/**************************************************************************
Function: write the PWM registers
Parameter: PWM
Returns: none
**************************************************************************/
void Set_Pwm(int moto)
{

    if(moto<0)		  { BIN2_SET ;			BIN1_RESET;}
	else 	          { BIN2_RESET;		    BIN1_SET;}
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
	int position=1040; //Target position: initial encoder count 10000; 1040 counts per revolution, depending on encoder resolution
	static int tmp,flag,count,adjust_count;
	tmp=click_N_Double(100);

	if(tmp==1)flag=1;//++
  if(tmp==2)flag=2;//--

	if(flag==1) //Rod moving in the positive direction
	{
		Position_Zero+=4;
		count+=4;
		if(count==position) 	flag=0,count=0;
	}
		if(flag==2) //Rod moving in the negative direction
	{
		Position_Zero-=4;
		count+=4;
		if(count==position) 	flag=0,count=0;
	}

	if(Long_Press_KEY2()==1)
	{
		Position_Zero=10000;
		auto_run=!auto_run;
	}

	if(Flag_Stop==1)
	{
		if(auto_run==1)
		{
			//Prompt
			//Automatic swing-up mode
			LED_OFF;
		}
		else if(auto_run==0) LED_ON;
	}

	if(KEY7==0)
	{
		adjust_count++;
	}
	else
		adjust_count=0;

	if(adjust_count>400)
		{
			clearoled=1;
			Angle_adjust=1;
			offset=0;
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
	if(1==Flag_Stop) //Stop the motor when battery voltage is too low
	{
		Flag_Stop=1;
		temp=1;
		BIN1_RESET;
		BIN2_RESET;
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
Function: zero-reference calibration
Parameters: none
Returns: none
**************************************************************************/
void Find_Zero(void)
{
	 static float count;

	//Initialization sets autorun_step0=0, so this step runs automatically
if(autorun_step0==0)  //Return to the midpoint
 {
		Position_Zero=POSITION_MIDDLE;//Set the midpoint target


	 //Downward-stabilization PID: settle the rod at the initial angle and position
		Balance_Pwm=Balance(Angle_Balance+2070)/8;   //Tilt PD control
		Position_Pwm=Pre_Position(Encoder);

	 //If too far from the midpoint, use PID to adjust gradually
		if(Encoder<7950)Moto=Incremental_PI(Encoder,POSITION_MIDDLE); //Closed-loop position control; enable PID after leaving the edge
		else	Moto=-Balance_Pwm+Position_Pwm;     //Read the PD controller PWM output

 //Require 200 detections at the initial angle and position before waiting for swing-up
 //Prepare swing-up: clear flags and motor PWM, set Target_Position=POSITION_MIDDL-668 and autorun_step0=1 to prevent re-entry
		if(Angle_Balance<(ANGLE_ORIGIN+300)&&Angle_Balance>(ANGLE_ORIGIN-300)&&(Encoder>(POSITION_MIDDLE-50)&&Encoder<(POSITION_MIDDLE+50)))  count++;
		if(Angle_Balance<(ANGLE_ORIGIN+300)&&Angle_Balance>(ANGLE_ORIGIN-300))count+=0.1;
		if(count>200)	autorun_step0=1,autorun_step1=0,Moto=0,Target_Position=POSITION_MIDDLE-668;//Stop at the midpoint and set the target for swing-up
	 }

	 //Limit motor speed during closed-loop position control
		if(Moto>2500)	Moto=2500;   //Limit speed during closed-loop position control
		if(Moto<-2500)Moto=-2500;
		Set_Pwm(Moto);//Control the motor
 }
/**************************************************************************
Function: automatic swing-up
Parameters: none
Returns: none
**************************************************************************/
void Auto_run(void)
{
	static u8 speed=0;
	static u8 help_count=0;
	static u16 pid_adjust=0;

	if(autorun_step1==0)  //Automatic swing-up step 1; always entered on the first run
	{
			 //Determine the reversal direction
			if((Angle_Balance>(ANGLE_ORIGIN-120)&&Angle_Balance<(ANGLE_ORIGIN+120)))
			{
				if(D_Angle_Balance<=0) right=1;
				else if(D_Angle_Balance>0) left=1;
			}

			//Determine speed and displacement when the rod returns to its initial position
			if(left==1)
			{
				if((Angle_Balance>(ANGLE_ORIGIN-50)&&Angle_Balance<(ANGLE_ORIGIN+50)))
				{
					left=0;
					Target_Position=POSITION_MIDDLE+800;
					if(speed>1) Target_Position=POSITION_MIDDLE+160; //Adjust the rod gradually until stabilization is possible
				}
			}

			else if(right==1)
			{
				if((Angle_Balance>(ANGLE_ORIGIN-50)&&Angle_Balance<(ANGLE_ORIGIN+50)))
				{
					right=0;
					Target_Position=POSITION_MIDDLE-482;
					if(speed>1) Target_Position=POSITION_MIDDLE-160; //Adjust the rod gradually until stabilization is possible
				}
			}

		   //Closed-loop position control
	  	 Moto=Position_PID(Encoder,Target_Position);

		 //The rod has reached the balance region; begin gradual adjustment
			if(Angle_Balance<(ANGLE_MIDDLE+385)&&Angle_Balance>(ANGLE_MIDDLE-385))
			{
				speed++;
			}

			//Check capture conditions: away from the rail edge, near upright and near-zero angular velocity
			if(Angle_Balance<(ANGLE_MIDDLE+120)&&Angle_Balance>(ANGLE_MIDDLE-120)&&(Encoder>6300&&Encoder<9300)&&(D_Angle_Balance>-30&&D_Angle_Balance<30))
			{
				speed++;
				success_count++;
			}

       else success_count = 0;//Clear the counter if conditions are not met

			//After three valid detections, mark capture success and set capture PID gains
			if(success_count>3)
			{
				autorun_step1=1,success_flag=1;
				Balance_KP=210,Balance_KD=150,Position_KP=8,Position_KD=130;//PID parameters at swing-up capture
			}

			//Limit the value
			if(Moto>4100)	Moto=4100;   //Limit speed during closed-loop position control
			if(Moto<-5100)Moto=-5100;
	}

		//Capture conditions met; enter normal balance
		else if(success_flag==1)//Capture at the highest point
		{

			 if(wait_count==0) Position_Zero=Encoder;//Before capture, use the current position as the balance target
			 Balance_Pwm =Balance(Angle_Balance);                                          //Angle PD control
			 if(++Position_Target>4)   Position_Pwm=Position(Encoder),Position_Target=0;    //Position PD control runs every 25 ms


			//After balancing for a while, move the target gradually to the midpoint
			 wait_count++;
			 if(wait_count>100&&wait_count<2000)
			 {
				 if(Position_Zero>8100) Position_Zero--;
				 else if(Position_Zero<8100)Position_Zero++;
			 }
			 if(wait_count>2000) wait_count = 2001;//Saturate the counter to prevent wraparound

			 //After successful capture, return PID gains from capture values to stabilization values
			 if(help_count==0)
			 {
				 pid_adjust ++ ;
				 if( pid_adjust%100==0) //Adjust gradually to avoid oscillation and instability
				 {
					 Balance_KP+=10;
					 Balance_KD+=10;
					 Position_KP += 0.5 ;
					 Position_KD +=10 ;
				 }
				 if(Balance_KP>400) Balance_KP=400;
				 if(Balance_KD>400) Balance_KD=400;
				 if(Position_KP>20) Position_KP=20;
				 if(Position_KD>300)Position_KD=300;
				 if(Balance_KP==400&&Balance_KD==400&&Position_KP==20&&Position_KD==300) help_count=1; //After adjustment, release the PID limits so the keys can change gains
			 }

				//Combine the outputs
				Moto=Balance_Pwm-Position_Pwm;     //Read the PD controller PWM output
		}
}
/**************************************************************************
Function: incremental PI controller
Parameters: measured encoder value and target speed
Returns: motor PWM
Use the incremental discrete PID equation
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k) is the current error
e(k-1) is the previous error, and so on
pwm is the incremental output
The speed loop uses PI control only
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)
**************************************************************************/
int Incremental_PI (int Encoder,int Target)
{
	 static float Bias,Pwm,Last_bias;
	 Bias=Encoder-Target;                                  //Calculate the error
	 Pwm+=10*(Bias-Last_bias)/20+10*Bias/20;   //Incremental PI controller
	 Last_bias=Bias;	                                     //Save the previous error
	 return Pwm;                                           //Incremental output
}

/**************************************************************************
Function: calculate rod angular rate
Parameters: none
Returns: none
**************************************************************************/
void Get_D_Angle_Balance(void)
{
		if(++D_Count>5) //Calculate angle differences over 25 ms
		{
			D_Angle_Balance=Mean_Filter(Angle_Balance-Last_Angle_Balance);	//Smooth the angular velocity to reduce noise
//			D_Angle_Balance=Angle_Balance-Last_Angle_Balance; // Rod angular-rate sample
			Last_Angle_Balance=Angle_Balance; //Save previous data
			D_Count=0;	//Clear the counter
		}
}

/**************************************************************************
Function: smoothing filter
Parameter: speed
Returns: filtered data
**************************************************************************/
int Mean_Filter(int sensor)
{
  u8 i;
  s32 Sum_Speed = 0;
  s16 Filter_Speed;
  static  s16 Speed_Buf[FILTERING_TIMES]={0};
  for(i = 1 ; i<FILTERING_TIMES; i++)
  {
    Speed_Buf[i - 1] = Speed_Buf[i];
  }
  Speed_Buf[FILTERING_TIMES - 1] =sensor;

  for(i = 0 ; i < FILTERING_TIMES; i++)
  {
    Sum_Speed += Speed_Buf[i];
  }
  Filter_Speed = (s16)(Sum_Speed / FILTERING_TIMES);//
	return Filter_Speed;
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

	  Position_Least =Encoder-Target;             //===
    Position_Bias *=0.8;
    Position_Bias += Position_Least*0.2;	             //First-order low-pass filter
	  Position_Differential=Position_Bias-Last_Position;
	  Last_Position=Position_Bias;
		Position_PWM=Position_Bias*Position_KP+Position_Differential*Position_KD; //Speed control
	  return Position_PWM;
}

/**************************************************************************
Function: downward-stabilization position PD control
Parameter: encoder
Returns: position-control PWM
作    者：平衡小车之家
**************************************************************************/
int Pre_Position(int Encoder)
{
    static float Position_PWM,Last_Position,Position_Bias,Position_Differential;
  	Position_Bias =Encoder-Position_Zero; //Calculate the error
		Position_Differential=Position_Bias-Last_Position;//Integrate the error
		Last_Position=Position_Bias;//Save the previous error
    Position_PWM=Position_Bias*25+Position_Differential*600; //Position control
		return Position_PWM;//Return value
}
