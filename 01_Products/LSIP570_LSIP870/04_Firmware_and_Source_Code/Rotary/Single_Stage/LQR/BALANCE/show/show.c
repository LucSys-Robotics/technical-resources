#include "show.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
unsigned char i,temp;          //Counter variable
unsigned char Send_Count; //Number of bytes to transmit over the serial port
float Vol;
extern float theta, theta_dot, alpha, alpha_dot, last_alpha;//Arm angle, arm angular velocity, rod tilt and rod angular velocity
/**************************************************************************
Function: update the OLED display
Parameters: none
Returns: none
**************************************************************************/
void oled_show(void)
{
	//Row 1: carriage displacement
	 OLED_ShowString(0,0,"a");
	 OLED_ShowString(36,0,":");  //Display information
	
	 if(alpha<0)
	 {
		 OLED_ShowString(46,0,"-");
		 OLED_ShowNumber(54,0,-(int)alpha,1,12); //Display the integer part
	   OLED_ShowString(62,0,".");        //Display the decimal point
     OLED_ShowNumber(68,0,-(alpha-(int)alpha)*100,2,12); //Display the integer part
     OLED_ShowString(92,0,"rad");           //Display the unit		
     if(-(alpha-(int)alpha)*100<10)
		 {
			 OLED_ShowNumber(68,0,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,0," ");
		 OLED_ShowNumber(54,0,(int)alpha,1,12); //Display the integer part
	   OLED_ShowString(62,0,".");        //Display the decimal point
     OLED_ShowNumber(68,0,(alpha-(int)alpha)*100,2,12); //Display the integer part
     OLED_ShowString(92,0,"rad");           //Display the unit	
     if((alpha-(int)alpha)*100<10)
		 {
			 OLED_ShowNumber(68,0,0,1,12); //Display the integer part
		 }			 
	 }

		//Row 2: carriage linear velocity//	
//	 OLED_ShowChinese_12(0,10,110,1);
	 OLED_ShowString(0,10,"a");
	 OLED_ShowChinese_12(8,10-2,111,1);
	 OLED_ShowChinese_12(16,10,112,1);
   OLED_ShowChinese_12(24,10,113,1);
	 OLED_ShowChinese_12(32,10,114,1);
	 OLED_ShowString(36,10,":");         //Display information
	 
	 if(alpha_dot<0)
	 {
		 OLED_ShowString(46,10,"-");
		 OLED_ShowNumber(54,10,-(int)alpha_dot,1,12); //Display the integer part
	   OLED_ShowString(62,10,".");        //Display the decimal point
     OLED_ShowNumber(68,10,-(alpha_dot-(int)alpha_dot)*100,2,12); //Display the integer part
     OLED_ShowString(84,10,"rad/s");           //Display the unit		
     if(-(alpha_dot-(int)alpha_dot)*100<10)
		 {
			 OLED_ShowNumber(68,10,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,10," ");
		 OLED_ShowNumber(54,10,(int)alpha_dot,1,12); //Display the integer part
	   OLED_ShowString(62,10,".");        //Display the decimal point
     OLED_ShowNumber(68,10,(alpha_dot-(int)alpha_dot)*100,2,12); //Display the integer part
     OLED_ShowString(84,10,"rad/s");           //Display the unit	
     if((alpha_dot-(int)alpha_dot)*100<10)
		 {
			 OLED_ShowNumber(68,10,0,1,12); //Display the integer part
		 }			 
	 }
					
		//Row 3: angle//	
	 OLED_ShowChinese_12(0,20+1,108,1);
	 OLED_ShowString(36,20,":");            //Display information
	 
	 if(theta<0)
	 {
		 OLED_ShowString(46,20,"-");
		 OLED_ShowNumber(54,20,-(int)theta,1,12); //Display the integer part
	   OLED_ShowString(62,20,".");        //Display the decimal point
     OLED_ShowNumber(68,20,-(theta-(int)theta)*100,2,12); //Display the integer part
     OLED_ShowString(92,20,"rad");           //Display the unit		
     if(-(theta-(int)theta)*100<10)
		 {
			 OLED_ShowNumber(68,20,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,20," ");
		 OLED_ShowNumber(54,20,(int)theta,1,12); //Display the integer part
	   OLED_ShowString(62,20,".");        //Display the decimal point
     OLED_ShowNumber(68,20,(theta-(int)theta)*100,2,12); //Display the integer part
     OLED_ShowString(92,20,"rad");           //Display the unit	
     if((theta-(int)theta)*100<10)
		 {
			 OLED_ShowNumber(68,20,0,1,12); //Display the integer part
		 }			 
	 }

		//Row 4: angular velocity//	
	 OLED_ShowChinese_12(0,30+1,108,1);
	 OLED_ShowChinese_12(8,30-2,111,1);
	 OLED_ShowChinese_12(16,30,112,1);
	 OLED_ShowChinese_12(24,30,113,1);
	 OLED_ShowChinese_12(32,30,114,1);
	 OLED_ShowString(36,30,":");           //Display information

	 if(theta_dot<0)
	 {
		 OLED_ShowString(46,30,"-");
		 OLED_ShowNumber(54,30,-(int)theta_dot,1,12); //Display the integer part
	   OLED_ShowString(62,30,".");        //Display the decimal point
     OLED_ShowNumber(68,30,-(theta_dot-(int)theta_dot)*100,2,12); //Display the integer part
     OLED_ShowString(84,30,"rad/s");           //Display the unit		
     if(-(theta_dot-(int)theta_dot)*100<10)
		 {
			 OLED_ShowNumber(68,30,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,30," ");
		 OLED_ShowNumber(54,30,(int)theta_dot,1,12); //Display the integer part
	   OLED_ShowString(62,30,".");        //Display the decimal point
     OLED_ShowNumber(68,30,(theta_dot-(int)theta_dot)*100,2,12); //Display the integer part
     OLED_ShowString(84,30,"rad/s");           //Display the unit	
     if((theta_dot-(int)theta_dot)*100<10)
		 {
			 OLED_ShowNumber(68,30,0,1,12); //Display the integer part
		 }			 
	 }	
			
	//Row 5: voltage and target position//			
//			OLED_ShowString(80,40,"T:");	  
//			OLED_ShowNumber(95,40,Position_Zero,5,12) ; 
			OLED_ShowString(00,40,"VOL:");
			OLED_ShowString(41,40,".");
			OLED_ShowString(63,40,"V");
			OLED_ShowNumber(28,40,Voltage/100,2,12);
			OLED_ShowNumber(51,40,Voltage%100,2,12);
		 if(Voltage%100<10) 	OLED_ShowNumber(45,40,0,2,12);
		//Row 6: angular displacement sensor and encoder data//
		OLED_ShowString(80,50,"P:");    OLED_ShowNumber(95,50,Encoder,5,12); 
		OLED_ShowString(0,50,"ADC:");  OLED_ShowNumber(30,50,Angle_Balance,4,12);
		//Refresh//
		OLED_Refresh_Gram();	
	}

/**************************************************************************
Function: transmit virtual-oscilloscope data to the PC; disable the display
Parameters: none
Returns: none
作    者：平衡小车之家
**************************************************************************/
void DataScope(void)
{   
		DataScope_Get_Channel_Data( Angle_Balance, 1 );      
		DataScope_Get_Channel_Data( Encoder, 2 );         
		DataScope_Get_Channel_Data( 0, 3 );              
//		DataScope_Get_Channel_Data( 0 , 4 );   
//		DataScope_Get_Channel_Data(0, 5 ); // Replace 0 with the value to display
//		DataScope_Get_Channel_Data(0 , 6 ); // Replace 0 with the value to display
//		DataScope_Get_Channel_Data(0, 7 );
//		DataScope_Get_Channel_Data( 0, 8 ); 
//		DataScope_Get_Channel_Data(0, 9 );  
//		DataScope_Get_Channel_Data( 0 , 10);
		Send_Count = DataScope_Data_Generate(3);
		for( i = 0 ; i < Send_Count; i++) 
		{
		while((USART1->SR&0X40)==0);  
		USART1->DR = DataScope_OutPut_Buffer[i]; 
		}
}	

//Prompt: the rod needs alignment; press Next to begin
void show_Tips(void)
{
 //Start the angle-sensor alignment check; follow the prompts and press User to confirm
  OLED_ShowChinese_12(28,0,0,1);
	OLED_ShowChinese_12(42,0,1,1);
	OLED_ShowChinese_12(56,0,2,1);
	OLED_ShowChinese_12(70,0,3,1);
	OLED_ShowChinese_12(84,0,4,1);
	OLED_ShowChinese_12(98,0,5,1);
	OLED_ShowChinese_12(112,0,6,1);
	OLED_ShowChinese_12(0,16,7,1);
	OLED_ShowChinese_12(14,16,8,1);
	OLED_ShowChinese_12(28,16,9,1);
	OLED_ShowChinese_12(42,16,10,1);
	OLED_ShowChinese_12(56,16,11,1);
	OLED_ShowChinese_12(70,16,12,1);
	OLED_ShowChinese_12(84,16,13,1);
	OLED_ShowChinese_12(98,16,14,1);
	OLED_ShowChinese_12(112,16,15,1);
	OLED_ShowChinese_12(0,32,16,1);
	OLED_ShowChinese_12(14,32,17,1);
	OLED_ShowChinese_12(28,32,18,1);
	OLED_ShowChinese_12(42,32,19,1);
	OLED_ShowChinese_12(56,32,20,1);
	OLED_ShowChinese_12(70,32,21,1);
	OLED_ShowChinese_12(84,32,22,1);
	OLED_ShowChinese_12(98,32,23,1);
	OLED_ShowChinese_12(112,32,24,1);
	OLED_ShowChinese_12(0,48,25,1);
	OLED_ShowChinese_12(14,48,26,1);
	OLED_ShowChinese_12(28,48,27,1);
	OLED_ShowChinese_12(42,48,28,1);
	OLED_ShowChinese_12(46,48,28,1);
	OLED_ShowChinese_12(50,48,28,1);
	
	OLED_Refresh_Gram();
}

//Page 0: secure the pendulum and let the rod hang vertically at rest; press Next to continue
void step_0(void)
{
  OLED_ShowChinese_12(0,0,12,1);
	OLED_ShowChinese_12(14,0,29,1);
	OLED_ShowChinese_12(28,0,30,1);
	OLED_ShowChinese_12(42,0,31,1);
	OLED_ShowChinese_12(56,0,32,1);
	OLED_ShowChinese_12(70,0,33,1);
	OLED_ShowChinese_12(84,0,34,1);
	OLED_ShowChinese_12(98,0,11,1);
	OLED_ShowChinese_12(112,0,35,1);
	OLED_ShowChinese_12(0,16,36,1);
	OLED_ShowChinese_12(14,16,37,1);
	OLED_ShowChinese_12(28,16,38,1);
	OLED_ShowChinese_12(42,16,39,1);
	OLED_ShowChinese_12(56,16,40,1);
	OLED_ShowChinese_12(70,16,41,1);
	OLED_ShowChinese_12(84,16,42,1);
	OLED_ShowChinese_12(98,16,43,1);
	OLED_ShowChinese_12(112,16,44,1);
	OLED_ShowChinese_12(0,32,45,1);
	OLED_ShowChinese_12(14,32,46,1);
	OLED_ShowChinese_12(28,32,19,1);
	OLED_ShowChinese_12(42,32,47,1);
	OLED_ShowChinese_12(56,32,48,1);
	OLED_ShowChinese_12(70,32,49,1);
	OLED_ShowChinese_12(84,32,50,1);
	OLED_ShowChinese_12(98,32,51,1);
	OLED_ShowChinese_12(112,32,24,1);
	OLED_ShowChinese_12(0,48,41,1);
	OLED_ShowChinese_12(14,48,52,1);
	OLED_ShowChinese_12(28,48,53,1);
	OLED_ShowChinese_12(42,48,24,1);
	OLED_ShowChinese_12(56,48,25,1);
	OLED_ShowChinese_12(70,48,54,1);
	OLED_ShowChinese_12(84,48,55,1);
	OLED_ShowChinese_12(98,48,28,1);
	OLED_ShowChinese_12(102,48,28,1);
	OLED_ShowChinese_12(106,48,28,1);
	OLED_Refresh_Gram();
}

//Page 1: loosen the two screws connecting the rod and angle sensor, then turn the rod adjustment knob
void step_1(void)
{
	OLED_ShowChinese(0,0,60,1);
	OLED_ShowChinese(16,0,61,1);
	OLED_ShowChinese(32,0,62,1);
	OLED_ShowChinese(48,0,7,1);
	OLED_ShowChinese(64,0,8,1);
	OLED_ShowChinese(80,0,63,1);
	OLED_ShowChinese(96,0,64,1);
	OLED_ShowChinese(112,0,65,1);
	OLED_ShowChinese(0,16,66,1);
	OLED_ShowChinese(16,16,67,1);
	OLED_ShowChinese(32,16,68,1);
	OLED_ShowChinese(48,16,69,1);
	OLED_ShowChinese(64,16,70,1);
	OLED_ShowChinese(80,16,71,1);
	OLED_ShowChinese(96,16,72,1);
	OLED_ShowChinese(112,16,73,1);
	OLED_ShowChinese(0,32,74,1);
	OLED_ShowChinese(16,32,75,1);
	OLED_ShowChinese(32,32,19,1);
	OLED_ShowChinese(48,32,76,1);
	OLED_ShowChinese(64,32,17,1);
	OLED_ShowChinese(80,32,77,1);
	OLED_ShowChinese(96,32,48,1);
	OLED_ShowChinese(112,32,5,1);
	OLED_ShowChinese(0,48,6,1);
	OLED_ShowChinese(16,48,7,1);
	OLED_ShowChinese(32,48,8,1);
	OLED_ShowChinese(48,48,27,1);
	OLED_ShowChinese(64,48,28,1);
	OLED_ShowChinese(80,48,29,1);
	OLED_ShowChinese(96,48,17,1);
	OLED_ShowChinese(112,48,41,1);	
	OLED_Refresh_Gram();
}

//Page 2: with the rod hanging vertically, set ADC to 1010-1030, then tighten the connection screws
void step_2(void)
{
	OLED_ShowChinese(0,0,78,1);
	OLED_ShowChinese(16,0,7,1);
	OLED_ShowChinese(32,0,8,1);
	OLED_ShowChinese(48,0,42,1);
	OLED_ShowChinese(64,0,43,1);
	OLED_ShowChinese(80,0,44,1);
	OLED_ShowChinese(96,0,45,1);
	OLED_ShowChinese(112,0,79,1);
	OLED_ShowChar(0,16,'A',16,1);
	OLED_ShowChar(8,16,'D',16,1);
	OLED_ShowChar(16,16,'C',16,1);
	OLED_ShowChinese(24,16,71,1);
	OLED_ShowChinese(40,16,31,1);
	OLED_ShowChinese(56,16,80,1);
	OLED_ShowNumber(72,16,1010,4,16);
	OLED_ShowChinese(104,16,33,1);//To
	OLED_ShowNumber(0,32,1030,4,16);
	OLED_ShowChinese(32,32,34,1);
	OLED_ShowChinese(48,32,35,1); //Between
	OLED_ShowChinese(64,32,17,1);
	OLED_ShowChinese(80,32,77,1);
	OLED_ShowChinese(96,32,48,1);
	OLED_ShowChinese(112,32,19,1);
	OLED_ShowChinese(0,48,81,1);
	OLED_ShowChinese(16,48,61,1);
	OLED_ShowChinese(32,48,62,1);
	OLED_ShowChinese(48,48,7,1);
	OLED_ShowChinese(64,48,8,1);
	OLED_ShowChinese(80,48,63,1);
	OLED_ShowChinese(96,48,64,1);
	OLED_ShowChinese(112,48,65,1);
	OLED_Refresh_Gram();
}


//Page 3: tighten the angle-sensor screws; press User to check the alignment
void step_3(void)
{
	OLED_ShowChinese(0,0,66,1);
	OLED_ShowChinese(16,0,67,1);
	OLED_ShowChinese(32,0,68,1);
	OLED_ShowChinese(48,0,69,1);
	OLED_ShowChinese(64,0,70,1);
	OLED_ShowChinese(80,0,71,1);
	OLED_ShowChinese(96,0,72,1);
	OLED_ShowChinese(112,0,73,1);
	OLED_ShowChinese(0,16,74,1);
	OLED_ShowChinese(16,16,75,1);
	OLED_ShowChinese(32,16,18,1); // 。
	OLED_ShowChinese(48,16,5,1);//After adjustment, press User to check
	OLED_ShowChinese(64,16,6,1);
	OLED_ShowChinese(80,16,46,1);
	OLED_ShowChinese(96,16,47,1);
	OLED_ShowChinese(112,16,48,1);
	OLED_ShowChinese(0,32,9,1);
	OLED_ShowChinese(16,32,10,1);
	OLED_ShowChinese(32,32,11,1);
	OLED_ShowChinese(48,32,12,1);
	OLED_ShowChinese(64,32,13,1);
	OLED_ShowChinese(80,32,14,1);
	OLED_ShowChinese(96,32,56,1);
	OLED_ShowChinese(112,32,94,1);
	OLED_ShowChar(24,48,'A',16,1);
	OLED_ShowChar(32,48,'D',16,1);
	OLED_ShowChar(40,48,'C',16,1);
  OLED_ShowNumber(78,48,Angle_Balance,4,16);
	OLED_Refresh_Gram();
}

//Check page: checking alignment...10. Keep the rod still
void check_display(void)
{
	OLED_ShowChinese_12(21,0,56,1);
	OLED_ShowChinese_12(35,0,57,1);
	OLED_ShowChinese_12(49,0,58,1);
	OLED_ShowChinese_12(63,0,59,1);
	OLED_ShowChinese_12(77,0,60,1);
	OLED_ShowChinese_12(91,0,61,1);
	OLED_ShowChinese_12(105,0,62,1);
	OLED_ShowChinese_12(0,16,63,1);
	OLED_ShowChinese_12(14,16,64,1);
	OLED_ShowChinese_12(28,16,65,1);
	OLED_ShowChinese_12(46,16,28,1);
	OLED_ShowChinese_12(53,16,28,1);
	OLED_ShowChinese_12(60,16,28,1);
	OLED_ShowChinese_12(67,16,28,1);
	OLED_ShowChinese_12(74,16,28,1);
	OLED_ShowChinese_12(81,16,28,1);
	//Countdown
	//Keep the rod still
	OLED_ShowChinese_12(14,32,12,1);
	OLED_ShowChinese_12(28,32,43,1);
	OLED_ShowChinese_12(42,32,44,1);
	OLED_ShowChinese_12(56,32,36,1);
	OLED_ShowChinese_12(70,32,37,1);
	OLED_ShowChinese_12(84,32,45,1);
	OLED_ShowChinese_12(98,32,46,1);
	OLED_ShowChar(24,48,'A',16,1);
	OLED_ShowChar(32,48,'D',16,1);
	OLED_ShowChar(40,48,'C',16,1);
  OLED_ShowNumber(78,48,Angle_Balance,4,16);
	OLED_Refresh_Gram();
}

//Success page: alignment complete; press User to enter normal operation
void success_display(void)
{
	OLED_ShowChinese(32,4,5,1);      /*Adjust*/
	OLED_ShowChinese(48,4,6,1);      /*Adjustment*/
	OLED_ShowChinese(64,4,47,1);     /*Success*/
	OLED_ShowChinese(80,4,87,1);     /*Success*/
	OLED_ShowChinese(24,24,9,1);     /*Press*/
	OLED_ShowChinese(40,24,10,1);    /*Down*/
	OLED_ShowChinese(56,24,11,1);    /*User*/
	OLED_ShowChinese(72,24,12,1);    /*User*/
	OLED_ShowChinese(88,24,13,1);    /*Press*/
	OLED_ShowChinese(104,24,14,1);   /*Key*/
	OLED_ShowChinese(0,44,88,1);     /*Enter*/
	OLED_ShowChinese(16,44,89,1);    /*Enter*/
	OLED_ShowChinese(32,44,90,1);    /*System*/
	OLED_ShowChinese(48,44,91,1);	   /*System*/
	OLED_Refresh_Gram();
}

//Failure page: check failed; repeat the alignment
void fail_display(void)
{
	OLED_ShowChinese(24,16,56,1);
	OLED_ShowChinese(40,16,94,1);
	OLED_ShowChinese(56,16,100,1);
	OLED_ShowChinese(72,16,101,1);
	OLED_ShowChinese(88,16,102,1);
	OLED_ShowChinese(24,32,0,1);
	OLED_ShowChinese(40,32,103,1);
	OLED_ShowChinese(56,32,104,1);
	OLED_ShowChinese(72,32,5,1);
	OLED_ShowChinese(88,32,6,1);
	OLED_Refresh_Gram();
}
