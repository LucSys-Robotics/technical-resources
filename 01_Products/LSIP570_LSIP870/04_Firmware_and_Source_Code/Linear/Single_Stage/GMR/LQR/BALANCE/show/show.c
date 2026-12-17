#include "show.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
unsigned char i,temp;          //Counter variable
unsigned char Send_Count; //Number of bytes to transmit over the serial port
float Vol;
extern u8 success_flag;
extern float D_Angle_Balance;
/**************************************************************************
Function: update the OLED display
Parameters: none
Returns: none
**************************************************************************/
void oled_show(void)
{
	u8 temp = countoffset*0.170f;
	if(clearoled)
	{
		OLED_Clear();
		OLED_Refresh_Gram();
		clearoled=0;
		return;
	}
		if(Angle_adjust==1)
	{
		OLED_ShowString(0, 0, "Angle adjust");
		OLED_ShowString(0, 20, "wait:");
		OLED_ShowNumber(60, 20, waitforstatic, 3, 12);

		if(start_adjust==0)
			OLED_ShowString(0,35,"please wait...");
		else if (start_adjust==1)
			OLED_ShowString(0,35,"start adjust...");

		//Progress bar
		if(temp>58)
		{
			OLED_ShowNumber_F(58, 50, ((countoffset/750.0f)*100), 2, 12);
			if(temp>73)OLED_ShowString_F(70,50,"%");
		}
		else
		{
			OLED_ShowNumber(58, 50, ((countoffset/750.0f)*100), 2, 12);
			OLED_ShowString(70,50,"%");
		}
		if(countoffset!=0) OLED_ShowChar(temp,50,' ',12,0);
	}
	else
	{
	 //Row 1: carriage displacement
	 OLED_ShowString(0,0,"x");
	 OLED_ShowString(36,0,":");  //Display information
	
	 if(x<0)
	 {
		 OLED_ShowString(46,0,"-");
		 OLED_ShowNumber(54,0,-(int)x,1,12); //Display the integer part
	   OLED_ShowString(62,0,".");        //Display the decimal point
     OLED_ShowNumber(68,0,-(x-(int)x)*100,2,12); //Display the integer part
     OLED_ShowString(92,0,"m");           //Display the unit		
     if(-(x-(int)x)*100<10)
		 {
			 OLED_ShowNumber(68,0,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,0," ");
		 OLED_ShowNumber(54,0,(int)x,1,12); //Display the integer part
	   OLED_ShowString(62,0,".");        //Display the decimal point
     OLED_ShowNumber(68,0,(x-(int)x)*100,2,12); //Display the integer part
     OLED_ShowString(92,0,"m");           //Display the unit	
     if((x-(int)x)*100<10)
		 {
			 OLED_ShowNumber(68,0,0,1,12); //Display the integer part
		 }			 
	 }

		//Row 2: carriage linear velocity//	
	 OLED_ShowChinese_12(0,10,110,1);
	 OLED_ShowChinese_12(8,10-2,111,1);
	 OLED_ShowChinese_12(16,10,112,1);
   OLED_ShowChinese_12(24,10,113,1);
	 OLED_ShowChinese_12(32,10,114,1);
	 OLED_ShowString(36,10,":");         //Display information
	 
	 if(x_speed<0)
	 {
		 OLED_ShowString(46,10,"-");
		 OLED_ShowNumber(54,10,-(int)x_speed,1,12); //Display the integer part
	   OLED_ShowString(62,10,".");        //Display the decimal point
     OLED_ShowNumber(68,10,-(x_speed-(int)x_speed)*100,2,12); //Display the integer part
     OLED_ShowString(92,10,"m/s");           //Display the unit		
     if(-(x_speed-(int)x_speed)*100<10)
		 {
			 OLED_ShowNumber(68,10,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,10," ");
		 OLED_ShowNumber(54,10,(int)x_speed,1,12); //Display the integer part
	   OLED_ShowString(62,10,".");        //Display the decimal point
     OLED_ShowNumber(68,10,(x_speed-(int)x_speed)*100,2,12); //Display the integer part
     OLED_ShowString(92,10,"m/s");           //Display the unit	
     if((x_speed-(int)x_speed)*100<10)
		 {
			 OLED_ShowNumber(68,10,0,1,12); //Display the integer part
		 }			 
	 }
					
		//Row 3: angle//	
	 OLED_ShowChinese_12(0,20+1,108,1);
	 OLED_ShowString(36,20,":");            //Display information
	 
	 if(angle<0)
	 {
		 OLED_ShowString(46,20,"-");
		 OLED_ShowNumber(54,20,-(int)angle,1,12); //Display the integer part
	   OLED_ShowString(62,20,".");        //Display the decimal point
     OLED_ShowNumber(68,20,-(angle-(int)angle)*100,2,12); //Display the integer part
     OLED_ShowString(92,20,"rad");           //Display the unit		
     if(-(angle-(int)angle)*100<10)
		 {
			 OLED_ShowNumber(68,20,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,20," ");
		 OLED_ShowNumber(54,20,(int)angle,1,12); //Display the integer part
	   OLED_ShowString(62,20,".");        //Display the decimal point
     OLED_ShowNumber(68,20,(angle-(int)angle)*100,2,12); //Display the integer part
     OLED_ShowString(92,20,"rad");           //Display the unit	
     if((angle-(int)angle)*100<10)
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

	 if(angle_speed<0)
	 {
		 OLED_ShowString(46,30,"-");
		 OLED_ShowNumber(54,30,-(int)angle_speed,1,12); //Display the integer part
	   OLED_ShowString(62,30,".");        //Display the decimal point
     OLED_ShowNumber(68,30,-(angle_speed-(int)angle_speed)*100,2,12); //Display the integer part
     OLED_ShowString(84,30,"rad/s");           //Display the unit		
     if(-(angle_speed-(int)angle_speed)*100<10)
		 {
			 OLED_ShowNumber(68,30,0,1,12); //Display the integer part
		 }			 
	 }
	 else
	 {
		 OLED_ShowString(46,30," ");
		 OLED_ShowNumber(54,30,(int)angle_speed,1,12); //Display the integer part
	   OLED_ShowString(62,30,".");        //Display the decimal point
     OLED_ShowNumber(68,30,(angle_speed-(int)angle_speed)*100,2,12); //Display the integer part
     OLED_ShowString(84,30,"rad/s");           //Display the unit	
     if((angle_speed-(int)angle_speed)*100<10)
		 {
			 OLED_ShowNumber(68,30,0,1,12); //Display the integer part
		 }			 
	 }	
	//Row 5: voltage//			

			OLED_ShowString(00,40,"VOL:");
			OLED_ShowString(41,40,".");
			OLED_ShowString(63,40,"V");
			OLED_ShowNumber(28,40,Voltage/100,2,12);
			OLED_ShowNumber(51,40,Voltage%100,2,12);
			
		 if(Voltage%100<10) 	OLED_ShowNumber(45,40,0,2,12);
	 
		//Row 6: angular displacement sensor and encoder data//
		OLED_ShowString(80,50,"P:");    OLED_ShowNumber(95,50,Encoder,5,12); 
		OLED_ShowString(0,50,"ADC:");  OLED_ShowNumber(30,50,Angle_Balance,4,12);
	}
		//Refresh//
		OLED_Refresh_Gram();	
	}

