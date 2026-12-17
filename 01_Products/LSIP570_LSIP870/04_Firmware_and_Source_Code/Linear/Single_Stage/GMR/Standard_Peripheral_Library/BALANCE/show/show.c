/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update：2021-12-09

All rights reserved
***********************************************/
#include "show.h"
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
		u8 temp = countoffset*0.064;
		if(temp>58)
		{
			OLED_ShowNumber_F(58, 50, ((countoffset/2000.0f)*100), 2, 12);
			if(temp>73)OLED_ShowString_F(70,50,"%");
		}
		else
		{
			OLED_ShowNumber(58, 50, ((countoffset/2000.0f)*100), 2, 12);
			OLED_ShowString(70,50,"%");
		}
		if(countoffset!=0) OLED_ShowChar(temp,50,' ',12,0);
	}
	else
	{
	//Row 1: angle PD proportional gain Position_KP//
		OLED_ShowString(00,00,"B-KP");
		OLED_ShowNumber(40,00,Balance_KP,3,12);
		OLED_ShowString(57,00,"."),
		OLED_ShowNumber(61,00,(int)(Balance_KP*10)%10,1,12);

		OLED_ShowString(95,00,"A:");
		OLED_ShowNumber(108,00,Amplitude1,2,12);

		//Row 2: angle PD derivative gain//
		OLED_ShowString(00,10,"B-KD");
		OLED_ShowNumber(40,10,Balance_KD,3,12);
		OLED_ShowString(57,10,"."),
		OLED_ShowNumber(61,10,(int)(Balance_KD*10)%10,1,12);

		OLED_ShowString(95,10,"A:");
		OLED_ShowNumber(108,10,Amplitude2,2,12);
		//Row 3: encoder Position_KP//
		OLED_ShowString(00,20,"P-KP");
		OLED_ShowNumber(40,20,Position_KP,3,12);
		OLED_ShowString(57,20,"."),
		OLED_ShowNumber(61,20,(int)(Position_KP*10)%10,1,12);

		OLED_ShowString(95,20,"A:");
		OLED_ShowNumber(108,20,Amplitude3,2,12);
		//Row 4: encoder 1//
		OLED_ShowString(00,30,"P-KD");
		OLED_ShowNumber(40,30,Position_KD,3,12);
		OLED_ShowString(57,30,"."),
		OLED_ShowNumber(61,30,(int)(Position_KD*10)%10,1,12);

		OLED_ShowString(95,30,"A:");
		OLED_ShowNumber(108,30,Amplitude4,2,12);
		//Scrolling menu: select the PD parameter to adjust
		  if(Menu==1)
		{
			 OLED_ShowChar(75,00,'Y',12,1);
			 OLED_ShowChar(75,10,'N',12,1);
			 OLED_ShowChar(75,20,'N',12,1);
			 OLED_ShowChar(75,30,'N',12,1);
		}
		  else	if(Menu==2)
		{
			 OLED_ShowChar(75,00,'N',12,1);
			 OLED_ShowChar(75,10,'Y',12,1);
			 OLED_ShowChar(75,20,'N',12,1);
			 OLED_ShowChar(75,30,'N',12,1);
			}
	  else if(Menu==3)
		{
			 OLED_ShowChar(75,00,'N',12,1);
			 OLED_ShowChar(75,10,'N',12,1);
			 OLED_ShowChar(75,20,'Y',12,1);
			 OLED_ShowChar(75,30,'N',12,1);
			}
	  else if(Menu==4)
		{
			 OLED_ShowChar(75,00,'N',12,1);
			 OLED_ShowChar(75,10,'N',12,1);
			 OLED_ShowChar(75,20,'N',12,1);
			 OLED_ShowChar(75,30,'Y',12,1);
		  }

	//Row 5: voltage and target position//
			OLED_ShowString(80,40,"T:");
			OLED_ShowNumber(95,40,Position_Zero,5,12) ;
			OLED_ShowString(00,40,"VOL:");
			OLED_ShowString(41,40,".");
			OLED_ShowString(63,40,"V");
			OLED_ShowNumber(28,40,Voltage/100,2,12);
			OLED_ShowNumber(51,40,Voltage%100,2,12);

		 if(Voltage%100<10) 	OLED_ShowNumber(45,40,0,2,12);
		//Row 6: angular displacement sensor and encoder data//
		OLED_ShowString(80,50,"P:");    OLED_ShowNumber(95,50,Encoder,5,12);
		OLED_ShowString(0,50,"Agl:");  OLED_ShowNumber(30,50,Angle_Balance,4,12);
	}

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
