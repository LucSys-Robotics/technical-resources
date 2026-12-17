#include "key.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
/**************************************************************************
Function: initialize the keys
Parameters: none
Returns: none 
**************************************************************************/
void KEY_Init(void)
{
	RCC->APB2ENR|=1<<2;    //Enable the PORTA clock	   	 
	GPIOA->CRH&=0XFFF00FFF; 
	GPIOA->CRH|=0X00088000;
	
	GPIOA->CRL&=0X0F0FF0FF; 
	GPIOA->CRL|=0X80800800;
	
  GPIOA->ODR|=1<<2; //PA2 pull-up	
  GPIOA->ODR|=1<<7; //PA7 pull-up	
  GPIOA->ODR|=1<<5; //PA5 pull-up
	GPIOA->ODR|=3<<11; //PA11/12 pull-ups	
} 
/**************************************************************************
Function: scan the keys
Parameter: double-click detection interval
Returns: 0 = no action, 1 = single click, 2 = double click 
**************************************************************************/
u8 click_N_Double (u8 time)
{
		static	u8 flag_key,count_key,double_key;	
		static	u16 count_single,Forever_count;
	  if(KEY2==0)  Forever_count++;   //Long-press flag is not set
     else        Forever_count=0;
		if(0==KEY2&&0==flag_key)		flag_key=1;	
	  if(0==count_key)
		{
				if(flag_key==1) 
				{
					double_key++;
					count_key=1;	
				}
				if(double_key==2) 
				{
					double_key=0;
					count_single=0;
					return 2;//Action for a double click
				}
		}
		if(1==KEY2)			flag_key=0,count_key=0;
		
		if(1==double_key)
		{
			count_single++;
			if(count_single>time&&Forever_count<time)
			{
			double_key=0;
			count_single=0;	
			return 1;//Action for a single click
			}
			if(Forever_count>time)
			{
			double_key=0;
			count_single=0;	
			}
		}	
		return 0;
}
///**************************************************************************
//Function: scan the keys
//Parameters: none
//Returns: 0 = no action, 1 = single click 
//**************************************************************************/
u8 click(void)
{
			static u8 flag_key=1;//Key-release flag
			if(flag_key&&(KEY5==0||KEY11==0||KEY12==0))
			{
			flag_key=0;
			delay_ms(50);
			if(KEY5==0)return 5;	
      else if (KEY11==0) return 11;
      else if (KEY12==0)	return 12;		
			}
			else	flag_key=1;
			return 0;//No key pressed
}
/**************************************************************************
Function: detect a long press
Parameters: none
Returns: 0 = no action, 1 = two-second long press
**************************************************************************/
u8 Long_Press()
{
			static u16 Long_Press_count,Long_Press=0;
	    if(Long_Press==0&&KEY7==0)  Long_Press_count++;   //Long-press flag is not set
      else                       Long_Press_count=0; 
		  if(Long_Press_count>20)		
			{
				Long_Press=1;	
				Long_Press_count=0;
				return 1;
			}				
			 if(Long_Press==1)     //Set the long-press flag
			{
				  Long_Press=0;
			}
			return 0;
}

u8 Long_Press_KEY2(void)
{
			static u16 Long_Press_count,Long_Press=0;
	    if(Long_Press==0&&KEY2==0)  Long_Press_count++;   //Long-press flag is not set
      else                       Long_Press_count=0; 
		  if(Long_Press_count>200)		
			{
				Long_Press=1;	
				Long_Press_count=0;
				return 1;
			}				
			 if(Long_Press==1)     //Set the long-press flag
			{
				  Long_Press=0;
			}
			return 0;
}

