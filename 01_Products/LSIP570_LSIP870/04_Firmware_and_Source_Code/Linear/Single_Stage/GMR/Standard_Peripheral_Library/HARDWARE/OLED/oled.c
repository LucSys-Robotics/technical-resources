/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update£º2021-12-09

All rights reserved
***********************************************/
#include "oled.h"
#include "stdlib.h"
#include "oledfont.h"  	 
#include "delay.h"
	   
u8 OLED_GRAM[128][8];	 
void OLED_Refresh_Gram(void)
{
	u8 i,n;		    
	for(i=0;i<8;i++)  
	{  
		OLED_WR_Byte (0xb0+i,OLED_CMD);    //Set the page address (0-7)
		OLED_WR_Byte (0x00,OLED_CMD);      //Set the low column-address bits
		OLED_WR_Byte (0x10,OLED_CMD);      //Set the high column-address bits   
		for(n=0;n<128;n++)OLED_WR_Byte(OLED_GRAM[n][i],OLED_DATA); 
	}   
}

//Write one byte to the OLED
//dat: data or command to write
//cmd: 0 = command, 1 = data
void OLED_WR_Byte(u8 dat,u8 cmd)
{	
	u8 i;			  
	if(cmd)
	  OLED_RS_Set();
	else 
	  OLED_RS_Clr();		  
	for(i=0;i<8;i++)
	{			  
		OLED_SCLK_Clr();
		if(dat&0x80)
		   OLED_SDIN_Set();
		else 
		   OLED_SDIN_Clr();
		OLED_SCLK_Set();
		dat<<=1;   
	}				 		  
	OLED_RS_Set();   	  
} 

	  	  
//Enable the OLED display    
void OLED_Display_On(void)
{
	OLED_WR_Byte(0X8D,OLED_CMD);  //SET DCDC command
	OLED_WR_Byte(0X14,OLED_CMD);  //DCDC ON
	OLED_WR_Byte(0XAF,OLED_CMD);  //DISPLAY ON
}
//Disable the OLED display     
void OLED_Display_Off(void)
{
	OLED_WR_Byte(0X8D,OLED_CMD);  //SET DCDC command
	OLED_WR_Byte(0X10,OLED_CMD);  //DCDC OFF
	OLED_WR_Byte(0XAE,OLED_CMD);  //DISPLAY OFF
}		   			 
//Clear the display to black	  
void OLED_Clear(void)  
{  
	u8 i,n;  
	for(i=0;i<8;i++)for(n=0;n<128;n++)OLED_GRAM[n][i]=0X00;  
	OLED_Refresh_Gram();//Update the display
}
//Draw a pixel 
//x:0~127
//y:0~63
//t: 1 = set, 0 = clear				   
void OLED_DrawPoint(u8 x,u8 y,u8 t)
{
	u8 pos,bx,temp=0;
	if(x>127||y>63)return;//Out of range
	pos=7-y/8;
	bx=y%8;
	temp=1<<(7-bx);
	if(t)OLED_GRAM[x][pos]|=temp;
	else OLED_GRAM[x][pos]&=~temp;	    
}


//Display a character at the specified position, including partial characters
//x:0~127
//y:0~63
//mode: 0 = inverted, 1 = normal				 
//size: select 16- or 12-pixel font 
void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 size,u8 mode)
{      			    
	u8 temp,t,t1;
	u8 y0=y;
	chr=chr-' ';//Calculate the offset value				   
    for(t=0;t<size;t++)
    {   
		if(size==12)temp=oled_asc2_1206[chr][t];  //Use the 1206 font
		else temp=oled_asc2_1608[chr][t];		 //Use the 1608 font 	                          
        for(t1=0;t1<8;t1++)
		{
			if(temp&0x80)OLED_DrawPoint(x,y,mode);
			else OLED_DrawPoint(x,y,!mode);
			temp<<=1;
			y++;
			if((y-y0)==size)
			{
				y=y0;
				x++;
				break;
			}
		}  	 
    }          
}
//Calculate m to the power n
u32 oled_pow(u8 m,u8 n)
{
	u32 result=1;	 
	while(n--)result*=m;    
	return result;
}				  
//Display two digits
//x,y: starting coordinates	 
//len: number of digits
//size: font size
//mode: 0 = filled, 1 = overlay
//num: value (0-4294967295)	 		  
void OLED_ShowNumber(u8 x,u8 y,u32 num,u8 len,u8 size)
{         	
	u8 t,temp;
	u8 enshow=0;						   
	for(t=0;t<len;t++)
	{
		temp=(num/oled_pow(10,len-t-1))%10;
		if(enshow==0&&t<(len-1))
		{
			if(temp==0)
			{
				OLED_ShowChar(x+(size/2)*t,y,' ',size,1);
				continue;
			}else enshow=1; 
		 	 
		}
	 	OLED_ShowChar(x+(size/2)*t,y,temp+'0',size,1); 
	}
} 

//Display a string
//x,y: starting coordinates  
//*p: start address of the string
//Use the 16-pixel font
void OLED_ShowString(u8 x,u8 y,const u8 *p)
{
#define MAX_CHAR_POSX 122
#define MAX_CHAR_POSY 58          
    while(*p!='\0')
    {       
        if(x>MAX_CHAR_POSX){x=0;y+=16;}
        if(y>MAX_CHAR_POSY){y=x=0;OLED_Clear();}
        OLED_ShowChar(x,y,*p,12,1);	 
        x+=8;
        p++;
    }  
}	   

//Display 16x16 Song-style Chinese glyphs
void OLED_ShowChinese(u8 x,u8 y,u16 chr,u8 mode)
{      			    
//	u8 temp,t,t1;
//	u8 y0=y;
//  for(t=0;t<32;t++)
//	{
//		temp=asc2_Chinese[chr][t];
//		for(t1=0;t1<8;t1++)
//		{
//			if(temp&0x80)OLED_DrawPoint(x,y,mode);
//			else OLED_DrawPoint(x,y,!mode);
//			temp<<=1;
//			y++;
//			if((y-y0)==16)
//			{
//				y=y0;
//				x++;
//				break;
//			}
//		}	 		
//	}	        
}


void OLED_ShowChinese_12(u8 x,u8 y,u16 chr,u8 mode)
{      			    
//	u8 temp,t,t1;
//	u8 y0=y;
//  for(t=0;t<28;t++)
//	{
//		temp=asc2_Chinese_12[chr][t];
//		for(t1=0;t1<8;t1++)
//		{
//			if(temp&0x80)OLED_DrawPoint(x,y,mode);
//			else OLED_DrawPoint(x,y,!mode);
//			temp<<=1;
//			y++;
//			if((y-y0)==16)
//			{
//				y=y0;
//				x++;
//				break;
//			}
//		}	 		
//	}	        
}

//Display digits inverted
void OLED_ShowNumber_F(u8 x,u8 y,u32 num,u8 len,u8 size)
{
	u8 t,temp;
	u8 enshow=0;
	for(t=0;t<len;t++)
	{
		temp=(num/oled_pow(10,len-t-1))%10;
		if(enshow==0&&t<(len-1))
		{
			if(temp==0)
			{
				OLED_ShowChar(x+(size/2)*t,y,' ',size,0);
				continue;
			}else enshow=1;

		}
	 	OLED_ShowChar(x+(size/2)*t,y,temp+'0',size,0);
	}
}
//Display a string inverted
void OLED_ShowString_F(u8 x,u8 y,const char *p)
{
#define MAX_CHAR_POSX 122
#define MAX_CHAR_POSY 58
    while(*p!='\0')
    {
        if(x>MAX_CHAR_POSX){x=0;y+=16;}
        if(y>MAX_CHAR_POSY){y=x=0;OLED_Clear();}
        OLED_ShowChar(x,y,*p,12,0);
        x+=8;
        p++;
    }
}

/**************************************************************************
Function: Initialize the OLED
Input   : none
Output  : none
Function: initialize the OLED	
Parameters: none 
Returns: none
**************************************************************************/					    
void OLED_Init(void)
{ 	
  GPIO_InitTypeDef GPIO_InitStructure;
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE); 				 //Enable the PORTB clock
  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3|GPIO_Pin_4|GPIO_Pin_5;//Configure the port
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;      				 //Push-pull output
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;     					 //2M
  GPIO_Init(GPIOB, &GPIO_InitStructure);					               //Initialize GPIO using the specified parameters 
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);          //Enable the PORTA clock
  GPIO_InitStructure.GPIO_Pin =  GPIO_Pin_15;
  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;               //Configure as output
  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
  GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	PWR_BackupAccessCmd(ENABLE); //Allow writes to RTC and backup registers
	RCC_LSEConfig(RCC_LSE_OFF);  //Disable the external low-speed oscillator before using PC13/14/15 as general-purpose I/O
	BKP_TamperPinCmd(DISABLE);   //Disable tamper detection to use PC13 as general-purpose I/O
	PWR_BackupAccessCmd(DISABLE);//Disable writes to backup registers

	OLED_RST_Clr();
	delay_ms(100);
	OLED_RST_Set(); 
					  
	OLED_WR_Byte(0xAE,OLED_CMD); //Disable the display
	OLED_WR_Byte(0xD5,OLED_CMD); //Set the clock divider and oscillator frequency
	OLED_WR_Byte(80,OLED_CMD);   //Bits 3:0 divider; bits 7:4 oscillator frequency
	OLED_WR_Byte(0xA8,OLED_CMD); //Set the multiplex ratio
	OLED_WR_Byte(0X3F,OLED_CMD); //Default 0x3F (1/64) 
	OLED_WR_Byte(0xD3,OLED_CMD); //Set the display offset
	OLED_WR_Byte(0X00,OLED_CMD); //Default zero

	OLED_WR_Byte(0x40,OLED_CMD); //Set the display start line using bits 5:0
													    
	OLED_WR_Byte(0x8D,OLED_CMD); //Configure the charge pump
	OLED_WR_Byte(0x14,OLED_CMD); //Bit 2 enables or disables it
	OLED_WR_Byte(0x20,OLED_CMD); //Set the memory-addressing mode
	OLED_WR_Byte(0x02,OLED_CMD); //Bits 1:0: 00 = column mode, 01 = row mode, 10 = page mode (default)
	OLED_WR_Byte(0xA1,OLED_CMD); //Segment remap: bit 0 = 0 maps 0 to 0; bit 0 = 1 maps 0 to 127
	OLED_WR_Byte(0xC0,OLED_CMD); //COM scan direction: bit 3 = 0 normal, 1 remapped COM[N-1] to COM0; N is the multiplex count
	OLED_WR_Byte(0xDA,OLED_CMD); //Configure COM hardware pins
	OLED_WR_Byte(0x12,OLED_CMD); //Configure bits 5:4
		 
	OLED_WR_Byte(0x81,OLED_CMD); //Set contrast
	OLED_WR_Byte(0xEF,OLED_CMD); //Range 1-255, default 0x7F; higher values are brighter
	OLED_WR_Byte(0xD9,OLED_CMD); //Set the precharge interval
	OLED_WR_Byte(0xf1,OLED_CMD); //[3:0],PHASE 1;[7:4],PHASE 2;
	OLED_WR_Byte(0xDB,OLED_CMD); //Set the VCOMH voltage ratio
	OLED_WR_Byte(0x30,OLED_CMD); //[6:4] 000,0.65*vcc;001,0.77*vcc;011,0.83*vcc;

	OLED_WR_Byte(0xA4,OLED_CMD); //Enable the entire display: bit 0 = 1 on, 0 off (white/black)
	OLED_WR_Byte(0xA6,OLED_CMD); //Display mode: bit 0 = 1 inverted, 0 normal	    						   
	OLED_WR_Byte(0xAF,OLED_CMD); //Enable the display	 
	OLED_Clear();
}  




