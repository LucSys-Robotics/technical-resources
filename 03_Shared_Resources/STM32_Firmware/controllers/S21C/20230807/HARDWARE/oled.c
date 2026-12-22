#include "oled.h"
#include "stdlib.h"
#include "oledfont.h"  	 
#include "delay.h"
 /**************************************************************************
Author: Pingheng Xiaoche Zhijia. 

**************************************************************************/		   
u8 OLED_GRAM[128][8];	   //OLED display buffer; write pixels here before refreshing the display.

/**************************************************************************
Function: draw the OLED screen content.
Inputs: none.
Returns: none.
**************************************************************************/
void Oled_Show(void)
{  
		OLED_Refresh_Gram(); //Refresh the display.
	
		//First line.
		OLED_ShowString(00,00,"LEFT  A");
		OLED_ShowNumber(60,00, 39,3,12);	
		OLED_ShowString(80,00,"ms");
		//Second line.
		OLED_ShowString(00,10,"RIGHT B");
		OLED_ShowNumber(60,10, 52,3,12);	
		OLED_ShowString(80,10,"ms");
}
void OLED_Refresh_Gram(void) //Refresh the display.
{
	u8 i,n;		    
	for(i=0;i<8;i++)  
	{  
		OLED_WR_Byte (0xb0+i,OLED_CMD);    //Set page address (0-7).
		OLED_WR_Byte (0x00,OLED_CMD);      //Set the low column address.
		OLED_WR_Byte (0x10,OLED_CMD);      //Set the high column address.   
		for(n=0;n<128;n++)OLED_WR_Byte(OLED_GRAM[n][i],OLED_DATA); 
	}   
}
/**************************************************************************
Function: write one byte to the OLED.
Inputs: dat is the byte; cmd selects command (0) or data (1).
Returns: none.
**************************************************************************/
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
//////////////////////////////////////////////////////////////////////////////      
void OLED_Display_On(void)//Enable the OLED display.
{
	OLED_WR_Byte(0X8D,OLED_CMD);  //SET DCDC command.
	OLED_WR_Byte(0X14,OLED_CMD);  //DCDC ON
	OLED_WR_Byte(0XAF,OLED_CMD);  //DISPLAY ON
}
//////////////////////////////////////////////////////////////////////////////     
void OLED_Display_Off(void)//Disable the OLED display.
{
	OLED_WR_Byte(0X8D,OLED_CMD);  //SET DCDC command.
	OLED_WR_Byte(0X10,OLED_CMD);  //DCDC OFF
	OLED_WR_Byte(0XAE,OLED_CMD);  //DISPLAY OFF
}	
////////////////////////////////////////////////////////////////////////////////
//Clear the screen to black.	  
void OLED_Clear(void)  
{  
	u8 i,n;  
	for(i=0;i<8;i++)for(n=0;n<128;n++)OLED_GRAM[n][i]=0X00;  
	OLED_Refresh_Gram();//Update the display.
}
/**************************************************************************
Function: draw an OLED pixel.
Inputs: x=0-127, y=0-63; t=1 sets the pixel, t=0 clears it.		
Returns: none.
**************************************************************************/
void OLED_DrawPoint(u8 x,u8 y,u8 t)
{
	u8 pos,bx,temp=0;
	if(x>127||y>63)return;//Outside the display bounds.
	pos=7-y/8;
	bx=y%8;
	temp=1<<(7-bx);
	if(t)OLED_GRAM[x][pos]|=temp;
	else OLED_GRAM[x][pos]&=~temp;	    
}
/**************************************************************************
Function: display a character at the selected position.
Inputs: x=0-127, y=0-63; mode=0 inverse, 1 normal; font size 12 or 16.		
Returns: none.
**************************************************************************/
void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 size,u8 mode)
{      			    
	u8 temp,t,t1;
	u8 y0=y;
	chr=chr-' ';//Convert the character to a font-table offset.				   
    for(t=0;t<size;t++)
    {   
		if(size==12)temp=oled_asc2_1206[chr][t];  //Use the 12x6 font.
		else temp=oled_asc2_1608[chr][t];		 //Use the 16x8 font. 	                          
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

//Compute m raised to n.
u32 oled_pow(u8 m,u8 n)
{
	u32 result=1;	 
	while(n--)result*=m;    
	return result;
}	
/**************************************************************************
Function: display a number.
Inputs: x=0-127, y=0-63; num=0-4294967295; mode=0 fill, 1 overlay; font size 12 or 16.		
Returns: none.
**************************************************************************/  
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
/**************************************************************************
Function: display a string.
Inputs: x=0-127, y=0-63; p points to the start of the string.
Returns: none.
**************************************************************************/  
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
/**************************************************************************
Function: initialize the OLED.
Inputs: none.
Returns: none.
**************************************************************************/ 
void OLED_Init(void)
{ 	 	 
  GPIO_InitTypeDef GPIO_InitStruct;
                                                      //Enable the GPIOA and GPIOB clocks.
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_GPIOB,ENABLE); 
	
	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;        //PB3, PB4 and PB5: push-pull output.
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_3|GPIO_Pin_4|GPIO_Pin_5;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOB,&GPIO_InitStruct);

	GPIO_InitStruct.GPIO_Mode = GPIO_Mode_Out_PP;       //PA15: push-pull output.
	GPIO_InitStruct.GPIO_Pin = GPIO_Pin_15;
	GPIO_InitStruct.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOA,&GPIO_InitStruct);
		

	OLED_RST_Clr();
	delay_ms(100);
	OLED_RST_Set();   //Reset the OLED.
					  
	OLED_WR_Byte(0xAE,OLED_CMD); //Disable the display.
	OLED_WR_Byte(0xD5,OLED_CMD); //Set the clock divider and oscillator frequency.
	OLED_WR_Byte(80,OLED_CMD);   //Bits 3:0: clock divider; bits 7:4: oscillator frequency.
	OLED_WR_Byte(0xA8,OLED_CMD); //Set the multiplex ratio.
	OLED_WR_Byte(0X3F,OLED_CMD); //Default 0x3F (1/64). 
	OLED_WR_Byte(0xD3,OLED_CMD); //Set the display offset.
	OLED_WR_Byte(0X00,OLED_CMD); //Default: zero.

	OLED_WR_Byte(0x40,OLED_CMD); //Set display start line; bits 5:0 contain the line number.
													    
	OLED_WR_Byte(0x8D,OLED_CMD); //Charge-pump configuration.
	OLED_WR_Byte(0x14,OLED_CMD); //Bit 2: enable/disable.
	OLED_WR_Byte(0x20,OLED_CMD); //Set memory-addressing mode.
	OLED_WR_Byte(0x02,OLED_CMD); //Bits 1:0: 00 horizontal, 01 vertical, 10 page mode; default 10.
	OLED_WR_Byte(0xA1,OLED_CMD); //Segment remap: bit 0 selects column 0 or column 127.
	OLED_WR_Byte(0xC0,OLED_CMD); //Set COM scan direction: normal or remapped COM[N-1] to COM0; N is the multiplex ratio.
	OLED_WR_Byte(0xDA,OLED_CMD); //Configure COM hardware pins.
	OLED_WR_Byte(0x12,OLED_CMD); //Configure bits 5:4.
		 
	OLED_WR_Byte(0x81,OLED_CMD); //Set contrast.
	OLED_WR_Byte(0xEF,OLED_CMD); //Brightness 1-255; default 0x7F; larger values are brighter.
	OLED_WR_Byte(0xD9,OLED_CMD); //Set the precharge period.
	OLED_WR_Byte(0xf1,OLED_CMD); //[3:0],PHASE 1;[7:4],PHASE 2;
	OLED_WR_Byte(0xDB,OLED_CMD); //Set the VCOMH voltage level.
	OLED_WR_Byte(0x30,OLED_CMD); //[6:4] 000,0.65*vcc;001,0.77*vcc;011,0.83*vcc;

	OLED_WR_Byte(0xA4,OLED_CMD); //Configure entire-display mode.
	OLED_WR_Byte(0xA6,OLED_CMD); //Set normal or inverse display mode.	    						   
	OLED_WR_Byte(0xAF,OLED_CMD); //Enable the display.	 
	OLED_Clear();                //Clear the screen.
}  




