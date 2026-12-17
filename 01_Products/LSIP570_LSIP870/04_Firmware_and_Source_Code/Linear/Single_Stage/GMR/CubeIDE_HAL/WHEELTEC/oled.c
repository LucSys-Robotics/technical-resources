/*
 * oled.c
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */


#include "oled.h"
#include "stdlib.h"
#include "oledfont.h"

u8 OLED_GRAM[128][8];
/**************************************************************************
Function: Refresh the OLED screen
Input   : none
Output  : none
Function: refresh the OLED
Parameters: none
Returns: none
**************************************************************************/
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
/**************************************************************************
Function: Refresh the OLED screen
Input   : Dat: data/command to write, CMD: data/command flag 0, represents the command;1, represents data
Output  : none
Function: write one byte to the OLED
Parameters: dat = data/command; cmd = 0 for command, 1 for data
Returns: none
**************************************************************************/
void OLED_WR_Byte(u8 dat,u8 cmd)
{
	u8 i;
	if(cmd)
	{
		OLED_RS_Set();
	}

	else
	{
		OLED_RS_Clr();
	}

	for(i=0;i<8;i++)
	{
		OLED_SCLK_Clr();
		if(dat&0x80)
		{
			 OLED_SDIN_Set();
		}

		else
		{
			 OLED_SDIN_Clr();
		}

		OLED_SCLK_Set();
		dat<<=1;
	}
	OLED_RS_Set();
}
/**************************************************************************
Function: Turn on the OLED display
Input   : none
Output  : none
Function: enable the OLED display
Parameters: none
Returns: none
**************************************************************************/
void OLED_Display_On(void)
{
	OLED_WR_Byte(0X8D,OLED_CMD);  //SET DCDC command
	OLED_WR_Byte(0X14,OLED_CMD);  //DCDC ON
	OLED_WR_Byte(0XAF,OLED_CMD);  //DISPLAY ON
}
/**************************************************************************
Function: Turn off the OLED display
Input   : none
Output  : none
Function: disable the OLED display
Parameters: none
Returns: none
**************************************************************************/
void OLED_Display_Off(void)
{
	OLED_WR_Byte(0X8D,OLED_CMD);  //SET DCDC command
	OLED_WR_Byte(0X10,OLED_CMD);  //DCDC OFF
	OLED_WR_Byte(0XAE,OLED_CMD);  //DISPLAY OFF
}
/**************************************************************************
Function: Screen clear function, clear the screen, the entire screen is black, and did not light up the same
Input   : none
Output  : none
Function: clear the display to black
Parameters: none
Returns: none
**************************************************************************/
void OLED_Clear(void)
{
	u8 i,n;
	for(i=0;i<8;i++)for(n=0;n<128;n++)OLED_GRAM[n][i]=0X00;
	OLED_Refresh_Gram(); //Update the display
}
/**************************************************************************
Function: Draw point
Input   : x,y: starting coordinate;T :1, fill,0, empty
Output  : none
Function: draw a pixel
Parameters: x,y = coordinates; t = 1 to set, 0 to clear
Returns: none
**************************************************************************/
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
/**************************************************************************
Function: Displays a character, including partial characters, at the specified position
Input   : x,y: starting coordinate;Len: The number of digits;Size: font size;Mode :0, anti-white display,1, normal display
Output  : none
Function: display a character at the specified position, including partial characters
Parameters: x,y = coordinates; len = digits; size = font size; mode = 0 inverted, 1 normal
Returns: none
**************************************************************************/
void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 size,u8 mode)
{
	u8 temp,t,t1;
	u8 y0=y;
	chr=chr-' '; //Calculate the offset value
    for(t=0;t<size;t++)
    {
		if(size==12)temp=oled_asc2_1206[chr][t];  //Use the 1206 font
		else temp=oled_asc2_1608[chr][t];		      //Use the 1608 font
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
/**************************************************************************
Function: Find m to the NTH power
Input   : m: base number, n: power number
Output  : none
Function: calculate m to the power n
Parameters: m = base, n = exponent
Returns: none
**************************************************************************/
u32 oled_pow(u8 m,u8 n)
{
	u32 result=1;
	while(n--)result*=m;
	return result;
}

/**************************************************************************
Function: Displays 2 numbers
Input   : x,y: starting coordinate;Len: The number of digits;Size: font size;Mode: mode, 0, fill mode, 1, overlay mode;Num: value (0 ~ 4294967295);
Output  : none
Function: display two digits
Parameters: x,y = coordinates; len = digits; size = font size; mode = 0 filled, 1 overlay; num = 0-4294967295
Returns: none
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
Function: Display string
Input   : x,y: starting coordinate;*p: starting address of the string
Output  : none
Function: display a string
Parameters: x,y = coordinates; p = start address of the string
Returns: none
**************************************************************************/
void OLED_ShowString(u8 x,u8 y,const char *p)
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
Function: Initialize the OLED
Input   : none
Output  : none
Function: initialize the OLED
Parameters: none
Returns: none
**************************************************************************/
void OLED_Init(void)
{

	OLED_RST_Clr();
	HAL_Delay(100);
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

/**************************************************************************
Function: Display character
Input   : x: indicates the horizontal coordinates displayed; Y: the vertical coordinates that show the display;
          no: the line number in the array of the Chinese character (module) in the hzk-and "array", which is determined by the line number to determine the characters shown in the array,
          The value of the width of the font here must be consistent with the size of the dot matrix value of the use of the word mold.
          font_height: the font is high for the use of the word mold, because my screen pixels are 32hours, 128----0~ 7, and four bits per page
Output  : none
Note: this method is used to show that the Chinese character must satisfy the size of the word that the word model generates the software to generate the same size as the dot matrix
Function: display a Chinese glyph
Parameters: x = horizontal coordinate; y = vertical coordinate
          no: row index in hzk[][] identifying the glyph bitmap
              font_width must match the width used when generating the glyph bitmap
          font_height is the generated glyph height; the described 32x128 display uses eight pages numbered 0-7, four bits per page
Returns: none
The generated glyph width must match the bitmap dimensions to prevent corrupted characters
**************************************************************************/
void OLED_ShowCHinese(u8 x,u8 y,u8 no,u8 font_width,u8 font_height)
{
//	 u8 t, i;
//   for(i=0;i<(font_height/8);i++)	//The maximum height of font_height is 32. this screen is only 8 pages (line), four digits per page
//	                                //Maximum font_height is 32: eight pages, four bits per page
//	 {
//			OLED_Set_Pos(x,y+i);
//			for(t=0;t<font_width;t++)		//The maximum value of font_width is 128. the screen is only that large
//		                              //Maximum font_width is 128, matching the display width
//			{
//					OLED_WR_Byte(Hzk16[(font_height/8)*no+i][t],OLED_DATA);
//			}
//	 }
}
/**************************************************************************
Function: Set the coordinates (position) displayed on the screen.
Input   : x, y: starting point coordinates
Output  : none
Function: set the glyph position on the display
Parameters: x,y = starting coordinates
Returns: none
**************************************************************************/
void OLED_Set_Pos(unsigned char x, unsigned char y)
{
	 OLED_WR_Byte(0xb0+y,OLED_CMD);
	 OLED_WR_Byte(((x&0xf0)>>4)|0x10,OLED_CMD);
	 OLED_WR_Byte((x&0x0f),OLED_CMD);
}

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
