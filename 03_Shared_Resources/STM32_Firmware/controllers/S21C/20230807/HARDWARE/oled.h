#ifndef __OLED_H
#define __OLED_H			  	 
#include "sys.h"
 /**************************************************************************
Author: Pingheng Xiaoche Zhijia. 

**************************************************************************/

//OLED GPIO definitions. 
#define OLED_RST_Clr() PBout(3)=0   //RES
#define OLED_RST_Set() PBout(3)=1   //RES

#define OLED_RS_Clr() PAout(15)=0    //DC
#define OLED_RS_Set() PAout(15)=1    //DC

#define OLED_SCLK_Clr()  PBout(5)=0  //SCL
#define OLED_SCLK_Set()  PBout(5)=1   //SCL

#define OLED_SDIN_Clr()  PBout(4)=0   //SDA
#define OLED_SDIN_Set()  PBout(4)=1   //SDA

#define OLED_CMD  0	//Write a command.
#define OLED_DATA 1	//Write data.

	
//OLED control functions.
void Oled_Show(void);
void OLED_WR_Byte(u8 dat,u8 cmd);	         //Write one byte to the OLED.
void OLED_Display_On(void);                //Enable the OLED display.
void OLED_Display_Off(void);               //Disable the OLED display.
void OLED_Refresh_Gram(void);		   				 //Refresh the display.		    
void OLED_Init(void);                      //Initialize the OLED.
void OLED_Clear(void);                     //Clear the OLED to black.
void OLED_DrawPoint(u8 x,u8 y,u8 t);       //Draw an OLED pixel.
void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 size,u8 mode); //Display a character at the selected position.
void OLED_ShowNumber(u8 x,u8 y,u32 num,u8 len,u8 size); //Display a number at the selected position.
void OLED_ShowString(u8 x,u8 y,const u8 *p);	          //Display a string at the selected position.
#endif     
	 
