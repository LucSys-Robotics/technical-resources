#ifndef __KEY_H
#define __KEY_H	 
#include "sys.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
#define KEY5 PAin(5)   
#define KEY2 PAin(2)
#define KEY7 PAin(7)
#define KEY11 PAin(11)
#define KEY12 PAin(12)
void KEY_Init(void);          //Initialize the keys
u8 click_N_Double (u8 time);  //Scan for single and double clicks
u8 click(void);               //Scan for a single click
u8 Long_Press(void);
u8 Long_Press_KEY2(void);
#endif 
