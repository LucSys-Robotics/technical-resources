#ifndef __KEY_H
#define __KEY_H	 
#include "sys.h"
#define KEY PAin(5)
void KEY_Init(void);          // Initialize user button
u8 click_N_Double (u8 time);  
u8 click(void);               
u8 Long_Press(void);
u8  select(void);
#endif 
