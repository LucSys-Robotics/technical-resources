#ifndef __LED_H
#define __LED_H
#include "sys.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
//LED pin definitions
#define LED PAout(4) // PA4
void LED_Init(void);  //Initialize
void Led_Flash(u16 time);
#endif
