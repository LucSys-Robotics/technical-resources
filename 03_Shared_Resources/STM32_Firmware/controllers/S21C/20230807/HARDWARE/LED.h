#ifndef __LED_H 
#define __LED_H 

#include "sys.h"

#define LED1 PBout(0)
#define LED2 PBout(1)
#define LED3 PBout(10)

void LED_Init(void); 
void LED_Cotrol(float vx, float vz);

#endif //End of include guard.
