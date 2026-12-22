#ifndef __RED_MAKE_H 
#define __RED_MAKE_H 

#include "sys.h"

#define RED_ON    1
#define RED_put_1 PAout(0)
#define RED_put_2 PAout(1)
#define RED_put_3 PAout(2)

void RedMake_Init(void);

void Red_1_ON_us(int time);
void Red_1_OFF_us(int time);
void Red_1_send_cycle_26us(int time);
void Red_2_ON_us(int time);
void Red_2_OFF_us(int time);
void Red_2_send_cycle_26us(int time);
void Red_3_ON_us(int time);
void Red_3_OFF_us(int time);
void Red_3_send_cycle_26us(int time);

#endif //End of include guard.
