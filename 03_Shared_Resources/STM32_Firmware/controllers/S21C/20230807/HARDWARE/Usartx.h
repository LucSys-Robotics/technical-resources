#ifndef __USARTX_H 
#define __USARTX_H 

#include "sys.h"

void uart1_init(u32 bound);
void usart1_send(u8 data);
void uart3_init(u32 bound);
void usart3_send(u8 data);

#endif //End of include guard.
