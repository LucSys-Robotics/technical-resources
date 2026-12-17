#include "timer.h"
#include "led.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
/**************************************************************************
Function: initialize the timer interrupt
Parameters: arr = auto-reload value; psc = clock prescaler 
Returns: none
**************************************************************************/
u32 val,val2;//
void Timer1_Init(u16 arr,u16 psc)  
{  
	RCC->APB2ENR|=1<<11;//Enable the TIM1 clock    
 	TIM1->ARR=arr;      //Set the counter auto-reload value   
	TIM1->PSC=psc;      //Prescaler 7200 gives a 10 kHz counter clock
	TIM1->DIER|=1<<0;   //Enable update interrupts				
	TIM1->DIER|=1<<6;   //Enable trigger interrupts	   
	TIM1->CR1|=0x01;    //Enable the timer
	MY_NVIC_Init(1,3,TIM1_UP_IRQn,2);
}  

//Configure TIM2 channel 1 input capture
//arr: auto-reload value
//psc: clock prescaler
void TIM2_Cap_Init(u16 arr,u16 psc)
{		 
	RCC->APB1ENR|=1<<0;   	//Enable the TIM2 clock 
	RCC->APB2ENR|=1<<2;    	//Enable the PORTA clock  
	 
	GPIOA->CRL&=0XFFFF0FFF;	//Clear the previous PA3 configuration  
	GPIOA->CRL|=0X00008000;	//PA3 input   
	GPIOA->ODR|=0<<3;		//PA3 pull-down
	  
 	TIM2->ARR=arr;  		//Set the counter auto-reload value   
	TIM2->PSC=psc;  		//Prescaler 

	TIM2->CCMR2|=1<<8;		//CC4S=01: select the input; IC1 mapped to TI1
 	TIM2->CCMR2|=1<<12; 	//IC4F=0000: input filter sampled at Fck_int, valid after two events
 	TIM2->CCMR2|=0<<10; 	//IC4PS=00: no input prescaling 

	TIM2->CCER&=~(1<<13); 		//CC4P=0: capture rising edges
	TIM2->CCER|=1<<12; 		//CC4E=1: allow transfer of the counter value to the capture register

	TIM2->DIER|=1<<4;   	//Enable capture interrupts				
	TIM2->DIER|=1<<0;   	//Enable update interrupts	
	TIM2->CR1|=0x01;    	//Enable TIM2
	MY_NVIC_Init(0,3,TIM2_IRQn,2);//Preemption priority 2, subpriority 0, group 2	   
}

//TIM2 interrupt handler	 
void TIM2_IRQHandler(void)
{ 
	static u8 state = 0;
	static u8 cnt = 0;
	static u16 cnt_period = 0;
	u16 tsr;
	tsr=TIM2->SR;
//	u32 temp = 0;
	if(cnt_period < 600 )///For the first 600 cycles, average the counts per period; this takes approximately 0.72 s
	{
		if(tsr&0x10)//Enter the TIM2_CCR4 capture interrupt
		{
			switch(state)
			{
				case 0://Start counting
					state++;
					TIM2->CNT = 0;
					//temp = TIM3->CCR3;
					break;
				case 1:
					//val += ((int)(TIM3->CCR3 - temp) + cnt*65536); // Read the count
					val += (TIM2->CCR4 + cnt*65536);//Read the counter
					if(++cnt_period == 600)
						val = val/600;
					cnt = 0;
					state = 0;
					break;
				default:break;
			}
		}
		if((tsr&0X01)&&state == 1)//Count overflow interrupts after capturing the first rising edge
			cnt++;
	}
	
	else//Start measuring the high-level duration
	{
		if(tsr&0x10)//Enter the TIM2_CCR4 capture interrupt
		{
			switch(state)
			{
				case 0://Rising edge captured
					state++;
					TIM2->CNT = 0;
					TIM2->CCER|=1<<13; 				//CC4P=1: capture falling edges 
					break;
				case 1:
					//state++;//
					val2 = TIM2->CCR4 + cnt*65536;//Read the high-level duration count
					cnt = 0;
					state = 0;
					TIM2->CCER&=~(1<<13);			//CC1P=0: capture rising edges
					break;
				default:break;
			}
		}
		if((tsr&0X01)&&state == 1)//Count overflow interrupts after capturing the first rising edge
			cnt++;
	}
	TIM2->SR=0;//Clear the interrupt flag
	
}

/**************************************************************************
Function: read the angle-sensor angle
Parameter: sample count
Returns: raw angle value
作    者：平衡小车之家
**************************************************************************/
float Get_Position(u16 times)
{
	u16 temp_count = 0;
	float Position_Sum = 0;
	for(temp_count = 0;temp_count < times;temp_count++)
	{
		Position_Sum += ((float)val2/(float)val*4098-1);
		__nop();//
		__nop();//Short delay
	}
	Position_Sum = (4097-Position_Sum/times) - offset;
	if(Position_Sum<0)
		Position_Sum += 4097;
	else if(Position_Sum>4097)
		Position_Sum -= 4097;
	
	if(start_adjust==1)
	{
		getoffset+=Position_Sum;
		if(++countoffset==750) getoffset = getoffset/750.0f,countoffset=0,start_adjust=2;
	}
	
	return Position_Sum;
}
