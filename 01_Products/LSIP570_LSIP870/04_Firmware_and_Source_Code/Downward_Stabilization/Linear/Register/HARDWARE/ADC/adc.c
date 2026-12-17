#include "adc.h"
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
/**************************************************************************
Function: initialize ADC battery-voltage measurement
Parameters: none
Returns: none
作    者：平衡小车之家
**************************************************************************/
void  Baterry_Adc_Init(void)
{  
  
  //Initialize the I/O first
 	RCC->APB2ENR|=1<<2;    //Enable the PORTA clock 
	GPIOA->CRL&=0XF0FFFFFF;//PA6 analog input 
	RCC->APB2ENR|=1<<9;    //Enable the ADC1 clock	  
	RCC->APB2RSTR|=1<<9;   //Reset ADC1
	RCC->APB2RSTR&=~(1<<9);//Reset complete	    
	RCC->CFGR&=~(3<<14);   //Clear the clock-divider field	
	//SYSCLK/DIV2=12M: set the ADC clock to 12 MHz; do not exceed 14 MHz
	//Exceeding this clock reduces ADC accuracy 
	RCC->CFGR|=2<<14;      	 
	ADC1->CR1&=0XF0FFFF;   //Clear the operating-mode field
	ADC1->CR1|=0<<16;      //Independent mode  
	ADC1->CR1&=~(1<<8);    //Non-scan mode	  
	ADC1->CR2&=~(1<<1);    //Single-conversion mode
	ADC1->CR2&=~(7<<17);	   
	ADC1->CR2|=7<<17;	   //Software-controlled conversion  
	ADC1->CR2|=1<<20;      //Use an external conversion trigger (SWSTART); an event is required
	ADC1->CR2&=~(1<<11);   //Right aligned	 
	ADC1->SQR1&=~(0XF<<20);
	ADC1->SQR1&=0<<20;     //One conversion in the regular sequence: regular sequence 1 only 			   
	//Set channel 6 sampling time
	ADC1->SMPR2&=0XF0FFFFFF; //Clear the sampling-time field	  
	ADC1->SMPR2|=7<<18;      // 239.5 cycles; a longer sampling interval can improve accuracy	 

	ADC1->CR2|=1<<0;	    //Enable the ADC	 
	ADC1->CR2|=1<<3;        //Enable reset calibration  
	while(ADC1->CR2&1<<3);  //Wait for calibration to finish 			 
    //Software sets this bit; hardware clears it after initializing the calibration register 		 
	ADC1->CR2|=1<<2;        //Start ADC calibration	   
	while(ADC1->CR2&1<<2);  //Wait for calibration to finish 
	
	Angle_Adc_Init(); 
}		

/**************************************************************************
Function: sample the ADC
Parameter: ADC1 channel
Returns: ADC conversion result
作    者：平衡小车之家
**************************************************************************/
u16 Get_Adc(u8 ch)   
{
	//Set the conversion sequence	  		 
	ADC1->SQR3&=0XFFFFFFE0;//Regular sequence 1, channel ch
	ADC1->SQR3|=ch;		  			    
	ADC1->CR2|=1<<22;       //Start regular-channel conversion 
	while(!(ADC1->SR&1<<1));//Wait for conversion to finish	 	   
	return ADC1->DR;		//Return the ADC value	
}

/**************************************************************************
Function: read the battery voltage 
Parameters: none
Returns: battery voltage in mV
作    者：平衡小车之家
**************************************************************************/
int Get_battery_volt(void)   
{  
	int Volt;                                          //Battery voltage
	Volt=Get_Adc(Battery_Ch)*3.3*11*100/1.0/4096;		 //Resistor-divider scaling; refer to the schematic
	return Volt;
}

/**************************************************************************
Function: initialize the angle sensor
Parameters: none
Returns: none
作    者：平衡小车之家
**************************************************************************/
void  Angle_Adc_Init(void)
{    
//Initialize the I/O first
 	RCC->APB2ENR|=1<<2;    //Enable the PORTA clock 
	GPIOA->CRL&=0XFFFF0FFF;//PA3 analog input 	 		 
	RCC->APB2ENR|=1<<9;    //Enable the ADC1 clock	  
	RCC->APB2RSTR|=1<<9;   //Reset ADC1
	RCC->APB2RSTR&=~(1<<9);//Reset complete	    
	RCC->CFGR&=~(3<<14);   //Clear the clock-divider field	
	//SYSCLK/DIV2=12M: set the ADC clock to 12 MHz; do not exceed 14 MHz
	//Exceeding this clock reduces ADC accuracy 
	RCC->CFGR|=2<<14;      	 

	ADC1->CR1&=0XF0FFFF;   //Clear the operating-mode field
	ADC1->CR1|=0<<16;      //Independent mode  
	ADC1->CR1&=~(1<<8);    //Non-scan mode	  
	ADC1->CR2&=~(1<<1);    //Single-conversion mode
	ADC1->CR2&=~(7<<17);	   
	ADC1->CR2|=7<<17;	   //Software-controlled conversion  
	ADC1->CR2|=1<<20;      //Use an external conversion trigger (SWSTART); an event is required
	ADC1->CR2&=~(1<<11);   //Right aligned	 
	ADC1->SQR1&=~(0XF<<20);
	ADC1->SQR1&=0<<20;     //One conversion in the regular sequence: regular sequence 1 only 			   
	//Set channel 3 sampling time
	ADC1->SMPR2&=0XFFFF0FFF;//Clear the channel sampling-time field	  
	ADC1->SMPR2|=7<<9;      //239.5-cycle sampling interval for improved accuracy	 

	ADC1->CR2|=1<<0;	    //Enable the ADC	 
	ADC1->CR2|=1<<3;        //Enable reset calibration  
	while(ADC1->CR2&1<<3);  //Wait for calibration to finish 			 
    //Software sets this bit; hardware clears it after initializing the calibration register 		 
	ADC1->CR2|=1<<2;        //Start ADC calibration	   
	while(ADC1->CR2&1<<2);  //Wait for calibration to finish
	delay_ms(1);
}		

//Read channel ch times times and calculate the average 
//ch: channel number
//times: number of samples
//Returns: average of times conversions on channel ch
u16 Get_Adc_Average(u8 ch,u8 times)
{
	u32 temp_val=0;
	u8 t;
	for(t=0;t<times;t++)
	{
		temp_val+=Get_Adc(ch);
		delay_us(200);
	}
	return temp_val/times;
} 
	 








