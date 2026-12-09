#include "adc.h"
#define TSL_SI    PAout(3)   //SI  
#define TSL_CLK   PAout(2)   //CLK 
/* Routine: Dly us. */
void Dly_us(void)
{
   int ii;    
   for(ii=0;ii<10;ii++);      
}
/* Sample linear CCD sensor. */
 void RD_TSL(void) 
{
 u8 i=0,tslp=0;
  TSL_CLK=1;
  TSL_SI=0; 
  Dly_us();
      
  TSL_SI=1; 
  TSL_CLK=0;
  Dly_us();
      
  TSL_CLK=1;
  TSL_SI=0;
  Dly_us(); 
  for(i=0;i<128;i++)
  { 
    TSL_CLK=0; 
    Dly_us();  // Adjust exposure time
		Dly_us();  // Adjust exposure time
    ADV[tslp]=(Get_Adc(8))>>4;
    ++tslp;
    TSL_CLK=1;
     Dly_us();
  }  
}
/* Initialize ADC for battery voltage measurement. */
void  Adc_Init(void)
{    
  // Initialize GPIO first
 	RCC->APB2ENR|=1<<3;    // Enable PORTb clock
	GPIOB->CRL&=0XFFFFFFF0;// PB1  analog input
	RCC->APB2ENR|=1<<9;    // Enable ADC1 clock
	RCC->APB2RSTR|=1<<9;   // Reset ADC1
	RCC->APB2RSTR&=~(1<<9);// Release reset
	RCC->CFGR&=~(3<<14);   // Clear prescaler bits
	// Check ADC prescaler; ADC clock must not exceed 14 MHz
	// Excessive ADC clock reduces conversion accuracy
	RCC->CFGR|=2<<14;      	 
	ADC1->CR1&=0XF0FFFF;   // Clear ADC mode bits
	ADC1->CR1|=0<<16;      // Independent mode
	ADC1->CR1&=~(1<<8);    // Non-scan mode
	ADC1->CR2&=~(1<<1);    // Single conversion mode
	ADC1->CR2&=~(7<<17);	   
	ADC1->CR2|=7<<17;	   // Software-triggered conversion
	ADC1->CR2|=1<<20;      // Use SWSTART trigger
	ADC1->CR2&=~(1<<11);   // Right-aligned result
	ADC1->SQR1&=~(0XF<<20);
	ADC1->SQR1&=0<<20;     // One conversion in regular sequence
	// Set channel 4 sample time
	ADC1->SMPR2&=0XFFFFFF0F; // Clear sampling-time bits
	ADC1->SMPR2|=7<<3;      // 239.5-cycle sampling time; longer acquisition may improve accuracy

	ADC1->CR2|=1<<0;	    // Enable ADC
	ADC1->CR2|=1<<3;        // Reset calibration
	while(ADC1->CR2&1<<3);  // Wait for calibration to finish
    // Set by software and cleared by hardware after calibration initialization
	ADC1->CR2|=1<<2;        // Start ADC calibration
	while(ADC1->CR2&1<<2);  // Wait for calibration to finish
}		

/* Return a conversion for the selected ADC channel. */
u16 Get_Adc(u8 ch)   
{
	// Set conversion sequence
	ADC1->SQR3&=0XFFFFFFE0;// Regular sequence rank 1, channel ch
	ADC1->SQR3|=ch;		  			    
	ADC1->CR2|=1<<22;       // Start regular conversion
	while(!(ADC1->SR&1<<1));// Wait for conversion to finish
	return ADC1->DR;		// Return ADC result
}

/* Calculate battery voltage in centivolts. */
int Get_battery_volt(void)   
{  
	int Volt;// Battery voltage
	Volt=Get_Adc(Battery_Ch)*3.3*11*100/4096;	// Convert ADC reading using resistor divider ratio
	return Volt;
}

/* Routine: CCD. */
void CCD(void)   
{  
	int i,j;
	usart1_send(0xff);			
   for(i=0; i<100;i++) 
  { 
    RD_TSL();           
   	j=0;
		for(j=0;j<128;j++)
		{
    if(ADV[j] ==0XFF)  ADV[j]--;    
    usart1_send(ADV[j]);
    }   
	}
}
/* Initialize linear CCD sensor inputs. */
void  ccd_Init(void)
{    
// Initialize GPIO first
	RCC->APB2ENR|=1<<2;    // Enable GPIOA clock
 	RCC->APB2ENR|=1<<3;    // Enable GPIOB clock
	GPIOB->CRL&=0XFFFFFFF0;// PB0  analog input
 	 
	GPIOA->CRL&=0XFFFF00FF;//PA2 3 
	GPIOA->CRL|=0X00002200;// PA2 3  push-pull output  2MHZ
	 
	RCC->APB2ENR|=1<<9;    // Enable ADC1 clock
	RCC->APB2RSTR|=1<<9;   // Reset ADC1
	RCC->APB2RSTR&=~(1<<9);// Release reset
	RCC->CFGR&=~(3<<14);   // Clear prescaler bits
	// Check ADC prescaler; ADC clock must not exceed 14 MHz
	// Excessive ADC clock reduces conversion accuracy
	RCC->CFGR|=2<<14;      	 

	ADC1->CR1&=0XF0FFFF;   // Clear ADC mode bits
	ADC1->CR1|=0<<16;      // Independent mode
	ADC1->CR1&=~(1<<8);    // Non-scan mode
	ADC1->CR2&=~(1<<1);    // Single conversion mode
	ADC1->CR2&=~(7<<17);	   
	ADC1->CR2|=7<<17;	   // Software-triggered conversion
	ADC1->CR2|=1<<20;      // Use SWSTART trigger
	ADC1->CR2&=~(1<<11);   // Right-aligned result
	ADC1->SQR1&=~(0XF<<20);
	ADC1->SQR1&=0<<20;     // One conversion in regular sequence
	// Set channel 7 sample time
	ADC1->SMPR2&=0XF0FFFFFF;// Clear sampling-time bits
	ADC1->SMPR2|=7<<24;      // Channel 8 sampling time: 239.5 cycles

	ADC1->CR2|=1<<0;	    // Enable ADC
	ADC1->CR2|=1<<3;        // Reset calibration
	while(ADC1->CR2&1<<3);  // Wait for calibration to finish
    // Set by software and cleared by hardware after calibration initialization
	ADC1->CR2|=1<<2;        // Start ADC calibration
	while(ADC1->CR2&1<<2);  // Wait for calibration to finish
	delay_ms(1);
}		


/* Initialize inductive sensor ADC. */
void  ele_Init(void)
{    
// Initialize GPIO first
	RCC->APB2ENR|=1<<2;    // Enable GPIOA clock
 	RCC->APB2ENR|=1<<3;    // Enable GPIOB clock
	GPIOB->CRL&=0XFFFFFFF0;// PB0  analog input
	GPIOA->CRL&=0XFFFF00FF;//PA2 3 
   
	 
	RCC->APB2ENR|=1<<9;    // Enable ADC1 clock
	RCC->APB2RSTR|=1<<9;   // Reset ADC1
	RCC->APB2RSTR&=~(1<<9);// Release reset
	RCC->CFGR&=~(3<<14);   // Clear prescaler bits
	// Check ADC prescaler; ADC clock must not exceed 14 MHz
	// Excessive ADC clock reduces conversion accuracy
	RCC->CFGR|=2<<14;      	 

	ADC1->CR1&=0XF0FFFF;   // Clear ADC mode bits
	ADC1->CR1|=0<<16;      // Independent mode
	ADC1->CR1&=~(1<<8);    // Non-scan mode
	ADC1->CR2&=~(1<<1);    // Single conversion mode
	ADC1->CR2&=~(7<<17);	   
	ADC1->CR2|=7<<17;	   // Software-triggered conversion
	ADC1->CR2|=1<<20;      // Use SWSTART trigger
	ADC1->CR2&=~(1<<11);   // Right-aligned result
	ADC1->SQR1&=~(0XF<<20);
	ADC1->SQR1&=0<<20;     // One conversion in regular sequence
	// Set channel 7 sample time
	ADC1->SMPR2&=0XF0FF00FF;// Clear sampling-time bits
	ADC1->SMPR2|=7<<24;      // Channel 8 sampling time: 239.5 cycles

	ADC1->CR2|=1<<0;	    // Enable ADC
	ADC1->CR2|=1<<3;        // Reset calibration
	while(ADC1->CR2&1<<3);  // Wait for calibration to finish
    // Set by software and cleared by hardware after calibration initialization
	ADC1->CR2|=1<<2;        // Start ADC calibration
	while(ADC1->CR2&1<<2);  // Wait for calibration to finish
	delay_ms(1);
}		


