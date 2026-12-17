/***********************************************
Maintained by LucSys Robotics.


 

Version: 1.0
Modified: 2021-12-09



 

Version:1.0
Update：2021-12-09

All rights reserved
***********************************************/
#include "adc.h"
/**************************************************************************
Function: initialize the ADC
Parameters: none
Returns: none
作    者：平衡小车之家
**************************************************************************/
void Adc_Init(void)
{    
 	ADC_InitTypeDef ADC_InitStructure; 
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |RCC_APB2Periph_ADC1	, ENABLE );	  //Enable the ADC1 channel clock
	RCC_ADCCLKConfig(RCC_PCLK2_Div6);   //ADC prescaler 6: 72 MHz / 6 = 12 MHz; maximum ADC clock 14 MHz
	//Configure the analog input pin                         
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3|GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;		//Analog input pin
	GPIO_Init(GPIOA, &GPIO_InitStructure);	
	ADC_DeInit(ADC1);  //Reset all ADC1 peripheral registers to their default values
	ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;	//ADC mode: ADC1 and ADC2 operate independently
	ADC_InitStructure.ADC_ScanConvMode = DISABLE;	//Single-channel ADC mode
	ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;	//Single-conversion ADC mode
	ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;	//Start conversions by software, not an external trigger
	ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;	//Right-align ADC data
	ADC_InitStructure.ADC_NbrOfChannel = 1;	//Number of ADC channels in the regular conversion sequence
	ADC_Init(ADC1, &ADC_InitStructure);	//Initialize ADCx registers using ADC_InitStruct   
	ADC_Cmd(ADC1, ENABLE);	//Enable ADC1
	ADC_ResetCalibration(ADC1);	//Enable reset calibration  	 
	while(ADC_GetResetCalibrationStatus(ADC1));	//Wait for reset calibration to finish	
	ADC_StartCalibration(ADC1);	 //Start ADC calibration
	while(ADC_GetCalibrationStatus(ADC1));	 //Wait for calibration to finish
}		

/**************************************************************************
Function: sample the ADC
Parameter: ADC1 channel
Returns: ADC conversion result
作    者：平衡小车之家
**************************************************************************/
u16 Get_Adc(u8 ch)   
{
	//Configure the ADC regular-group channel, sequence and sampling time
	if(ch==6) ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_239Cycles5 );	     //Supply-voltage channel: use the longest sampling interval for accuracy
	else if (ch==3)   ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_1Cycles5 ); //Angle-sensor channel: use the shortest sampling interval for speed			     
	ADC_SoftwareStartConvCmd(ADC1, ENABLE);		       //Enable software-triggered ADC1 conversion		 
	while(!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC ));  //Wait for conversion to finish
	return ADC_GetConversionValue(ADC1);	           //Return the latest ADC1 regular-group conversion result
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
	 








