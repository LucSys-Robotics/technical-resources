#ifndef __SYS_H
#define __SYS_H	  
#include <stm32f10x.h>   
 /**************************************************************************
作者：平衡小车之家 
/
**************************************************************************/
//0: uC/OS support disabled
//1: uC/OS support enabled
#define SYSTEM_SUPPORT_UCOS		0		//Select whether SYSTEM supports uC/OS
																	    
	 
//Bit-band access for 8051-style GPIO control
//See Chapter 5 (pages 87-92) of The Definitive Guide to the ARM Cortex-M3
//I/O access macros
#define BITBAND(addr, bitnum) ((addr & 0xF0000000)+0x2000000+((addr &0xFFFFF)<<5)+(bitnum<<2)) 
#define MEM_ADDR(addr)  *((volatile unsigned long  *)(addr)) 
#define BIT_ADDR(addr, bitnum)   MEM_ADDR(BITBAND(addr, bitnum)) 
//I/O address mapping
#define GPIOA_ODR_Addr    (GPIOA_BASE+12) //0x4001080C 
#define GPIOB_ODR_Addr    (GPIOB_BASE+12) //0x40010C0C 
#define GPIOC_ODR_Addr    (GPIOC_BASE+12) //0x4001100C 
#define GPIOD_ODR_Addr    (GPIOD_BASE+12) //0x4001140C 
#define GPIOE_ODR_Addr    (GPIOE_BASE+12) //0x4001180C 
#define GPIOF_ODR_Addr    (GPIOF_BASE+12) //0x40011A0C    
#define GPIOG_ODR_Addr    (GPIOG_BASE+12) //0x40011E0C    

#define GPIOA_IDR_Addr    (GPIOA_BASE+8) //0x40010808 
#define GPIOB_IDR_Addr    (GPIOB_BASE+8) //0x40010C08 
#define GPIOC_IDR_Addr    (GPIOC_BASE+8) //0x40011008 
#define GPIOD_IDR_Addr    (GPIOD_BASE+8) //0x40011408 
#define GPIOE_IDR_Addr    (GPIOE_BASE+8) //0x40011808 
#define GPIOF_IDR_Addr    (GPIOF_BASE+8) //0x40011A08 
#define GPIOG_IDR_Addr    (GPIOG_BASE+8) //0x40011E08 
 
//I/O access operates on one pin only
//Ensure n is less than 16
#define PAout(n)   BIT_ADDR(GPIOA_ODR_Addr,n)  //Output 
#define PAin(n)    BIT_ADDR(GPIOA_IDR_Addr,n)  //Input 

#define PBout(n)   BIT_ADDR(GPIOB_ODR_Addr,n)  //Output 
#define PBin(n)    BIT_ADDR(GPIOB_IDR_Addr,n)  //Input 

#define PCout(n)   BIT_ADDR(GPIOC_ODR_Addr,n)  //Output 
#define PCin(n)    BIT_ADDR(GPIOC_IDR_Addr,n)  //Input 

#define PDout(n)   BIT_ADDR(GPIOD_ODR_Addr,n)  //Output 
#define PDin(n)    BIT_ADDR(GPIOD_IDR_Addr,n)  //Input 

#define PEout(n)   BIT_ADDR(GPIOE_ODR_Addr,n)  //Output 
#define PEin(n)    BIT_ADDR(GPIOE_IDR_Addr,n)  //Input

#define PFout(n)   BIT_ADDR(GPIOF_ODR_Addr,n)  //Output 
#define PFin(n)    BIT_ADDR(GPIOF_IDR_Addr,n)  //Input

#define PGout(n)   BIT_ADDR(GPIOG_ODR_Addr,n)  //Output 
#define PGin(n)    BIT_ADDR(GPIOG_IDR_Addr,n)  //Input
/////////////////////////////////////////////////////////////////
//Definitions for Ex_NVIC_Config
#define GPIO_A 0
#define GPIO_B 1
#define GPIO_C 2
#define GPIO_D 3
#define GPIO_E 4
#define GPIO_F 5
#define GPIO_G 6 

#define FTIR   1  //Trigger on the falling edge
#define RTIR   2  //Rising-edge trigger
#include "delay.h"
#include "led.h"
#include "key.h"
#include "oled.h"
#include "usart.h"
#include "adc.h"
#include "timer.h"
#include "motor.h"
#include "encoder.h"
#include "show.h"								   
#include "DataScope_DP.h"
#include "exti.h"
#include "control.h"
#include "stmflash.h"

//JTAG mode definitions
#define JTAG_SWD_DISABLE   0X02
#define SWD_ENABLE         0X01
#define JTAG_SWD_ENABLE    0X00	                                     
extern u8 Flag_Stop,delay_50,delay_flag;         //Stop flag and precise 50 ms timing flag
extern int Encoder,Position_Zero;            //Encoder pulse count
extern int Moto;                                   //Motor PWM command	
extern int Voltage;                                //Battery-voltage sampling variables
extern float Angle_Balance;                        //Angular displacement sensor data
extern float Balance_KP,Balance_KD,Position_KP,Position_KD;  //PID coefficients
extern float Menu,Amplitude1,Amplitude2,Amplitude3,Amplitude4; //PID tuning parameters
extern u8 system_start;

extern float Position_KP_1,Position_KD_1; 

extern int offset;
extern u8 Angle_adjust; //Flag for angle-sensor alignment mode
extern u8 flashflag; //Flag indicating that the offset must be written to flash
/////////////////////////////////////////////////////////////////  
void Stm32_Clock_Init(u8 PLL);  //Initialize the clock  
void Sys_Soft_Reset(void);      //Software system reset
void Sys_Standby(void);         //Standby mode 	
void MY_NVIC_SetVectorTable(u32 NVIC_VectTab, u32 Offset);//Set the offset address
void MY_NVIC_PriorityGroupConfig(u8 NVIC_Group);//Set the NVIC priority grouping
void MY_NVIC_Init(u8 NVIC_PreemptionPriority,u8 NVIC_SubPriority,u8 NVIC_Channel,u8 NVIC_Group);//Configure interrupts
void Ex_NVIC_Config(u8 GPIOx,u8 BITx,u8 TRIM);//Configure external interrupts for GPIOA-G only
void JTAG_Set(u8 mode);
//////////////////////////////////////////////////////////////////////////////
//Assembly functions
void WFI_SET(void);		//Execute WFI
void INTX_DISABLE(void);//Disable all interrupts
void INTX_ENABLE(void);	//Enable all interrupts
void MSR_MSP(u32 addr);	//Set the stack address
#endif











