#ifndef __SYS_H
#define __SYS_H	  
#include <stm32f10x.h>   

// 0: uC/OS disabled
// 1: uC/OS enabled
#define SYSTEM_SUPPORT_UCOS		0		// Configure uC/OS support
																	    
	 
// Bit-band GPIO access

// GPIO access macros
#define BITBAND(addr, bitnum) ((addr & 0xF0000000)+0x2000000+((addr &0xFFFFF)<<5)+(bitnum<<2)) 
#define MEM_ADDR(addr)  *((volatile unsigned long  *)(addr)) 
#define BIT_ADDR(addr, bitnum)   MEM_ADDR(BITBAND(addr, bitnum)) 
// GPIO address mapping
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
 
// Access one GPIO pin at a time
// Ensure n is less than 16
#define PAout(n)   BIT_ADDR(GPIOA_ODR_Addr,n)  // Output
#define PAin(n)    BIT_ADDR(GPIOA_IDR_Addr,n)  // Input

#define PBout(n)   BIT_ADDR(GPIOB_ODR_Addr,n)  // Output
#define PBin(n)    BIT_ADDR(GPIOB_IDR_Addr,n)  // Input

#define PCout(n)   BIT_ADDR(GPIOC_ODR_Addr,n)  // Output
#define PCin(n)    BIT_ADDR(GPIOC_IDR_Addr,n)  // Input

#define PDout(n)   BIT_ADDR(GPIOD_ODR_Addr,n)  // Output
#define PDin(n)    BIT_ADDR(GPIOD_IDR_Addr,n)  // Input

#define PEout(n)   BIT_ADDR(GPIOE_ODR_Addr,n)  // Output
#define PEin(n)    BIT_ADDR(GPIOE_IDR_Addr,n)  // Input

#define PFout(n)   BIT_ADDR(GPIOF_ODR_Addr,n)  // Output
#define PFin(n)    BIT_ADDR(GPIOF_IDR_Addr,n)  // Input

#define PGout(n)   BIT_ADDR(GPIOG_ODR_Addr,n)  // Output
#define PGin(n)    BIT_ADDR(GPIOG_IDR_Addr,n)  // Input
/////////////////////////////////////////////////////////////////

#define GPIO_A 0
#define GPIO_B 1
#define GPIO_C 2
#define GPIO_D 3
#define GPIO_E 4
#define GPIO_F 5
#define GPIO_G 6 
#define SERVO_INIT 750
#define FTIR   1  
#define RTIR   2  
#include "delay.h"
#include "led.h"
#include "key.h"
#include "oled.h"
#include "usart.h"
#include "usart3.h"
#include "adc.h"
#include "timer.h"
#include "motor.h"
#include "encoder.h"
#include "show.h"								   
#include "DataScope_DP.h"
#include "pstwo.h"
#include "exti.h"
#include "stmflash.h"

#define JTAG_SWD_DISABLE   0X02
#define SWD_ENABLE         0X01
#define JTAG_SWD_ENABLE    0X00	
extern int Flag_Direction; 
extern u8 Flag_Way,Flag_Show,Flag_Stop,Flag_Next;   // Stop and display flags; stopped and display enabled at startup
extern int Encoder_Left,Encoder_Right;             // Left and right encoder pulse counts
extern int Encoder_A_EXTI,Encoder_Temp;  
extern float Velocity,Velocity_Set,Turn,Angle_Set;
extern int Motor_A,Motor_B,Servo,Target_A,Target_B;  
extern int Voltage;                                // Battery voltage sampling variables
extern float Show_Data_Mb;                         // Global variable for display data
extern u8 delay_50,delay_flag; 
extern float Velocity_KP,Velocity_KI;	       // Speed controller gain variables
extern int PS2_LX,PS2_LY,PS2_RX,PS2_RY,PS2_KEY;
extern u16 ADV[128];
extern u8 CCD_Zhongzhi,CCD_Yuzhi,PID_Send,Flash_Send,Bluetooth_Velocity,APP_RX;     
extern int Sensor_Left,Sensor_Middle,Sensor_Right,Sensor;
extern u16 PID_Parameter[10],Flash_Parameter[10];
/////////////////////////////////////////////////////////////////  
void Stm32_Clock_Init(u8 PLL);  
void Sys_Soft_Reset(void);      
void Sys_Standby(void);         
void MY_NVIC_SetVectorTable(u32 NVIC_VectTab, u32 Offset);
void MY_NVIC_PriorityGroupConfig(u8 NVIC_Group);
void MY_NVIC_Init(u8 NVIC_PreemptionPriority,u8 NVIC_SubPriority,u8 NVIC_Channel,u8 NVIC_Group);
void Ex_NVIC_Config(u8 GPIOx,u8 BITx,u8 TRIM);
void JTAG_Set(u8 mode);
//////////////////////////////////////////////////////////////////////////////
// Assembly routines
void WFI_SET(void);		// Execute WFI instruction
void INTX_DISABLE(void);// Disable all interrupts
void INTX_ENABLE(void);	// Enable all interrupts
void MSR_MSP(u32 addr);	// Set stack pointer
#include <string.h> 
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#endif











