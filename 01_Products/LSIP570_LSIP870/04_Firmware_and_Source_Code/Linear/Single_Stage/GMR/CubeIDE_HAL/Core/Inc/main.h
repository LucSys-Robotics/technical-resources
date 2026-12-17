/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef volatile uint8_t vu8;
typedef volatile uint16_t vu16;
typedef volatile uint32_t vu32;
#include "delay.h"
#include "oled.h"
#include "stdio.h" //printf support
#include "bsp_adc.h"
#include "control.h"
#include "Encoder.h"
#include "exti.h"
#include "key.h"
#include "oled.h"
#include "led.h"
#include "show.h"
#include "DataScope_DP.h"
#include "stm32flash.h"

extern u8 Flag_Stop,delay_50,delay_flag;         //Stop flag and precise 50 ms timing flag
extern int Encoder,Position_Zero;            //Encoder pulse count
extern int Moto;                                   //Motor PWM command
extern int Voltage;                                //Battery-voltage sampling variables
extern float Angle_Balance;                        //Angular displacement sensor data
extern float Balance_KP,Balance_KD,Position_KP,Position_KD;  //PID coefficients
extern float Menu,Amplitude1,Amplitude2,Amplitude3,Amplitude4; //PID tuning parameters
extern int offset;
extern u8 Angle_adjust;
extern u8 flashflag;
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define reserved_key_Pin GPIO_PIN_2
#define reserved_key_GPIO_Port GPIOA
#define PWM_Capture_Pin GPIO_PIN_3
#define PWM_Capture_GPIO_Port GPIOA
#define LED_Pin GPIO_PIN_4
#define LED_GPIO_Port GPIOA
#define User_key_Pin GPIO_PIN_5
#define User_key_GPIO_Port GPIOA
#define User_key_EXTI_IRQn EXTI9_5_IRQn
#define Voltage_adc_Pin GPIO_PIN_6
#define Voltage_adc_GPIO_Port GPIOA
#define Menu_key_Pin GPIO_PIN_7
#define Menu_key_GPIO_Port GPIOA
#define Menu_key_EXTI_IRQn EXTI9_5_IRQn
#define PWMA_Pin GPIO_PIN_0
#define PWMA_GPIO_Port GPIOB
#define PWMB_Pin GPIO_PIN_1
#define PWMB_GPIO_Port GPIOB
#define BIN2_Pin GPIO_PIN_12
#define BIN2_GPIO_Port GPIOB
#define BIN1_Pin GPIO_PIN_13
#define BIN1_GPIO_Port GPIOB
#define AIN1_Pin GPIO_PIN_14
#define AIN1_GPIO_Port GPIOB
#define AIN2_Pin GPIO_PIN_15
#define AIN2_GPIO_Port GPIOB
#define PID__Pin GPIO_PIN_11
#define PID__GPIO_Port GPIOA
#define PID__EXTI_IRQn EXTI15_10_IRQn
#define PID_A12_Pin GPIO_PIN_12
#define PID_A12_GPIO_Port GPIOA
#define PID_A12_EXTI_IRQn EXTI15_10_IRQn
#define OLED_DC_Pin GPIO_PIN_15
#define OLED_DC_GPIO_Port GPIOA
#define OLED_RES_Pin GPIO_PIN_3
#define OLED_RES_GPIO_Port GPIOB
#define OLED_SDA_Pin GPIO_PIN_4
#define OLED_SDA_GPIO_Port GPIOB
#define OLED_SCL_Pin GPIO_PIN_5
#define OLED_SCL_GPIO_Port GPIOB
/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
