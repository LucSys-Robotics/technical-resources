/*
 * led.c
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */

#include "main.h"
void Led_Flash(u16 time);
#define LED_ON 		HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,GPIO_PIN_SET)
#define LED_OFF 	HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,GPIO_PIN_RESET)
#define ToggleLED   HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin)
