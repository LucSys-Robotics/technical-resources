/*
 * key.h
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */

#ifndef INC_KEY_H_
#define INC_KEY_H_
#include "main.h"

#define KEY2  HAL_GPIO_ReadPin(reserved_key_GPIO_Port, reserved_key_Pin)
#define KEY5  HAL_GPIO_ReadPin(User_key_GPIO_Port, User_key_Pin)
#define KEY7  HAL_GPIO_ReadPin(Menu_key_GPIO_Port, Menu_key_Pin)
#define KEY12 HAL_GPIO_ReadPin(PID_A12_GPIO_Port, PID_A12_Pin)
#define KEY11 HAL_GPIO_ReadPin(PID__GPIO_Port, PID__Pin)

u8 click_N_Double (u8 time);
u8 click(void);
u8 Long_Press(void);
u8 Long_Press_KEY2(void);
#endif /* INC_KEY_H_ */
