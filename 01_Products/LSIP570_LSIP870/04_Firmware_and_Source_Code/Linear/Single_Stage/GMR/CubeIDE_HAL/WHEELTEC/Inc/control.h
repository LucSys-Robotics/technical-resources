/*
 * control.h
 *
 *  Created on: Jun 11, 2022
 *      Author: lf
 */

#ifndef INC_CONTROL_H_
#define INC_CONTROL_H_
#include "main.h"
#include "tim.h"
#define BIN2_SET    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET)
#define BIN2_RESET  HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET)
#define BIN1_SET    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET)
#define BIN1_RESET  HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET)
#define PWMB TIM3->CCR4
#define PWMA TIM3->CCR3

#define PI 3.14159265
#define ZHONGZHI 3060
#define FILTERING_TIMES  4

#define POSITION_MIDDLE 7925
#define ANGLE_ORIGIN 1020
#define ANGLE_MIDDLE 3060
extern	int Balance_Pwm,Velocity_Pwm;

extern float Bias;                       //Tilt error
extern float Last_Bias,D_Bias;    //PID variables
extern int balance;                     //PWM return value

extern float Position_PWM,Last_Position,Position_Bias,Position_Differential;
extern float Position_Least;
extern u8 clearoled;
//Angle-sensor alignment variables
extern double getoffset;
extern u16 countoffset;
extern u16 waitforstatic;
extern u8 start_adjust;

float Get_Position(u16 times);
int Balance(float angle);
int Position(int Encoder);
void Set_Pwm(int moto);
void Key(void);
void Xianfu_Pwm(void);
u8 Turn_Off(int voltage);
int myabs(int a);
void Find_Zero(void);
void Auto_run(void);
int Incremental_PI (int Encoder,int Target);
void Get_D_Angle_Balance(void);
int Mean_Filter(int sensor);
int Position_PID (int Encoder,int Target);
int Pre_Position(int Encoder);

#endif /* INC_CONTROL_H_ */
