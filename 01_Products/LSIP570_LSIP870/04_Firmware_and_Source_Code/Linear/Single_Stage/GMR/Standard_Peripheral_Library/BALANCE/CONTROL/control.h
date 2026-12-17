#ifndef __CONTROL_H
#define __CONTROL_H
#include "sys.h"
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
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

extern u8 clearoled;     //Flag indicating whether the display needs clearing
extern double getoffset; //Store the average error
extern u16 countoffset;  //Number of samples to average
extern u16 waitforstatic;//Filter variable for waiting until the rod is stable
extern u8 start_adjust;  //Track the adaptive-alignment step

int TIM1_UP_IRQHandler(void);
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
float Get_Position(u16 times);
#endif
