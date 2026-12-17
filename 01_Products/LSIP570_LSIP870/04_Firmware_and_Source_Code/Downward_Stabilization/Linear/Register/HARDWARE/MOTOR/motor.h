#ifndef __MOTOR_H
#define __MOTOR_H
#include <sys.h>	 
  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
#define PWMB   TIM3->CCR4    //The pendulum uses motor channel A only
#define BIN2   PBout(12)     //The pendulum uses motor channel A only
#define BIN1   PBout(13)     //The pendulum uses motor channel A only
#define AIN1   PBout(14)     //Reserved
#define AIN2   PBout(15)     //Reserved
#define PWMA   TIM3->CCR3    //Reserved
void MiniBalance_PWM_Init(u16 arr,u16 psc);
void MiniBalance_Motor_Init(void);
#endif
