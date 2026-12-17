#ifndef __ENCODER_H
#define __ENCODER_H
#include <sys.h>	 

/**************************************************************************
Encoder parameters

13-line motor encoder, A/B quadrature x4 and 30:1 gearbox reduction
Total encoder counts per gearbox output revolution:

    13 × 4 × 30 = 1560

When replacing the encoder or gearbox, update the following three macros
instead of finding individual constants such as 1040 and 1560 throughout the controller
**************************************************************************/
#define MOTOR_ENCODER_LINES                 13L
#define MOTOR_ENCODER_MULTIPLIER            4L
#define MOTOR_GEAR_RATIO                    30L

/* Encoder counts per gearbox output revolution: 1560 in this project */
#define ENCODER_COUNTS_PER_OUTPUT_REV       \
        (MOTOR_ENCODER_LINES * MOTOR_ENCODER_MULTIPLIER * MOTOR_GEAR_RATIO)

/* TIM4 encoder-counter startup value */
#define ENCODER_START_COUNT                 10000L

/*
 * Mechanical positions were calibrated with a 20:1 gearbox
 * For the same displacement with a 30:1 gearbox, multiply encoder counts by 30/20 = 1.5
 * old_distance must be a distance, not an absolute coordinate
 */
#define OLD_MOTOR_GEAR_RATIO                20L
#define ENCODER_SCALE_OLD_DISTANCE(old_distance) \
        (((long)(old_distance) * MOTOR_GEAR_RATIO + OLD_MOTOR_GEAR_RATIO / 2L) \
        / OLD_MOTOR_GEAR_RATIO)

  /**************************************************************************
作者：平衡小车之家
/
**************************************************************************/
#define ENCODER_TIM_PERIOD (u16)(65535)   //Must not exceed 65535; F103 timers are 16-bit
void Encoder_Init_TIM2(void);
void Encoder_Init_TIM4(void);
int Read_Encoder(u8 TIMX);
void TIM4_IRQHandler(void);
void TIM2_IRQHandler(void);
#endif
