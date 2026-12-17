#ifndef ENCODER_CONFIG_H
#define ENCODER_CONFIG_H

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

#endif
