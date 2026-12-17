#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "encoder_config.h"

/**************************************************************************
 *                           Control interval
 *
 * TIM1 invokes the control interrupt every 5 ms: 200 control updates per second
 **************************************************************************/
#define CONTROL_PERIOD_MS                         5L
#define CONTROL_FREQUENCY_HZ                      (1000L / CONTROL_PERIOD_MS)
#define CONTROL_MS_TO_TICKS(ms)                   (((long)(ms) + CONTROL_PERIOD_MS - 1L) / CONTROL_PERIOD_MS)

/**************************************************************************
 *                           Angle-sensor parameters
 *
 * ANGLE_ORIGIN: ADC value with the rod hanging naturally
 * ANGLE_MIDDLE: ADC value with the rod vertically upright
 *
 * All angle thresholds below are in ADC counts, not degrees
 **************************************************************************/
/* One ADC revolution is 4096 counts; this is a hardware specification */
#define ANGLE_ADC_FULL_SCALE                      4096.0f

/* Half a revolution is 2048 counts, used to handle wraparound from 4095 to 0 */
#define ANGLE_ADC_HALF_SCALE                      2048.0f

/* Convert one ADC count to radians automatically; no tuning required */
#define ANGLE_RAD_PER_COUNT                       (6.283185307f / ANGLE_ADC_FULL_SCALE)

/* ADC value with the rod hanging naturally; measure again after replacing the angle sensor */
#define ANGLE_ORIGIN                              1020.0f

/* ADC value with the rod vertically upright; also the angle PID target */
#define ANGLE_MIDDLE                              3100.0f

/*
 * During centering, allow at most 300 counts of error from the hanging reference
 * Increasing this allows swing-up while the rod is still moving; decreasing it requires a steadier, longer preparation
 */
#define AUTO_CENTER_ANGLE_TOLERANCE               300.0f

/*
 * Maximum upright angle error for PID capture: currently 60 ADC counts
 * This forms an elliptical threshold with rod speed; allowable speed approaches zero as the error approaches 60
 * Increasing this allows earlier capture but may admit excessive tilt
 * Decreasing this makes capture stricter but may miss a near-upright opportunity
 */
#define AUTO_CAPTURE_ENTER_TOLERANCE              60.0f

/*
 * Angle-error threshold for declaring stability after PID takeover
 * This affects the success declaration, not the start of capture
 * Increasing this declares success sooner with more risk of false stability; decreasing it makes the check stricter
 */
#define AUTO_CAPTURE_STABLE_TOLERANCE             60.0f

/*
 * Maximum angle error during capture; exceeding 250 counts means capture failed
 * Increasing this keeps PID recovery active longer; decreasing it returns to swing-up sooner
 */
#define AUTO_CAPTURE_ABORT_TOLERANCE              250.0f

/*
 * Maximum rod speed for PID capture, in ADC counts per second
 * 750 is the limit at zero angle error; the elliptical condition reduces it when angle error is nonzero
 * Increasing this permits capture at higher speed, making recovery harder
 * Decreasing this admits slower motion but may miss an upright crossing
 */
#define AUTO_CAPTURE_MAX_SPEED                    750.0f


/*
 * Maximum rod speed for declaring swing-up success after PID takeover
 * Increasing this declares success sooner; decreasing it requires slower rod motion
 */
#define AUTO_BALANCE_STABLE_MAX_SPEED             500.0f

/*
 * Rod angular-velocity low-pass coefficient; range 0-1
 * Higher values respond faster with more noise; lower values are smoother with more delay
 */
#define ANGLE_SPEED_FILTER_FACTOR                 0.25f

/**************************************************************************
 *                           Energy-based swing-up parameters
 *
 * These equations follow the LQR and energy-control reference project
 * Compute rod energy, then the required carriage acceleration, then use the motor
 * model to obtain voltage and PWM; energy error is not used directly as PWM
 **************************************************************************/

/*
 * Energy equation:
 * E = 0.0032 * angular_velocity^2 + 0.1764 * (cos(angle) - 1)
 *
 * The upright energy target is 0; below upright, E is negative and energy must be added
 * The next two coefficients describe the reference rod model; do not tune them independently
 */
#define AUTO_MODEL_ENERGY_KINETIC                 0.0032f
#define AUTO_MODEL_ENERGY_POTENTIAL               0.1764f

/*
 * Practical energy-control target
 * The ideal model needs E=0 at upright, but rail friction,
 * belt resistance and gearbox losses require an energy margin
 * 2026-10-16: changed from 0.004 to 0.006 to evaluate whether additional energy shortens late swing-up
 * Increasing this makes crossing upright easier but faster; decreasing it softens the motion,
 * but an excessively low value may prevent the rod from reaching upright
 */
#define AUTO_ENERGY_TARGET                        0.006f

/*
 * Requested carriage-acceleration magnitude when energy is insufficient; the reference uses 98
 * Primary swing-up strength parameter: increase for stronger motion, decrease for gentler motion
 */
#define AUTO_MODEL_ACCELERATION                   98.0f

/*
 * Motor-model coefficients mapping carriage acceleration, velocity and rod motion to motor voltage
 * Use these coefficients together; do not tune them individually like PID gains
 */
#define AUTO_MODEL_VOLTAGE_ACCEL_GAIN             0.0336f
#define AUTO_MODEL_VOLTAGE_SPEED_GAIN             11.5556f
#define AUTO_MODEL_COUPLING_NUMERATOR             0.0014f
#define AUTO_MODEL_COUPLING_DENOMINATOR           0.0012f
#define AUTO_MODEL_ACCEL_COUPLING                 0.0180f
#define AUTO_MODEL_CENTRIFUGAL_GAIN               0.4220f

/*
 * The reference uses a 0.036 m pulley diameter: one output-shaft revolution
 * moves the carriage 0.036*pi m in the model; use this to convert encoder speed to m/s
 */
#define AUTO_CART_TRAVEL_PER_OUTPUT_REV_M         (0.036f * 3.14159265f)

/*
 * Convert motor-model voltage to PWM using a 7200-count PWM period
 * and a 12 V supply
 */
#define AUTO_MODEL_SUPPLY_VOLTAGE                 12.0f
#define AUTO_MODEL_PWM_PERIOD                     7200.0f

/*
 * At complete rest, Sign() returns zero, so the energy controller may not initiate motion
 * On the first start of an automatic swing-up sequence, apply +3200 PWM for 250 ms
 * to initiate motion; do not repeat this kick after failed capture when the rod may already have high energy
 */
#define AUTO_ENERGY_INITIAL_KICK_PWM              3200
#define AUTO_ENERGY_INITIAL_KICK_TICKS            CONTROL_MS_TO_TICKS(250L)

/*
 * Maximum energy-control PWM: 6900, matching the reference limit
 * The motor model calculates PWM continuously; 6900 is a limit, not a constant command
 */
#define AUTO_ENERGY_PWM_MAX                       6900

/*
 * Weak centering proportional gain during energy swing-up; force increases with distance from the midpoint
 * Higher values constrain the carriage but disturb swing-up; lower values allow freer motion and more drift
 */
#define AUTO_ENERGY_CENTER_KP                     0.60f

/*
 * Additional carriage-speed damping; the motor model already compensates velocity,
 * so the default is zero to avoid duplicate damping suppressing the swing
 * Increase from a small value only after confirming excessive one-way carriage speed
 */
#define AUTO_ENERGY_CENTER_KD                     0.0f

/* Maximum centering PWM prevents centering from overwhelming energy control */
#define AUTO_ENERGY_CENTER_PWM_MAX                1000

/*
 * Carriage-speed filter coefficient; range 0-1
 * Higher values respond faster with more noise; lower values are steadier but slower
 */
#define CART_SPEED_FILTER_FACTOR                  0.25f

/*
 * Maximum carriage speed for PID capture: currently 600 encoder counts/s
 * Used only for transition from state 2 to state 3; every capture uses the same strict elliptical check
 * After takeover, this threshold neither determines stability nor disengages PID
 * Increasing this allows capture while the carriage moves quickly and can cause one-way travel
 * Decreasing this requires slower carriage motion but may miss the upright crossing
 */
#define AUTO_CAPTURE_MAX_CART_SPEED               600.0f

/*
 * Maximum carriage speed for continuous-stability checks after PID takeover, in encoder counts/s
 * Retain 1200 for the 100 ms capture-success check and the 1000 ms pre-centering check
 * Keep this separate from the takeover threshold so tightening capture does not also tighten success detection
 * Exceeding it resets the stability timer and pauses target movement; it does not disengage PID
 */
#define AUTO_BALANCE_STABLE_MAX_CART_SPEED         1200.0f

/**************************************************************************
 *                           Position parameters
 *
 * The earlier configuration used a 20:1 gearbox; with a 30:1 gearbox, counts
 * for the same physical displacement are multiplied by 30/20 = 1.5
 *
 * Distance macros centralize this conversion instead of scattering constants such as 5900, 7925, 9900
 * and 1040 throughout the control code
 **************************************************************************/

/* Reference distance from the startup encoder coordinate to the mechanical midpoint: 10000 - 7925 */
#define OLD_HOME_TO_TRACK_CENTER_DISTANCE         2075L

/* Reference left and right boundary distances from the startup encoder coordinate */
#define OLD_HOME_TO_LEFT_LIMIT_DISTANCE           4100L
#define OLD_HOME_TO_RIGHT_LIMIT_DISTANCE          100L

/* Reference position range allowing transition to balance: 6300-9300 */
#define OLD_HOME_TO_CAPTURE_MIN_DISTANCE          3700L
#define OLD_HOME_TO_CAPTURE_MAX_DISTANCE          700L

/* Scale the reference distances by 30/20 to obtain the new encoder coordinates */
#define POSITION_MIDDLE                           ((int)(ENCODER_START_COUNT - ENCODER_SCALE_OLD_DISTANCE(OLD_HOME_TO_TRACK_CENTER_DISTANCE)))
#define TRACK_LEFT_LIMIT                          ((int)(ENCODER_START_COUNT - ENCODER_SCALE_OLD_DISTANCE(OLD_HOME_TO_LEFT_LIMIT_DISTANCE)))
#define TRACK_RIGHT_LIMIT                         ((int)(ENCODER_START_COUNT - ENCODER_SCALE_OLD_DISTANCE(OLD_HOME_TO_RIGHT_LIMIT_DISTANCE)))
#define AUTO_CENTER_RIGHT_HARD_LIMIT               ((int)(ENCODER_START_COUNT + ENCODER_SCALE_OLD_DISTANCE(100L)))
#define AUTO_CAPTURE_POSITION_MIN                 ((int)(ENCODER_START_COUNT - ENCODER_SCALE_OLD_DISTANCE(OLD_HOME_TO_CAPTURE_MIN_DISTANCE)))
#define AUTO_CAPTURE_POSITION_MAX                 ((int)(ENCODER_START_COUNT - ENCODER_SCALE_OLD_DISTANCE(OLD_HOME_TO_CAPTURE_MAX_DISTANCE)))

/* Allowed centering error: 50 reference encoder counts before scaling */
#define AUTO_CENTER_POSITION_TOLERANCE            ((int)ENCODER_SCALE_OLD_DISTANCE(50L))

/*
 * Near the rail edge during energy swing-up, prevent further outward motor commands
 * A reference margin of 300 becomes 450 encoder counts after multiplying by 30/20
 * Increasing the margin prevents outward motion earlier but reduces usable swing-up travel
 * Decreasing it permits more travel closer to the mechanical boundary
 */
#define AUTO_ENERGY_EDGE_MARGIN                   ((int)ENCODER_SCALE_OLD_DISTANCE(300L))
#define AUTO_ENERGY_LEFT_SOFT_LIMIT               (TRACK_LEFT_LIMIT + AUTO_ENERGY_EDGE_MARGIN)
#define AUTO_ENERGY_RIGHT_SOFT_LIMIT              (TRACK_RIGHT_LIMIT - AUTO_ENERGY_EDGE_MARGIN)

/*
 * A KEY2 single or double click requests half an output-shaft revolution
 * At 30:1, one revolution is 1560 counts and half a revolution is 780 counts
 */
#define MANUAL_MOVE_DISTANCE                      ((int)(ENCODER_COUNTS_PER_OUTPUT_REV / 2L))

/*
 * Preserve the previous target speed; halving the distance reduces movement time from about 1.3 s
 * to about 0.65 s: 650 ms is 130 control intervals of 5 ms
 */
#define MANUAL_MOVE_DURATION_TICKS                CONTROL_MS_TO_TICKS(650L)
#define MANUAL_MOVE_STEP_PER_TICK                 ((int)((MANUAL_MOVE_DISTANCE + MANUAL_MOVE_DURATION_TICKS - 1L) / MANUAL_MOVE_DURATION_TICKS))

/**************************************************************************
 *                           Timing and protection parameters
 **************************************************************************/
/*
 * Require the centering angle and position to remain valid for 500 ms before energy swing-up
 * Increasing this requires a steadier start; decreasing it starts sooner with more residual motion
 */
#define AUTO_CENTER_STABLE_TICKS                  CONTROL_MS_TO_TICKS(500L)

/*
 * After PID takeover, angle, rod speed and carriage speed must remain valid for 100 ms
 * before declaring success; any invalid sample restarts the 100 ms timer
 * Increasing this makes success detection stricter; decreasing it enters normal balance sooner
 */
#define AUTO_CAPTURE_STABLE_TICKS                 CONTROL_MS_TO_TICKS(100L)

/*
 * After successful capture, remain stable at the capture position for 1000 ms
 * before gradually moving the target to the rail midpoint; the position loop remains enabled
 * Both angle and position loops operate fully from capture onward; only target movement is delayed
 * A longer wait allows more settling; a shorter wait moves sooner but can disturb newly established balance
 */
#define AUTO_BALANCE_BEFORE_RETURN_TICKS          CONTROL_MS_TO_TICKS(1000L)

/*
 * Capture has no timeout: maintain full PID while waiting for 100 ms of continuous stability
 * Excessive tilt returns to swing-up; absolute rail limits and undervoltage cause immediate fault shutdown
 * Do not disengage PID merely because success has not yet been confirmed
 */

/* Stop immediately below this battery-voltage threshold, using the application's voltage-sampling units */
#define BATTERY_MIN_VOLTAGE                       700

/* In manual balance, stop the motor when upright angle error exceeds 500 counts */
#define MANUAL_MAX_ANGLE_ERROR                    500.0f

/**************************************************************************
 *                           PWM limits
 **************************************************************************/
/* Absolute final PWM limit for every mode; final motor-command protection */
#define MOTOR_PWM_MAX                             6900

/* Maximum centering PWM limits rapid carriage motion during preparation */
#define AUTO_CENTER_PWM_MAX                       2500

/**************************************************************************
 *                           PID parameters
 *
 * Retain the application's PID gains without dividing them by the gear-ratio change
 * The 30:1 gearbox has a lower mechanical output speed than the 20:1 gearbox; retaining gains
 * lets the larger encoder error produce more PWM to compensate for the reduced output speed
 *
 * Scale encoder positions and distances by 30/20, but use the actual operating PID gains
 **************************************************************************/
/*
 * Normal upright angle-loop KP: proportional correction for departure from upright
 * Higher KP responds faster but can cause high-frequency vibration; lower KP may not recover tilt
 */
#define BALANCE_KP_DEFAULT                       460.0f

/*
 * Normal upright angle-loop KD: anticipatory braking based on rod angular speed, reducing overshoot
 * Higher KD increases damping and noise sensitivity; lower KD can permit oscillation
 */
#define BALANCE_KD_DEFAULT                       400.0f

/*
 * Normal balance position-loop KP, shown as P-KP on the OLED and adjusted with the keys
 * Higher KP returns toward the target faster but may compete with the angle loop
 */
#define POSITION_KP_DEFAULT                       15.0f

/*
 * Normal balance position-loop KD, shown as P-KD on the OLED and adjusted with the keys
 * Higher KD damps carriage motion but can cause rough motion or vibration
 */
#define POSITION_KD_DEFAULT                       220.0f

/*
 * Independent position-loop gains for automatic upright capture
 * These are not displayed on the OLED and do not follow normal balance key adjustments
 * Manual balance and automatic state 4 both use POSITION_KP/KD above
 */
#define AUTO_CAPTURE_POSITION_KP                  13.0f
#define AUTO_CAPTURE_POSITION_KD                  160.0f

/* Position KP for pre-start centering, separate from upright-balance KP */
#define AUTO_CENTER_POSITION_KP                  16.0f

/* Position KD for pre-start centering, slowing the carriage near the midpoint */
#define AUTO_CENTER_POSITION_KD                  400.0f

/*
 * Position-error filter coefficient; range 0-1
 * Higher values respond faster; lower values are smoother but track position more slowly
 */
#define POSITION_FILTER_FACTOR                    0.20f

/*
 * Target speed toward the midpoint after successful swing-up and the 1000 ms stability wait
 * Currently equivalent to one output-shaft revolution every 10 s; increasing it returns faster,
 * decreasing it returns more gently; the position loop always uses the full 15/220 gains
 */
#define BALANCE_TARGET_RETURN_SPEED               ((float)ENCODER_COUNTS_PER_OUTPUT_REV / 10.0f)

/*
 * Automatic swing-up states
 *
 * IDLE: stopped, waiting for the user to start
 * CENTERING: move to the rail midpoint and wait for the rod to hang naturally
 * SWINGING: add or remove energy according to the current rod energy
 * CAPTURE: attempt to enter balance when the rod approaches upright
 * BALANCING: swing-up successful; run normal stabilization
 * FAULT: stop the motor after a boundary or undervoltage fault and wait for a new start
 **************************************************************************/
typedef enum
{
    AUTO_STATE_IDLE = 0,
    AUTO_STATE_CENTERING,
    AUTO_STATE_SWINGING,
    AUTO_STATE_CAPTURE,
    AUTO_STATE_BALANCING,
    AUTO_STATE_FAULT
} AutoSwingState;



extern volatile AutoSwingState Auto_State;

extern u8 auto_run;
extern volatile u8 success_flag;
extern volatile float D_Angle_Balance;
extern volatile float D_Encoder;

extern int Balance_Pwm;
extern int Position_Pwm;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
int Balance(float angle);
int Position(int encoder_value);
void Set_Pwm(int moto);
void Key(void);
void Xianfu_Pwm(void);
u8 Turn_Off(int voltage);
int myabs(int value);

/* Automatic swing-up public interface */
void AutoSwing_Reset(void);
void Find_Zero(void);
void Auto_run(void);

/* Sensor and basic control functions */
void Get_D_Angle_Balance(void);
int Mean_Filter(int sensor);
int Pre_Position(int encoder_value);

#endif
