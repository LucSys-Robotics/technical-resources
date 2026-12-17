/**************************************************************************
 * Linear inverted pendulum controller
 *
 * The automatic swing-up sequence uses an explicit state machine in place of
 * multiple interacting flags. Each state has one role and all counters reset together,
 * allowing a new attempt after stopping without carrying over previous attempt data
 *
 * Control interval: 5 ms (200 Hz)
 **************************************************************************/
#include "control.h"
#include <math.h>

/**************************************************************************
 *                           Global control variables
 **************************************************************************/

int Balance_Pwm = 0;
int Position_Pwm = 0;
u8 Position_Target = 0;

/* Retained for compatibility with the external-interrupt header */
u8 Swing_up = 1;

/* Angle-loop history */
float Bias = 0.0f;
float Last_Bias = 0.0f;
float D_Bias = 0.0f;
int balance = 0;

/* Position-loop history */
float Position_PWM = 0.0f;
float Last_Position = 0.0f;
float Position_Bias = 0.0f;
float Position_Differential = 0.0f;
float Position_Least = 0.0f;

/* 0 = manual start, 1 = automatic swing-up */
u8 auto_run = 0;

/* Retain success_flag because the OLED and other existing code read it */
volatile u8 success_flag = 0;

/* Angular velocity in ADC counts/s; the sign indicates rotation direction */
volatile float D_Angle_Balance = 0.0f;
float Last_Angle_Balance = 0.0f;

/*
 * Carriage velocity in encoder counts/s
 * This represents actual carriage motion, not motor PWM
 */
volatile float D_Encoder = 0.0f;
static int Last_Encoder = 0;
static u8 Encoder_Speed_Initialized = 0;

/* Current automatic swing-up state */
volatile AutoSwingState Auto_State = AUTO_STATE_IDLE;


/**************************************************************************
 *                           Automatic swing-up runtime data
 *
 * All runtime fields are grouped in one structure and cleared by AutoSwing_Reset(),
 * preventing individual static variables from retaining data across attempts
 **************************************************************************/
typedef struct
{
    long state_ticks;              /* Number of 5 ms intervals spent in the current state */
    long stable_ticks;             /* Duration of continuously valid conditions */
    u8 capture_retry;              /* Failed-capture count */
    float balance_target;          /* Floating-point target for gradual movement during balance */
    u8 user_position_control;      /* 1: the user moved the target; disable automatic centering for this attempt */
} AutoSwingData;

static AutoSwingData Auto_Data;

/* Whether the angular-velocity filter has received its first sample */
static u8 Angle_Speed_Initialized = 0;

/*
 * Manual starts have no automatic centering, so the current encoder coordinate may not be 6887
 * Use the manual-start coordinate as the midpoint and apply the same left/right
 * travel distances as automatic balance, giving both modes the same physical movement range
 */
static int Manual_Move_Left_Limit = AUTO_ENERGY_LEFT_SOFT_LIMIT;
static int Manual_Move_Right_Limit = AUTO_ENERGY_RIGHT_SOFT_LIMIT;

/**************************************************************************
 *                           File-local function declarations
 **************************************************************************/
static float Float_Abs(float value);
static int Float_Sign(float value);
static float Angle_Error(float angle, float target);
static int Limit_Int(int value, int minimum, int maximum);
static u8 Encoder_Is_Safe(int encoder_value);
static u8 Encoder_Is_Centering_Safe(int encoder_value);
static u8 Encoder_Can_Capture(int encoder_value);
static u8 Auto_Can_Enter_Capture(float upright_error, float angle_speed);

static void Reset_Angle_Controller(void);
static void Reset_Angle_Speed(void);
static void Reset_Encoder_Speed(void);
static void Get_D_Encoder(void);
static void Reset_Position_Controller(void);
static void Reset_All_Controllers(void);
static void Prepare_Upright_Controller(int position_target);
static void Manual_Set_Move_Range(int center_position);
static int Balance_With_Gains(float angle, float kp, float kd);
static int Position_With_Gains(int encoder_value, int target, float kp, float kd);
static int Position_For_Capture(int encoder_value);
static void Auto_Update_Position_Loop(void);
static void Auto_Update_Balancing_Position_Loop(void);

static void Control_Start(void);
static void Control_Stop(void);
static void Auto_Enter_Fault(void);
static void Auto_Enter_Swing(void);
static void Auto_Enter_Capture(void);
static void Auto_Retry_Swing(void);
static void Auto_Update_Centering(void);
static void Auto_Update_Swinging(void);
static void Auto_Update_Capture(void);
static void Auto_Update_Balancing(void);
static void Manual_Update(void);

/**************************************************************************
 * Function: TIM1 5 ms control interrupt
 *
 * Fixed execution order:
 * 1. Read sensors
 * 2. Process start/stop transitions
 * 3. Run manual control or the automatic state machine
 * 4. Scan keys
 **************************************************************************/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    static u8 last_stop_flag = 1;
    static u8 start_stop_debounce_ticks = 0;

    if (htim->Instance == TIM1)
    {
        /* HAL_TIM_IRQHandler clears the update flag before this callback. */

        /* Provide non-blocking 50 ms timing for the main loop */
        if (delay_flag == 1)
        {
            if (++delay_50 == 10)
            {
                delay_50 = 0;
                delay_flag = 0;
            }
        }

        Encoder = Read_Encoder(4);
        Get_D_Encoder();
        Angle_Balance = Get_Adc_Average(3, 10);
        Voltage = Get_battery_volt();
        Get_D_Angle_Balance();

        /*
         * Consume start/stop requests from external interrupts and ignore contact bounce for 50 ms,
         * so one key press causes one state transition
         */
        if (start_stop_debounce_ticks > 0)
        {
            start_stop_debounce_ticks--;
        }
        if (Start_Stop_Request == 1)
        {
            Start_Stop_Request = 0;
            if (start_stop_debounce_ticks == 0)
            {
                Flag_Stop = !Flag_Stop;
                start_stop_debounce_ticks = (u8)CONTROL_MS_TO_TICKS(50L);
            }
        }

        /*
         * The user key or protection logic changes Flag_Stop
         * Initialize once on a 1-to-0 start transition, not on every control interval
         */
        if (Flag_Stop != last_stop_flag)
        {
            if (Flag_Stop == 0)
            {
                Control_Start();
            }
            else
            {
                Control_Stop();
            }
            last_stop_flag = Flag_Stop;
        }

        if (Flag_Stop == 0)
        {
            if (Voltage < BATTERY_MIN_VOLTAGE)
            {
                /* Undervoltage protection applies in both manual and automatic modes */
                Auto_Enter_Fault();
            }
            else if (auto_run == 1)
            {
                Auto_run();
            }
            else
            {
                Manual_Update();
            }
        }

        if (Flag_Stop == 1)
        {
            Set_Pwm(0);
        }
        else
        {
            Led_Flash(100);
        }

        Key();

    }
}

/**************************************************************************
 * Function: start a new control sequence
 **************************************************************************/
static void Control_Start(void)
{
    Reset_All_Controllers();
    Reset_Angle_Speed();
    Reset_Encoder_Speed();

    if (auto_run == 1)
    {
        AutoSwing_Reset();
        Auto_State = AUTO_STATE_CENTERING;
        Position_Zero = POSITION_MIDDLE;
    }
    else
    {
        AutoSwing_Reset();
        Prepare_Upright_Controller(Encoder);
        Manual_Set_Move_Range(Encoder);
        Swing_up = 1;
    }
}

/**************************************************************************
 * Function: clear controller state on a normal stop
 **************************************************************************/
static void Control_Stop(void)
{
    Set_Pwm(0);
    Reset_All_Controllers();

    /* A user stop returns to IDLE; the next start begins a new sequence */
    if (Auto_State != AUTO_STATE_FAULT)
    {
        AutoSwing_Reset();
    }
}

/**************************************************************************
 * Function: angle PD control
 **************************************************************************/
static int Balance_With_Gains(float angle, float kp, float kd)
{
    Bias = Angle_Error(angle, ANGLE_MIDDLE);
    D_Bias = Bias - Last_Bias;
    Last_Bias = Bias;

    balance = (int)(-kp * Bias - kd * D_Bias);
    return balance;
}

int Balance(float angle)
{
    return Balance_With_Gains(angle, Balance_KP, Balance_KD);
}

/**************************************************************************
 * Function: position PD control
 *
 * Low-pass filter the position error, then calculate its difference
 **************************************************************************/
static int Position_With_Gains(int encoder_value, int target, float kp, float kd)
{
    Position_Least = (float)(encoder_value - target);
    Position_Bias = Position_Bias * (1.0f - POSITION_FILTER_FACTOR)
                  + Position_Least * POSITION_FILTER_FACTOR;
    Position_Differential = Position_Bias - Last_Position;
    Last_Position = Position_Bias;

    Position_PWM = Position_Bias * kp + Position_Differential * kd;
    return (int)Position_PWM;
}

int Position(int encoder_value)
{
    /* Position_KP/KD are the normal balance gains shown on the OLED and adjusted with the keys */
    return Position_With_Gains(encoder_value, Position_Zero,
                               Position_KP, Position_KD);
}

/* Automatic upright capture uses fixed 13/160 gains, independent of normal balance tuning */
static int Position_For_Capture(int encoder_value)
{
    return Position_With_Gains(encoder_value, Position_Zero,
                               AUTO_CAPTURE_POSITION_KP,
                               AUTO_CAPTURE_POSITION_KD);
}

int Pre_Position(int encoder_value)
{
    return Position_With_Gains(encoder_value, POSITION_MIDDLE,
                               AUTO_CENTER_POSITION_KP,
                               AUTO_CENTER_POSITION_KD);
}

/**************************************************************************
 * Function: run the position loop with automatic-capture gains
 *
 * During upright capture, apply the independent 13/160 gains every 25 ms
 * No gain ramp, additional low-pass filter or switching delay
 **************************************************************************/
static void Auto_Update_Position_Loop(void)
{
    if (++Position_Target > 4)
    {
        Position_Pwm = Position_For_Capture(Encoder);
        Position_Target = 0;
    }
}

/**************************************************************************
 * Function: run the normal balance position loop after successful automatic swing-up
 *
 * AUTO_STATE_BALANCING and manual balance use the OLED-displayed 15/220 gains
 * Capture retains 13/160; preserve position-loop history on transition to avoid an output discontinuity
 **************************************************************************/
static void Auto_Update_Balancing_Position_Loop(void)
{
    if (++Position_Target > 4)
    {
        Position_Pwm = Position(Encoder);
        Position_Target = 0;
    }
}

/**************************************************************************
 * Function: reset controller history
 **************************************************************************/
static void Reset_Angle_Controller(void)
{
    Bias = 0.0f;
    Last_Bias = 0.0f;
    D_Bias = 0.0f;
    balance = 0;
    Balance_Pwm = 0;
}

static void Reset_Angle_Speed(void)
{
    Last_Angle_Balance = Angle_Balance;
    D_Angle_Balance = 0.0f;
    Angle_Speed_Initialized = 1;
}

static void Reset_Encoder_Speed(void)
{
    Last_Encoder = Encoder;
    D_Encoder = 0.0f;
    Encoder_Speed_Initialized = 1;
}

static void Reset_Position_Controller(void)
{
    Position_PWM = 0.0f;
    Last_Position = 0.0f;
    Position_Bias = 0.0f;
    Position_Differential = 0.0f;
    Position_Least = 0.0f;
    Position_Pwm = 0;
    Position_Target = 0;
}

static void Reset_All_Controllers(void)
{
    Reset_Angle_Controller();
    Reset_Position_Controller();
    Moto = 0;
}

/**************************************************************************
 * Function: prepare for upright balance
 *
 * Preserve velocity information needed by KD when switching controllers
 * Reconstruct history from measured angular and carriage velocities, so the first PID sample
 * uses both P and D rather than losing braking at takeover
 **************************************************************************/
static void Prepare_Upright_Controller(int position_target)
{
    Reset_All_Controllers();

    Position_Zero = position_target;

    Bias = Angle_Error(Angle_Balance, ANGLE_MIDDLE);
    D_Bias = D_Angle_Balance / (float)CONTROL_FREQUENCY_HZ;
    Last_Bias = Bias - D_Bias;

    Position_Least = (float)(Encoder - position_target);
    Position_Bias = Position_Least;
    /* Use the current position as target so the initial position difference is zero */
    Position_Differential = 0.0f;
    Last_Position = Position_Bias;
}

/**************************************************************************
 * Function: set the key-command movement range for manual balance
 *
 * Automatic balance is centered on POSITION_MIDDLE (currently 6887), with targets between
 * AUTO_ENERGY_LEFT_SOFT_LIMIT and AUTO_ENERGY_RIGHT_SOFT_LIMIT
 * A manual start may begin at encoder count 10000, so 9400 cannot be used directly as its upper limit
 * Map the manual-start position to the automatic-mode midpoint by shifting coordinates only,
 * preserving the same allowed left/right travel distances
 **************************************************************************/
static void Manual_Set_Move_Range(int center_position)
{
    Manual_Move_Left_Limit = center_position
                             - (POSITION_MIDDLE - AUTO_ENERGY_LEFT_SOFT_LIMIT);
    Manual_Move_Right_Limit = center_position
                              + (AUTO_ENERGY_RIGHT_SOFT_LIMIT - POSITION_MIDDLE);
}

/**************************************************************************
 * Function: write the control output to the motor
 **************************************************************************/
void Set_Pwm(int moto)
{
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, moto > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, moto < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, myabs(moto));
}

void Xianfu_Pwm(void)
{
    Moto = Limit_Int(Moto, -MOTOR_PWM_MAX, MOTOR_PWM_MAX);
}

/**************************************************************************
 * Function: manual-start mode
 **************************************************************************/
static void Manual_Update(void)
{
    if (Turn_Off(Voltage) == 1)
    {
        return;
    }

    Balance_Pwm = Balance(Angle_Balance);

    /* Manual balance and automatic state 4 use the OLED position gains, updated every 25 ms */
    if (++Position_Target > 4)
    {
        Position_Pwm = Position(Encoder);
        Position_Target = 0;
    }

    /* The motor direction requires subtracting the position-loop output from the angle-loop output */
    Moto = Balance_Pwm - Position_Pwm;
    Xianfu_Pwm();
    Set_Pwm(Moto);
}

/**************************************************************************
 * Function: process keys
 *
 * KEY2 single click: move the balance target one revolution in one direction
 * KEY2 double click: move the balance target one revolution in the opposite direction
 * Available in manual balance and after successful automatic swing-up; disabled during stop, swing-up and capture
 * A user movement command cancels automatic centering for this attempt and balances at the new target
 * KEY2 long press: change manual/automatic mode; force a stop during mode changes
 **************************************************************************/
void Key(void)
{
    static int move_direction = 0;
    static int move_remaining = 0;
    int key_action;
    int move_step;
    int move_position_min;
    int move_position_max;

    key_action = click_N_Double(100);

    if ((Flag_Stop == 0)
        && ((auto_run == 0) || (Auto_State == AUTO_STATE_BALANCING)))
    {
        if ((auto_run == 1) && ((key_action == 1) || (key_action == 2)))
        {
            /* Continue from the current target without jumping to the midpoint or clearing PID history */
            Auto_Data.user_position_control = 1;
            Auto_Data.balance_target = (float)Position_Zero;
        }

        if (key_action == 1)
        {
            move_direction = 1;
            move_remaining = MANUAL_MOVE_DISTANCE;
        }
        else if (key_action == 2)
        {
            move_direction = -1;
            move_remaining = MANUAL_MOVE_DISTANCE;
        }

        if (move_remaining > 0)
        {
            move_step = MANUAL_MOVE_STEP_PER_TICK;
            if (move_step > move_remaining)
            {
                move_step = move_remaining;
            }

            Position_Zero += move_direction * move_step;

            /*
             * Automatic mode uses the calibrated absolute coordinates
             * Manual mode uses the same range size centered on the manual-start position
             */
            if (auto_run == 1)
            {
                move_position_min = AUTO_ENERGY_LEFT_SOFT_LIMIT;
                move_position_max = AUTO_ENERGY_RIGHT_SOFT_LIMIT;
            }
            else
            {
                move_position_min = Manual_Move_Left_Limit;
                move_position_max = Manual_Move_Right_Limit;
            }
            Position_Zero = Limit_Int(Position_Zero,
                                      move_position_min,
                                      move_position_max);
            if (auto_run == 1)
            {
                /* Synchronize the automatic balance target so the next update does not restore an old target */
                Auto_Data.balance_target = (float)Position_Zero;
            }
            move_remaining -= move_step;
        }
    }
    else
    {
        move_direction = 0;
        move_remaining = 0;
    }

    if (Long_Press_KEY2() == 1)
    {
        /* Do not switch controllers directly during operation; stop first */
        Flag_Stop = 1;
        Set_Pwm(0);
        auto_run = !auto_run;
        Position_Zero = (int)ENCODER_START_COUNT;
        AutoSwing_Reset();
        Reset_All_Controllers();
        Reset_Angle_Speed();
        Reset_Encoder_Speed();
        move_direction = 0;
        move_remaining = 0;
    }

    if (Flag_Stop == 1)
    {
        if (auto_run == 1)
        {
            HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
        }
        else
        {
            HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
        }
    }
}

/**************************************************************************
 * Function: manual-mode protection
 **************************************************************************/
u8 Turn_Off(int voltage)
{
    if (Flag_Stop == 1)
    {
        Set_Pwm(0);
        return 1;
    }

    if ((Float_Abs(Angle_Error(Angle_Balance, ANGLE_MIDDLE)) > MANUAL_MAX_ANGLE_ERROR)
        || (voltage < BATTERY_MIN_VOLTAGE))
    {
        Flag_Stop = 1;
        Set_Pwm(0);
        return 1;
    }

    return 0;
}

/**************************************************************************
 * Function: reset all automatic swing-up data
 *
 * Run on start, restart after a user stop and every mode change
 **************************************************************************/
void AutoSwing_Reset(void)
{
    Auto_Data.state_ticks = 0;
    Auto_Data.stable_ticks = 0;
    Auto_Data.capture_retry = 0;
    Auto_Data.balance_target = (float)POSITION_MIDDLE;
    Auto_Data.user_position_control = 0;


    success_flag = 0;

    Auto_State = AUTO_STATE_IDLE;
}

/**************************************************************************
 * Function: enter FAULT and stop the motor immediately
 **************************************************************************/
static void Auto_Enter_Fault(void)
{
    Moto = 0;
    success_flag = 0;
    Auto_State = AUTO_STATE_FAULT;
    Flag_Stop = 1;
    Set_Pwm(0);
}

/**************************************************************************
 * Function: dispatch automatic swing-up states
 **************************************************************************/
void Auto_run(void)
{
    /*
     * At power-up, the encoder starts at ENCODER_START_COUNT, slightly beyond the normal right boundary
     * Allow centering from this known starting point; use stricter boundaries during swing-up
     */
    if (((Auto_State == AUTO_STATE_CENTERING)
         && !Encoder_Is_Centering_Safe(Encoder))
        || ((Auto_State != AUTO_STATE_CENTERING)
            && !Encoder_Is_Safe(Encoder)))
    {
        Auto_Enter_Fault();
        return;
    }

    switch (Auto_State)
    {
        case AUTO_STATE_CENTERING:
            Find_Zero();
            break;

        case AUTO_STATE_SWINGING:
            Auto_Update_Swinging();
            break;

        case AUTO_STATE_CAPTURE:
            Auto_Update_Capture();
            break;

        case AUTO_STATE_BALANCING:
            Auto_Update_Balancing();
            break;

        case AUTO_STATE_IDLE:
        case AUTO_STATE_FAULT:
        default:
            Set_Pwm(0);
            break;
    }
}

/**************************************************************************
 * Function: return to the rail midpoint and confirm that the rod hangs steadily
 **************************************************************************/
void Find_Zero(void)
{
    Auto_Update_Centering();
}

static void Auto_Update_Centering(void)
{
    float angle_error;
    float angle_change_per_tick;
    int angle_pwm;

    Position_Zero = POSITION_MIDDLE;

    Position_Pwm = Pre_Position(Encoder);

    /*
     * Apply light damping while the rod hangs; D_Angle_Balance is a per-second rate,
     * so divide by the control frequency to obtain the change per interval
     */
    angle_error = Angle_Error(Angle_Balance, ANGLE_ORIGIN);
    angle_change_per_tick = D_Angle_Balance / (float)CONTROL_FREQUENCY_HZ;
    angle_pwm = (int)(-(Balance_KP / 8.0f) * angle_error
                      -(Balance_KD / 8.0f) * angle_change_per_tick);

    Moto = Position_Pwm - angle_pwm;
    Moto = Limit_Int(Moto, -AUTO_CENTER_PWM_MAX, AUTO_CENTER_PWM_MAX);
    Set_Pwm(Moto);

    /* Require angle and position to remain valid together; restart the counter if either fails */
    if ((Float_Abs(angle_error) <= AUTO_CENTER_ANGLE_TOLERANCE)
        && (myabs(Encoder - POSITION_MIDDLE) <= AUTO_CENTER_POSITION_TOLERANCE))
    {
        Auto_Data.stable_ticks++;
    }
    else
    {
        Auto_Data.stable_ticks = 0;
    }

    if (Auto_Data.stable_ticks >= AUTO_CENTER_STABLE_TICKS)
    {
        Auto_Enter_Swing();
    }
}

/**************************************************************************
 * Function: transition from centering to swing-up
 **************************************************************************/
static void Auto_Enter_Swing(void)
{
    Auto_State = AUTO_STATE_SWINGING;
    Auto_Data.state_ticks = 0;
    Auto_Data.stable_ticks = 0;

    Reset_All_Controllers();
    Moto = 0;
    Set_Pwm(0);
}

/**************************************************************************
 * Function: energy-based swing-up
 *
 * Do not use energy error directly as PWM. Instead:
 * 1. Convert ADC angle and angular velocity to radians
 * 2. Calculate energy E using the reference rod model
 * 3. When energy is insufficient, select acceleration direction from E*angular_velocity*cos(angle)
 * 4. Convert acceleration to voltage through the motor model, then convert voltage to PWM
 * 5. Stop adding energy above the upright target and let the rod decelerate
 **************************************************************************/
static void Auto_Update_Swinging(void)
{
    float upright_error;
    float angle_speed;
    float model_angle_rad;
    float model_angular_speed_rad_s;
    float model_cart_speed_m_s;
    float angle_cosine;
    float angle_sine;
    float model_energy;
    float energy_error;
    float wanted_acceleration;
    float motor_voltage;
    int energy_pwm;
    int center_pwm;

    /*
     * Swing-up has no timeout; state_ticks only tracks the first 250 ms startup interval
     * Stop incrementing after that interval to prevent overflow during long operation
     */
    if (Auto_Data.state_ticks <= AUTO_ENERGY_INITIAL_KICK_TICKS)
    {
        Auto_Data.state_ticks++;
    }
    upright_error = Float_Abs(Angle_Error(Angle_Balance, ANGLE_MIDDLE));
    angle_speed = Float_Abs(D_Angle_Balance);

    /* First check whether the rod has entered the valid PID takeover region */
    if (Auto_Can_Enter_Capture(upright_error, angle_speed))
    {
        Auto_Enter_Capture();
        return;
    }

    /*
     * The reference model defines vertically upright as zero radians
     * Its positive angle direction opposes the ADC-error direction, so apply a minus sign
     */
    model_angle_rad = -Angle_Error(Angle_Balance, ANGLE_MIDDLE)
                    * ANGLE_RAD_PER_COUNT;
    model_angular_speed_rad_s = -D_Angle_Balance * ANGLE_RAD_PER_COUNT;
    model_cart_speed_m_s = (-D_Encoder / (float)ENCODER_COUNTS_PER_OUTPUT_REV)
                         * AUTO_CART_TRAVEL_PER_OUTPUT_REV_M;

    angle_cosine = (float)cos((double)model_angle_rad);
    angle_sine = (float)sin((double)model_angle_rad);

    model_energy = AUTO_MODEL_ENERGY_KINETIC
                 * model_angular_speed_rad_s * model_angular_speed_rad_s
                 + AUTO_MODEL_ENERGY_POTENTIAL * (angle_cosine - 1.0f);

    energy_error = model_energy - AUTO_ENERGY_TARGET;

    /*
     * At rest, Sign() is zero, so the reference equation cannot initiate motion by itself
     * On the first start of the sequence, apply a fixed startup PWM for 250 ms
     * Never repeat the fixed kick after failed capture; the rod may already have high energy
     */
    if ((Auto_Data.capture_retry == 0U)
        && (Auto_Data.state_ticks <= AUTO_ENERGY_INITIAL_KICK_TICKS))
    {
        energy_pwm = AUTO_ENERGY_INITIAL_KICK_PWM;
    }
    else if (energy_error > 0.0f)
    {
        /* Stop adding energy only after exceeding the target including its mechanical-loss margin */
        energy_pwm = 0;
    }
    else
    {
        wanted_acceleration = AUTO_MODEL_ACCELERATION
                            * (float)Float_Sign(energy_error
                                               * model_angular_speed_rad_s
                                               * angle_cosine);

        /*
         * The following expression is the reference inverse motor model
         * Inputs: requested carriage acceleration and current state; output motor_voltage: motor voltage
         */
        motor_voltage = AUTO_MODEL_VOLTAGE_ACCEL_GAIN * wanted_acceleration
                      + AUTO_MODEL_VOLTAGE_SPEED_GAIN * model_cart_speed_m_s
                      + (AUTO_MODEL_COUPLING_NUMERATOR * angle_cosine
                         * (AUTO_MODEL_ENERGY_POTENTIAL * angle_sine
                            - AUTO_MODEL_ACCEL_COUPLING * wanted_acceleration))
                        / AUTO_MODEL_COUPLING_DENOMINATOR
                      - AUTO_MODEL_CENTRIFUGAL_GAIN * angle_sine
                        * model_angular_speed_rad_s * model_angular_speed_rad_s;

        energy_pwm = (int)(AUTO_MODEL_PWM_PERIOD
                           * (motor_voltage / AUTO_MODEL_SUPPLY_VOLTAGE));
    }

    /*
     * Add weak centering only to prevent gradual carriage drift toward the rail edge
     * Positive Moto decreases the encoder count, so use the same sign as the normal position loop
     */
    center_pwm = (int)(AUTO_ENERGY_CENTER_KP * (float)(Encoder - POSITION_MIDDLE)
                       + AUTO_ENERGY_CENTER_KD * D_Encoder);
    center_pwm = Limit_Int(center_pwm,
                           -AUTO_ENERGY_CENTER_PWM_MAX,
                           AUTO_ENERGY_CENTER_PWM_MAX);

    Moto = energy_pwm + center_pwm;

    /* Soft boundary: prohibit outward commands near the rail edge */
    if ((Encoder <= AUTO_ENERGY_LEFT_SOFT_LIMIT) && (Moto > 0))
    {
        Moto = center_pwm;
    }
    else if ((Encoder >= AUTO_ENERGY_RIGHT_SOFT_LIMIT) && (Moto < 0))
    {
        Moto = center_pwm;
    }

    Moto = Limit_Int(Moto, -AUTO_ENERGY_PWM_MAX, AUTO_ENERGY_PWM_MAX);
    Set_Pwm(Moto);

}

/**************************************************************************
 * Function: enter upright capture
 **************************************************************************/
static void Auto_Enter_Capture(void)
{
    Auto_State = AUTO_STATE_CAPTURE;
    Auto_Data.state_ticks = 0;
    Auto_Data.stable_ticks = 0;
    Auto_Data.balance_target = (float)Encoder;
    Auto_Data.user_position_control = 0;
    Prepare_Upright_Controller(Encoder);

    /*
     * Enable both angle and position loops immediately on capture without waiting for the next 5 ms interval
     * Use the current carriage position as target, so the first position error is zero
     */
    Balance_Pwm = Balance(Angle_Balance);
    Position_Pwm = Position_For_Capture(Encoder);
    Position_Target = 0;
    Moto = Balance_Pwm - Position_Pwm;
    Xianfu_Pwm();
    Set_Pwm(Moto);
}

/**************************************************************************
 * Function: upright capture
 *
 * Use the full angle loop and the independent 13/160 position loop during capture
 * Keep the capture-position target without ramping, additional smoothing or PWM speed limiting
 * Do not disengage PID because of time or distance from takeover; return to swing-up only after excessive tilt
 * The state dispatcher continues to enforce absolute rail limits and undervoltage protection
 **************************************************************************/
static void Auto_Update_Capture(void)
{
    float upright_error;

    /* Capture has no timeout; do not increment state_ticks indefinitely */
    upright_error = Float_Abs(Angle_Error(Angle_Balance, ANGLE_MIDDLE));

    /* Check excessive-tilt protection before outputting PID; disengage only for excessive tilt */
    if (upright_error > AUTO_CAPTURE_ABORT_TOLERANCE)
    {
        Auto_Retry_Swing();
        return;
    }

    Balance_Pwm = Balance(Angle_Balance);
    Auto_Update_Position_Loop();
    Moto = Balance_Pwm - Position_Pwm;
    Xianfu_Pwm();
    Set_Pwm(Moto);

    if ((upright_error <= AUTO_CAPTURE_STABLE_TOLERANCE)
        && (Float_Abs(D_Angle_Balance) <= AUTO_BALANCE_STABLE_MAX_SPEED)
        && (Float_Abs(D_Encoder) <= AUTO_BALANCE_STABLE_MAX_CART_SPEED))
    {
        Auto_Data.stable_ticks++;
    }
    else
    {
        /* Reset only the continuous-stability timer, leaving PID and its history active */
        Auto_Data.stable_ticks = 0;
    }

    if (Auto_Data.stable_ticks >= AUTO_CAPTURE_STABLE_TICKS)
    {
        Auto_State = AUTO_STATE_BALANCING;
        Auto_Data.state_ticks = 0;
        Auto_Data.stable_ticks = 0;
        success_flag = 1;
        /* Preserve both PID controllers' gains, targets and history; no second takeover reset */
    }
}

/**************************************************************************
 * Function: resume swing-up after failed capture
 **************************************************************************/
static void Auto_Retry_Swing(void)
{

    /*
     * Capture retries are unlimited; the counter only distinguishes the first start
     * Saturate at 255 to prevent wraparound from triggering another fixed startup kick
     */
    if (Auto_Data.capture_retry < 255U)
    {
        Auto_Data.capture_retry++;
    }

    Auto_State = AUTO_STATE_SWINGING;
    Auto_Data.state_ticks = 0;
    Auto_Data.stable_ticks = 0;

    Reset_All_Controllers();
    Moto = 0;
    Set_Pwm(0);
}

/**************************************************************************
 * Function: normal balance after successful swing-up
 **************************************************************************/
static void Auto_Update_Balancing(void)
{
    float upright_error;
    float move_per_tick;
    u8 ready_to_return;

    upright_error = Float_Abs(Angle_Error(Angle_Balance, ANGLE_MIDDLE));

    if (upright_error > AUTO_CAPTURE_ABORT_TOLERANCE)
    {
        Auto_Enter_Fault();
        return;
    }

    /*
     * 100 ms of stable capture is sufficient to declare swing-up success, but target movement
     * requires a separate 1000 ms continuous-stability check
     * Restart the timer if any angle, rod-speed or carriage-speed sample fails
     */
    ready_to_return = 0;
    if ((upright_error <= AUTO_CAPTURE_STABLE_TOLERANCE)
        && (Float_Abs(D_Angle_Balance) <= AUTO_BALANCE_STABLE_MAX_SPEED)
        && (Float_Abs(D_Encoder) <= AUTO_BALANCE_STABLE_MAX_CART_SPEED))
    {
        if (Auto_Data.stable_ticks < AUTO_BALANCE_BEFORE_RETURN_TICKS)
        {
            Auto_Data.stable_ticks++;
        }
        if (Auto_Data.stable_ticks >= AUTO_BALANCE_BEFORE_RETURN_TICKS)
        {
            ready_to_return = 1;
        }
    }
    else
    {
        Auto_Data.stable_ticks = 0;
    }

    /*
     * Move the target only when stable; pause movement on instability
     * Both PID loops remain fully active without gain ramping or reduction
     * Use float for balance_target so small movements every 5 ms are not truncated to zero
     */
    move_per_tick = BALANCE_TARGET_RETURN_SPEED / (float)CONTROL_FREQUENCY_HZ;

    /* After a user movement command, do not pull the target back to center; restore automatic centering on the next swing-up */
    if (!Auto_Data.user_position_control && ready_to_return
        && (Auto_Data.balance_target < (float)POSITION_MIDDLE))
    {
        Auto_Data.balance_target += move_per_tick;
        if (Auto_Data.balance_target > (float)POSITION_MIDDLE)
        {
            Auto_Data.balance_target = (float)POSITION_MIDDLE;
        }
    }
    else if (!Auto_Data.user_position_control && ready_to_return
             && (Auto_Data.balance_target > (float)POSITION_MIDDLE))
    {
        Auto_Data.balance_target -= move_per_tick;
        if (Auto_Data.balance_target < (float)POSITION_MIDDLE)
        {
            Auto_Data.balance_target = (float)POSITION_MIDDLE;
        }
    }

    Position_Zero = (int)Auto_Data.balance_target;
    Balance_Pwm = Balance(Angle_Balance);
    Auto_Update_Balancing_Position_Loop();

    Moto = Balance_Pwm - Position_Pwm;
    Xianfu_Pwm();
    Set_Pwm(Moto);
}

/**************************************************************************
 * Function: calculate rod angular velocity
 *
 * Updating angular velocity only about every 30 ms delays direction changes near the bottom
 * Update every 5 ms and apply a first-order low-pass filter to suppress ADC noise
 **************************************************************************/
void Get_D_Angle_Balance(void)
{
    float angle_delta;
    float instant_speed;

    if (Angle_Speed_Initialized == 0)
    {
        Last_Angle_Balance = Angle_Balance;
        D_Angle_Balance = 0.0f;
        Angle_Speed_Initialized = 1;
        return;
    }

    angle_delta = Angle_Balance - Last_Angle_Balance;

    /* Handle ADC wraparound between 4095 and 0 */
    if (angle_delta > ANGLE_ADC_HALF_SCALE)
    {
        angle_delta -= ANGLE_ADC_FULL_SCALE;
    }
    else if (angle_delta < -ANGLE_ADC_HALF_SCALE)
    {
        angle_delta += ANGLE_ADC_FULL_SCALE;
    }

    instant_speed = angle_delta * (float)CONTROL_FREQUENCY_HZ;
    D_Angle_Balance = D_Angle_Balance * (1.0f - ANGLE_SPEED_FILTER_FACTOR)
                      + instant_speed * ANGLE_SPEED_FILTER_FACTOR;
    Last_Angle_Balance = Angle_Balance;
}

/**************************************************************************
 * Function: calculate carriage velocity
 *
 * Calculate the encoder-count difference every 5 ms, then apply
 * a low-pass filter. Including this velocity in the capture condition prevents takeover
 * merely because the rod is upright while the carriage is moving quickly
 **************************************************************************/
static void Get_D_Encoder(void)
{
    float instant_speed;

    if (Encoder_Speed_Initialized == 0)
    {
        Reset_Encoder_Speed();
        return;
    }

    instant_speed = (float)(Encoder - Last_Encoder)
                  * (float)CONTROL_FREQUENCY_HZ;
    D_Encoder = D_Encoder * (1.0f - CART_SPEED_FILTER_FACTOR)
              + instant_speed * CART_SPEED_FILTER_FACTOR;
    Last_Encoder = Encoder;
}

/**************************************************************************
 * Function: four-point averaging filter retained for interface compatibility
 **************************************************************************/
int Mean_Filter(int sensor)
{
    u8 index;
    long sum = 0;
    static int buffer[4] = {0, 0, 0, 0};

    for (index = 1; index < 4; index++)
    {
        buffer[index - 1] = buffer[index];
    }
    buffer[3] = sensor;

    for (index = 0; index < 4; index++)
    {
        sum += buffer[index];
    }

    return (int)(sum / 4);
}

/**************************************************************************
 *                           Utility functions
 **************************************************************************/
int myabs(int value)
{
    if (value < 0)
    {
        return -value;
    }
    return value;
}

static float Float_Abs(float value)
{
    if (value < 0.0f)
    {
        return -value;
    }
    return value;
}

/*
 * Return the sign of a floating-point value
 * Return 1 for positive, -1 for negative and 0 for zero
 * This matches Sign() in the LQR reference project
 */
static int Float_Sign(float value)
{
    if (value > 0.0f)
    {
        return 1;
    }
    if (value < 0.0f)
    {
        return -1;
    }
    return 0;
}

/* Calculate the shortest circular ADC angle error, approximately -2048 to +2048 */
static float Angle_Error(float angle, float target)
{
    float error;

    error = angle - target;
    if (error > ANGLE_ADC_HALF_SCALE)
    {
        error -= ANGLE_ADC_FULL_SCALE;
    }
    else if (error < -ANGLE_ADC_HALF_SCALE)
    {
        error += ANGLE_ADC_FULL_SCALE;
    }
    return error;
}

static int Limit_Int(int value, int minimum, int maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static u8 Encoder_Is_Safe(int encoder_value)
{
    if ((encoder_value <= TRACK_LEFT_LIMIT)
        || (encoder_value >= TRACK_RIGHT_LIMIT))
    {
        return 0;
    }
    return 1;
}

static u8 Encoder_Is_Centering_Safe(int encoder_value)
{
    if ((encoder_value <= TRACK_LEFT_LIMIT)
        || (encoder_value >= AUTO_CENTER_RIGHT_HARD_LIMIT))
    {
        return 0;
    }
    return 1;
}

static u8 Encoder_Can_Capture(int encoder_value)
{
    if ((encoder_value > AUTO_CAPTURE_POSITION_MIN)
        && (encoder_value < AUTO_CAPTURE_POSITION_MAX))
    {
        return 1;
    }
    return 0;
}

/**************************************************************************
 * Function: check whether upright PID takeover is appropriate
 *
 * Elliptical condition on angle error and angular velocity:
 * (upright_error / 60)^2 + (rod_speed / 750)^2 <= 1
 * Larger angle error permits less speed; separate independent limits are insufficient
 * All takeover paths use the same strict condition, without an auxiliary direction-change path
 * Also require a safe carriage position and speed no greater than 600
 **************************************************************************/
static u8 Auto_Can_Enter_Capture(float upright_error, float angle_speed)
{
    float angle_ratio;
    float speed_ratio;
    float capture_score;

    if (!Encoder_Can_Capture(Encoder)
        || (Float_Abs(D_Encoder) > AUTO_CAPTURE_MAX_CART_SPEED))
    {
        return 0;
    }

    angle_ratio = upright_error / AUTO_CAPTURE_ENTER_TOLERANCE;
    speed_ratio = angle_speed / AUTO_CAPTURE_MAX_SPEED;
    capture_score = angle_ratio * angle_ratio + speed_ratio * speed_ratio;

    if (capture_score <= 1.0f)
    {
        return 1;
    }
    return 0;
}
