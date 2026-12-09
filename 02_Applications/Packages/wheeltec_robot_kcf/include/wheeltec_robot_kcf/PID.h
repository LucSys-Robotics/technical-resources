
class PID {
public:
    float kp;
    float ki;
    float kd;
    float targetpoint;
    // Previous error
    //Last time error
    float prevError;
    // Integral
    //integral
    float intergral;
    // Derivative
    //differential
    float derivative;

    PID(float kp, float ki, float kd);

    void Set_PID(float kp, float ki, float kd);

    /**
     * Calculate PID output.
     * @param target Target value
     * @param current Current value
     * @return PWM
     */
    float compute(float target, float current);

    /**
     * Reset all errors when the set speed differs from the previous value.
     */
    void reset();
};
