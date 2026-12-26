#ifndef PID_H
#define PID_H


#include "time_utils.h"
#include "foc_utils.h"

/**
 *  PID controller class
 */
class PIDController
{
public:
    /**
     *  
     * @param P - Proportional gain 
     * @param I - Integral gain
     * @param D - Derivative gain 
     * @param ramp - Maximum speed of change of the output value
     * @param limit - Maximum output value
     * @param sampling_time - sampling time
     * 
     * @note If sampling time is not set the filter will measure the 
     *       elapsed time between each call. If yes it will consider it fixed. 
     * @note Sampling time can be changed dynamically as well by modifying the 
     *       variable Ts in runtime.
     */
    PIDController(float P, float I, float D, float ramp = NOT_SET, float limit = NOT_SET, float sampling_time = NOT_SET);
    ~PIDController() = default;

    float operator() (float error);
    /**
     * Same as operator()(error), with the present time given by the caller instead of read with _micros()
     * (e.g. one clock read per control loop for several controllers)
     * @param now_us - present time [us], from _micros()
     */
    float operator() (float error, unsigned long now_us);
    /**
     * Runs the controllers of the d and q axes: same results as d(error.d, now_us) and q(error.q, now_us)
     * The elapsed time is calculated once if both controllers ran at the same time. The settings can be different.
     */
    static DQ_s controlDQ(PIDController& d, PIDController& q, DQ_s error, unsigned long now_us);
    void reset();

    float P; //!< Proportional gain 
    float I; //!< Integral gain 
    float D; //!< Derivative gain 
    float output_ramp; //!< Maximum speed of change of the output value
    float limit; //!< Maximum output value
    float Ts; //!< Fixed sampling time (optional default NOT_SET)

protected:
    float elapsedTime(unsigned long now_us); //!< Ts if it is set, or the time since the previous call [s]
    float apply(float error, float dt); //!< controller step with this elapsed time
    float error_prev; //!< last tracking error value
    float output_prev;  //!< last pid output value
    float integral_prev; //!< last integral component value
    unsigned long timestamp_prev; //!< Last execution timestamp
};

#endif // PID_H