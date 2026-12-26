#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H


#include "time_utils.h"
#include "foc_utils.h"

/**
 *  Low pass filter class
 */
class LowPassFilter
{
public:
    /**
     * @param Tf - Low pass filter time constant
     * @param Ts - Filter sampling time
     * 
     * @note If sampling time Ts is not set the filter will measure the 
     *       elapsed time between each call. 
     * @note Ts can be changed dynamically as well by modifying the 
     *       variable in runtime.
     */
    LowPassFilter(float Tf, float Ts = NOT_SET);
    ~LowPassFilter() = default;

    float operator() (float x);
    /**
     * Same as operator()(x), with the present time given by the caller instead of read with _micros()
     * (e.g. one clock read per control loop for several filters)
     * @param now_us - present time [us], from _micros()
     */
    float operator() (float x, unsigned long now_us);
    /**
     * Filters the d and q values of a vector, each with its own filter: same results as d(x.d, now_us) and q(x.q, now_us)
     * The coefficient is calculated once if both filters have the same settings and ran at the same time.
     */
    static DQ_s filterDQ(LowPassFilter& d, LowPassFilter& q, DQ_s x, unsigned long now_us);
    float Tf; //!< Low pass filter time constant
    float Ts; //!< Fixed sampling time (optional default NOT_SET)

protected:
    float coefficient(unsigned long now_us); //!< weight of the previous value, negative after a long pause: start again from the new value
    float apply(float x, float alpha); //!< filter step with this coefficient
    unsigned long timestamp_prev;  //!< Last execution timestamp
    float y_prev; //!< filtered value in previous execution step 
};

#endif // LOWPASS_FILTER_H