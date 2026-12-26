#include "lowpass_filter.h"

LowPassFilter::LowPassFilter(float time_constant, float sampling_time)
    : Tf(time_constant)
    , Ts(sampling_time)
    , y_prev(0.0f)
{
    timestamp_prev = _micros();
}


float LowPassFilter::operator() (float x)
{
    return operator()(x, _micros());
}

float LowPassFilter::operator() (float x, unsigned long now_us)
{
    return apply(x, coefficient(now_us));
}

DQ_s LowPassFilter::filterDQ(LowPassFilter& d, LowPassFilter& q, DQ_s x, unsigned long now_us)
{
    bool same = d.Tf == q.Tf && d.Ts == q.Ts && d.timestamp_prev == q.timestamp_prev;
    float alpha_q = q.coefficient(now_us);
    float alpha_d = alpha_q;
    if (same) d.timestamp_prev = q.timestamp_prev;
    else alpha_d = d.coefficient(now_us);
    return {d.apply(x.d, alpha_d), q.apply(x.q, alpha_q)};
}

float LowPassFilter::coefficient(unsigned long now_us)
{
    // initalise the elapsed time with the fixed sampling tims Ts
    float dt = Ts; 
    // if Ts is not set, use adaptive sampling time
    // calculate the ellapsed time dt
    if(!_isset(dt)){
        unsigned long timestamp = now_us;
        dt = (timestamp - timestamp_prev)*1e-6f;

        if (dt < 0.0f ) dt = 1e-3f;
        else if(dt > 0.3f) {
            // long pause: start again from the new value
            timestamp_prev = timestamp;
            return -1.0f;
        }
        timestamp_prev = timestamp;
    }

    return Tf/(Tf + dt);
}

float LowPassFilter::apply(float x, float alpha)
{
    // calculate the first order filer
    float y = alpha < 0.0f ? x : alpha*y_prev + (1.0f - alpha)*x;

    // save the variables for the future steps
    y_prev = y;
    return y;
}
