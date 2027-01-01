#include "time_utils.h"

#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__) || defined(__AVR_ATmega328PB__)  || defined(__AVR_ATmega2560__) || defined(__AVR_ATmega32U4__)
// true if timer0, the one of micros(), is used for the pwm of the motor (32 times faster)
#define _TIMER0_PWM ((TCCR0B & 0b00000111) == 0x01)
// micros() between two overflows of timer0
#define _TIMER0_OVERFLOW_US (16384UL / (F_CPU / 1000000UL))

// micros() that never goes back: with the pwm timer0 counts up then down, only its overflows can be used
static unsigned long _timer0Micros(){
  unsigned long t = micros();
  return _TIMER0_PWM ? t - t % _TIMER0_OVERFLOW_US : t;
}
#endif

// function buffering delay() 
// arduino uno function doesn't work well with interrupts
void _delay(unsigned long ms){
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__) || defined(__AVR_ATmega328PB__)  || defined(__AVR_ATmega2560__) || defined(__AVR_ATmega32U4__)
  // if arduino uno and other atmega328p chips
  // use while instad of delay, 
  // due to wrong measurement based on changed timer0
  unsigned long us = ms*1000;
  if(_TIMER0_PWM) us *= 32;
  unsigned long start = _timer0Micros();
  while( _timer0Micros() - start < us ){};
#else
  // regular micros
  delay(ms);
#endif
}


// function buffering _micros() 
// arduino function doesn't work well with interrupts
unsigned long _micros(){
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__) || defined(__AVR_ATmega328PB__)  || defined(__AVR_ATmega2560__) || defined(__AVR_ATmega32U4__)
// if arduino uno and other atmega328p chips
    //return the value based on the prescaler
    return _TIMER0_PWM ? _timer0Micros()/32 : micros();
#else
  // regular micros
  return micros();
#endif
}
