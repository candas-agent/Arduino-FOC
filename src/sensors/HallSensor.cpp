#include "HallSensor.h"


/*
  HallSensor(int hallA, int hallB , int cpr, int index)
  - hallA, hallB, hallC    - HallSensor A, B and C pins
  - pp           - pole pairs
*/
HallSensor::HallSensor(int _hallA, int _hallB, int _hallC, int _pp){

  // hardware pins
  pinA = _hallA;
  pinB = _hallB;
  pinC = _hallC;

  // hall has 6 segments per electrical revolution
  cpr = _pp * 6;

  // extern pullup as default
  pullup = Pullup::USE_EXTERN;

  // initialise the state variables - they would otherwise be indeterminate
  // for sensors that do not live in the BSS section (heap/stack instances)
  use_interrupt = false;
  hall_state = 0;
  electric_sector = 0;
  electric_rotations = 0;
  total_interrupts = 0;
  pulse_diff = 0;
  pulse_timestamp = _micros();
  A_active = B_active = C_active = 0;
  direction = Direction::UNKNOWN;
  old_direction = Direction::UNKNOWN;
}

//  HallSensor interrupt callback functions
// A channel
void HallSensor::handleA() {
  updateState();
}
// B channel
void HallSensor::handleB() {
  updateState();
}

// C channel
void HallSensor::handleC() {
  updateState();
}

/**
 * Updates the state and sector following an interrupt
 */
void HallSensor::updateState() {
  // read the three pins each time: a missed interrupt is then corrected by the next one
  A_active = digitalRead(pinA);
  B_active = digitalRead(pinB);
  C_active = digitalRead(pinC);
  int8_t new_hall_state = C_active + (B_active << 1) + (A_active << 2);

  // glitch avoidance #1 - sometimes we get an interrupt but pins haven't changed
  if (new_hall_state == hall_state) return;
  // 000 and 111 do not exist: noise or a broken wire, not a movement
  if (new_hall_state == 0 || new_hall_state == 7) return;

  long new_pulse_timestamp = _micros();
  hall_state = new_hall_state;

  int8_t new_electric_sector = ELECTRIC_SECTORS[hall_state];
  int8_t electric_sector_dif = new_electric_sector - electric_sector;
  if (electric_sector_dif > 3) {
    //underflow
    direction = Direction::CCW;
    electric_rotations += direction;
  } else if (electric_sector_dif < (-3)) {
    //overflow
    direction = Direction::CW;
    electric_rotations += direction;
  } else {
    direction = (new_electric_sector > electric_sector)? Direction::CW : Direction::CCW;
  }
  electric_sector = new_electric_sector;

  // glitch avoidance #2 changes in direction can cause velocity spikes.  Possible improvements needed in this area
  if (direction == old_direction) {
    // not oscilating or just changed direction
    pulse_diff = new_pulse_timestamp - pulse_timestamp;
  } else {
    pulse_diff = 0;
  }

  pulse_timestamp = new_pulse_timestamp;
  total_interrupts++;
  old_direction = direction;
  if (onSectorChange != nullptr) onSectorChange(electric_sector);
}

/**
 * Optionally set a function callback to be fired when sector changes
 * void onSectorChange(int sector) {
 *  ... // for debug or call driver directly?
 * }
 * sensor.attachSectorCallback(onSectorChange);
 */
void HallSensor::attachSectorCallback(void (*_onSectorChange)(int sector)) {
  onSectorChange = _onSectorChange;
}



// Sensor update function. Safely copy volatile interrupt variables into Sensor base class state variables.
void HallSensor::update() {
  // Copy volatile variables in minimal-duration blocking section to ensure no interrupts are missed
  if (use_interrupt){
    noInterrupts();
  }else{
    updateState();
  }

  angle_prev_ts = pulse_timestamp;
  long last_electric_rotations = electric_rotations;
  int8_t last_electric_sector = electric_sector;
  if (use_interrupt) interrupts();
  angle_prev = ((float)((last_electric_rotations * 6 + last_electric_sector) % cpr) / (float)cpr) * _2PI ;
  full_rotations = (int32_t)((last_electric_rotations * 6 + last_electric_sector) / cpr);
}



/*
	Shaft angle calculation
  TODO: numerical precision issue here if the electrical rotation overflows the angle will be lost
*/
float HallSensor::getSensorAngle() {
  return ((float)(electric_rotations * 6 + electric_sector) / (float)cpr) * _2PI ;
}

/*
  Shaft velocity calculation
  function using mixed time and frequency measurement technique
*/
float HallSensor::getVelocity(){
  noInterrupts();
  unsigned long last_pulse_timestamp = pulse_timestamp;
  unsigned long last_pulse_diff = pulse_diff;
  interrupts();
  // no sector time yet (start, or direction just changed)
  if (last_pulse_diff == 0) return 0;
  unsigned long since_edge = _micros() - last_pulse_timestamp;
  if (since_edge > last_pulse_diff*10) {
    // Standstill: nothing for 10 times the last sector.
    // Reset to avoid the diff being used again when the time wraps.
    noInterrupts();
    if (pulse_diff == last_pulse_diff) {
        pulse_diff = 0;
    }
    interrupts();
    return 0;
  }

  // no edge for longer than the last sector: the rotor is now slower, the velocity decays until the next edge
  unsigned long dt = (since_edge > last_pulse_diff) ? since_edge : last_pulse_diff;
  return direction * (_2PI / (float)cpr) / (dt / 1000000.0f);

}

// HallSensor initialisation of the hardware pins 
// and calculation variables
void HallSensor::init(){
  // initialise the electrical rotations to 0
  electric_rotations = 0;

  // HallSensor - check if pullup needed for your HallSensor
  if(pullup == Pullup::USE_INTERN){
    pinMode(pinA, INPUT_PULLUP);
    pinMode(pinB, INPUT_PULLUP);
    pinMode(pinC, INPUT_PULLUP);
  }else{
    pinMode(pinA, INPUT);
    pinMode(pinB, INPUT);
    pinMode(pinC, INPUT);
  }

  // adopt the current hall state as the starting point instead of calling
  // updateState(): that would compare the measured sector with the zeroed
  // one and count a spurious +-1 electric rotation for 2 of the 6 power-up
  // positions, offsetting the angle and the full-rotation counter
  A_active = digitalRead(pinA);
  B_active = digitalRead(pinB);
  C_active = digitalRead(pinC);
  hall_state = C_active + (B_active << 1) + (A_active << 2);
  electric_sector = ELECTRIC_SECTORS[hall_state];

  pulse_timestamp = _micros();

  // we don't call Sensor::init() here because init is handled in HallSensor class.
}

// function enabling hardware interrupts for the callback provided
// if callback is not provided then the interrupt is not enabled
void HallSensor::enableInterrupts(void (*doA)(), void(*doB)(), void(*doC)()){
  // attach interrupt if functions provided

  // A, B and C callback
  if(doA != nullptr) attachInterrupt(digitalPinToInterrupt(pinA), doA, CHANGE);
  if(doB != nullptr) attachInterrupt(digitalPinToInterrupt(pinB), doB, CHANGE);
  if(doC != nullptr) attachInterrupt(digitalPinToInterrupt(pinC), doC, CHANGE);

  use_interrupt = true;
}
