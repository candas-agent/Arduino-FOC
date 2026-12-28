#ifndef HALL_MOTOR_CHARACTERISER_H
#define HALL_MOTOR_CHARACTERISER_H

#include "../common/base_classes/BLDCDriver.h"
#include "../common/base_classes/CurrentSense.h"
#include "../sensors/HallSensor.h"

/**
 * Measures a BLDC motor with hall sensors: resistance, inductance, flux linkage (KV), dead time of the driver,
 * placement of the halls. EXPERIMENTAL.
 *
 * Uses the driver, the current sense and the hall sensor of the library, no motor object: no alignment, pole pairs or
 * PID to give. The motor must be free to turn. It takes about 7 seconds:
 *  1. rest: zero and noise of the current readings;
 *  2. slow voltage ramp on phase A up to the test current, then small random voltage steps: gains of its own current
 *     loop, and the delay between a new duty cycle and the current that shows it;
 *  3. the current turns slowly by more than one electrical turn, both ways: order and position of the halls;
 *  4. wheel held still by the current: resistance and dead time;
 *  5. free wheel with random current jumps (1.5 to 6 s): inductance, flux, dead time of each phase, hall placement.
 *
 * step() must be called at a fixed rate, locked to the PWM: from the PWM or ADC interrupt, or run() does it with
 * micros(). The calculation in step() and poll() is in integers, for the MCUs without FPU.
 */
class HallMotorCharacteriser {
  public:
    enum Status : uint8_t {
      IDLE = 0,
      BUSY = 1,
      DONE = 2,
      OVERCURRENT = 3,    // above 2.7 x the test current
      NO_CURRENT = 4,     // test current not reached at half of the driver voltage limit (or no phase connected)
      NO_RESPONSE = 5,    // the current does not follow the voltage steps
      HALL_ERROR = 6,     // not six different sectors in one electrical turn, or an invalid hall state
      NOT_ENOUGH = 7,     // the wheel did not turn enough: held, or test current too low
      SENSE_ERROR = 8     // the phase currents do not fit together: sensor not connected, swapped or inverted
    };

    HallMotorCharacteriser(BLDCDriver& driver, CurrentSense& current_sense, HallSensor& sensor);

    /**
     * Start a measurement; the driver is enabled here and disabled at the end
     * @param current  test current [A]
     * @param ts  time between two calls of step() [s]
     */
    void start(float current, float ts);
    /** One reading of the currents and one new voltage; called every ts, from an interrupt or from the loop */
    Status step();
    /** Calculations without a fixed time, in the main loop, at least every few ms */
    void poll();
    /**
     * Blocking version: start(), then step() every `periods` PWM periods timed with micros(), and poll()
     * driver.pwm_frequency must be the real one
     */
    Status run(float current, int periods = 1);

    Status status() const { return state; }

    /** KV rating [rpm/V] as used by BLDCMotor */
    float KV(int pole_pairs) const { return _isset(flux_linkage) ? 60.0f / (_2PI * _SQRT3 * flux_linkage * pole_pairs) : NOT_SET; }

    // results, NOT_SET before a measurement ends with DONE
    float phase_resistance = NOT_SET;   //!< motor phase + one transistor [Ohm]
    float phase_inductance = NOT_SET;   //!< q axis [H]
    float flux_linkage = NOT_SET;       //!< [V s / rad electrical]
    float dead_time = NOT_SET;          //!< time lost at each period, transistors included [s]
    float dead_time_phase[3] = {NOT_SET, NOT_SET, NOT_SET};  //!< same, phase by phase [s]
    float hall_error[3] = {NOT_SET, NOT_SET, NOT_SET};       //!< placement of each hall against their mean [electrical degrees]
    float hall_edge[8];                 //!< electrical angle where the sector of each hall state starts [degrees], -1: not a sector
    float delay_steps = NOT_SET;        //!< mean delay between setPwm() and the current that shows it [steps]
    float test_voltage = NOT_SET;       //!< voltage that gave the test current at the ramp [V]

  protected:
    /**
     * The only two conversions of step() from and to physical units, slow on the MCUs without FPU. A class made for one MCU
     * can override them to use the ADC steps and the timer ticks directly.
     */
    /** currents of phases A, B, C in current units (`units` per ampere), 0 if not measured */
    virtual void readCurrents(int32_t i[3]);
    /** duty cycles of phases A, B, C, 32768 = 100 % */
    virtual void writeDuty(const int32_t d[3]);
    float units;                         // current units per ampere, set by start()

  private:
    enum Phase : uint8_t { REST, RAMP, SHAKE, SHAKE_SOLVE, TURN_HALLS, HALLS_SOLVE, STILL, FREE, SOLVE };
    static const int RING = 512;         // samples kept until the next hall edge (free wheel test)
    static const int TERMS = 9;          // iq, change of iq, speed, speed x id, dead time of phases A, B, C, placement of halls A, B
    static const int LEVEL = 1536;       // the test current in current units
    struct Sample { int16_t ia, ib, va, vb; };
    struct Edge { int32_t at; uint16_t angle; uint8_t hall; };

    BLDCDriver& driver;
    CurrentSense& cs;
    HallSensor& sensor;

    volatile Status state = IDLE;
    volatile Phase phase = REST;
    bool three;                          // three phase currents measured
    float ts;                            // [s]
    int32_t rate;                        // steps per second
    int32_t k;                           // steps since the start of the phase
    Sample* ring = nullptr;

    // voltages: 1/32768 of the supply; angles: 65536 per electrical turn
    int32_t top, vmax;                   // driver voltage limit, largest voltage asked
    int32_t kp, ki, integ_d, integ_q, target;
    int32_t weight[3];                   // part of the duty cycles set 0, 1, 2 steps ago in the voltage between two readings, x32768
    int32_t old_a[2], old_b[2];
    int32_t ramp, shake;
    int64_t zero[3], square[3]; int32_t zero_mean[3], noise;
    uint32_t lfsr;

    uint8_t last_halls; int32_t last_sector;
    int32_t sum_edge[8]; uint8_t n_edge[8]; uint16_t first_edge[8];
    int32_t hall_lower[8];

    int64_t still_v[2], still_i[2]; int32_t still_n;
    Edge edges[8]; volatile uint32_t edge_in; uint32_t edge_out;
    int64_t G[TERMS * (TERMS + 1) / 2], B[TERMS]; int32_t lines, sum[TERMS + 1], n_in, iq0, w_prev, dt_prev, off_prev[2];

    void next(Phase p) { k = 0; phase = p; }
    void stop(Status s);
    void setVoltage(int32_t va, int32_t vb);
    void currentLoop(int32_t a, int32_t b, uint32_t th);
    void rest(const int32_t i[3]);
    void solveShake();
    void solveHalls();
    void useEdges();
    void addSample(int32_t n, uint32_t th, int32_t w, const int32_t off[2]);
    void clearLine();
    Status solve();
};

#endif
