#include "HallMotorCharacteriser.h"
#include "../communication/SimpleFOCDebug.h"

#define BLOCK 8        // steps per line of the least squares
#define SLOW 400       // a longer time between two hall edges is not used [steps]
#define SMALL 102      // below 1/15 of the test current the effect of the dead time is not known well
#define TRIP 4096      // 2.7 x the test current
#define SHAKE_N 2048   // voltage steps of the SHAKE phase (as many int16_t as the ring holds)

// ---------------------------------------------------------------- integer maths
static const int16_t quarter[65] = {0,804,1608,2411,3212,4011,4808,5602,6393,7180,7962,8740,9512,10279,11039,11793,12540,13279,14010,14733,15447,16151,16846,17531,18205,18868,19520,20160,20788,21403,22006,22595,23170,23732,24279,24812,25330,25833,26320,26791,27246,27684,28106,28511,28899,29269,29622,29957,30274,30572,30853,31114,31357,31581,31786,31972,32138,32286,32413,32522,32610,32679,32729,32758,32767};
static int32_t isin(uint32_t a) {
  uint32_t x = a & 0x7fff;
  if (x > 0x4000) x = 0x8000 - x;
  int32_t j = x >> 8, y = quarter[j];
  if (j < 64) y += ((quarter[j + 1] - y) * (int32_t)(x & 255)) >> 8;
  return a & 0x8000 ? -y : y;
}
static int32_t icos(uint32_t a) { return isin(a + 0x4000); }
static int32_t third(int32_t x) { return (x * 21845 + 32768) >> 16; }
static int32_t invSqrt3(int32_t x) { return (x * 9459 + 8192) >> 14; }
static int32_t limit(int32_t x, int32_t m) { return x > m ? m : x < -m ? -m : x; }
static int32_t size(int32_t x) { return x < 0 ? -x : x; }

// Gauss elimination of a symmetric positive system of n lines, m[n][n + 1]; false if it has no clear solution
static bool eliminate(float* m, int n) {
  const int w = n + 1;
  for (int p = 0; p < n; p++) {
    if (!(m[p * w + p] > 1e-6f)) return false;
    for (int q = 0; q < n; q++) if (q != p) {
      const float f = m[q * w + p] / m[p * w + p];
      for (int c = p; c <= n; c++) m[q * w + c] -= f * m[p * w + c];
    }
  }
  return true;
}

// ---------------------------------------------------------------- start, stop
HallMotorCharacteriser::HallMotorCharacteriser(BLDCDriver& _driver, CurrentSense& _cs, HallSensor& _sensor)
  : driver(_driver), cs(_cs), sensor(_sensor) {}

void HallMotorCharacteriser::start(float current, float _ts) {
  ts = _ts;
  rate = (int32_t)(1.0f / ts + 0.5f);
  units = LEVEL / current;
  three = _isset(cs.pinA) && _isset(cs.pinB) && _isset(cs.pinC);
  if (!ring) ring = new Sample[RING];

  top = (int32_t)(_constrain(driver.voltage_limit / driver.voltage_power_supply, 0.0f, 1.0f) * 32768.0f);
  vmax = top / 2 + top / 50;
  weight[0] = 0; weight[1] = 32768; weight[2] = 0;
  integ_d = integ_q = target = ramp = shake = noise = 0;
  lfsr = 0xACE1;
  for (int p = 0; p < 3; p++) zero[p] = square[p] = zero_mean[p] = 0;
  for (int c = 0; c < 8; c++) { sum_edge[c] = n_edge[c] = first_edge[c] = 0; hall_lower[c] = -1; hall_edge[c] = -1; }
  still_v[0] = still_v[1] = still_i[0] = still_i[1] = still_n = 0;
  edge_in = edge_out = 0; last_sector = -1; last_halls = 0;
  for (int64_t& g : G) g = 0;
  for (int64_t& b : B) b = 0;
  lines = iq0 = w_prev = dt_prev = off_prev[0] = off_prev[1] = 0;
  clearLine();
  phase_resistance = phase_inductance = flux_linkage = dead_time = delay_steps = test_voltage = NOT_SET;
  for (int p = 0; p < 3; p++) dead_time_phase[p] = hall_error[p] = NOT_SET;

  driver.setPhaseState(PhaseState::PHASE_ON, PhaseState::PHASE_ON, PhaseState::PHASE_ON);
  driver.enable();
  cs.enable();
  setVoltage(0, 0);
  old_a[0] = old_a[1] = old_b[0] = old_b[1] = 0;
  next(REST);
  state = BUSY;
}

void HallMotorCharacteriser::stop(Status s) {
  driver.setPwm(0, 0, 0);
  driver.disable();
  state = s;
}

HallMotorCharacteriser::Status HallMotorCharacteriser::run(float current, int periods) {
  start(current, (float)periods / driver.pwm_frequency);
  const float step_us = 1e6f * ts;
  float rest_us = 0;                     // part of a microsecond carried to the next step
  unsigned long t = _micros();
  while (state == BUSY) {
    step();
    poll();
    rest_us += step_us;
    const unsigned long whole = (unsigned long)rest_us;
    rest_us -= whole;
    t += whole;
    while ((long)(_micros() - t) < 0) {}
  }
  return state;
}

// ---------------------------------------------------------------- one step
void HallMotorCharacteriser::readCurrents(int32_t i[3]) {
  const PhaseCurrent_s now = cs.getPhaseCurrents();
  i[0] = (int32_t)(now.a * units); i[1] = (int32_t)(now.b * units); i[2] = (int32_t)(now.c * units);
}

void HallMotorCharacteriser::writeDuty(const int32_t d[3]) {
  const float volt = driver.voltage_power_supply / 32768.0f;
  driver.setPwm(d[0] * volt, d[1] * volt, d[2] * volt);
}

// voltage as two axes, along phase A and across; centred in the range of the driver
void HallMotorCharacteriser::setVoltage(int32_t va, int32_t vb) {
  const int32_t h = (vb * 28378) >> 15, v[3] = {va, h - va / 2, -h - va / 2};
  int32_t lo = v[0], hi = v[0], d[3];
  for (int p = 1; p < 3; p++) { if (v[p] < lo) lo = v[p]; if (v[p] > hi) hi = v[p]; }
  for (int p = 0; p < 3; p++) { d[p] = v[p] + (top - lo - hi) / 2; d[p] = d[p] < 0 ? 0 : d[p] > top ? top : d[p]; }
  writeDuty(d);
  // what is really asked, after the limits; between two readings it is a mix of the last duty cycles
  const int32_t dm = third(d[0] + d[1] + d[2]), na = d[0] - dm, nb = invSqrt3(d[1] - d[2]);
  if (phase == FREE) {
    Sample& r = ring[k & (RING - 1)];
    r.va = (int16_t)((na * weight[0] + old_a[0] * weight[1] + old_a[1] * weight[2]) >> 15);
    r.vb = (int16_t)((nb * weight[0] + old_b[0] * weight[1] + old_b[1] * weight[2]) >> 15);
  }
  old_a[1] = old_a[0]; old_a[0] = na;
  old_b[1] = old_b[0]; old_b[0] = nb;
}

// current `target` on the q axis of the angle th, 0 on its d axis
void HallMotorCharacteriser::currentLoop(int32_t a, int32_t b, uint32_t th) {
  const int32_t s = isin(th), c = icos(th), ed = -((a * c + b * s) >> 15), eq = target - ((b * c - a * s) >> 15);
  integ_d = limit(integ_d + ed * ki, vmax << 12);
  integ_q = limit(integ_q + eq * ki, vmax << 12);
  const int32_t vd = limit((ed * kp + integ_d) >> 12, vmax), vq = limit((eq * kp + integ_q) >> 12, vmax);
  setVoltage((vd * c - vq * s) >> 15, (vd * s + vq * c) >> 15);
}

HallMotorCharacteriser::Status HallMotorCharacteriser::step() {
  if (state != BUSY) return state;
  int32_t i[3];
  readCurrents(i);
  for (int p = 0; p < 3; p++) i[p] -= zero_mean[p];
  if (!three) {                          // the third one is deduced
    if (!_isset(cs.pinA)) i[0] = -i[1] - i[2];
    else if (!_isset(cs.pinB)) i[1] = -i[0] - i[2];
    else i[2] = -i[0] - i[1];
  }
  for (int p = 0; p < 3; p++) if (size(i[p]) > TRIP) { stop(OVERCURRENT); return state; }
  const int32_t mean = third(i[0] + i[1] + i[2]), a = i[0] - mean, b = invSqrt3(i[1] - i[2]);
  const uint8_t s = sensor.hall_state & 7, halls = (uint8_t)((s >> 2 & 1) | (s & 2) | (s & 1) << 2);  // hall A = bit 0

  switch (phase) {
    case REST:
      rest(i);
      setVoltage(0, 0);
      break;
    case RAMP:                           // half of the range in one second
      ramp = (int32_t)((int64_t)k * (top / 2) / rate);
      setVoltage(ramp, 0);
      // current read in B or C but not in A: wiring or sensor error
      if ((size(i[1]) > LEVEL * 5 / 8 || size(i[2]) > LEVEL * 5 / 8) && a < LEVEL * 3 / 8) stop(SENSE_ERROR);
      else if (a >= LEVEL * 3 / 4) { zero[1] = zero[2] = 0; next(SHAKE); }
      else if (k > rate) stop(NO_CURRENT);
      break;
    case SHAKE: {                        // voltage 3/4 or 5/4 of this one, at random
      if (k < rate / 10) { setVoltage(ramp, 0); break; }
      lfsr = (lfsr >> 1) ^ (-(lfsr & 1) & 0xB400u);
      zero[1] += i[1]; zero[2] += i[2];
      const int up = lfsr & 1, n = k - rate / 10;
      shake = ramp / 4;
      ((int16_t*)ring)[n] = (int16_t)((a & ~1) | up);
      setVoltage(ramp + (up ? shake : -shake), 0);
      if (n == SHAKE_N - 1) {
        // the current must come back half through B, half through C (3/8 of the test current each); the wheel can still swing
        const int32_t small = LEVEL / 8 * SHAKE_N;
        if (zero[1] > -small || zero[2] > -small) stop(SENSE_ERROR);
        else next(SHAKE_SOLVE);
      }
      break;
    }
    case TURN_HALLS: {                   // field 1/6 + 1 turn forward, then back, 0.8 s per turn
      const int32_t settle = rate / 2, turn = rate * 4 / 5, go = turn * 7 / 6;
      const int32_t x = k < settle ? 0 : k < settle + go ? k - settle : k < settle + 2 * go ? settle + 2 * go - k : 0;
      const uint16_t field = (uint16_t)((int64_t)x * 65536 / turn);
      target = k < settle ? LEVEL / 2 + (int64_t)k * (LEVEL / 2) / settle : LEVEL;
      if (k > settle && halls != last_halls) {
        const bool back = k >= settle + go;
        const uint8_t code = back ? last_halls : halls;   // the sector above this edge
        // seen twice in the same direction: the second one stays, the wheel then follows with its full friction angle
        if (!back) { first_edge[code] = field; n_edge[code] |= 1; }
        else { sum_edge[code] = field; n_edge[code] |= 2; }
      }
      last_halls = halls;
      currentLoop(a, b, field - 0x4000);
      if (k >= settle + 2 * go) next(HALLS_SOLVE);
      break;
    }
    case STILL: {                        // current along phase A, the wheel aligns itself; then up and down
      const int32_t settle = rate * 4 / 5, t = k - settle, half = rate / 50, part = t < 0 ? 0 : t % (2 * half);
      const int high = t < 0 || part >= half;
      target = high ? LEVEL : LEVEL / 2;
      if (t >= 0 && part % half >= half / 2) { still_v[high] += old_a[0]; still_i[high] += a; still_n++; }
      currentLoop(a, b, 0xC000);
      if (t >= rate * 2 / 5 / (2 * half) * (2 * half) - 1) next(FREE);
      break;
    }
    case FREE: {                         // random current jumps every 2.5 ms, direction changed every 0.3 s
      const int32_t sector = hall_lower[halls];
      if (sector < 0) { stop(HALL_ERROR); return state; }
      if (k % (rate / 400) == 0) {
        for (int n = 0; n < 8; n++) lfsr = (lfsr >> 1) ^ (-(lfsr & 1) & 0xB400u);
        target = ((int32_t)(lfsr & 1023) * 5 / 4 - 256) * LEVEL >> 10;
        if (k / (rate * 3 / 10) & 1) target = -target;
      }
      if (sector != last_sector && last_sector >= 0) {
        const bool up = (int16_t)(sector - last_sector) > 0;
        Edge& e = edges[edge_in & 7];
        e.at = k; e.angle = (uint16_t)(up ? sector : last_sector); e.hall = halls ^ last_halls;
        edge_in = edge_in + 1;
      }
      last_sector = sector; last_halls = halls;
      ring[k & (RING - 1)].ia = (int16_t)a; ring[k & (RING - 1)].ib = (int16_t)(i[1] - mean);
      currentLoop(a, b, (uint32_t)sector + 5461);
      if (k >= rate * 3 / 2 && (lines >= 300 || k >= rate * 6)) { next(SOLVE); stop(BUSY); }  // power off, the result comes from poll()
      break;
    }
    case SHAKE_SOLVE:                    // poll() is calculating: hold
      setVoltage(ramp, 0);
      break;
    case HALLS_SOLVE:
      currentLoop(a, b, 0xC000);
      break;
    case SOLVE:
      break;
  }
  k++;
  return state;
}

void HallMotorCharacteriser::rest(const int32_t i[3]) {
  const int32_t from = rate / 20, n = rate / 5;    // 50 ms, then 200 ms
  if (k < from) return;
  for (int p = 0; p < 3; p++) { zero[p] += i[p]; square[p] += (int64_t)i[p] * i[p]; }
  if (k < from + n - 1) return;
  float var = 0;
  for (int p = 0; p < 3; p++) {
    const float m = (float)zero[p] / n;
    zero_mean[p] = (int32_t)(m + (m < 0 ? -0.5f : 0.5f));
    var += (float)square[p] / n - m * m;
  }
  // noise of a current in the rotating axes: 2/3 of the variance of one reading; third phase deduced: all of it
  noise = (int32_t)(three ? var * 2 / 9 : var / 4);
  next(RAMP);
  k = -1;
}

// ---------------------------------------------------------------- main loop
void HallMotorCharacteriser::poll() {
  if (state != BUSY) return;
  if (phase == SHAKE_SOLVE) solveShake();
  else if (phase == HALLS_SOLVE) solveHalls();
  else if (phase == FREE) useEdges();
  else if (phase == SOLVE) { useEdges(); state = solve(); delete[] ring; ring = nullptr; }
}

// i[n+1] = x0 i[n] + x1 u[n] + x2 u[n-1] + x3 u[n-2] + x4, u = +1 or -1: the current response and its delay
void HallMotorCharacteriser::solveShake() {
  const int16_t* v = (const int16_t*)ring;
  float m[5][6] = {}, mean = 0;
  for (int n = 0; n < SHAKE_N; n++) mean += v[n];
  mean /= SHAKE_N;
  for (int n = 2; n < SHAKE_N - 1; n++) {
    const float x[6] = {(v[n] - mean) / LEVEL, v[n] & 1 ? 1.f : -1.f, v[n - 1] & 1 ? 1.f : -1.f, v[n - 2] & 1 ? 1.f : -1.f, 1.f, (v[n + 1] - mean) / LEVEL};
    for (int p = 0; p < 5; p++) for (int q = p; q < 6; q++) m[p][q] += x[p] * x[q];
  }
  for (int p = 0; p < 5; p++) for (int q = 0; q < p; q++) m[p][q] = m[q][p];
  if (!eliminate(&m[0][0], 5)) { stop(NO_RESPONSE); return; }
  float g[3], all = 0;
  for (int p = 0; p < 3; p++) { g[p] = m[p + 1][5] / m[p + 1][p + 1]; if (g[p] < 0) g[p] = 0; all += g[p]; }
  if (!(all > 1e-4f)) { stop(NO_RESPONSE); return; }
  weight[0] = (int32_t)(32768 * g[0] / all); weight[1] = (int32_t)(32768 * g[1] / all); weight[2] = 32768 - weight[0] - weight[1];
  delay_steps = (g[1] + 2 * g[2]) / all;
  test_voltage = ramp * driver.voltage_power_supply / 32768.0f * 4 / 3;
  // gain: 0.3 of an error corrected per step; integral: the electrical time constant (R from the ramp, dead time included)
  const float per_unit = shake / (all * LEVEL);                      // L / ts, voltage unit per current unit
  const float r = ramp / (0.75f * LEVEL);
  const float ratio = _constrain(r / per_unit, 0.005f, 0.5f);
  kp = (int32_t)(0.3f * per_unit * 4096);
  ki = (int32_t)(0.3f * per_unit * 4096 * ratio);
  if (kp < 1) kp = 1;
  if (ki < 1) ki = 1;
  // the current loop takes over at the voltage of the ramp: field on phase A
  integ_d = 0; integ_q = ramp << 12;
  last_halls = 0;
  next(TURN_HALLS);
}

// Where each sector starts: mean of the two directions (the friction makes the wheel late on the field both ways).
// The six edges are taken 60 degrees apart; a mean position close to a multiple of 30 degrees is taken as exact.
void HallMotorCharacteriser::solveHalls() {
  uint8_t code[6]; uint16_t at[6]; int n = 0;
  for (int c = 0; c < 8; c++) if (n_edge[c]) {
    if (n_edge[c] != 3 || c == 0 || c == 7 || n == 6) { stop(HALL_ERROR); return; }
    code[n] = c;
    at[n++] = (uint16_t)(first_edge[c] + (int16_t)((uint16_t)sum_edge[c] - first_edge[c]) / 2);
  }
  if (n != 6) { stop(HALL_ERROR); return; }
  int32_t dev = 0;                       // against a grid through the first edge
  int32_t slot[6]; uint8_t used = 0;
  for (int c = 0; c < 6; c++) {
    const int32_t x = (uint16_t)(at[c] - at[0]);
    slot[c] = ((x * 6 + 32768) >> 16) % 6;
    used |= 1 << slot[c];
    dev += (int16_t)(x - slot[c] * 65536 / 6);
  }
  if (used != 63) { stop(HALL_ERROR); return; }
  int32_t base = at[0] + dev / 6;
  const int32_t grid = ((base * 12 + 32768) >> 16) * 65536 / 12;
  if (size(base - grid) < 1820) base = grid;                          // 10 degrees
  for (int c = 0; c < 6; c++) {
    hall_lower[code[c]] = (base + slot[c] * 65536 / 6) & 0xFFFF;
    const uint8_t s = (uint8_t)((code[c] & 1) << 2 | (code[c] & 2) | code[c] >> 2);
    hall_edge[s] = hall_lower[code[c]] * (360.0f / 65536);
  }
  integ_d = 0;
  next(STILL);
}

void HallMotorCharacteriser::clearLine() {
  n_in = 0;
  for (int32_t& s : sum) s = 0;
}

// One step: th = angle at the reading (32 bit), w = its change per step.
// off: change of the speed if hall A or B moves by 1/6 turn.
void HallMotorCharacteriser::addSample(int32_t n, uint32_t th, int32_t w, const int32_t off[2]) {
  const Sample r0 = ring[n & (RING - 1)], r1 = ring[(n + 1) & (RING - 1)];
  const int32_t a0 = r0.ia, b0 = r0.ib, a1 = r1.ia, b1 = r1.ib;
  if (n_in == 0 || n_in == BLOCK) {      // both ends of a line: the change of iq
    const int32_t iq = (invSqrt3(a0 + 2 * b0) * icos(th >> 16) - a0 * isin(th >> 16)) >> 13;
    if (n_in == BLOCK) {
      sum[1] = iq - iq0;
      int64_t* g = G;
      for (int p = 0; p < TERMS; p++) {
        for (int q = p; q < TERMS; q++) *g++ += (int64_t)sum[p] * sum[q];
        B[p] += (int64_t)sum[p] * sum[TERMS];
      }
      lines++;
      clearLine();
    }
    iq0 = iq;
  }
  const int32_t pa = a0 + a1, pb = b0 + b1, pc = -pa - pb;            // twice the mean current of the step
  if (size(pa) < 2 * SMALL || size(pb) < 2 * SMALL || size(pc) < 2 * SMALL) { clearLine(); return; }
  const uint32_t m = (th + w / 2) >> 16;
  const int32_t s = isin(m), c = icos(m), y = invSqrt3(pa + 2 * pb);
  const int32_t iq = (y * c - pa * s) >> 15, id = (pa * c + y * s) >> 15;
  sum[0] += iq; sum[2] += w >> 10; sum[3] += ((w >> 10) * id) >> 12;
  const int32_t da = -s >> 5, half = c * 887 >> 15, db = half - da / 2, dc = -half - da / 2;  // share of each phase in the q voltage, x1024, x3/2
  sum[4] += pa > 0 ? da : -da; sum[5] += pb > 0 ? db : -db; sum[6] += pc > 0 ? dc : -dc;
  sum[7] += off[0] >> 10; sum[8] += off[1] >> 10;
  sum[TERMS] += (r0.vb * c - r0.va * s) >> 15;
  n_in++;
}

// The samples between two hall edges: their angle and speed are known only once the second edge has come
void HallMotorCharacteriser::useEdges() {
  while (edge_in - edge_out >= 2) {
    const Edge e0 = edges[edge_out & 7], e1 = edges[(edge_out + 1) & 7];
    edge_out++;
    const int32_t dt = e1.at - e0.at;
    const int16_t step = (int16_t)(e1.angle - e0.angle);
    uint32_t th = (uint32_t)e0.angle << 16;
    if (dt >= SLOW || size(step) < 7000 || size(step) > 15000) { clearLine(); dt_prev = 0; continue; }
    const bool fresh = dt_prev == 0;
    const int32_t w = (int32_t)step * 65536 / dt, span = (dt + dt_prev) / 2, dw = fresh ? 0 : (w - w_prev) / span;
    w_prev = w; dt_prev = dt;
    int32_t off[2], doff[2];             // the same straight line for the effect of a badly placed hall
    for (int p = 0; p < 2; p++) {
      const int32_t x = (e1.hall >> p & 1) * size(w) - (e0.hall >> p & 1) * size(w);
      doff[p] = fresh ? 0 : (x - off_prev[p]) / span;
      off_prev[p] = x;
      off[p] = x - doff[p] * (dt / 2);
    }
    th += w / 2;
    int32_t now = w - dw * (dt / 2);     // speed: straight line; angle: even steps between the two edges
    for (int32_t n = e0.at; n < e1.at; n++) {
      addSample(n, th, now, off);
      th += w; now += dw; off[0] += doff[0]; off[1] += doff[1];
    }
  }
}

HallMotorCharacteriser::Status HallMotorCharacteriser::solve() {
  if (lines < 100 || still_i[1] <= still_i[0]) return NOT_ENOUGH;
  const float volt = driver.voltage_power_supply / 32768.0f, half = still_n / 2,
              pwm_period = driver.pwm_frequency > 0 ? 1.0f / driver.pwm_frequency : ts;  // the dead time comes back at each PWM period
  const float r = (float)(still_v[1] - still_v[0]) / (float)(still_i[1] - still_i[0]) * volt * units;
  const float dead = ((float)still_v[1] / half * volt - r * (float)still_i[1] / half / units) * 0.75f / driver.voltage_power_supply * pwm_period;
  G[TERMS] -= (int64_t)lines * noise * 16 * 2;                        // noise of the readings taken out of the square of the current change
  float m[TERMS][TERMS + 1], scale[TERMS];
  for (int p = 0, at = 0; p < TERMS; at += TERMS - p, p++) scale[p] = G[at] > 0 ? 1.0f / sqrtf((float)G[at]) : 0;
  const int64_t* g = G;
  for (int p = 0; p < TERMS; p++) {
    for (int q = p; q < TERMS; q++) m[p][q] = m[q][p] = (float)*g++ * scale[p] * scale[q];
    m[p][TERMS] = (float)B[p] * scale[p];
  }
  if (!eliminate(&m[0][0], TERMS)) return NOT_ENOUGH;
  float x[TERMS];
  for (int p = 0; p < TERMS; p++) x[p] = m[p][TERMS] / m[p][p] * scale[p];
  phase_resistance = r;
  dead_time = dead;
  phase_inductance = x[1] * volt * units * 4 * ts;
  flux_linkage = x[2] * volt * 4194304.0f / _2PI * ts;
  // dead time: differences from the free wheel, level from the still test, more exact (phase A counts for half there)
  float shift = dead;
  for (int p = 0; p < 3; p++) { dead_time_phase[p] = x[4 + p] * 1024.0f * 1.5f / 32768.0f * pwm_period; shift -= dead_time_phase[p] * (p ? 0.25f : 0.5f); }
  for (int p = 0; p < 3; p++) dead_time_phase[p] += shift;
  const float ha = x[7] / x[2] * 60.0f, hb = x[8] / x[2] * 60.0f, hm = (ha + hb) / 3;
  hall_error[0] = ha - hm; hall_error[1] = hb - hm; hall_error[2] = -hm;
  return DONE;
}
