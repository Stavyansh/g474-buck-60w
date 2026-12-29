#include "supply.h"
#include "design_params.h"
#include <stddef.h>

/* Limits, all my choices: the board is drawn for 18-28 V in and 10 A or 60 W out. */
#define VIN_ON_MIN     17500
#define VIN_RUN_MIN    16500
#define VIN_MAX        30000
#define VIN_BENCH_MIN   9000     /* enough for the 8 V supply of the gate driver */
#define VIN_NONE        5000     /* below this there is no input: only gate signals can be tested */
#define I_MAX_MA       11000
#define P_MAX_MW       66000
#define I_BENCH_MA      3000
#define OVERLOAD_MS       50
#define T_TRIP            95     /* the sensor reads 12 to 25 C below the high-side MOSFET's junction (rough model) */
#define T_RESTART         80
#define NO_CONTROL_MS     20
#define ZERO_TOL_CODE     85     /* +/-0.6 A around the expected zero */
#define DRIVER_MS          2
#define READY_MS          60     /* after switching off: time to learn the current-sense zero again */

supply_t sup;

static struct { int32_t raw_q4, mv; int ok; } point[2];
static int timer, overload_ms, off_target_ms, idle_ms, cooling;
static int empty;                              /* calls in a row without a new ADC sample */
static int32_t vout_q4;

/* ---------------------------------------------------------------- units */

static int32_t cal_apply(int32_t mv)
{
  return mv + (int32_t)((int64_t)mv * sup.cal.gain_ppm / 1000000) + sup.cal.offset_mv;
}

static int32_t mv_raw(int32_t q4)
{
  return (int32_t)(((int64_t)q4 * VOUT_FS_MV + 32768) >> 16);
}

static int32_t code_q8_for(int32_t mv)
{
  int64_t raw = (int64_t)(mv - sup.cal.offset_mv) * 1000000 / (1000000 + sup.cal.gain_ppm);
  return (int32_t)(raw * 4096 * 256 / VOUT_FS_MV);
}

static int32_t vin_code(int32_t mv)
{
  return clamp(mv * 4096 / VIN_FS_MV, 0, 4095);
}

/* Returns -99 for a shorted sensor and 199 for an open one. */
static int32_t temperature(int32_t code)
{
  static const int16_t t[] = NTC_CODES;
  const int n = (int)(sizeof t / sizeof *t);
  uint32_t rail = hw_rail_mv();
  if (code > 4080) return 199;
  if (code < 20) return -99;                    /* reported as a fault, not as a temperature */
  if (rail) code = code * 3300 / (int32_t)rail;     /* the divider hangs on 3.3 V, not on the reference */
  if (code >= t[0]) return -10;
  for (int i = 1; i < n; i++)
    if (code >= t[i]) return -10 + 10 * i - 10 * (code - t[i]) / (t[i - 1] - t[i]);
  return 140;
}

/* The ADC samples late in the off-time, below the average current. Add the difference back.
 * It assumes the value is held at 0.9 of the period (LOOP_HELD), the nominal inductance and 0.4 us of delay in
 * the current amplifier: check on the board. */
static int32_t average_current(int32_t sample_ma)
{
  if (!hw_outputs_on()) return sample_ma;
  int32_t d_permille = loop.duty * 1000 / PWM_PERIOD;
  return sample_ma + sup.vout_mv * T_OVER_L_PERMILLE / 1000 * (300 - d_permille / 2) / 1000;
}

/* ------------------------------------------------------------- shutdown */

static void stop(void)
{
  hw_outputs(0);
  hw_driver(0);
  hw_loop_mode(LOOP_IDLE);
}

static void trip(uint32_t why)
{
  if (sup.state != ST_FAULT) {
    sup.last.trips = why;
    sup.last.ms = sup.ms;
    sup.last.vout_mv = sup.vout_mv; sup.last.vin_mv = sup.vin_mv;
    sup.last.il_ma = sup.il_ma; sup.last.temp_c = sup.temp_c;
    sup.last.duty = loop.duty;
  }
  stop();
  sup.trips |= why;
  sup.state = ST_FAULT;
}

static void set_limits(void)
{
  int32_t v = sup.set_mv;
  if (sup.state == ST_RAMP || sup.state == ST_ON) {
    /* Follow the reference while it moves, so the trip never sits below the present output. */
    int32_t now = cal_apply(mv_raw(loop.ref_q8 >> 4));
    if (now > v) v = now;
  } else if (sup.state != ST_OPEN && sup.vout_mv > v) {
    v = sup.vout_mv;
  }
  int32_t ovp = v + v / 5 + 500;
  if (ovp > 13900) ovp = 13900;                     /* the ADC and comparator stop at 14.5 V */
  hw_limits(code_q8_for(ovp) >> 8, (sup.zero_q4 >> 4) + (sup.bench ? OCP_BENCH_COUNTS : OCP_COUNTS));
}

/* What stands in the way of a start. */
static uint32_t blocked(int open)
{
  uint32_t t = hw_live_trips();
  uint32_t ref = hw_reference_ppt();
  int no_power = open && sup.vin_mv < VIN_NONE;     /* USB only: the MOSFETs have no supply */
  if (ref < 970 || ref > 1030) t |= TRIP_REFERENCE;
  if (idle_ms < READY_MS) t |= TRIP_NO_SAMPLES;     /* needs fresh averages first */
  if (!no_power && (sup.vin_mv < (sup.bench ? VIN_BENCH_MIN : VIN_ON_MIN) || sup.vin_mv > VIN_MAX)) t |= TRIP_INPUT;
  if (sup.zero_q4 < (IL_ZERO_CODE - ZERO_TOL_CODE) * 16 || sup.zero_q4 > (IL_ZERO_CODE + ZERO_TOL_CODE) * 16) t |= TRIP_SENSOR;
  if (sup.temp_c == 199 || sup.temp_c == -99) t |= TRIP_SENSOR;
  else if (sup.temp_c >= (cooling ? T_RESTART : T_TRIP)) t |= TRIP_TEMPERATURE;
  return t;
}

/* ------------------------------------------------------------- commands */

void supply_init(void)
{
  sup = (supply_t){ .state = ST_OFF, .set_mv = 5000, .zero_q4 = IL_ZERO_CODE * 16, .temp_c = 25 };
  timer = overload_ms = off_target_ms = idle_ms = cooling = empty = 0;
  point[0].ok = point[1].ok = 0;
  if (!hw_cal_load(&sup.cal)) sup.cal = (cal_t){ 0, 0 };
  loop.vin_lo = vin_code(VIN_RUN_MIN);
  loop.vin_hi = vin_code(VIN_MAX);
  stop();
  set_limits();
}

static uint32_t start(int open)
{
  if (sup.state == ST_FAULT) return sup.trips;      /* "off" clears it */
  if (sup.state != ST_OFF) return 0;
  uint32_t t = blocked(open);
  if (t) return t;
  int no_power = open && sup.vin_mv < VIN_NONE;
  loop.vin_lo = no_power ? 0 : vin_code(sup.bench ? VIN_BENCH_MIN - 1000 : VIN_RUN_MIN);
  loop.vin_hi = vin_code(no_power ? VIN_NONE : VIN_MAX);     /* a supply plugged in now must stop the test */
  loop.target_q8 = code_q8_for(sup.set_mv);
  set_limits();
  hw_clear_trips();
  hw_driver(1);                                     /* PWM pins are still held low */
  sup.state = ST_START;
  timer = DRIVER_MS;
  overload_ms = off_target_ms = 0;
  return 0;
}

static int open_after_start;

uint32_t supply_on(void)
{
  if (sup.state != ST_OPEN && sup.state != ST_START) open_after_start = 0;
  return start(0);
}

uint32_t supply_open(int permille)
{
  loop.open_duty = clamp(permille * PWM_PERIOD / 1000 + DEADTIME_COUNTS, DUTY_MIN, PWM_PERIOD / 2);
  if (sup.state == ST_OPEN) return 0;
  open_after_start = 1;
  return start(1);
}

void supply_off(void)
{
  if (sup.trips & TRIP_TEMPERATURE) cooling = 1;
  stop();
  hw_clear_trips();
  sup.trips = 0;
  sup.state = ST_OFF;
  idle_ms = 0;
}

int supply_set(int32_t mv)
{
  if (mv < VSET_MIN || mv > VSET_MAX) return 0;
  sup.set_mv = mv;
  loop.target_q8 = code_q8_for(mv);
  if (sup.state == ST_ON) sup.state = ST_RAMP;
  set_limits();
  return 1;
}

void supply_bench(int on)
{
  sup.bench = on;
  set_limits();
}

int supply_cal_point(int which, int32_t meter_mv)
{
  if (sup.state != ST_ON || meter_mv < 2000 || meter_mv > 13000) return -1;
  point[which].raw_q4 = vout_q4;
  point[which].mv = meter_mv;
  point[which].ok = 1;
  if (!point[0].ok || !point[1].ok) return 0;
  int32_t a = mv_raw(point[0].raw_q4), b = mv_raw(point[1].raw_q4);
  if (b - a < 4000) return 0;                       /* too close together to give a slope */
  int32_t gain = (int32_t)((int64_t)(point[1].mv - point[0].mv) * 1000000 / (b - a)) - 1000000;
  int32_t offset = point[0].mv - a - (int32_t)((int64_t)a * gain / 1000000);
  if (gain > 30000 || gain < -30000 || offset > 100 || offset < -100) { point[which].ok = 0; return -1; }
  sup.cal = (cal_t){ gain, offset };
  point[0].ok = point[1].ok = 0;
  supply_set(sup.set_mv);
  return 1;
}

void supply_cal_reset(void)
{
  sup.cal = (cal_t){ 0, 0 };
  point[0].ok = point[1].ok = 0;
  supply_set(sup.set_mv);
}

/* ------------------------------------------------------------ every 1 ms */

static void leds(void)
{
  int run = 0, fault = 0;
  switch (sup.state) {
  case ST_ON: case ST_OPEN: run = 1; break;
  case ST_START: case ST_RAMP: run = sup.ms % 200 < 100; break;
  case ST_FAULT: {
    /* Blinks as many times as the number of the first reason, then a pause. */
    int code = 1;
    while (code < TRIP_COUNT && !(sup.trips >> (code - 1) & 1u)) code++;
    uint32_t t = sup.ms % (uint32_t)(code * 400 + 1200);
    fault = t < (uint32_t)code * 400 && t % 400 < 200;
    break; }
  default: run = sup.ms % 2000 < 50; break;          /* alive, output off */
  }
  hw_leds(run, fault);
}

void supply_tick(uint32_t ms)
{
  sums_t s;
  sup.ms += ms;
  /* A late call counts as at most 5 ms, so a delay in the main loop cannot use up a time limit on its own. */
  int step = ms > 5 ? 5 : (int)ms;
  hw_take(&s);
  if (s.n == 0) {
    /* Two calls close together may find nothing new. Three in a row: the ADC or the control interrupt has stopped. */
    if (++empty >= 3) {
      idle_ms = 0;
      if (sup.state != ST_OFF && sup.state != ST_FAULT) trip(TRIP_NO_SAMPLES);
    }
    leds();
    return;
  }
  empty = 0;
  vout_q4 = (int32_t)(s.vout * 16 / s.n);
  int32_t il_q4 = (int32_t)(s.il * 16 / s.n);
  sup.vout_mv = cal_apply(mv_raw(vout_q4));
  sup.vin_mv = (int32_t)((uint64_t)s.vin * VIN_FS_MV / s.n / 4096);
  sup.il_ma = average_current((int32_t)((int64_t)(il_q4 - sup.zero_q4) * IL_FS_MA / 65536));
  sup.temp_c = temperature((int32_t)(s.temp / s.n));
  if (sup.temp_c < T_RESTART) cooling = 0;

  int running = sup.state == ST_RAMP || sup.state == ST_ON || sup.state == ST_OPEN;
  if (sup.state != ST_OFF && sup.state != ST_FAULT) {
    int on = hw_outputs_on();                       /* first: a trip after this line is still named below or next time */
    uint32_t t = hw_trips();
    t |= hw_fast_trips();
    if (sup.temp_c == 199 || sup.temp_c == -99) t |= TRIP_SENSOR;
    else if (sup.temp_c >= T_TRIP) t |= TRIP_TEMPERATURE;

    if (running) {
      int32_t lim = sup.bench ? I_BENCH_MA : I_MAX_MA;
      if (sup.vout_mv > 0 && P_MAX_MW * 1000 / sup.vout_mv < lim) lim = P_MAX_MW * 1000 / sup.vout_mv;
      overload_ms = sup.il_ma > lim ? overload_ms + step : 0;
      if (overload_ms >= OVERLOAD_MS) t |= TRIP_OVERLOAD;
      if (!on && !t) t |= TRIP_NO_CONTROL;      /* stopped, and nobody says why: debugger halt */
    }
    if (sup.state == ST_RAMP || sup.state == ST_ON) {
      int32_t err = (loop.ref_q8 >> 4) - vout_q4, max = loop.ref_q8 >> 4 >> 3;     /* 12 % */
      off_target_ms = (err > max || err < -max) ? off_target_ms + step : 0;
      if (off_target_ms >= NO_CONTROL_MS) t |= TRIP_NO_CONTROL;
    }
    if (t) trip(t);
  }

  switch (sup.state) {
  case ST_OFF:
    if (idle_ms < 1000000) idle_ms += step;
    /* Learn the current-sense zero while nothing flows; the first 10 ms still carry decaying current. */
    if (idle_ms > 10) sup.zero_q4 += (il_q4 - sup.zero_q4) / 8;
    if (idle_ms <= READY_MS || sup.ms % 256 == 0) set_limits();
    break;
  case ST_START:
    timer -= step;
    if (timer > 0) break;
    hw_loop_mode(open_after_start ? LOOP_OPEN : LOOP_CLOSED);
    hw_outputs(1);
    sup.state = open_after_start ? ST_OPEN : ST_RAMP;
    break;
  case ST_RAMP:
    if (loop.ref_q8 == loop.target_q8) sup.state = ST_ON;
    set_limits();
    break;
  default: break;
  }
  leds();
}
