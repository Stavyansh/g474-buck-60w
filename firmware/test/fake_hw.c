/* Stands in for hw.c on the PC: the power stage, its sensors, the comparators and the PWM timer.
 * Time steps of 50 ns or less with exact switching edges. The numbers come from sim/design.py through test_firmware.py.
 * Not modelled: switching loss, gate-drive details, inductor saturation, layout effects. */
#include "../src/hw.h"
#include "../src/supply.h"
#include "../src/console.h"
#include "../src/buffers.h"
#include "../src/design_params.h"
#include <math.h>
#include <string.h>

typedef struct {
  double l, r, cb, rb, cc, rc, cin;                    /* power stage */
  double vsrc, rsrc, sinks;                            /* input supply; sinks: can it absorb current? */
  double gload, iload;                                 /* load: conductance and constant current */
  double vdiv_gain, vdiv_offset, izero, noise;         /* sensor errors: output divider, volts; current zero, volts */
  double temp_code, ref_ppt, rail_mv, adc_stopped, unplugged;
} plant_t;

typedef struct { double il, vb, vc, vin, vout, ilpk, ilmin, vpk, vinpk, t, ovlow; } state_t;

plant_t plant;
state_t st;
loop_t loop;
char text[1 << 16];
int text_n, led_run, led_fault, driver, outputs, saves;
static cal_t flash;
static int flash_ok;
static uint32_t latched, fast;
static int32_t ovp, ocp, cmp1 = DUTY_MIN;
static sums_t sums;
static record_t record;
int32_t trip_codes[2];                                 /* overvoltage and overcurrent limits, ADC codes */
int dropped, driver_steps, dead_outputs;               /* characters lost; steps from driver on to outputs on; outputs cannot turn on */
static int driver_age;
static double tx_used;                                 /* serial port: 4096 characters of buffer, 115200 baud */
static rx_t rx;
static char wire[8192];                                /* typed, still on its way: 0.09 characters a control step */
static int wire_n, wire_i;
static double wire_t;
#define TX_LEN 4096
static double il_f, vo_f, over_oc, over_ov;
static uint32_t seed = 1;

#define FLT_DELAY 200e-9                               /* comparator, PWM timer, driver, gate */
#define DT (DEADTIME_COUNTS * 4e-6 / PWM_PERIOD)
#define TSW 4e-6
#define VREF 2.9

static double gauss(void)
{
  double s = 0;
  for (int i = 0; i < 12; i++) { seed = seed * 1664525u + 1013904223u; s += seed / 4294967296.0; }
  return s - 6;
}

static int32_t adc(double v)
{
  double c = v / (VREF * plant.ref_ppt / 1000) * 4096 + plant.noise * gauss();
  return c < 0 ? 0 : c > 4095 ? 4095 : (int32_t)c;
}

static double solve_vout(double il, double vb, double vc)
{
  double gb = 1 / plant.rb, gc = 1 / plant.rc;
  double v = (il + vb * gb + vc * gc - plant.iload) / (gb + gc + plant.gload);
  return v < 0.3 && plant.iload > 0 ? (il + vb * gb + vc * gc) / (gb + gc + plant.gload + plant.iload / 0.3) : v;
}

/* sw: 1 high side on, 0 low side on, -1 both off */
static void deriv(const double x[4], int sw, double d[4])
{
  double vo = solve_vout(x[0], x[1], x[2]), vsw;
  if (sw == 1) vsw = x[3];
  else if (sw == 0) vsw = 0;
  else vsw = x[0] > 0 ? -0.8 : x[0] < 0 ? x[3] + 0.8 : vo;
  double iin = plant.unplugged ? 0 : (plant.vsrc - x[3]) / plant.rsrc;
  if (iin < 0 && !plant.sinks) iin = 0;
  int from_input = sw == 1 || (sw == -1 && x[0] < 0);
  d[0] = (vsw - vo - x[0] * plant.r) / plant.l;
  d[1] = (vo - x[1]) / (plant.rb * plant.cb);
  d[2] = (vo - x[2]) / (plant.rc * plant.cc);
  d[3] = (iin - (from_input ? x[0] : 0) - 0.01) / plant.cin;      /* 10 mA for the board itself */
  if (x[3] <= 0 && d[3] < 0) d[3] = 0;
}

static void advance(double len, int want)
{
  int n = (int)ceil(len / 50e-9);
  double h = n ? len / n : 0;
  for (int i = 0; i < n; i++) {
    int sw = outputs && driver ? want : -1;
    double x[4] = { st.il, st.vb, st.vc, st.vin }, k1[4], k2[4], m[4];
    deriv(x, sw, k1);
    for (int j = 0; j < 4; j++) m[j] = x[j] + h / 2 * k1[j];
    int blocks = sw == -1 && (x[0] == 0 || x[0] * m[0] < 0);         /* the body diodes stop the current at zero */
    deriv(m, sw, k2);
    double il = x[0] + h * k2[0];
    if (blocks || (sw == -1 && x[0] * il < 0)) il = 0;
    st.il = il; st.vb = x[1] + h * k2[1]; st.vc = x[2] + h * k2[2]; st.vin = x[3] + h * k2[3];
    st.vout = solve_vout(st.il, st.vb, st.vc);
    st.t += h;
    if (st.il > st.ilpk) st.ilpk = st.il;
    if (st.il < st.ilmin) st.ilmin = st.il;
    if (st.vout > st.vpk) st.vpk = st.vout;
    if (st.vout < st.ovlow) st.ovlow = st.vout;
    if (st.vin > st.vinpk) st.vinpk = st.vin;

    il_f += h / 0.53e-6 * (st.il - il_f);                          /* 300 kHz current amplifier */
    vo_f += h / 0.36e-6 * (st.vout - vo_f);                        /* output divider with 150 pF */
    double vref = VREF * plant.ref_ppt / 1000;
    over_oc = plant.izero + il_f * 0.1 > ocp * vref / 4096 ? over_oc + h : 0;
    over_ov = (vo_f * plant.vdiv_gain + plant.vdiv_offset) / 5 > ovp * vref / 4096 ? over_ov + h : 0;
    if (over_oc >= FLT_DELAY) { latched |= TRIP_OVERCURRENT; outputs = 0; }
    if (over_ov >= FLT_DELAY) { latched |= TRIP_OVERVOLTAGE; outputs = 0; }
  }
}

static void period(double *vo, double *i, double *vi)
{
  double ton = cmp1 * TSW / PWM_PERIOD, sample = (double)LOOP_HELD / PWM_PERIOD * TSW, on = ton > DT ? ton - DT : 0;
  advance(DT < ton ? DT : ton, -1);
  advance(on, 1);
  advance(DT, -1);
  double t = (DT < ton ? DT : ton) + on + DT;
  if (t < sample) { advance(sample - t, 0); t = sample; }
  if (vo) { *vo = vo_f; *i = il_f; *vi = st.vin; }
  advance(TSW - t, 0);
}

/* One control step: two switching periods. The new duty is loaded at the end, as the master timer does. */
static void control_step(void)
{
  double vo, i, vi;
  tx_used = tx_used > 0.09216 ? tx_used - 0.09216 : 0;             /* 11520 characters a second */
  if (wire_i < wire_n && (wire_t += 0.09216) >= 1) { wire_t -= 1; rx_put(&rx, wire[wire_i++]); }
  if (driver) driver_age++; else driver_age = 0;
  period(&vo, &i, &vi);
  int32_t cv = adc((vo * plant.vdiv_gain + plant.vdiv_offset) / 5), ci = adc(plant.izero + i * 0.1), cin = adc(vi / 12);
  int32_t next = cmp1;
  if (!plant.adc_stopped) {
    next = loop_step(&loop, cv, cin);
    if (outputs) {
      int bad = loop_check(&loop, cv, cin);
      if (bad != LOOP_FINE) { outputs = driver = 0; fast = bad == LOOP_BAD_INPUT ? TRIP_INPUT : TRIP_NO_CONTROL; }
    }
    sums.vout += (uint32_t)cv; sums.vin += (uint32_t)cin; sums.il += (uint32_t)ci;
    sums.temp += (uint32_t)plant.temp_code; sums.n++;
    record_step(&record, (rec_t){ (uint16_t)cv, (uint16_t)cin, (uint16_t)ci, (uint16_t)loop.duty }, loop.mode != LOOP_IDLE, outputs);
  }
  period(NULL, NULL, NULL);
  cmp1 = next;
}

/* ---- called from Python */
void run_steps(int n)
{
  static int k;
  while (n--) {
    control_step();
    if (++k == 125) { k = 0; supply_tick(1); }
    console_poll();
  }
}

void power_up(void)
{
  memset(&st, 0, sizeof st); memset(&loop, 0, sizeof loop); memset(&sums, 0, sizeof sums);
  memset(&record, 0, sizeof record); memset(&rx, 0, sizeof rx); wire_n = wire_i = 0; wire_t = 0;
  il_f = vo_f = over_oc = over_ov = 0;
  latched = fast = 0; tx_used = 0; dropped = driver_age = driver_steps = dead_outputs = 0; outputs = driver = text_n = 0; text[0] = 0; cmp1 = DUTY_MIN;
  supply_init();
  console_init();
}

void clear_peaks(void) { st.ilpk = st.ilmin = st.il; st.vpk = st.ovlow = st.vout; st.vinpk = st.vin; }
void clear_text(void) { text_n = 0; text[0] = 0; }
void erase_flash(void) { flash_ok = 0; }
void outputs_die(void) { outputs = 0; }                /* stopped, and no trip says why */
void type_text(const char *s) { wire_n = wire_i = 0; while (*s && wire_n < (int)sizeof wire) wire[wire_n++] = *s++; }
/* The main loop was held up: many control steps, then one late call. */
void stall(int ms) { for (int i = 0; i < ms * 125; i++) control_step(); supply_tick((uint32_t)ms); supply_tick(1); }

/* ---- hw.h */
void hw_take(sums_t *s) { *s = sums; memset(&sums, 0, sizeof sums); }
int hw_record(int i, rec_t *r) { return record_get(&record, i, r); }
void hw_limits(int32_t a, int32_t b) { trip_codes[0] = ovp = clamp(a, 0, 4095); trip_codes[1] = ocp = clamp(b, 0, 4095); }
void hw_driver(int on) { driver = on; }
void hw_loop_mode(int m) { if (m == LOOP_IDLE && loop.mode != LOOP_IDLE) record.frozen = 1; loop.mode = m; }
void hw_outputs(int on) { outputs = on && !dead_outputs; if (on) { record.frozen = 0; driver_steps = driver_age; } }
int hw_outputs_on(void) { return outputs; }
uint32_t hw_trips(void) { return latched; }
uint32_t hw_live_trips(void) { return (over_oc > 0 ? TRIP_OVERCURRENT : 0u) | (over_ov > 0 ? TRIP_OVERVOLTAGE : 0u); }
void hw_clear_trips(void) { latched = fast = 0; }
uint32_t hw_fast_trips(void) { uint32_t t = fast; fast = 0; return t; }
void hw_leds(int r, int f) { led_run = r; led_fault = f; }
void hw_debug_dac(int c, int s) { (void)c; (void)s; }
int hw_usb_present(void) { return 1; }
uint32_t hw_reference_ppt(void) { return (uint32_t)plant.ref_ppt; }
uint32_t hw_rail_mv(void) { return (uint32_t)plant.rail_mv; }
void hw_timing(uint32_t *a, uint32_t *b) { *a = 3000; *b = 0; }
const char *hw_reset_cause(void) { return "power-up"; }
uint32_t hw_crash(uint32_t *cfsr) { *cfsr = 0; return 0; }
int hw_on_crystal(void) { return 1; }
void hw_putc(char c)
{
  if (tx_used >= TX_LEN) { dropped++; return; }
  tx_used++;
  if (text_n < (int)sizeof text - 1) { text[text_n++] = c; text[text_n] = 0; }
}
int hw_getc(void) { return rx_get(&rx); }
int hw_tx_room(void) { return TX_LEN - (int)tx_used; }
int hw_cal_load(cal_t *c) { if (flash_ok) *c = flash; return flash_ok; }
int hw_cal_save(const cal_t *c) { flash = *c; flash_ok = 1; saves++; return 1; }
