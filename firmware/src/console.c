#include "console.h"
#include "supply.h"
#include "design_params.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char line[48];
static unsigned used;
static int bad_line;                           /* too long, or characters were lost */
static int log_at = -1, watch, was_fault;
static uint32_t watch_at;

static const char *const TRIP[TRIP_COUNT] = {
  "overcurrent", "overvoltage", "input-out-of-range", "adc-not-ready", "too-hot", "overload", "sensor-implausible",
  "2.9V-reference-wrong", "output-not-following" };
static const char *const STATE[] = { "OFF", "STARTING", "RAMPING", "ON", "OPEN-LOOP", "FAULT" };
static const char *const SIGNAL[] = { "vout", "il", "error", "duty", "ref" };

static void out(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void out(const char *fmt, ...)
{
  char b[160];
  va_list a;
  va_start(a, fmt);
  vsnprintf(b, sizeof b, fmt, a);
  va_end(a);
  for (char *p = b; *p; p++) {
    if (*p == '\n') hw_putc('\r');
    hw_putc(*p);
  }
}

static void volts(const char *name, int32_t mv)
{
  int32_t a = mv < 0 ? -mv : mv;
  out("%s %s%ld.%03ld V  ", name, mv < 0 ? "-" : "", (long)(a / 1000), (long)(a % 1000));
}

static void amps(int32_t ma)
{
  int32_t a = ma < 0 ? -ma : ma;
  out("I %s%ld.%02ld A  ", ma < 0 ? "-" : "", (long)(a / 1000), (long)(a % 1000 / 10));
}

static void trips(uint32_t t)
{
  if (!t) out(" none");
  for (int i = 0; i < TRIP_COUNT; i++) if (t >> i & 1u) out(" %s", TRIP[i]);
  out("\n");
}

static int32_t duty_permille(int32_t d)
{
  return clamp(d - DEADTIME_COUNTS, 0, PWM_PERIOD) * 1000 / PWM_PERIOD;
}

static void status(void)
{
  int32_t d = duty_permille(loop.duty);
  out("%s%s  ", STATE[sup.state], sup.bench ? " (bench)" : "");
  volts("set", sup.set_mv);
  volts("in", sup.vin_mv);
  volts("out", sup.vout_mv);
  amps(sup.il_ma);
  out("duty %ld.%ld %%  %ld C", (long)(d / 10), (long)(d % 10), (long)sup.temp_c);
  if (sup.trips) { out("  trips:"); trips(sup.trips); } else out("\n");
}

static void info(void)
{
  uint32_t worst, late;
  hw_timing(&worst, &late);
  out("last reset: %s, clock: %s, USB: %s\n", hw_reset_cause(), hw_on_crystal() ? "24 MHz crystal" : "INTERNAL (crystal failed)",
      hw_usb_present() ? "plugged in" : "no");
  uint32_t cfsr, pc = hw_crash(&cfsr);
  if (pc) out("CRASHED at address 0x%08lx, CFSR 0x%08lx (look it up in build/buck60.map)\n", (unsigned long)pc, (unsigned long)cfsr);
  out("3.3 V rail %lu mV, ADC reference %lu.%lu %% of 2.9 V\n", (unsigned long)hw_rail_mv(),
      (unsigned long)(hw_reference_ppt() / 10), (unsigned long)(hw_reference_ppt() % 10));
  out("control step: worst %lu ns from ADC trigger to new duty (must stay below %d), %lu late\n", (unsigned long)worst,
      (LOOP_PERIOD - LOOP_SAMPLE) * 100 / 544, (unsigned long)late);
  out("current zero: %ld.%ld codes (expected %d)\n", (long)(sup.zero_q4 / 16), (long)(sup.zero_q4 % 16 * 10 / 16), IL_ZERO_CODE);
  out("calibration: gain %ld ppm, offset %ld mV\n", (long)sup.cal.gain_ppm, (long)sup.cal.offset_mv);
  if (sup.last.trips) {
    out("last shutdown at %lu ms:", (unsigned long)sup.last.ms);
    trips(sup.last.trips);
    out("  just before: ");
    volts("in", sup.last.vin_mv);
    volts("out", sup.last.vout_mv);
    amps(sup.last.il_ma);
    out("%ld C\n", (long)sup.last.temp_c);
  }
}

static void help(void)
{
  out("status | info | watch <0|1>       values, health, repeat every second\n");
  out("set <mV>                          output voltage, 3300 to 12000\n");
  out("on | off                          off also clears a fault\n");
  out("bench <0|1>                       first tests: 9 V input allowed, trip 6 A, limit 3 A\n");
  out("open <permille>                   fixed duty up to 500, bench only; works on USB power alone\n");
  out("                                  the overvoltage trip still follows 'set': 5 V set trips at 6.5 V\n");
  out("log                               last 256 control steps before a stop, as CSV\n");
  out("dac <1|2> <vout|il|error|duty|ref>  signal on J5 pins DA1, DA2\n");
  out("cal low <mV> | cal high <mV>      enter the meter reading at a low and a high output\n");
  out("cal save | cal reset\n");
}

static void result(uint32_t t)
{
  if (t) { out("refused:"); trips(t); if (t == TRIP_NO_SAMPLES) out("after off, wait 0.1 s and try again; if it stays, the ADC or PWM timer is not running\n"); }
  else status();
}

/* A whole decimal number and nothing after it. */
static int number(const char *s, long *v)
{
  char *end;
  if (!s) return 0;
  *v = strtol(s, &end, 10);
  return end != s && !*end;
}

static void calibrate(const char *what, const char *arg)
{
  long mv;
  if (!what) { help(); return; }
  if (!strcmp(what, "save")) {
    if (sup.state != ST_OFF) out("switch off first\n");
    else out(hw_cal_save(&sup.cal) ? "saved\n" : "SAVE FAILED\n");
  } else if (!strcmp(what, "reset")) {
    supply_cal_reset();
    out("calibration cleared, not saved\n");
  } else if ((!strcmp(what, "low") || !strcmp(what, "high")) && number(arg, &mv)) {
    int r = supply_cal_point(what[0] == 'h', (int32_t)mv);
    if (r < 0) out("refused: needs a steady output and a reading within 3 %%\n");
    else if (!r) out("noted, now the other point (at least 4 V apart)\n");
    else out("done: gain %ld ppm, offset %ld mV. Check, then off and cal save\n", (long)sup.cal.gain_ppm, (long)sup.cal.offset_mv);
  } else help();
}

static void command(char *s)
{
  char *c = strtok(s, " "), *a = strtok(NULL, " "), *b = strtok(NULL, " ");
  long v;
  if (!c) return;
  if (!strcmp(c, "status")) status();
  else if (!strcmp(c, "info")) info();
  else if (!strcmp(c, "on")) result(supply_on());
  else if (!strcmp(c, "off")) { supply_off(); status(); }
  else if (!strcmp(c, "set")) {
    if (!number(a, &v) || v < 0 || v > 100000 || !supply_set((int32_t)v)) out("set needs 3300 to 12000 (mV)\n");
    else status();
  } else if (!strcmp(c, "bench") && number(a, &v) && (v == 0 || v == 1)) {
    if (sup.state != ST_OFF) out("switch off first\n");
    else { supply_bench((int)v); status(); }
  } else if (!strcmp(c, "open") && number(a, &v) && v >= 0 && v <= 500) {
    if (!sup.bench) out("only in bench mode\n");
    else if (sup.state == ST_RAMP || sup.state == ST_ON) out("switch off first\n");
    else result(supply_open((int)v));
  } else if (!strcmp(c, "log")) {
    out("step,vout_mV,il_mA,vin_mV,duty_permille\n");
    log_at = 0;
  } else if (!strcmp(c, "watch") && number(a, &v)) watch = v != 0;
  else if (!strcmp(c, "dac") && number(a, &v) && (v == 1 || v == 2) && b) {
    for (int i = 0; i < 5; i++) if (!strcmp(b, SIGNAL[i])) { hw_debug_dac((int)v - 1, i); out("ok\n"); return; }
    help();
  } else if (!strcmp(c, "cal")) calibrate(a, b);
  else help();
}

void console_init(void)
{
  used = 0;
  bad_line = 0;
  log_at = -1;
  watch = was_fault = 0;
  out("\ng474-buck-60w rev 1. Output off. Type help.\n");
  info();
}

void console_char(char c)
{
  if (c == '\r' || c == '\n') {
    line[used] = 0;
    /* A damaged line is dropped whole: half a command must never run. */
    if (bad_line) out("line too long or characters lost: ignored\n");
    else if (used) command(line);
    used = 0;
    bad_line = 0;
  } else if (c == 8 || c == 127) {
    if (used) used--;
  } else if (c == CONSOLE_LOST || used >= sizeof line - 1) {
    bad_line = 1;
  } else {
    line[used++] = c;
  }
}

void console_poll(void)
{
  /* Nothing here may wait for the serial port: that would hold up the protection. So a command is only taken
   * when its whole answer fits, and the log never fills the buffer so far that a command would have to wait. */
  int c;
  while (hw_tx_room() >= CONSOLE_ROOM && (c = hw_getc()) >= 0) console_char((char)c);

  if (sup.state == ST_FAULT && !was_fault) {
    out("SHUT DOWN:");
    trips(sup.trips);
    out("type info for details, log for the last 2 ms, off to clear\n");
  }
  was_fault = sup.state == ST_FAULT;

  if (log_at >= 0 && hw_tx_room() > CONSOLE_ROOM + 500) {
    rec_t r;
    if (!hw_record(log_at, &r)) { log_at = -1; return; }
    out("%d,%ld,%ld,%ld,%ld\n", log_at, (long)r.vout * VOUT_FS_MV / 4096, (long)(r.il * 16 - sup.zero_q4) * IL_FS_MA / 65536,
        (long)r.vin * VIN_FS_MV / 4096, (long)duty_permille(r.duty));
    log_at++;
  } else if (log_at < 0 && watch && sup.ms - watch_at >= 1000 && hw_tx_room() > CONSOLE_ROOM + 500) {
    watch_at = sup.ms;
    status();
  }
}
