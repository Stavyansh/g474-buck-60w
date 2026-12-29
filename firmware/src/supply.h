/* The power supply itself: states, limits, protection, calibration. Runs once per millisecond. */
#ifndef SUPPLY_H
#define SUPPLY_H

#include "hw.h"

enum { ST_OFF, ST_START, ST_RAMP, ST_ON, ST_OPEN, ST_FAULT };

#define VSET_MIN 3300
#define VSET_MAX 12000

typedef struct {
  int state, bench;
  int32_t set_mv;
  int32_t vout_mv, vin_mv, il_ma, temp_c;     /* averages over 1 ms; il is the estimated average */
  uint32_t trips;
  struct { uint32_t trips, ms; int32_t vout_mv, vin_mv, il_ma, temp_c, duty; } last;   /* at the last shutdown */
  cal_t cal;
  int32_t zero_q4;                            /* current-sense zero, ADC code x 16 */
  uint32_t ms;
} supply_t;

extern supply_t sup;

void supply_init(void);
void supply_tick(uint32_t ms);                /* every 1 ms; ms: how long since the last call */

/* These return 0, or the TRIP_ bits that stand in the way. */
uint32_t supply_on(void);
uint32_t supply_open(int permille);           /* fixed duty, bench mode only */
void supply_off(void);                        /* also clears a fault */
int supply_set(int32_t mv);                   /* 0 if outside the range */
void supply_bench(int on);
int supply_cal_point(int which, int32_t meter_mv);   /* which: 0 low, 1 high. 1 = done, 0 = needs the other, -1 = refused */
void supply_cal_reset(void);

#endif
