/* Control arithmetic. No hardware access, so the PC tests run this same file. */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdint.h>

/* The control interrupt runs from RAM on the board: flash wait states would make it slower. */
#ifdef __arm__
#define RAMFUNC __attribute__((section(".RamFunc")))
#else
#define RAMFUNC
#endif

typedef struct {
  int32_t e[4];   /* error history: ADC codes x 256 */
  int32_t y[3];   /* output history: duty at the nominal input, PWM counts x 256 */
} comp_t;

enum { LOOP_IDLE, LOOP_CLOSED, LOOP_OPEN };

typedef struct {
  comp_t comp;
  int32_t mode;
  int32_t ref_q8, target_q8;   /* reference now and where it is going: ADC codes x 256 */
  int32_t duty, open_duty;     /* PWM counts */
  int32_t vin_lo, vin_hi;      /* allowed input, ADC codes */
  int32_t vin_bad;             /* readings in a row outside that */
  int32_t runaway;             /* steps in a row with far more duty than the output voltage explains */
} loop_t;

/* Reference speed per control step (8 us), in 1/256 ADC code: 200 V/s up, 17 V/s down.
 * Down is slow because an unloaded output pushes its energy back into the input. */
#define REF_UP   116
#define REF_DOWN 10
#define OPEN_SLEW 4                            /* PWM counts per step, about 0.2 % duty per 0.1 ms */
#define VIN_BAD_MAX 4                          /* 32 us */
#define RUNAWAY_MAX 25                         /* 200 us */

enum { LOOP_FINE, LOOP_BAD_INPUT, LOOP_RUNAWAY };

void comp_init(comp_t *c, int32_t y0);         /* y0 in x 256 units */

/* One 3p3z step, all in the x 256 units above; feeds the limits back (anti-windup). Full 64-bit sums:
 * dropping low bits, as the G474's filter unit does, cost 16 mV of output accuracy in simulation. */
int32_t comp_step(comp_t *c, int32_t err, int32_t lo, int32_t hi);

/* Open-loop duty that matches the present output, so switching on does not pull current back. */
int32_t duty_matching(int32_t vout, int32_t vin);

/* One control step: ADC codes in, PWM compare value out. */
int32_t loop_step(loop_t *l, int32_t vout, int32_t vin);

/* Called after each step while the outputs are on. Anything but LOOP_FINE means: switch off now.
 * Runaway catches a broken output-voltage divider: the reading stays low while the real output climbs. */
int loop_check(loop_t *l, int32_t vout, int32_t vin);

static inline int32_t clamp(int32_t x, int32_t lo, int32_t hi)
{
  return x < lo ? lo : (x > hi ? hi : x);
}

#endif
