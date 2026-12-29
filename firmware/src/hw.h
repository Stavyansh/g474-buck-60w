/* Everything the application asks of the hardware. The PC tests replace this file's functions. */
#ifndef HW_H
#define HW_H

#include <stdint.h>
#include "control.h"

/* Latched shutdown reasons. The first two are done by comparators and the PWM timer, without software. */
#define TRIP_OVERCURRENT  (1u << 0)
#define TRIP_OVERVOLTAGE  (1u << 1)
#define TRIP_INPUT        (1u << 2)   /* input voltage out of range */
#define TRIP_NO_SAMPLES   (1u << 3)   /* ADC or control interrupt stopped */
#define TRIP_TEMPERATURE  (1u << 4)
#define TRIP_OVERLOAD     (1u << 5)   /* average current or power too high for 50 ms */
#define TRIP_SENSOR       (1u << 6)   /* current-sense zero or temperature sensor implausible */
#define TRIP_REFERENCE    (1u << 7)   /* 2.9 V ADC reference missing or wrong */
#define TRIP_NO_CONTROL   (1u << 8)   /* output far from its set point, or outputs off for no known reason */
#define TRIP_COUNT        9

extern loop_t loop;                    /* run by the control interrupt, 125 kHz */

/* Sums of raw ADC codes since the last call. */
typedef struct { uint32_t vout, vin, il, temp, n; } sums_t;
void hw_take(sums_t *s);

/* The last 256 control steps before a shutdown, kept until the next start. */
typedef struct { uint16_t vout, vin, il, duty; } rec_t;
#define REC_LEN 256
int hw_record(int i, rec_t *r);        /* i = 0 is the oldest; returns 0 when there is no more */

void hw_limits(int32_t ovp_code, int32_t ocp_code);
void hw_driver(int on);                /* gate-driver enable pin */
void hw_loop_mode(int mode);           /* LOOP_... */
void hw_outputs(int on);               /* the PWM pins */
int hw_outputs_on(void);
uint32_t hw_trips(void);               /* latched overcurrent and overvoltage */
uint32_t hw_live_trips(void);          /* comparators right now */
void hw_clear_trips(void);
uint32_t hw_fast_trips(void);          /* stopped by the control interrupt; reading clears it */

void hw_leds(int run, int fault);
void hw_debug_dac(int channel, int signal);   /* channel 0, 1; signal 0 to 4 */
int hw_usb_present(void);
uint32_t hw_reference_ppt(void);       /* measured 2.9 V reference, parts per thousand of nominal */
uint32_t hw_rail_mv(void);             /* 3.3 V supply, measured at start-up */
void hw_timing(uint32_t *worst_ns, uint32_t *late);   /* ADC sample to new duty; clears itself */
const char *hw_reset_cause(void);
uint32_t hw_crash(uint32_t *cfsr);     /* where the program crashed before this reset (0: it did not), and the fault status */
int hw_on_crystal(void);

void hw_putc(char c);                  /* never waits: a full buffer drops the character */
int hw_getc(void);                     /* -1 when nothing arrived */
int hw_tx_room(void);

typedef struct { int32_t gain_ppm, offset_mv; } cal_t;
int hw_cal_load(cal_t *c);
int hw_cal_save(const cal_t *c);       /* only with the outputs off: stops the CPU for about 25 ms */

#endif
