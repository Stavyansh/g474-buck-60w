/* The fault log and the serial input buffer. Both are filled by an interrupt and read by the main loop.
 * hw.c and the PC tests use this same code. */
#ifndef BUFFERS_H
#define BUFFERS_H

#include "hw.h"
#include "console.h"

#define ALWAYS_INLINE static inline __attribute__((always_inline))
#define IN_ORDER() __asm volatile("" ::: "memory")       /* the compiler may not move reads and writes across this */

/* ---- fault log: the last control steps before a stop */
typedef struct { rec_t at[REC_LEN]; volatile uint32_t next; volatile uint8_t frozen, copying; } record_t;

/* From the control interrupt. running: the loop is on. outputs: the PWM pins are on. */
ALWAYS_INLINE void record_step(record_t *r, rec_t now, int running, int outputs)
{
  if (r->frozen || r->copying) return;
  uint32_t i = r->next;
  r->at[i] = now;
  r->next = (i + 1) % REC_LEN;
  if (running && !outputs) r->frozen = 1;      /* a shutdown: keep what led up to it */
}

/* i = 0 is the oldest and takes a copy: printing is slow, and recording goes on meanwhile. */
static inline int record_get(record_t *r, int i, rec_t *out)
{
  static rec_t copy[REC_LEN];
  if (i < 0 || i >= REC_LEN) return 0;
  if (i == 0) {
    r->copying = 1;
    IN_ORDER();
    for (uint32_t k = 0; k < REC_LEN; k++) copy[k] = r->at[(r->next + k) % REC_LEN];
    IN_ORDER();
    r->copying = 0;
  }
  *out = copy[i];
  return 1;
}

/* ---- serial input */
#define RX_LEN 256u
typedef struct { char at[RX_LEN]; volatile uint32_t in, out; uint8_t lost; } rx_t;

/* From the serial interrupt. After a loss, CONSOLE_LOST goes in front of the next character, so that the
 * console drops that line instead of running two halves joined together. */
static inline void rx_put(rx_t *r, char c)
{
  if (r->in - r->out > RX_LEN - 2u) { r->lost = 1; return; }
  if (r->lost) { r->lost = 0; r->at[r->in % RX_LEN] = CONSOLE_LOST; IN_ORDER(); r->in++; }
  r->at[r->in % RX_LEN] = c;
  IN_ORDER();
  r->in++;
}

static inline int rx_get(rx_t *r)
{
  if (r->in == r->out) return -1;
  char c = r->at[r->out % RX_LEN];
  IN_ORDER();
  r->out++;
  return (unsigned char)c;
}

#endif
