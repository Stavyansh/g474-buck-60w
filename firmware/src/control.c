#include "control.h"
#include "design_params.h"

/* Not const: they live in RAM next to the code that uses them. */
static int32_t B[4] = COMP_B;
static int32_t A[3] = COMP_A;

void comp_init(comp_t *c, int32_t y0)
{
  for (int i = 0; i < 4; i++) c->e[i] = 0;
  for (int i = 0; i < 3; i++) c->y[i] = y0;
}

RAMFUNC int32_t comp_step(comp_t *c, int32_t err, int32_t lo, int32_t hi)
{
  c->e[3] = c->e[2]; c->e[2] = c->e[1]; c->e[1] = c->e[0]; c->e[0] = err;

  /* The coefficients are for an error scaled by 8 and share a gain of 2^R / 32768. */
  int64_t acc = 0;
  for (int i = 0; i < 4; i++) acc += (int64_t)B[i] * c->e[i];
  acc *= 8;
  for (int i = 0; i < 3; i++) acc += (int64_t)A[i] * c->y[i];
  acc = (acc + (1 << (14 - COMP_R))) >> (15 - COMP_R);

  int32_t y = acc < lo ? lo : acc > hi ? hi : (int32_t)acc;
  c->y[2] = c->y[1]; c->y[1] = c->y[0]; c->y[0] = y;
  return y;
}

RAMFUNC int32_t duty_matching(int32_t vout, int32_t vin)
{
  if (vin < 100) return DUTY_MIN;                  /* below 0.9 V there is no input, only noise to divide */
  /* 32-bit safe: 4095 * 14500 fits, and the ratio is scaled to PWM counts in two steps. */
  uint32_t ratio_q12 = ((uint32_t)vout * VOUT_FS_MV) / (((uint32_t)vin * VIN_FS_MV) >> 12 | 1u);
  if (ratio_q12 > 4096u) ratio_q12 = 4096u;
  /* The high side turns on one dead time late, so ask for that much more. */
  return clamp((int32_t)(ratio_q12 * PWM_PERIOD >> 12) + DEADTIME_COUNTS, DUTY_MIN, DUTY_MAX);
}

RAMFUNC int32_t loop_step(loop_t *l, int32_t vout, int32_t vin)
{
  /* Input feedforward: duty = y * VIN_NOM / vin. The floor limits the gain if the reading is bad. */
  int32_t vf = vin < VIN_NOM_CODE / 4 ? VIN_NOM_CODE / 4 : vin;

  if (l->mode == LOOP_CLOSED) {
    l->ref_q8 += clamp(l->target_q8 - l->ref_q8, -REF_DOWN, REF_UP);
    int32_t lo = DUTY_MIN * vf / VIN_NOM_CODE, hi = DUTY_MAX * vf / VIN_NOM_CODE;
    int32_t y = comp_step(&l->comp, l->ref_q8 - (vout << 8), lo * 256, hi * 256);
    int32_t ff_q16 = (VIN_NOM_CODE << 16) / vf;
    l->duty = clamp((int32_t)(((int64_t)y * ff_q16) >> 24), DUTY_MIN, DUTY_MAX);
  } else if (l->mode == LOOP_OPEN) {
    l->duty += clamp(l->open_duty - l->duty, -OPEN_SLEW, OPEN_SLEW);
  } else {
    /* Outputs off: stay ready to start at the voltage already on the output capacitors. */
    l->duty = duty_matching(vout, vin);
    l->ref_q8 = vout << 8;
    comp_init(&l->comp, l->duty * vf / VIN_NOM_CODE * 256);
  }
  return l->duty;
}

RAMFUNC int loop_check(loop_t *l, int32_t vout, int32_t vin)
{
  l->vin_bad = (vin < l->vin_lo || vin > l->vin_hi) ? l->vin_bad + 1 : 0;
  l->runaway = (l->mode == LOOP_CLOSED && l->duty > duty_matching(vout, vin) + PWM_PERIOD / 5) ? l->runaway + 1 : 0;
  if (l->vin_bad >= VIN_BAD_MAX) { l->vin_bad = 0; return LOOP_BAD_INPUT; }
  if (l->runaway >= RUNAWAY_MAX) { l->runaway = 0; return LOOP_RUNAWAY; }
  return LOOP_FINE;
}
