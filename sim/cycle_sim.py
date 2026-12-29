"""Cycle-by-cycle simulation of the switching converter with the real integer arithmetic.

The power stage is solved exactly between switch edges. The controller sees a 12-bit ADC code,
runs the FMAC q1.15 arithmetic (including its truncation) and writes an integer compare value.
It runs every 2nd period: a sample taken in period k sets the duty of periods k+2 and k+3.
ADC noise is Gaussian with an assumed level. Not modelled: dead time, switching loss.
"""
import numpy as np
import design as d

MAXCODE = int(d.DMAX * d.PER_HRTIM)
MINCODE = int(d.DMIN * d.PER_HRTIM)


def adc(v, noise=0.0):
    return max(0, min(4095, int(v / d.VREF * 4096 + noise)))


class Stage:
    """x = [iL, v_bulk, v_ceramic]; one exact solution per (load, input voltage)."""

    def __init__(self, rload, vin, vout, l=d.L, cb=d.CB, rb=d.RB):
        cc, rc = d.cer(vout, d.NCO), d.RC1 / d.NCO
        g = 1 / rload + 1 / rb + 1 / rc
        self.c = np.array([1, 1 / rb, 1 / rc]) / g             # v_out = c . x
        c = self.c
        a = np.array([(-c - [d.RS, 0, 0]) / l,
                      (c - [0, 1, 0]) / (rb * cb),
                      (c - [0, 0, 1]) / (rc * cc)])
        self.w, self.v = np.linalg.eig(a)
        self.vi = np.linalg.inv(self.v)
        self.xon = -np.linalg.solve(a, [vin / l, 0, 0])
        self.off = np.zeros(3)

    def step(self, x, on, t):
        xs = self.xon if on else self.off
        return (self.v @ (np.exp(self.w * t) * (self.vi @ (x - xs)))).real + xs

    def vout(self, x):
        return float(self.c @ x)


class Fmac3p3z:
    """Same truncation as the FMAC model checked against the board in g474-fmac-filter-bench:
    each product drops 8 bits (q30 -> q22), then the sum is shifted down to q1.15."""

    def __init__(self, y0):
        self.e, self.y = [0] * 4, [y0] * 3
        self.b, self.a = d.BQ.tolist(), d.AQ.tolist()

    def __call__(self, err, lo, hi):
        self.e = [err] + self.e[:3]
        acc = sum((b * e) >> 8 for b, e in zip(self.b, self.e))
        acc += sum((a * y) >> 8 for a, y in zip(self.a, self.y))
        y = max(lo, min(hi, acc >> (7 - d.R)))            # limits fed back: anti-windup
        self.y = [y] + self.y[:2]
        return y


def run(n, load, vin=d.VIN, vref=d.VOUT, pwm_div=1, inj=None, noise=d.ADC_NOISE, seed=1, avg=0, **parts):
    """n control steps of 2 periods each. load, vin and vref are numbers or functions of the step number.

    Returns, per step: sampled v_out, compensator codes, applied codes, highest inductor current.
    With avg=m, the first item is instead the true mean output over the last m steps.
    """
    fn = lambda q: q if callable(q) else (lambda k: q)
    load, vin, vref = fn(load), fn(vin), fn(vref)
    stages = {}
    v0, vi0 = vref(0), vin(0)
    d0 = (v0 + v0 / load(0) * d.RS) / vi0
    ctl = Fmac3p3z(round(d0 * d.PER_HRTIM * vi0 / d.VIN))
    applied = round(d0 * d.PER_HRTIM)
    x = np.array([v0 / load(0) - (vi0 - v0) * d0 * d.TS / parts.get("l", d.L) / 2, v0, v0])
    means = []
    vs, ys, ds, ipk = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n)
    rng = np.random.default_rng(seed)
    nz, nzi = rng.normal(0, noise, n), rng.normal(0, noise, n)
    tsam = d.SAMPLE * d.TS
    for k in range(n):
        key = (load(k), vin(k))
        if key not in stages:
            stages[key] = Stage(*key, v0, **parts)
        st = stages[key]
        ton = applied / d.PER_HRTIM * d.TS
        if k >= n - avg:                                  # midpoint average over one switching period
            on = st.vout(np.mean([st.step(x, True, ton * (j + 0.5) / 16) for j in range(16)], axis=0))
            x1, toff = st.step(x, True, ton), d.TS - ton
            off = st.vout(np.mean([st.step(x1, False, toff * (j + 0.5) / 16) for j in range(16)], axis=0))
            means.append((on * ton + off * toff) / d.TS)
        x = st.step(x, True, ton)
        i1 = x[0]
        x = st.step(x, False, tsam - ton)
        vs[k], ds[k] = st.vout(x), applied
        x = st.step(x, False, d.TS - tsam)
        x = st.step(x, True, ton)
        ipk[k] = max(i1, x[0])
        x = st.step(x, False, d.TS - ton)
        ff = d.VIN / max(d.VIN / 2, adc(vin(k) * d.HVIN, nzi[k]) / 4096 * d.VREF / d.HVIN)
        ref = round(vref(k) * d.HDIV / d.VREF * 4096)
        y = ctl((ref - adc(vs[k] * d.HDIV, nz[k])) << 3, int(MINCODE / ff), min(32767, int(MAXCODE / ff)))
        ys[k] = y
        nxt = (y + (inj(k + 1) if inj else 0)) * ff
        applied = int(max(MINCODE, min(MAXCODE, nxt)) // pwm_div * pwm_div)
    return (np.mean(means) if avg else vs), ys, ds, ipk


def sweep_amp(f):
    """Injection size in compare codes, grown with frequency so the response stays above one ADC step."""
    return min(1500.0, 120 * max(1.0, (f / 2e3) ** 1.5))


def sfra_point(f, settle=400, rload=d.VOUT / d.IMAX, noise=d.ADC_NOISE):
    """Loop gain measured the way the board will do it: add a small sine to the duty and
    correlate what goes into the PWM with what the compensator sends back."""
    n = max(3000, int(np.ceil(20 / d.TC / f)))
    cyc = max(1, round(f * n * d.TC))
    w = 2 * np.pi * cyc / n
    amp = sweep_amp(f)
    _, y, a, _ = run(settle + n + 1, rload, noise=noise, inj=lambda k: int(round(amp * np.sin(w * k))))
    ph = np.exp(-1j * w * np.arange(n))
    # a[k+1] = y[k] + inj: line the two up before comparing
    yy, dd = y[settle:settle + n], a[settle + 1:settle + n + 1]
    return cyc / n / d.TC, -(yy @ ph) / (dd @ ph)
