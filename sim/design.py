"""Numbers for the 60 W adjustable buck (18-28 V in, 3.3-12 V out, 10 A or 60 W) and its compensator.

Every other file takes its values from here. Run it to print the design.
The method and most of the code come from my earlier project g474-digital-buck.
"""
import itertools
import numpy as np
from scipy.optimize import brentq
from scipy.signal import bilinear

# --- Operating range --------------------------------------------------------
VIN, VOUT = 24.0, 5.0                       # nominal point
VINS, VOUTS = (18.0, 24.0, 28.0), (3.3, 5.0, 6.0, 12.0)
IMAX, PMAX = 10.0, 60.0
FSW = 250e3
TS = 1 / FSW
UPD = 2                                     # the control loop runs every 2nd switching period
TC = UPD * TS


def imax(vout):
    return min(IMAX, PMAX / vout)


# --- Power stage ------------------------------------------------------------
L, DCR = 4.7e-6, 8.4e-3                     # Bourns SRP1265A-4R7M, 20 % drop at 28 A
RDS = 4.4e-3 * 1.4                          # SiR186LDP max at 10 V gate, raised for heat and 8 V drive (estimate)
RSH = 5e-3                                  # shunt between the inductor and the output
RTRACE = 2e-3                               # copper and terminals (estimate)
RS = RDS + DCR + RSH + RTRACE               # everything in series with the inductor
CB, RB = 4 * 330e-6, 20e-3 / 4              # 4 x Kyocera AVX APC0809331M016R, 20 mohm max each
NCO, NCI = 3, 4                             # 10 uF ceramics at the output and at the input
RC1 = 3e-3                                  # one ceramic's ESR near 250 kHz
CBULK, RBULK = 220e-6, 0.18                 # MCVFZ050M221GB3L input electrolytic, 10 x 10.5 mm row of its datasheet
LF, RF = 1.0e-6, 15.2e-3                    # input filter inductor between the electrolytic and the ceramics
RDF = 1.0 / 3                               # three 1 ohm resistors across it: stops ringing when a supply is plugged in

# CL32B106KBJNNNE capacitance against DC voltage, read by eye off Samsung's DC bias graph
_BIAS_V = np.array([0, 5, 10, 15, 20, 25, 30, 35, 40, 50.0])
_BIAS_C = np.array([1, .935, .80, .655, .525, .42, .345, .285, .235, .17]) * 10e-6


def cer(v, n):
    return n * float(np.interp(v, _BIAS_V, _BIAS_C))


# Bourns L vs. I chart for the SRP1265A-4R7M; Wurth 7443330470 chart for comparison
SAT = {"powder core (Bourns)": ([0, 5.6, 11.2, 16.8, 22.4, 28], [4.65, 4.62, 4.58, 4.53, 4.47, 4.39]),
       "ferrite core (Wurth)": ([0, 5, 10, 15, 20, 25, 30], [4.7, 4.7, 4.6, 4.15, 2.0, 0.85, 0.6])}

# --- Microcontroller --------------------------------------------------------
VREF = 2.9                                  # ADC reference, the STM32's own VREFBUF (DS12288, Table 78)
HDIV = 1 / 5                                # output divider: 12 V -> 2.4 V, full scale 14.5 V
HVIN = 1 / 12                               # input divider: 28 V -> 2.33 V
ADC_NOISE = 1.5                             # LSB rms, ASSUMED until measured on a board
PER_HRTIM = 21760                           # 170 MHz * 32 / 250 kHz
SAMPLE = 0.90                               # ADC sample point in the last period before the control run
DMIN, DMAX = 0.03, 0.80                     # DMAX keeps the sample inside the off-time
TDEAD = 100e-9                              # shorter lets both MOSFETs conduct if the gate threshold is at its 1.0 V minimum
# The new duty is loaded 1.1 periods (4.4 us) after the sample; the G474 needed 3.0 us on the Nucleo.
TLOAD = (2 - SAMPLE) * TS

# --- Current sensing and protection -----------------------------------------
GSENSE = 20 * RSH                           # V/A at the ADC, TSC2010 gain 20
OCP = 16.0                                  # A, comparator trip on the inductor current
OCP_TOL = 0.07                              # trip tolerance; the datasheet limits add up to less, see accuracy.py
BWSENSE = 300e3                             # Hz, TSC2010 minimum over temperature, 2.7 V table (the board runs it at 3.3 V)
TOFF = 200e-9                               # comparator to HRTIM fault output 31 ns, driver 20 ns, gate discharge, margin
RGH, RSN, CSN = 8.2, 1.0, 3.0e-9            # high-side gate resistor, snubber (two 1.5 nF)
LSN = 1.7e-9                                # snubber parts and wiring: 1.2 to 1.7 nH calculated from the layout
GTOL, TFILT = 1.03, 0.5e-6                  # corners only: divider and reference gain error, delay of a filter at the ADC pin

# --- Pass criteria, fixed 2026-12-28 before the first run ----------------------
SPEC = dict(
    dc_err=0.01,                            # output within 1 %
    ripple=0.01,                            # output ripple, peak to peak, fraction of the output
    pm_nom=50.0, pm_corner=45.0, gm=10.0,   # degrees, degrees, dB
    step_dev=0.05,                          # deviation on a half-to-full load step, fraction of the output
    step_settle=500e-6,                     # back inside 1 %
    line_dev=0.03,                          # deviation on an 18 V -> 28 V input step
    ramp_over=0.02,                         # overshoot after a 3.3 -> 12 V ramp in 10 ms
    vds=48.0,                               # MOSFET spike: 80 % of the 60 V rating
    ishort=25.0,                            # A into a shorted output: the SiR186LDP avalanche current rating
    ibulk=0.45,                             # A rms, ripple rating of the input electrolytic
    vsup=40.0,                              # V, maximum operating input of the NEX40400 supply chip
    vbridge=48.0,                           # V at the bridge while plugging in; added after an independent review
    fuse=0.25,                              # plug-in surge as a fraction of the fuse's melting I2t (rule of thumb)
    zin=0.33,                               # input filter impedance / converter input resistance (10 dB apart);
                                            # added with the filter inductor, before its first run
    agree=0.05,                             # crossover: ngspice vs Python
)
FUSE_I2T = 8.7                              # A2s, Schurter UST 1206 7 A datasheet


def points():
    return list(itertools.product(VINS, VOUTS))


def duty(vin, vout, i):
    return (vout + i * RS) / vin


def plant(f, rload, vin=VIN, vout=VOUT, l=L, cb=CB, cc=None, rb=RB):
    """Averaged duty-to-output transfer function."""
    cc = cer(vout, NCO) if cc is None else cc
    s = 2j * np.pi * np.asarray(f, float)
    zo = 1 / (1 / rload + 1 / (rb + 1 / (s * cb)) + 1 / (RC1 / NCO + 1 / (s * cc)))
    return vin * zo / (zo + RS + s * l)


def comp_float(fz1, fz2, fp1, fp2, k):
    """Type 3 compensator k(1+s/wz1)(1+s/wz2)/(s(1+s/wp1)(1+s/wp2)), Tustin -> b, a.

    a is in FMAC form: y[n] = sum b x[n-i] + sum a y[n-1-j].
    """
    w = 2 * np.pi
    num = k * np.polymul([1 / (w * fz1), 1], [1 / (w * fz2), 1])
    den = np.polymul([1, 0], np.polymul([1 / (w * fp1), 1], [1 / (w * fp2), 1]))
    b, a = bilinear(num, den, 1 / TC)
    return b, -a[1:]


def quantize(b, a):
    """Round to q1.15 with a shared 2^r gain, keeping sum(a) exactly 1.

    If sum(a) is not exactly 1 the integrator leaks and the output has a DC error.
    """
    r = int(np.ceil(np.log2(max(np.abs(b).max(), np.abs(a).max()) / (32767 / 32768))))
    assert 0 <= r <= 7, "gain does not fit the FMAC"
    q = 32768 / 2 ** r
    bi, ai = np.round(b * q).astype(int), np.round(a * q).astype(int)
    ai[0] += int(q) - ai.sum()
    return bi, ai, r


def comp(f, b, a):
    z1 = np.exp(-2j * np.pi * np.asarray(f, float) * TC)
    return sum(v * z1 ** i for i, v in enumerate(b)) / (1 - sum(v * z1 ** (i + 1) for i, v in enumerate(a)))


# The FMAC output code is the HRTIM compare value: duty = code / PER_HRTIM.
KPWM = 32768 / PER_HRTIM


def delay(vin=VIN, vout=VOUT):
    """ADC sample -> first PWM edge it controls. The same duty is used again one period later."""
    return TLOAD + vout / vin * TS


def loop(f, b, a, vin=VIN, vout=VOUT, i=None, **kw):
    """Loop gain. The firmware multiplies the duty by VIN/vin (input feedforward)."""
    i = imax(vout) if i is None else i
    s = 2j * np.pi * np.asarray(f, float)
    hold = (1 + np.exp(-s * TS)) / 2
    return (comp(f, b, a) * KPWM * VIN / vin * plant(f, vout / i, vin, vout, **kw)
            * HDIV / VREF * np.exp(-s * delay(vin, vout)) * hold)


def margins(f, t):
    """Crossover (Hz), phase margin (deg), gain margin (dB) from a swept loop gain."""
    f = np.asarray(f, float)
    mag, ph = 20 * np.log10(np.abs(t)), np.degrees(np.unwrap(np.angle(t)))
    ph -= 360 * np.round((ph[0] + 90) / 360)
    i = np.where((mag[:-1] > 0) & (mag[1:] <= 0))[0][-1]
    u = mag[i] / (mag[i] - mag[i + 1])
    fc = f[i] * (f[i + 1] / f[i]) ** u
    pm = 180 + ph[i] + u * (ph[i + 1] - ph[i])
    j = np.where((ph[:-1] > -180) & (ph[1:] <= -180))[0]
    gm = -max(np.interp(-180, [ph[k + 1], ph[k]], [mag[k + 1], mag[k]]) for k in j) if len(j) else np.inf
    return fc, pm, gm


# Zeros around the LC resonance, poles above the crossover. 10 kHz was the first try: with part tolerances
# it left almost no phase margin, because sampling, computing and the PWM together take 6 to 9 us.
FC = 4.2e3
F0 = 1 / (2 * np.pi * np.sqrt(L * (CB + cer(VOUT, NCO))))
PZ = dict(fz1=0.25 * F0, fz2=0.9 * F0, fp1=60e3, fp2=60e3)
_unit = lambda k: abs(loop(FC, *comp_float(**PZ, k=k)))
K = brentq(lambda k: _unit(k) - 1, 1, 1e6)
B, A = comp_float(**PZ, k=K)
BQ, AQ, R = quantize(B, A)
BF, AF = BQ * 2.0 ** R / 32768, AQ * 2.0 ** R / 32768      # what the FMAC really runs


def corners():
    """Margins over input, output, load and part tolerance (ESR x0.5 to x1.5 for temperature and age)."""
    f = np.logspace(2, np.log10(0.49 / TC), 1500)
    for (vi, vo), i, kl, kb, kc, ke in itertools.product(
            points(), (0.05, 0.5, 1), (0.75, 1, 1.2), (0.8, 1, 1.2), (0.7, 1.1), (0.5, 1, 1.5)):
        load = max(0.05, i * imax(vo))
        t = loop(f, BF, AF, vi, vo, load, l=L * kl, cb=CB * kb, cc=cer(vo, NCO) * kc, rb=RB * ke)
        yield (margins(f, GTOL * np.exp(-2j * np.pi * f * TFILT) * t),
               (vi, vo, load, kl, kb, kc, ke))


if __name__ == "__main__":
    f = np.logspace(2, np.log10(0.49 / TC), 4000)
    print(f"LC resonance {F0:.0f} Hz, ESR zero {1/(2*np.pi*RB*CB):.0f} Hz")
    for vi, vo in points():
        di = (vi - vo) * vo / vi * TS / L
        print(f"{vi:.0f} V -> {vo} V: duty {vo/vi:.2f}, inductor ripple {di:.2f} A, peak {imax(vo)+di/2:.2f} A, "
              "fc/PM/GM %.0f Hz %.1f deg %.1f dB" % margins(f, loop(f, BF, AF, vi, vo)))
    print(f"ADC step {VREF/4096/HDIV*1e3:.2f} mV at the output, PWM step {max(VINS)/PER_HRTIM*1e3:.2f} mV")
    print("q1.15 b", BQ.tolist(), "a", AQ.tolist(), "R", R, "sum(a)*2^R/32768 =", AF.sum())
    w = list(corners())
    m, g = min(w, key=lambda r: r[0][1]), min(w, key=lambda r: r[0][2])
    print(len(w), "corners: worst PM %.1f" % m[0][1], m[1], "worst GM %.1f" % g[0][2], g[1])
