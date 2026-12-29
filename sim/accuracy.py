"""Output-voltage and overcurrent-trip error, from datasheet limits. Worst = every error at its limit in the same direction."""
from math import sqrt
import design as d

DT = 50                                     # K, chip and dividers warming up from 25 C (assumption)
LOOP = 0.29                                 # %, worst DC error of the control loop, from run_sims.py
LSB = d.VREF / 4096


def total(e):
    return sum(e.values()), sqrt(sum(x * x for x in e.values()))


def output(vout, ref, tref, calibrated=False):
    """Errors in % of the output. ref: reference error at 25 C, tref: its drift in ppm/K."""
    lsb = 100 * LSB / d.HDIV / vout         # one ADC step in % of the output
    e = {"reference drift": tref * DT / 1e4, "reference ageing, 1000 ppm": 0.1, "divider drift, 25 ppm/K each": 0.8 * 50 * DT / 1e4, "control loop": LOOP}
    if calibrated:                          # gain and offset measured once per board: only curvature is left
        return e | {"ADC curvature, 4.4 LSB": 4.4 * lsb}
    return e | {"reference at 25 C": ref, "reference line and load": 0.04 + 0.11, "divider 0.1 % parts": 0.8 * 0.2, "ADC total error, 8.4 LSB": 8.4 * lsb}


def trip():
    """Errors in A at the 16 A trip."""
    g, i = d.GSENSE, d.OCP
    return {"shunt 1 %": 0.01 * i, "shunt drift, 75 ppm/K": 75e-6 * DT * i, "amplifier gain 0.3 %, 25 ppm/K": (0.003 + 25e-6 * DT) * i,
            "amplifier offset 1.1 mV": 1.1e-3 / 5e-3, "0.5 V offset divider, 3 % supply, 1 % parts": 0.5 * (0.03 + 0.017) / g,
            "DAC3, 5 LSB (DAC1 would be 30)": 5 * LSB / g, "comparator offset 9 mV": 9e-3 / g, "reference, with line, load and ageing": (0.0014 + 100e-6 * DT + 0.0025) * 2.1 / g}


if __name__ == "__main__":
    # Line: 2000 ppm/V over 0.2 V. Load: 500 ppm/mA at 2.2 mA. ADC: Table 69, one ADC running; no maximum is given for two.
    # AMS1117-3.3: 3.201-3.399 V over temperature. VREFBUF: 2.896-2.904 V at 25 C, 50 + 50 ppm/K (DS12288, Tables 20 and 78).
    cases = (("3.3 V regulator as reference (first drawing)", 3.0, 0, False), ("VREFBUF", 0.14, 100, False),
             ("VREFBUF, board calibrated once", 0.14, 100, True))
    print("Output error in %, worst / likely (root of the sum of squares)")
    for name, ref, tref, cal in cases:
        print(f"  {name:45s}" + "   ".join("%4.1f V: %.1f / %.1f" % (v, *total(output(v, ref, tref, cal))) for v in (3.3, 5.0, 12.0)))
    w, r = total(trip())
    print(f"Overcurrent trip at {d.OCP:.0f} A: worst +/-{w:.2f} A ({w / d.OCP * 100:.1f} %), likely +/-{r:.2f} A; simulations use {d.OCP_TOL * 100:.0f} %")
    assert w / d.OCP <= d.OCP_TOL
