#!/usr/bin/env python3
"""Runs the firmware's own control.c, supply.c and console.c on the PC against a simulated power stage.

    python3 firmware/test/test_firmware.py        about half a minute

The power stage is in fake_hw.c. hw.c, the part that touches the chip, does not run here: only its ADC settings are read.
"""
import ctypes as ct
import re
import subprocess
import sys
import traceback
from concurrent.futures import ProcessPoolExecutor
from math import exp
from pathlib import Path

import numpy as np

FW = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path[:0] = [str(FW.parent / "sim"), str(FW / "tools")]
import cycle_sim as cs
import design as d
import gen_params

LIB = FW / "build/sil.so"
D = ct.c_double


class Plant(ct.Structure):
    _fields_ = [(n, D) for n in "l r cb rb cc rc cin vsrc rsrc sinks gload iload vdiv_gain vdiv_offset izero noise "
                                "temp_code ref_ppt rail_mv adc_stopped unplugged".split()]


class State(ct.Structure):
    _fields_ = [(n, D) for n in "il vb vc vin vout ilpk ilmin vpk vinpk t ovlow".split()]


class Comp(ct.Structure):
    _fields_ = [("e", ct.c_int32 * 4), ("y", ct.c_int32 * 3)]


class Loop(ct.Structure):
    _fields_ = [("comp", Comp)] + [(n, ct.c_int32) for n in "mode ref_q8 target_q8 duty open_duty vin_lo vin_hi vin_bad runaway".split()]


def build():
    LIB.parent.mkdir(exist_ok=True)
    subprocess.run(["gcc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-O2", "-fsanitize=undefined", "-fsanitize-undefined-trap-on-error",
                    "-shared", "-fPIC", "-o", str(LIB)] + [str(FW / f) for f in ("test/fake_hw.c", "src/control.c", "src/supply.c", "src/console.c")]
                   + ["-lm"], check=True)


def ntc(t):
    r = 10e3 * exp(3434 * (1 / (t + 273.15) - 1 / 298.15))
    return 3.3 * r / (r + 10e3) / d.VREF * 4096


class Board:
    """A powered board: type commands, let time pass, look at what happened."""

    def __init__(self, vin=24.0, vout0=0.0, temp=30, **kw):
        self.c = ct.CDLL(str(LIB))
        self.p, self.s = Plant.in_dll(self.c, "plant"), State.in_dll(self.c, "st")
        v = dict(l=d.L, r=d.RS, cb=d.CB, rb=d.RB, cc=d.cer(5.0, d.NCO), rc=d.RC1 / d.NCO, cin=d.CBULK + d.cer(vin, d.NCI), vsrc=vin, rsrc=0.1,
                 sinks=0, gload=1e-4, iload=0, vdiv_gain=1, vdiv_offset=0, izero=0.5, noise=d.ADC_NOISE, temp_code=ntc(temp), ref_ppt=1000,
                 rail_mv=3300, adc_stopped=0, unplugged=0)
        for k, x in (v | kw).items():
            setattr(self.p, k, x)
        self.c.power_up()
        self.s.vb = self.s.vc = self.s.vout = vout0
        self.s.vin = vin
        self.run(100)
        self.c.clear_text()

    def run(self, ms):
        self.c.run_steps(round(ms * 125))

    def cmd(self, s, ms=0.0):
        self.c.clear_text()
        for ch in s + "\r":
            self.c.console_char(ct.c_char(ch.encode()))
        if ms:
            self.run(ms)
        return self.text()

    def text(self):
        return ct.string_at(ct.addressof((ct.c_char * 65536).in_dll(self.c, "text"))).decode()

    def type(self, s):
        """Through the serial port, as a person or a script would send it."""
        self.c.type_text(s.encode())

    def num(self, name):
        return ct.c_int.in_dll(self.c, name).value

    def limits(self):
        """Hardware trip points now: output volts and amps."""
        v, i = (ct.c_int32 * 2).in_dll(self.c, "trip_codes")
        return v * d.VREF / 4096 / d.HDIV, (i * d.VREF / 4096 - self.p.izero) / 0.1

    def state(self):
        return self.cmd("status").split()[0]

    def on(self, mv, ms=120):
        self.cmd(f"set {mv}")
        self.c.clear_peaks()
        return self.cmd("on", ms)

    def outputs(self):
        return ct.c_int.in_dll(self.c, "outputs").value

    def mean(self, ms=4):
        v = []
        for _ in range(int(ms * 25)):
            self.c.run_steps(5)
            v.append(self.s.vout)
        return float(np.mean(v))


def trip_name(b):
    return " ".join(re.findall(r"trips: (.+)", b.cmd("status")))


# ------------------------------------------------------------------ tests: each returns a list of (name, passed, detail)

def t_params():
    return [("design_params.h matches sim/design.py", gen_params.OUT.read_text() == gen_params.render(), "")]


def t_compensator():
    lib = ct.CDLL(str(LIB))
    rng = np.random.default_rng(1)
    b, a, c, e, y, worst = d.BF, d.AF, Comp(), [0] * 4, [9000.0] * 3, 0
    lib.comp_init(ct.byref(c), 9000 * 256)
    for err in np.concatenate([rng.uniform(-50, 50, 60000), rng.uniform(-4095, 4095, 60000)]):
        q = int(err * 256)
        e = [q / 256 * 8] + e[:3]
        y = [min(17408.0, max(652.0, float(np.dot(b, e) + np.dot(a, y))))] + y[:2]
        worst = max(worst, abs(lib.comp_step(ct.byref(c), q, 652 * 256, 17408 * 256) / 256 - y[0]))
    out = [("compensator equals the designed filter", worst < 1, f"off by {worst:.3f} of 21760 counts at most")]
    lo = Loop(mode=1, vin_hi=4095)
    lo.target_q8 = 3390 * 256
    duty = [lib.loop_step(ct.byref(lo), *map(int, r)) for r in rng.integers(0, 4096, (150000, 2))]
    out.append(("duty stays inside its limits for any ADC codes", min(duty) >= 652 and max(duty) <= 17408, f"{min(duty)} to {max(duty)}"))
    worst = 0
    for vi, vo in d.points():
        got = lib.duty_matching(cs.adc(vo * d.HDIV), cs.adc(vi * d.HVIN)) / d.PER_HRTIM - 0.025
        worst = max(worst, abs(got - vo / vi))
    out.append(("starting duty matches the output voltage", worst < 0.003, f"off by {worst:.4f} at most"))
    out.append(("starting duty with nothing connected", lib.duty_matching(0, 0) == lib.duty_matching(30, 2) == 652 and lib.duty_matching(4095, 100) == 17408, ""))
    return out


def t_start(vi, vo, full):
    b = Board(vi, iload=d.imax(vo) if full else 0)
    b.on(round(vo * 1000))
    m, st = b.mean(), b.state()
    over = b.s.vpk / vo - 1
    ok = st == "ON" and abs(m / vo - 1) < 0.01 and over < 0.03 and b.s.ilpk < 14.9
    return [(f"soft start {vi:.0f} V to {vo} V, {'full' if full else 'no'} load", ok,
             f"{st}, {m:.3f} V, peak {over * 100:+.1f} %, {b.s.ilpk:.1f} A")]


def t_steps():
    out = []
    b = Board(28, iload=5)
    b.on(3300)
    b.c.clear_peaks(); b.p.iload = 10; b.run(5)
    dip = 1 - b.s.ovlow / 3.3
    b.c.clear_peaks(); b.p.iload = 5; b.run(5)
    rise = b.s.vpk / 3.3 - 1
    out.append(("load step 5 to 10 A and back at 3.3 V", max(dip, rise) < 0.05 and b.state() == "ON", f"-{dip * 100:.1f} % +{rise * 100:.1f} %"))
    b = Board(18, iload=5, rsrc=0.02)
    b.on(12000)
    b.c.clear_peaks(); b.p.vsrc = 28; b.run(10)
    dev = max(b.s.vpk / 12 - 1, 1 - b.s.ovlow / 12)
    out.append(("input step 18 to 28 V at 12 V out", dev < 0.03 and b.state() == "ON", f"{dev * 100:.1f} %"))
    return out


def t_down():
    b = Board(28, sinks=0)
    b.on(12000)
    b.c.clear_peaks()
    b.cmd("set 3300", 900)
    m, st = b.mean(), b.state()
    return [("12 V to 3.3 V, no load, supply cannot take energy back", st == "ON" and abs(m - 3.3) < 0.033 and b.s.vinpk < 30,
             f"{st}, input peaks at {b.s.vinpk:.1f} V, {b.s.ilmin:.1f} A lowest")]


def t_prebias():
    b = Board(24, vout0=10.0)
    b.on(5000, 700)
    m, st, low = b.mean(), b.state(), b.s.ilmin
    a = Board(24, vout0=4.0)
    a.on(5000)
    return [("start with 10 V already on the output, set to 5 V", st == "ON" and abs(m - 5) < 0.05 and low > -4 and b.s.vinpk < 30,
             f"{st}, {low:.1f} A lowest, input {b.s.vinpk:.1f} V"),
            ("start with 4 V already on the output, set to 5 V", a.state() == "ON" and a.s.ovlow > 3.8, f"never below {a.s.ovlow:.2f} V")]


def t_short():
    out = []
    for vi, mv in ((28, 3300), (24, 12000), (28, 12000)):
        b = Board(vi, iload=2)
        b.on(mv)
        b.c.clear_peaks(); b.p.gload = 1 / 5e-3; b.run(3)
        out.append((f"short circuit at {mv / 1000} V from {vi} V", "overcurrent" in trip_name(b) and not b.outputs() and b.s.ilpk < 25,
                    f"{b.s.ilpk:.1f} A peak, {trip_name(b)}"))
    r = b.cmd("on", 5)
    out.append(("stays off after a fault until 'off'", "refused" in r and not b.outputs(), ""))
    b.p.gload = 1e-4
    b.cmd("off", 200)
    b.cmd("on", 120)
    out.append(("starts again after 'off'", b.state() == "ON", b.state()))
    b = Board(24)
    b.p.gload = 1 / 5e-3
    b.on(5000, 60)
    out.append(("start into a short", not b.outputs() and b.s.ilpk < 25, f"{b.s.ilpk:.1f} A peak, {trip_name(b)}"))
    return out


def t_overload():
    b = Board(24, iload=10)
    b.on(5000)
    full, i_read = b.state(), None
    i_read = float(re.search(r"I ([\d.]+) A", b.cmd("status")).group(1))
    b.p.iload = 11.8; b.run(30); early = b.outputs(); b.run(50)
    out = [("10 A is allowed", full == "ON", full), ("current reading at 10 A", abs(i_read - 10) < 0.4, f"{i_read} A"),
           ("11.8 A is stopped after 50 ms", early and "overload" in trip_name(b) and not b.outputs(), trip_name(b))]
    b = Board(24, iload=5)
    b.on(12000)
    a = b.state()
    b.p.iload = 6.2; b.run(80)
    return out + [("60 W limit at 12 V: 5 A allowed, 6.2 A stopped", a == "ON" and "overload" in trip_name(b), trip_name(b))]


def t_input():
    out = []
    for v, word in ((0, "in"), (16, "in"), (31, "in")):
        b = Board(v)
        r = b.on(5000, 20)
        out.append((f"refuses to start at {v} V in", "refused: input-out-of-range" in r and not b.outputs(), r.split("\n")[0].strip()))
    for name, change in (("input dips to 14 V", dict(vsrc=14.0)), ("input rises to 33 V", dict(vsrc=33.0)), ("input unplugged", dict(unplugged=1))):
        b = Board(24, iload=2, rsrc=0.02)
        b.on(5000)
        for k, x in change.items():
            setattr(b.p, k, x)
        b.run(40)
        out.append((name + " while running", "input-out-of-range" in trip_name(b) and not b.outputs(), trip_name(b)))
    return out


def t_sensors():
    out = []
    for name, kw, word in (("temperature sensor open", dict(temp_code=4095), "sensor"), ("temperature sensor shorted", dict(temp_code=2), "sensor"),
                           ("too hot", dict(temp_code=ntc(98)), "too-hot"), ("current amplifier dead (0 V)", dict(izero=0.0), "sensor"),
                           ("current amplifier stuck high", dict(izero=2.8), "sensor"), ("reference 14 % high", dict(ref_ppt=1138), "reference"),
                           ("reference missing", dict(ref_ppt=0.001), "reference")):
        b = Board(24, **kw)
        r = b.on(5000, 20)
        out.append((f"refuses to start: {name}", "refused" in r and word in r and not b.outputs(), r.split("\n")[0].strip()))
    b = Board(24, iload=5, temp=60)
    b.on(5000)
    b.p.temp_code = ntc(97); b.run(5)
    hot = trip_name(b)
    b.cmd("off"); b.p.temp_code = ntc(88); b.run(100)
    r1 = b.cmd("on", 10)
    b.p.temp_code = ntc(75); b.run(100)
    b.cmd("on", 150)
    out.append(("over-temperature: stops, waits until below 80 C", "too-hot" in hot and "refused" in r1 and b.state() == "ON", f"{hot}; {r1.split(chr(10))[0].strip()}"))
    b = Board(24)
    b.p.temp_code = ntc(85)
    t = [int(re.search(r"(-?\d+) C", (setattr(b.p, "temp_code", ntc(x)), b.run(2), b.cmd("status"))[2]).group(1)) - x for x in (0, 25, 47, 85, 110)]
    out.append(("temperature reading, 0 to 110 C", max(map(abs, t)) <= 1, f"errors {t} C"))
    t = []
    for x in (25, 60, 95):                                           # the sensor hangs on the 3.3 V rail, here 5 % low
        b = Board(24, rail_mv=3135, temp_code=ntc(x) * 0.95)
        t.append(int(re.search(r"(-?\d+) C", b.cmd("status")).group(1)) - x)
    out.append(("temperature reading with the 3.3 V rail 5 % low", max(map(abs, t)) <= 1, f"errors {t} C"))
    b = Board(24, iload=1)
    b.on(5000)
    b.p.adc_stopped = 1; b.run(5)
    out.append(("ADC stops while running", not b.outputs() and "adc" in trip_name(b), trip_name(b)))
    return out


def t_divider():
    """The output divider breaks. The loop then sees a wrong voltage and must not drive the output up."""
    out = []
    b = Board(28, iload=0.5)
    b.on(12000)
    b.p.vdiv_gain = 0.0; b.run(5)
    out.append(("output reading lost at 12 V", not b.outputs() and b.s.vpk < 16, f"output peaks at {b.s.vpk:.1f} V, {trip_name(b)}"))
    b = Board(28, iload=0.5)
    b.on(3300)
    b.p.vdiv_gain = 0.0; b.run(5)
    out.append(("output reading lost at 3.3 V", not b.outputs() and b.s.vpk < 10, f"output peaks at {b.s.vpk:.1f} V, {trip_name(b)}"))
    b = Board(28, vdiv_gain=0.0)
    b.on(12000)
    out.append(("start with no output reading at all", not b.outputs() and b.s.vpk < 10, f"output peaks at {b.s.vpk:.1f} V, {trip_name(b)}"))
    b = Board(24, iload=0.5)
    b.on(5000)
    b.p.vdiv_gain = 5.0; b.run(3)
    out.append(("output reading jumps high", not b.outputs() and "overvoltage" in trip_name(b), trip_name(b)))
    b = Board(24, iload=1)
    b.on(12000)
    b.p.iload = -25.0
    while b.outputs() and b.s.vpk < 20:
        b.c.run_steps(1)
    v = b.s.vpk; b.run(2)
    out.append(("output pushed up from outside", v < 15 and "overvoltage" in trip_name(b), f"stops at {v:.1f} V, {trip_name(b)}"))
    return out


def t_calibration():
    b = Board(24, iload=1, vdiv_gain=1.008, vdiv_offset=0.02)
    b.c.erase_flash()
    b.on(3300); e0 = b.mean() / 3.3 - 1
    r1 = b.cmd(f"cal low {round(b.mean() * 1000)}")
    b.cmd("set 12000", 150)
    r2 = b.cmd(f"cal high {round(b.mean() * 1000)}")
    b.run(50)
    e12 = b.mean() / 12 - 1
    b.cmd("set 3300", 900); e3 = b.mean() / 3.3 - 1
    out = [("two-point calibration removes a 0.8 % divider error", abs(e3) < 0.002 and abs(e12) < 0.002 and "done" in r2,
            f"3.3 V: {e0 * 100:+.2f} % before, {e3 * 100:+.2f} % after; 12 V {e12 * 100:+.2f} %")]
    no = b.cmd("cal save"); b.cmd("off", 100); yes = b.cmd("cal save")
    b.c.power_up(); b.run(100)
    out.append(("calibration is saved only while off, and loaded at power-up", "switch off" in no and "saved" in yes and "gain 0 ppm" not in b.cmd("info"), ""))
    b.on(3300); b.cmd("cal low 3300"); b.cmd("set 12000", 150)
    g = b.cmd("info").split("gain")[1].split(",")[0]
    r = b.cmd("cal high 11400")
    out.append(("a wrong meter reading is refused", "refused" in r and g == b.cmd("info").split("gain")[1].split(",")[0], r.split(":")[0]))
    b.c.erase_flash()
    return out


def t_bench():
    b = Board(0.0)
    r0 = b.cmd("open 200", 5)
    b.cmd("bench 1")
    b.cmd("open 200", 60)
    out = [("fixed duty only in bench mode", "only in bench" in r0, ""), ("gate signals can be tested without input power", b.outputs() == 1, b.state())]
    b.p.vsrc = 24.0; b.run(5)
    out.append(("plugging in power during that test stops it", not b.outputs() and abs(b.s.ilpk) < 9, f"{trip_name(b)}, {b.s.ilpk:.1f} A"))
    b = Board(12, iload=2.5)
    b.cmd("bench 1"); b.cmd("set 5000"); b.cmd("open 250", 400)
    v = b.mean()
    out.append(("fixed 25 % duty from 12 V, 2.5 A", b.state() == "OPEN-LOOP" and abs(v - 3) < 0.15 and b.s.ilpk < 6, f"{v:.2f} V, {b.s.ilpk:.1f} A peak"))
    b.p.iload = 3.6; b.run(80)
    out.append(("bench current limit", not b.outputs(), trip_name(b)))
    b = Board(12, gload=1 / 5)
    b.cmd("bench 1")
    b.on(5000)
    out.append(("closed loop at 12 V in, bench mode", b.state() == "ON" and abs(b.mean() - 5) < 0.05, b.state()))
    return out


def t_console():
    out = []
    b = Board(24)
    bad = ["set 13000", "set 3299", "set -5", "set", "set 5000x", "set 99999999999999", "open 501", "dac 3 vout", "cal low abc", "bench 2"]
    b.cmd("set 5000")
    for s in bad:
        b.cmd(s)
    out.append(("bad numbers change nothing", " 5.000 V" in b.cmd("status").split("in ")[0], ""))
    r = b.cmd("on" + " " * 60 + "x")
    out.append(("a line that is too long is dropped", "too long" in r and not b.outputs(), ""))
    b.cmd("set 60\x1800")
    b.cmd("set 6000" + " " * 60 + "\x7f" * 60)
    out.append(("a line with lost characters is dropped", " 5.000 V" in b.cmd("status").split("in ")[0], ""))
    rng = np.random.default_rng(5)
    words = "on off set open bench cal low high save dac log watch 1 0 5000 12000 status info \x00 \x7f % %n %s -1 vout".split(" ")
    b.on(5000)
    for _ in range(3000):
        b.cmd(" ".join(rng.choice(words, rng.integers(1, 5))))
        b.c.run_steps(int(rng.integers(0, 60)))
    b.cmd("off"); b.cmd("bench 0"); b.cmd("cal reset"); b.cmd("watch 0"); b.run(200)
    b.on(5000)
    out.append(("3000 random command lines, then it still works", b.state() == "ON" and abs(b.mean() - 5) < 0.05, b.state()))
    b.p.gload = 1 / 5e-3; b.run(2)
    b.cmd("log"); b.run(900)
    rows = [list(map(int, x.split(","))) for x in b.text().split("\r\n")[1:] if x.count(",") == 4]
    ok = len(rows) == 256 and abs(rows[50][1] - 5000) < 100 and max(r[2] for r in rows) > 9000
    out.append(("the log shows the last 256 steps before a short", ok, f"{len(rows)} rows, current up to {max(r[2] for r in rows) / 1000:.1f} A"))
    info = b.cmd("info")
    out.append(("info shows the last shutdown", "last shutdown" in info and "overcurrent" in info, ""))
    led = []
    for _ in range(4000):
        b.c.run_steps(125)
        led.append(ct.c_int.in_dll(b.c, "led_fault").value)
    n = sum(1 for i in range(1600 * 2) if led[i] < led[i + 1])
    out.append(("fault LED blinks once per pause for overcurrent", n == 2, f"{n} blinks in 3.2 s"))
    return out


def t_timing():
    h = dict(re.findall(r"#define (LOOP_\w+|DUTY_MAX|DEADTIME_COUNTS|PWM_PERIOD) +(\d+)", gen_params.OUT.read_text()))
    h = {k: int(v) for k, v in h.items()}
    # ADC clock, order and sampling times as hw.c really sets them. One conversion takes 12.5 clocks after sampling.
    src = (FW / "src/hw.c").read_text()
    adc = int(re.search(r"define SYSCLK +(\d+)u", src).group(1)) / int(re.search(r"LL_ADC_CLOCK_SYNC_PCLK_DIV(\d)", src).group(1))
    ts = {(a, c): int(x) + 0.5 for a, c, x in re.findall(r"SamplingTime\(ADC(\d), LL_ADC_CHANNEL_(\d), LL_ADC_SAMPLINGTIME_(\d+)CYCLES_5", src)}
    order = {(a, r): c for a, r, c in re.findall(r"INJ_SetSequencerRanks\(ADC(\d), LL_ADC_INJ_RANK_(\d), LL_ADC_CHANNEL_(\d)", src)}
    t_vo, t_vin, t_il = ts["1", order["1", "1"]], ts["2", order["2", "1"]], ts["2", order["2", "2"]]
    clk, per = h["PWM_PERIOD"] * d.FSW / adc, h["PWM_PERIOD"]
    held = h["LOOP_SAMPLE"] + (2.125 + t_vo) * clk
    il_held = h["LOOP_SAMPLE_VIN"] + (2.125 + t_vin + 12.5 + t_il) * clk
    return [("the ADC reads the right pins in the right order", (order["1", "1"], order["2", "1"], order["2", "2"], order["2", "3"]) == ("2", "1", "4", "6"), ""),
            ("output voltage is held where the loop design assumes it", abs(held / per - d.SAMPLE) < 0.005 and abs(held - h["LOOP_HELD"]) < clk,
             f"{held / per:.3f} of the period"),
            ("current is held at the same moment", abs(held - il_held) < clk, f"{abs(held - il_held) / per * 4000:.0f} ns apart"),
            ("conversion ends before the high side switches on again", held + 12.5 * clk < per, f"{(per - held - 12.5 * clk) / per * 4000:.0f} ns to spare"),
            ("sampling starts after the longest on-time", h["LOOP_SAMPLE"] + 2.125 * clk > h["DUTY_MAX"], ""),
            ("both triggers fall on the same ADC clock edge", h["LOOP_SAMPLE"] % 128 == h["LOOP_SAMPLE_VIN"] % 128 == 0, "")]


def t_limits():
    out = []
    for mv, want in ((5000, 6.5), (3300, 4.46), (12000, 13.9)):
        b = Board(24)
        b.on(mv, 200)
        v, i = b.limits()
        out.append((f"overvoltage limit at {mv / 1000} V", abs(v - want) < 0.1, f"{v:.2f} V"))
    b = Board(24, izero=0.53)                                        # amplifier offset: 0.3 A
    b.run(200); b.on(5000)
    out.append(("overcurrent limit follows the measured zero", abs(b.limits()[1] - 16) < 0.05, f"{b.limits()[1]:.2f} A"))
    b.cmd("off"); b.cmd("bench 1"); b.run(100)
    out.append(("overcurrent limit in bench mode", abs(b.limits()[1] - 6) < 0.05, f"{b.limits()[1]:.2f} A"))
    t = []
    for k in range(1, 12):                                           # stop at different points of the ripple
        b = Board(24, izero=0.53)
        b.c.run_steps(21 * k); b.on(5000); b.cmd("off"); b.run(300)
        t.append(b.limits()[1])
    out.append(("the zero is learned again after every stop", max(t) - min(t) < 0.03, f"limit {min(t):.2f} to {max(t):.2f} A"))
    return out


def t_shutdown():
    out = []
    b = Board(24, iload=1)
    b.on(5000)
    out.append(("gate driver gets time to wake up before the PWM starts", b.num("driver_steps") >= 200, f"{b.num('driver_steps') * 8 / 1000:.1f} ms"))
    b.cmd("off", 2)
    out.append(("'off' also switches the gate driver off", not b.num("driver") and not b.outputs(), ""))
    for name, change, word in (("overload", dict(iload=11.8), "overload"), ("temperature sensor comes off", dict(temp_code=4095), "sensor"),
                               ("too hot", dict(temp_code=ntc(100)), "too-hot")):
        b = Board(24, iload=5)
        b.on(5000)
        for k, x in change.items():
            setattr(b.p, k, x)
        b.run(80)
        ok = word in trip_name(b) and not b.outputs() and not b.num("driver")
        b.cmd("log"); b.run(900)
        duty = [int(x.split(",")[4]) for x in b.text().split("\r\n")[1:] if x.count(",") == 4]
        out.append((f"{name}: stopped, driver off", ok, trip_name(b)))
        out.append((f"{name}: the log shows the running supply", len(duty) == 256 and min(duty[:200]) > 150, f"{len(duty)} rows, duty {min(duty[:200])} permille"))
    b = Board(24, iload=1)
    b.on(5000)
    b.c.outputs_die(); b.run(3)
    out.append(("outputs stopped without a reason", "FAULT" == b.state() and not b.num("driver"), trip_name(b)))
    b = Board(24)
    b.on(5000)
    r = b.cmd("off\ron", 100)
    out.append(("'on' straight after 'off' is refused, and works 0.1 s later", "try again" in r and "ON" in b.cmd("on", 1000) + b.state(), ""))
    b = Board(9.5, iload=1)
    b.cmd("bench 1")
    b.on(12000, 300)
    out.append(("12 V asked from 9.5 V: gives up", "not-following" in trip_name(b) and not b.outputs(), trip_name(b)))
    b = Board(24, vout0=14.3)
    r = b.cmd("on", 5)
    out.append(("refuses to start while the overvoltage comparator is on", r.startswith("refused") and "overvoltage" in r and not b.num("driver"), r.split("\n")[0].strip()))
    return out


def t_serial():
    out = []
    b = Board(24, iload=5)
    b.on(5000)
    b.type("help\rhelp\rinfo\rstatus\rlog\rhelp\rinfo\rhelp\rstatus\rinfo\r" * 3 + "log\r")
    b.run(4000)
    out.append(("a flood of commands does not disturb the output", b.state() == "ON" and not b.num("dropped") and abs(b.mean() - 5) < 0.05,
                f"{b.state()}, {b.num('dropped')} characters lost"))
    b.type("log\r"); b.run(20); b.type("off\r")
    n = 0
    while b.outputs() and n < 500:
        b.run(1); n += 1
    out.append(("'off' works during a log", n < 100, f"after {n} ms"))
    b = Board(24, iload=5)
    b.on(5000)
    b.type("log\r"); b.run(30)
    b.p.gload = 1 / 5e-3; b.run(1500)
    a = b.text()
    b.cmd("log"); b.run(900)
    il = [int(x.split(",")[2]) for x in b.text().split("\r\n")[1:] if x.count(",") == 4]
    out.append(("a fault during a log is announced and recorded", "SHUT DOWN: overcurrent" in a and len(il) == 256 and max(il) > 9000, f"{max(il) / 1000:.1f} A"))
    out.append(("the log ends at the shutdown, not later", max(il[-3:]) > 5000, f"last rows {il[-3:]} mA"))
    b = Board(24, iload=5)
    b.on(5000)
    b.c.clear_text()
    b.type("status\r" * 900); b.run(1500)
    a = b.text()
    b.run(200)
    out.append(("too much input at once: damaged lines are dropped, none is run", "characters lost: ignored" in a and "set <mV>" not in a and b.state() == "ON",
                f"{a.count('ignored')} dropped, {a.count('duty')} answered"))
    longest = 0
    for s in ("help", "info", "status", "nonsense", "cal", "on", "set 1"):
        longest = max(longest, len(b.cmd(s)))
        b.run(300)
    room = int(re.search(r"CONSOLE_ROOM (\d+)", (FW / "src/console.h").read_text()).group(1))
    out.append(("every reply fits the space kept free for it", longest < room, f"{longest} of {room}"))
    for ms in (3, 10, 40):
        b = Board(24, iload=5)
        b.on(5000)
        for _ in range(5):
            b.c.stall(ms)
        out.append((f"main loop held up for {ms} ms, five times", b.state() == "ON", b.state()))
    b = Board(24, iload=5)
    b.cmd("set 12000"); b.cmd("on", 10); b.c.stall(40); b.run(100)
    out.append(("held up for 40 ms during soft start", b.state() == "ON", b.state()))
    return out


def t_noise():
    b = Board(24, iload=10, noise=4.0)
    b.on(5000, 3000)
    return [("3 s at 10 A with noisy ADC readings: no false trip", b.state() == "ON", b.state())]


JOBS = [(t_params,), (t_compensator,), (t_steps,), (t_down,), (t_prebias,), (t_short,), (t_overload,), (t_input,), (t_sensors,), (t_divider,),
        (t_calibration,), (t_bench,), (t_console,), (t_noise,), (t_timing,), (t_limits,), (t_shutdown,), (t_serial,)] + [(t_start, vi, vo, f) for vi, vo in d.points() for f in (0, 1)]


def job(j):
    try:
        return j[0](*j[1:])
    except Exception:                                                # one broken test must not hide the others
        return [(j[0].__name__ + " stopped", False, traceback.format_exc(limit=-1).strip().replace("\n", " | "))]


if __name__ == "__main__":
    build()
    failed = total = 0
    with ProcessPoolExecutor(6) as ex:
        for res in ex.map(job, JOBS):
            for name, ok, detail in res:
                total += 1
                failed += not ok
                print("PASS " if ok else "FAIL ", name + (f": {detail}" if detail else ""))
    print(f"\n{total - failed}/{total} passed")
    sys.exit(bool(failed))
