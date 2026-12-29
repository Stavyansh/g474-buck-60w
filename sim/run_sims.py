"""Run every simulation in parallel, check it against the pass criteria, and write results/."""
import json, shutil, subprocess, sys, tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import design as d
import cycle_sim as cs

HERE = Path(__file__).parent
RES = HERE / "results"
RES.mkdir(exist_ok=True)
EXE = shutil.which("ngspice") or sys.exit("ngspice not found")
MU0 = 4e-7 * np.pi
BLUE, ORANGE, RED, GREY = "#1f6fb4", "#d9822b", "#b03030", "#777777"


def spice(netlist, vin=d.VIN, vout=d.VOUT, iout=None, files=None, **p):
    """Run one netlist in its own folder and return its data as columns."""
    iout = d.imax(vout) if iout is None else iout
    base = dict(VIN=vin, VOUT=vout, IOUT=iout, VNOM=d.VIN, TS=d.TS, TC=d.TC, L=d.L, RDS=d.RDS, RS=d.RS,
                CB=d.CB, RB=d.RB, CC=d.cer(vout, d.NCO), RC=d.RC1 / d.NCO, CCI=d.cer(vin, d.NCI), RCI=d.RC1 / d.NCI,
                CBULK=d.CBULK, RBULK=d.RBULK, CHK=d.cer(vin, 1), RHK=d.RC1, RCAB=50e-3, LCAB=1e-6, LF=d.LF, RF=d.RF, RDF=d.RDF, VTO=1.9, CJO=2.6e-9, TT=4e-9, PKG=1.0, RDAMP=50, TDEAD=d.TDEAD, LSN=d.LSN, HDIV=d.HDIV, VREF=d.VREF,
                KPWM=d.KPWM, DELAY=d.delay(vin, vout), DUTY=d.duty(vin, vout, iout), DMAX=d.DMAX,
                **{f"B{i}": v for i, v in enumerate(d.BF)}, **{f"A{i}": v for i, v in enumerate(d.AF)})
    base.update(p)
    with tempfile.TemporaryDirectory() as t:
        t = Path(t)
        for f in (netlist, "fet.inc", "dly.inc"):
            shutil.copy(HERE / f, t)
        (t / "params.inc").write_text("* generated\n" + "".join(f".param {k}={v:.12g}\n" for k, v in base.items()))
        for name, text in (files or {}).items():
            (t / name).write_text(text)
        r = subprocess.run([EXE, "-b", netlist], cwd=t, capture_output=True, text=True, timeout=40)
        log = r.stdout + r.stderr
        dat = t / netlist.replace(".cir", ".dat")
        if any(w in log for w in ("rror", "singular", "too small", "aborted")) or not dat.exists():
            raise RuntimeError(f"ngspice problem in {netlist} {p}:\n{log[-2500:]}")
        return np.loadtxt(dat).T


def mean(t, y):
    return np.sum((y[1:] + y[:-1]) / 2 * np.diff(t)) / (t[-1] - t[0])


def settle_time(t, v, t0, band, target):
    bad = np.where((np.abs(v - target) > band) & (t >= t0))[0]
    return max(0.0, t[bad[-1]] - t0) if len(bad) else 0.0


# --- jobs: each returns plain numbers or arrays --------------------------------
def job_stage(vi, vo, kesr=1.0):
    t, v, _, il, _, vin, _, ib = spice("power_stage.cir", vi, vo, RBULK=d.RBULK * kesr)
    k = t > t[-1] - 5 * d.TS                                    # whole periods only
    ac = ib[k] - mean(t[k], ib[k])
    return dict(vi=vi, vo=vo, ripple=np.ptp(v[k]), di=np.ptp(il[k]), ipk=il[k].max(), vavg=mean(t[k], v[k]),
                ibulk=np.sqrt(mean(t[k], ac ** 2)), vinpp=np.ptp(vin[k]))


def job_fet():
    t, vg, _, vd = spice("fet_check.cir")
    q = lambda lvl: np.interp(lvl, vg, t) * 10e-3 * 1e9         # nC at 10 mA
    return q(4.5), q(10.0)


# the MOSFET model and the wiring values are estimates, so each is also tried at a different value
VARIANTS = {"as estimated": {}, "half the recovery charge": dict(TT=2e-9), "30 % less output capacitance": dict(CJO=1.8e-9),
            "50 % more package inductance": dict(PKG=1.5), "less wiring damping": dict(RDAMP=500),
            "lowest gate threshold": dict(VTO=1.0), "highest gate threshold": dict(VTO=2.5),
            "all the bad ones at once": dict(VTO=1.0, PKG=1.5, CJO=1.8e-9, RDAMP=500)}


def job_spike(ll, rg, snub, var="as estimated"):
    rsn, csn = snub
    ton = d.duty(28, 5, 10) * d.TS
    text = (HERE / "bridge_spikes.cir").read_text()
    for step in ("0.2n", "0.1n", "0.05n"):                      # about 1 run in 100 needs a finer time step to converge
        try:
            t, vlo, _, vhi, _, vg, _, i = spice(
                "bridge_spikes.cir", 28.0, 5.0, files={"bridge_spikes.cir": text.replace("0 0.2n uic", f"0 {step} uic")},
                LLOOP=ll * 1e-9, RGH=rg, RSN=rsn, CSN=csn, TON=ton, VDRV=8.0, RUP=4.5, RDN=1.5, IUP=0.75, IDN=1.3, **VARIANTS[var])
            break
        except RuntimeError as e:
            err = e
    else:
        raise err
    k = t > 0.6e-6
    on = (t > 1.0e-6) & (t < 1.0e-6 + ton - 50e-9)
    e = np.sum(((vhi * i)[1:] + (vhi * i)[:-1]) / 2 * np.diff(t) * k[1:])   # high-side energy, one period
    return dict(ll=ll, rg=rg, snub=csn > 1e-12, vlo=vlo[k].max(), vhi=vhi[k].max(), kick=vg[on].max(), phs=e * d.FSW)


def flux_table(core):
    """Inductor current as a function of flux (in uWb), from the datasheet L vs. I chart."""
    ic, lc = map(np.array, d.SAT[core])
    i = np.linspace(0, 80, 161)
    l = np.interp(i, ic, lc)
    fl = np.concatenate([[0], np.cumsum((l[1:] + l[:-1]) / 2 * np.diff(i))])
    pts = np.concatenate([-fl[:0:-1], fl]), np.concatenate([-i[:0:-1], i])
    return pts


def job_short(core, vo):
    fl, i = flux_table(core)
    fl = fl * 0.8                                               # inductor at its lower tolerance limit
    i0 = d.imax(vo) - (28 - vo) * vo / 28 * d.TS / (0.8 * d.L) / 2
    tab = ",".join(f"{a:.6g},{b:.6g}" for a, b in zip(fl, i))
    bl = (f"Bfl 0 fl I = (v(sw)-v(a))*1u\nCfl fl 0 1p ic={np.interp(i0, i, fl):.6g}\nRfl fl 0 1T\n"
          f"Bim im 0 V = pwl(v(fl),{tab})\nBl sw a I = v(im)\n")
    t, il, _, _, _, qd = spice("overcurrent.cir", 28.0, vo, files={"bl.inc": bl}, I0=i0, BWSENSE=d.BWSENSE,
                               TRIP=d.OCP * (1 + d.OCP_TOL), TOFF=d.TOFF)
    if t[-1] < 29.9e-6 or qd[-1] < 0.2 or (qd[t < 8e-6] > 0.2).any():
        raise RuntimeError("short-circuit simulation stopped early, never tripped, or tripped before the short")
    return dict(core=core, vo=vo, ipk=il.max(), before=il[t < 8e-6].max(), t=t, il=il)


def job_plug(rtvs, bulk, cable):
    v = np.linspace(0, 90, 91)
    c = np.array([d.cer(x, d.NCI) for x in v])
    q = np.concatenate([[0], np.cumsum((c[1:] + c[:-1]) / 2)])
    # charge in uC against volts; the current is its slope
    tab = ",".join(f"{a:.6g},{b*1e6:.6g}" for a, b in zip(v, q))
    cer = f"Bq q0 0 V = pwl(v(in,ci),{tab})\nVq q0 q 0\nCq q 0 1u\nBci in ci I = i(Vq)\n"
    t, vin, _, i, _, vcer = spice("hotplug.cir", 28.0, files={"cer.inc": cer}, RFUSE=8.7e-3, VBR=34.4,
                         RTVS=rtvs or 1e9, CBULK=d.CBULK if bulk else 1e-7,
                         RCAB=cable[0], LCAB=cable[1])
    if t[-1] < 399e-6:
        raise RuntimeError("hot-plug simulation stopped early")
    return dict(vpk=vin.max(), vbr=vcer.max(), i2t=mean(t, i ** 2) * (t[-1] - t[0]), ipk=i.max(), t=t, v=vin)


def job_loop():
    m = spice("loop_ac.cir")
    return m[0], -(m[1] + 1j * m[2]) / (m[4] + 1j * m[5])


def job_corners():
    w = list(d.corners())
    return len(w), min(w, key=lambda r: r[0][1]), min(w, key=lambda r: r[0][2])


N, K0 = 500, 250


def job_step(vi, vo, kl, kc, a=0.5, b=1.0):
    i = d.imax(vo)
    vs, _, _, ip = cs.run(N, lambda k: vo / (i * (b if k >= K0 else a)), vin=vi, vref=vo, l=d.L * kl, cb=d.CB * kc)
    tc = (np.arange(N) - K0) * d.TC
    return dict(vi=vi, vo=vo, dev=np.abs(vs[K0:] - vo).max() / vo, settle=settle_time(tc, vs, 0, vo * 0.01, vo),
                ipk=ip.max(), v=vs, t=tc)


def job_step_spice():
    m = spice("loop_step.cir", I0=5.0, DI=5.0)
    return m[0], m[1]


def job_line(vo):
    vs = cs.run(700, vo / d.imax(vo), vin=lambda k: 28.0 if k >= 300 else 18.0, vref=vo)[0]
    return np.abs(vs[300:] - vo).max() / vo


def job_ramp():
    ref = lambda k: 3.3 + (12.0 - 3.3) * min(1.0, max(0.0, (k - 250) / 1250))      # 10 ms
    vs, _, _, ip = cs.run(2200, 12 / 5.0, vin=18.0, vref=ref)
    return vs, [ref(k) for k in range(2200)], ip.max()


def job_dc(vi, vo, i):
    return abs(cs.run(1300, vo / i, vin=vi, vref=vo, avg=300)[0] / vo - 1)


def job_wander(div):
    return cs.run(2500, d.VOUT / d.IMAX, pwm_div=div)[0][-1800:].std() * 1e3


def main():
    boards = {"4 layers": (0.2e-3, 1.0), "2 layers": (1.5e-3, 1.0)}
    # flat loop over a plane: L = mu0 * height * length / width, plus vias and capacitor inductance (estimate)
    lloop = {n: MU0 * h * 20e-3 / 10e-3 * 1e9 + x for n, (h, x) in boards.items()}
    sweep = sorted({round(v, 2) for v in lloop.values()} | {3.0, 8.0, 12.0})
    snubs = {"no snubber": (1e6, 1e-13), "snubber": (d.RSN, d.CSN)}
    # cable plus supply: a normal lab lead, then short thick ones on a supply that can deliver the current
    cables = ((50e-3, 1e-6), (10e-3, 1e-7), (10e-3, 3e-7), (10e-3, 1e-6), (100e-3, 2e-6))
    with ProcessPoolExecutor(14) as ex:
        S = ex.submit
        f_stage = [S(job_stage, *p) for p in d.points()]
        f_fet = S(job_fet)
        f_spk = {(ll, rg, sn): S(job_spike, ll, rg, snubs[sn]) for ll in sweep for rg in (0.0, d.RGH) for sn in snubs}
        f_var = {(ll, v): S(job_spike, ll, d.RGH, snubs["snubber"], v) for ll in (1.5, 3.0) for v in VARIANTS}
        f_short = [S(job_short, c, vo) for c in d.SAT for vo in (5.0, 12.0)]
        f_plug = {(n, b, c): S(job_plug, r, b, c) for n, r in (("none", 0), ("SMBJ28A", 11 / 13.2), ("SMCJ28A", 11 / 33.1))
                  for b, c in [(True, c) for c in cables] + [(False, cables[0])]}
        f_loop, f_corn, f_sspice, f_ramp = S(job_loop), S(job_corners), S(job_step_spice), S(job_ramp)
        f_sfra = [S(cs.sfra_point, f) for f in np.geomspace(400, 40e3, 20)]
        f_step = [S(job_step, vi, vo, kl, kc) for vi, vo in d.points() for kl in (0.8, 1.0) for kc in (0.8, 1.0)]
        f_un = [S(job_step, vi, vo, kl, 0.8, 1.0, 0.5) for vi, vo in d.points() for kl in (0.8, 1.0)]
        f_big = [S(job_step, vi, vo, 1.0, 1.0, 0.01, 1.0) for vi, vo in d.points()]
        f_line = [S(job_line, vo) for vo in d.VOUTS]
        f_dc = [S(job_dc, vi, vo, i) for vi, vo in d.points() for i in (0.05, d.imax(vo))]
        f_w = [S(job_wander, 1), S(job_wander, 32)]
        out = lambda fs: [f.result() for f in fs]
        stage, short, step, line, dc = out(f_stage), out(f_short), out(f_step), out(f_line), out(f_dc)
        unload, big = out(f_un), out(f_big)
        f_bk = [S(job_stage, *p, 0.5) for p in d.points()]
        half = out(f_bk)
        spk = {k: f.result() for k, f in f_spk.items()}
        var = {k: f.result() for k, f in f_var.items()}
        plug = {k: f.result() for k, f in f_plug.items()}
        q45, q10 = f_fet.result()
        (fs, ts_), (nc, wp, wg), (tss, vss), (vr, vref, ipr) = f_loop.result(), f_corn.result(), f_sspice.result(), f_ramp.result()
        sf = out(f_sfra)
        w_hr, w_lo = out(f_w)

    rows, S_ = [], d.SPEC

    def check(name, value, limit, ok, unit=""):
        rows.append(dict(name=name, value=float(value), limit=limit, unit=unit, ok=bool(ok)))
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {value:.4g} {unit} (limit {limit})")

    # 1. Power stage
    w = max(stage, key=lambda r: r["ripple"] / r["vo"])
    check(f"Worst output ripple ({w['vi']:.0f} -> {w['vo']} V)", w["ripple"] / w["vo"] * 100, "<= 1", w["ripple"] / w["vo"] <= S_["ripple"], "% p-p")
    e = max(stage, key=lambda r: abs(r["di"] / ((r["vi"] - r["vo"]) * r["vo"] / r["vi"] * d.TS / d.L) - 1))
    x = e["di"] / ((e["vi"] - e["vo"]) * e["vo"] / e["vi"] * d.TS / d.L) - 1
    check("Inductor ripple against the formula, worst point", x * 100, "+/-10", abs(x) < 0.1, "%")
    w = max(stage + half, key=lambda r: r["ibulk"])
    check(f"Input electrolytic ripple current, rated or half ESR ({w['vi']:.0f} -> {w['vo']} V)", w["ibulk"], "<= 0.45", w["ibulk"] <= S_["ibulk"], "A rms")
    print(f"INFO  worst input ripple {max(r['vinpp'] for r in stage):.2f} V p-p; output error open loop "
          f"{max(abs(r['vavg'] / r['vo'] - 1) for r in stage) * 100:.1f} %")

    # 2. Spikes
    print(f"INFO  MOSFET model gate charge {q45:.1f} nC at 4.5 V, {q10:.1f} nC at 10 V; datasheet typical 15.2 and 31.5")
    l4, l2 = (round(lloop[n], 2) for n in ("4 layers", "2 layers"))
    pk = lambda ll, rg, sn: max(spk[ll, rg, sn]["vlo"], spk[ll, rg, sn]["vhi"])
    check(f"MOSFET spike, 4-layer loop {l4} nH, {d.RGH} ohm gate, snubber", pk(l4, d.RGH, "snubber"), "<= 48", pk(l4, d.RGH, "snubber") <= S_["vds"], "V")
    for k, r in sorted(spk.items()):
        if k[0] in (l4, l2):
            print(f"INFO  loop {k[0]} nH, gate {k[1]} ohm, {k[2]}: low FET {r['vlo']:.1f} V, high FET {r['vhi']:.1f} V, "
                  f"low gate kick {r['kick']:.2f} V, high FET loss {r['phs']:.2f} W")

    kv, rv = max(var.items(), key=lambda q: max(q[1]["vlo"], q[1]["vhi"]))
    vv = max(rv["vlo"], rv["vhi"])
    check(f"Same, worst of {len(var)} cases with other estimates ({kv[0]} nH, {kv[1]})", vv, "<= 48", vv <= S_["vds"], "V")
    print("INFO  high FET loss over those cases: " + ", ".join(f"{k[1]} {k[0]} nH {r['phs']:.2f} W" for k, r in var.items()))

    # 3. Short circuit
    for r in short:
        print(f"INFO  short from {r['vo']} V, {r['core']}: peak {r['ipk']:.1f} A, before the short {r['before']:.1f} A")
    r = max((r for r in short if "powder" in r["core"]), key=lambda r: r["ipk"])
    check("Peak current into a shorted output, 28 V in, 80 % duty, inductor -20 %", r["ipk"], "<= 25", r["ipk"] <= S_["ishort"], "A")
    lowtrip = d.OCP * (1 - d.OCP_TOL)
    ip = max(max(r["ipk"] for r in step + big), ipr)
    check("Highest normal peak current, load steps and 20 % low parts", ip, f"< {lowtrip:.1f}, the lowest trip level", ip < lowtrip, "A")

    # 4. Plugging in a live supply
    for n in ("none", "SMBJ28A", "SMCJ28A"):
        for b in (True, False):
            q = [plug[n, b, c] for c in (cables if b else cables[:1])]
            print(f"INFO  plug-in at 28 V, worst of {len(q)} cables, TVS {n}, electrolytic {'fitted' if b else 'missing'}: "
                  f"{max(r['vpk'] for r in q):.1f} V at the 8 V regulator, {max(r['vbr'] for r in q):.1f} V at the bridge, {max(r['ipk'] for r in q):.0f} A")
    q = [plug["SMBJ28A", True, c] for c in cables]
    check("Plug-in peak at the 8 V supply chip, worst cable", max(r["vpk"] for r in q), "<= 40", max(r["vpk"] for r in q) <= S_["vsup"], "V")
    check("Plug-in peak at the bridge, worst cable", max(r["vbr"] for r in q), "<= 48", max(r["vbr"] for r in q) <= S_["vbridge"], "V")
    x = max(r["i2t"] for r in q) / d.FUSE_I2T
    check("Plug-in surge, share of the fuse's melting I2t", x * 100, "<= 25", x <= S_["fuse"], "%")
    cin = d.CBULK + d.cer(28, d.NCI)
    eback = 0.5 * d.CB * (12 ** 2 - 3.3 ** 2)
    vback = np.sqrt(28 ** 2 + 2 * eback / cin)
    print(f"INFO  fast 12 -> 3.3 V change at no load returns {eback*1e3:.0f} mJ to the input: up to {vback:.0f} V if the supply cannot absorb it")

    # The converter looks like a negative resistance to its input filter; the filter must stay well below it.
    f = np.logspace(2, 6, 4000)
    s = 2j * np.pi * f
    worst = 0
    for vin in d.VINS:
        for ke, rs in ((a, b) for a in (0.5, 1, 4, 10) for b in (0.01, 0.05)):   # electrolytic ESR warm to cold and old; cable
            par = lambda a, b: a * b / (a + b)
            z = par(par(rs + s * 1e-6, d.RBULK * ke + 1 / (s * d.CBULK * 0.8)), d.RC1 + 1 / (s * d.cer(vin, 1)))
            z = z + par(d.RF + s * d.LF, d.RDF)
            z = par(z, d.RC1 / d.NCI + 1 / (s * d.cer(vin, d.NCI)))
            worst = max(worst, abs(z).max() / (vin ** 2 / (d.PMAX / 0.9)))
    check("Input filter impedance against the converter's input resistance", worst * 100, "<= 33", worst <= S_["zin"], "%")

    # 5. Loop
    fpy = np.logspace(2, np.log10(0.49 / d.TC), 3000)
    tpy = d.loop(fpy, d.BF, d.AF)
    fc_p, pm_p, _ = d.margins(fpy, tpy)
    fc_s, pm_s, gm_s = d.margins(fs, ts_)
    check("Crossover 24 -> 5 V, ngspice", fc_s, f"within 5 % of Python ({fc_p:.0f})", abs(fc_s / fc_p - 1) <= S_["agree"], "Hz")
    check("Phase margin 24 -> 5 V, ngspice", pm_s, ">= 50", pm_s >= S_["pm_nom"], "deg")
    check("Gain margin 24 -> 5 V, ngspice", gm_s, ">= 10", gm_s >= S_["gm"], "dB")
    fm, tm = np.array([s[0] for s in sf]), np.array([s[1] for s in sf])
    fc_m, pm_m, _ = d.margins(fm, tm)
    check("Crossover, sine sweep on the switching model", fc_m, "within 5 % of Python", abs(fc_m / fc_p - 1) <= S_["agree"], "Hz")
    check("Phase margin, sine sweep on the switching model", pm_m, f"within 5 deg of Python ({pm_p:.0f})", abs(pm_m - pm_p) <= 5, "deg")
    check(f"Worst phase margin over {nc} tolerance cases, 3 % gain error, ADC filter", wp[0][1], ">= 45", wp[0][1] >= S_["pm_corner"], "deg")
    check(f"Worst gain margin over {nc} tolerance cases, 3 % gain error, ADC filter", wg[0][2], ">= 10", wg[0][2] >= S_["gm"], "dB")

    # 6. Steps, ramp, accuracy
    w = max(step, key=lambda r: r["dev"])
    check(f"Worst half-to-full load step ({w['vi']:.0f} -> {w['vo']} V)", w["dev"] * 100, "<= 5", w["dev"] <= S_["step_dev"], "%")
    w = max(unload, key=lambda r: r["dev"])
    check(f"Worst full-to-half load step ({w['vi']:.0f} -> {w['vo']} V)", w["dev"] * 100, "<= 5", w["dev"] <= S_["step_dev"], "%")
    w = max(big, key=lambda r: r["dev"])
    print(f"INFO  1 % to full load step, outside the spec: {w['dev'] * 100:.1f} % ({w['vi']:.0f} -> {w['vo']} V)")
    w = max(step + unload, key=lambda r: r["settle"])
    check(f"Worst settling to 1 % ({w['vi']:.0f} -> {w['vo']} V)", w["settle"] * 1e6, "<= 500", w["settle"] <= S_["step_settle"], "us")
    nom = step[[i for i, f in enumerate([(vi, vo, kl, kc) for vi, vo in d.points() for kl in (0.8, 1.0) for kc in (0.8, 1.0)])
                if f == (24.0, 5.0, 1.0, 1.0)][0]]
    dev = np.abs(vss[tss >= 1e-3] - 5.0).max()
    check("Load step 24 -> 5 V, ngspice against switching model", dev * 1e3, f"within 15 % of {nom['dev']*5e3:.0f}", abs(dev / nom["dev"] / 5 - 1) <= 0.15, "mV")
    check("Input step 18 -> 28 V, worst output", max(line) * 100, "<= 3", max(line) <= S_["line_dev"], "%")
    ov = vr[1500:].max() / 12 - 1
    check("Overshoot after a 3.3 -> 12 V ramp in 10 ms", ov * 100, "<= 2", ov <= S_["ramp_over"], "%")
    check("Worst DC error of the true average, ideal dividers and reference", max(dc) * 100, "<= 1", max(dc) <= S_["dc_err"], "%")
    print(f"INFO  output wander at 1.5 LSB ADC noise: HRTIM {w_hr:.2f}, ordinary timer {w_lo:.2f} mV rms")

    # --- figure
    fig, ax = plt.subplots(2, 2, figsize=(11, 7.5), layout="constrained")
    a = ax[0, 0]
    for sn, c in (("no snubber", ORANGE), ("snubber", BLUE)):
        a.plot(sweep, [pk(ll, d.RGH, sn) for ll in sweep], "o-", color=c, label=sn)
    a.axhline(60, color=RED, lw=1, ls="--"); a.text(sweep[-1], 61, "MOSFET rating, 60 V", color=RED, ha="right")
    a.axhline(48, color=GREY, lw=1, ls="--"); a.text(sweep[-1], 45, "my limit, 48 V", color="#555555", ha="right")
    for n in boards:
        a.axvline(lloop[n], color="#bbbbbb", lw=1, ls=":"); a.text(lloop[n] + 0.1, 27, n, color="#555555")
    a.set(title="MOSFET voltage spike at 28 V in, 10 A (approximate model)", xlabel="wiring loop inductance (nH)", ylabel="peak voltage (V)", ylim=(25, 100))
    a.legend(frameon=False, loc="upper right")
    a = ax[0, 1]
    a.semilogx(fpy, 20 * np.log10(abs(tpy)), color=BLUE, label="Python, averaged")
    a.semilogx(fs, 20 * np.log10(abs(ts_)), "--", color=ORANGE, label="ngspice, averaged")
    a.semilogx(fm, 20 * np.log10(abs(tm)), "o", ms=4, color="#222222", label="sine sweep on switching model")
    a.axhline(0, color="#999999", lw=0.8)
    a.set(title="Loop gain, 24 V to 5 V at 10 A", xlabel="frequency (Hz)", ylabel="gain (dB)", xlim=(100, 6e4), ylim=(-40, 50))
    a.legend(frameon=False)
    a = ax[1, 0]
    a.plot((tss - 1e-3) * 1e6, vss, color=ORANGE, label="ngspice, averaged")
    a.plot(nom["t"] * 1e6, nom["v"], ".", ms=4, color="#222222", label="switching + integer model")
    a.set(title="Load step 5 A to 10 A, 24 V to 5 V", xlabel="time after step (µs)", ylabel="output (V)", xlim=(-200, 1500))
    a.legend(frameon=False)
    a = ax[1, 1]
    for r, c in ((next(r for r in short if "ferrite" in r["core"] and r["vo"] == 5), ORANGE), (next(r for r in short if "powder" in r["core"] and r["vo"] == 5), BLUE)):
        a.plot((r["t"] - 8e-6) * 1e6, r["il"], color=c, label=r["core"])
    a.axhline(25, color=GREY, lw=1, ls="--"); a.text(14.8, 25.4, "my limit, 25 A", color="#555555", ha="right")
    a.set(title="Output shorted at 28 V in", xlabel="time after short (µs)", ylabel="inductor current (A)", xlim=(-4, 15))
    a.legend(frameon=False)
    for x in ax.flat:
        x.grid(alpha=0.25)
        x.spines[["top", "right"]].set_visible(False)
    fig.savefig(RES / "stage2.png", dpi=130)
    json.dump(dict(evidence="simulated", checks=rows, adc_noise_lsb_assumed=d.ADC_NOISE,
                   spikes=list(spk.values()), wander_mV_rms=dict(hrtim=w_hr, timer=w_lo)), open(RES / "stage2.json", "w"), indent=1)
    bad = [r["name"] for r in rows if not r["ok"]]
    print(f"\n{len(rows)-len(bad)}/{len(rows)} passed" + (f"; failed: {bad}" if bad else ""))
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
