"""
Physically informed engine sound synthesis for the three vehicles (OGG Vorbis, mono, 44.1 kHz).

The model, per firing event:
  combustion -> exhaust blowdown pulse: a steep front, an exponential decay and a turbulent rasp burst. Every event
                has its own pressure, width, onset and turbulence, plus a slow 2-8 Hz load wobble. Harder pulses get a
                sharper front and disproportionately more rasp.
             -> exhaust system as a Kelly-Lochbaum waveguide: sections of different diameter (header, the two-stroke's
                diffuser / belly / baffle cones and stinger, collectors, muffler chambers) with scattering junctions.
                A twin has a header per cylinder.
             -> pressure-dependent saturation (asymmetric: shock steepening), muffler packing (low-pass), radiation
  + intake (suction pulses and air rush through the airbox snorkel, opens up with the throttle)
  + mechanics (engine block modes struck by each combustion, valve train ticks at 1.8-4 kHz, primary gear whine)

Output per vehicle, assets/dirtbike/sounds/engine/<vehicle>/:
  idle.ogg, on-<rpm>.ogg, off-<rpm>.ogg, limiter.ogg   seamless loops at fixed rpm. The game crossfades the two
                                                       nearest loops and pitches each one by at most about 1.3x.
  start.ogg, stop.ogg, pop1..4.ogg, shift.ogg          one-shots

Loops are exactly periodic. Every random choice is drawn per cycle from a table of `m` cycles, so the excitation
repeats after m cycles and the linear waveguide plus the memoryless saturation settle into the same period, with
no crossfaded seam. Every loop starts at the same crank angle (30 degrees before cylinder 1 fires), so the game can
keep the layers phase-locked.

Run:
  python tools/gen_sounds.py [vehicle...]         # build sounds
  python tools/gen_sounds.py --analyze [vehicle]  # level, spectral balance, cycle-to-cycle variation of every layer
  python tools/gen_sounds.py --measure FILE... [--rpm R --stroke 2|4]   # the same numbers for any recording
  python tools/gen_sounds.py --preview TRACE OUT  # mix a ride from a harness trace (SimHarness --engine-trace)
Needs numpy, scipy, soundfile.
"""
import json
import os
import sys

import numpy as np
import soundfile as sf
from scipy import signal

SR = 44100
C_AIR = 343.0
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(ROOT, "assets", "dirtbike", "sounds", "engine")
ON_SECONDS = 2.4      # full-throttle loops (stable combustion, short is fine)
LONG_SECONDS = 6.0    # idle / overrun / limiter loops (irregular: longer so the pattern is not learnt)
START_DEG = 30.0      # loops start this many crank degrees before cylinder 1 fires


# ====================================================================== engines

ENGINES = {
    # 250 cc two-stroke single: fires every revolution, expansion chamber, comes "on the pipe" around 8000 rpm
    "dirtbike": dict(
        recorded=True, pops_like="atv",   # layers rendered by tools/esim_engine.py (now a four-stroke): thumper pops
        stroke=2, fires=(0.0,), idle=1750, redline=11800,
        on=(2400, 3100, 4000, 5200, 6800, 8800, 11000), off=(2400, 3500, 5000, 7200, 10000),
        blowdown=70, rise=0.20, rasp=0.25, rasp_hf=0.02, drive=2.2, asym=0.35, powerband=(0.5, 0.78),
        c_gas=550.0,
        # (length m, inner diameter mm): header, diffuser cone, belly, baffle cone, stinger, silencer, tail
        headers=[[(0.20, 40)]],
        system=[(0.08, 50), (0.08, 63), (0.08, 78), (0.08, 94), (0.14, 108), (0.07, 84), (0.07, 58), (0.06, 34),
                (0.22, 22), (0.10, 45), (0.22, 52), (0.05, 24)],
        r_port=0.40, r_end=-0.70, loss=0.80, ir_fc=1800,
        muffler_fc=3600, muffler_peaks=((160, 1.2, 1.5),),
        intake=0.22, intake_len=0.33, intake_bp=(380, 1800), intake_deg=150,
        mech=0.10, modes=((1900, 0.004, 1.0), (3300, 0.003, 0.8), (5200, 0.002, 0.5)),
        valve=0.0, whine=0.010, teeth=21,
        off_amp=0.17, off_sigma=0.45, off_misfire=0.28, idle_amp=0.34, idle_sigma=0.22, idle_misfire=0.10,
        idle_jitter=0.030, alt_misfire=True,
        start=dict(kind="kick"),
        shift=dict(modes=((330, 0.012, 1.0), (900, 0.007, 0.7), (2100, 0.004, 0.5), (4300, 0.002, 0.3)), second=0.0, noise=0.03),
        # loudness (dB re the top on-load loop): rises 7 dB through the rev range, most of it as it comes on the pipe
        level=dict(span=7.0, pipe=0.65, off=-5.5, off_span=4.0, idle=-3.0, limiter=-1.0),
        bass_harm=0.9, bed=0.012,
        # no electronic limiter: over-revved, it signs out, missing irregularly
        limiter=dict(bounce=0.06, cut=0.25, dip=0.02, spread=0.8, cut_amp=0.15),
        seed=1,
    ),
    # big four-stroke parallel twin with a 270-degree crank (uneven 270/450 firing): loping, coarse roar on load
    "enduro": dict(
        recorded=True,                    # layers rendered by tools/esim_engine.py
        stroke=4, fires=(0.0, 270.0), idle=1350, redline=9600,
        on=(2000, 2600, 3400, 4400, 5700, 7300, 9200), off=(1900, 2800, 4000, 5700, 8000),
        blowdown=105, rise=0.22, rasp=0.60, rasp_hf=0.07, drive=2.0, asym=0.45, powerband=(0.3, 0.6),
        cyl_amp=(1.0, 0.93),                           # the two cylinders do not burn quite alike
        c_gas=520.0,
        headers=[[(0.52, 38)], [(0.61, 38)]],         # one per cylinder, different lengths
        system=[(0.30, 50), (0.10, 50), (0.32, 105), (0.10, 42), (0.06, 42)],
        r_port=0.45, r_end=-0.70, loss=0.80, ir_fc=2600,
        muffler_fc=2800, muffler_peaks=((90, 2.0, 2.0), (650, 1.2, 2.5)),
        intake=0.36, intake_len=0.55, intake_bp=(220, 1400), intake_deg=380,
        mech=0.06, modes=((1400, 0.005, 1.0), (2600, 0.004, 0.7), (4100, 0.003, 0.5)),
        valve=0.030, whine=0.006, teeth=23,
        off_amp=0.20, off_sigma=0.30, off_misfire=0.05, idle_amp=0.36, idle_sigma=0.18, idle_misfire=0.0,
        idle_jitter=0.022, alt_misfire=False,
        start=dict(kind="electric", crank=260, ratio=16, slots=7, motor_q=0.9),
        shift=dict(modes=((150, 0.04, 1.0), (420, 0.02, 0.7), (1100, 0.01, 0.5), (2600, 0.005, 0.3)), second=0.012, noise=0.02),
        level=dict(span=5.0, pipe=0.3, off=-5.5, off_span=4.0, idle=-3.0, limiter=-1.0),
        rasp_top=0.8, bark=1.3,                        # coarser, barkier at high rpm under load
        # the cylinders differ a little: front steepness, turbulence, valve noise
        cyl_rise=(1.0, 1.18), cyl_rasp=(1.0, 1.3), cyl_tick=(1.0, 0.75),
        bass_harm=0.7, bed=0.015,
        # fuel-injected soft limiter: quick, shallow, the cut cylinders still burn a little
        limiter=dict(bounce=0.07, cut=0.3, dip=0.025, spread=0.25, cut_amp=0.25),
        seed=7,
    ),
    # 450 cc four-stroke single: a thumper, every other revolution, big intake growl, crackles on the overrun
    "atv": dict(
        stroke=4, fires=(0.0,), idle=1650, redline=10400,
        on=(2300, 3000, 3900, 5000, 6500, 8400, 10200), off=(2300, 3300, 4700, 6600, 9200),
        blowdown=95, rise=0.15, rasp=0.50, rasp_hf=0.06, drive=2.3, asym=0.5, powerband=(0.35, 0.7),
        c_gas=530.0,
        headers=[[(0.70, 42)]],
        system=[(0.30, 46), (0.08, 46), (0.28, 95), (0.08, 36), (0.05, 36)],
        r_port=0.45, r_end=-0.70, loss=0.80, ir_fc=2200,
        muffler_fc=3200, muffler_peaks=((120, 1.5, 1.5), (520, 1.2, 0.5)),
        intake=0.38, intake_len=0.42, intake_bp=(280, 1700), intake_deg=360,
        mech=0.07, modes=((1600, 0.004, 1.0), (2900, 0.003, 0.8), (4600, 0.002, 0.5)),
        valve=0.035, whine=0.008, teeth=22,
        off_amp=0.18, off_sigma=0.38, off_misfire=0.08, idle_amp=0.36, idle_sigma=0.20, idle_misfire=0.02,
        idle_jitter=0.030, alt_misfire=False,
        start=dict(kind="electric", crank=330, ratio=21, slots=11, motor_q=1.4),
        shift=dict(modes=((110, 0.05, 1.0), (300, 0.03, 0.8), (850, 0.012, 0.5), (1900, 0.006, 0.3)), second=0.02, noise=0.06),
        level=dict(span=5.0, pipe=0.3, off=-5.5, off_span=4.0, idle=-3.0, limiter=-1.0),
        rasp_top=0.7, bark=1.0,
        bass_harm=0.8, bed=0.06,                       # cam chain and valve train clatter between the thumps
        # hard ignition cut against a heavy flywheel: slower, deeper bounce
        limiter=dict(bounce=0.12, cut=0.4, dip=0.05, spread=0.3, cut_amp=0.05),
        recorded=True,                                 # layers rendered by tools/esim_engine.py
        seed=11,
    ),
}


# ====================================================================== filters

def peaking(x, f, q, gain_db):
    """RBJ peaking EQ (muffler chamber / Helmholtz resonance)."""
    A = 10 ** (gain_db / 40)
    w = 2 * np.pi * f / SR
    al = np.sin(w) / (2 * q)
    b = [1 + al * A, -2 * np.cos(w), 1 - al * A]
    a = [1 + al / A, -2 * np.cos(w), 1 - al / A]
    return signal.lfilter(b, a, x)


def modal(x, modes):
    """Sum of damped resonators (f Hz, decay s, amplitude) struck by x."""
    y = np.zeros_like(x)
    for f, decay, amp in modes:
        r = np.exp(-1.0 / (decay * SR))
        th = 2 * np.pi * f / SR
        y += signal.lfilter([amp * (1 - r)], [1, -2 * r * np.cos(th), r * r], x)
    return y


def lowpass(x, fc, order=2):
    return signal.sosfilt(signal.butter(order, fc, "low", fs=SR, output="sos"), x)


def highpass(x, fc, order=2):
    return signal.sosfilt(signal.butter(order, fc, "high", fs=SR, output="sos"), x)


def bandpass(x, lo, hi, order=2):
    return signal.sosfilt(signal.butter(order, (lo, hi), "band", fs=SR, output="sos"), x)


def comb(x, length_m, refl, damp, c):
    d = max(2, int(round(2 * length_m / c * SR)))
    a = np.zeros(d + 1)
    a[0] = 1.0
    a[1] -= damp
    a[d] -= refl * (1 - damp)
    return signal.lfilter([1.0, -damp], a, x)


# ====================================================================== exhaust waveguide

def tube_ir(sections, c, r_port, r_end, loss, seconds=0.25):
    """Impulse response (pressure at the open end) of a chain of cylindrical sections: Kelly-Lochbaum scattering at
    every change of diameter, a partly closed port at the start, an open end that reflects lows and lets highs out."""
    n = int(seconds * SR)
    d = [max(1, int(round(L / c * SR))) for L, _ in sections]
    A = [(D / 1000.0) ** 2 for _, D in sections]
    k = [(A[i] - A[i + 1]) / (A[i] + A[i + 1]) for i in range(len(A) - 1)]
    g = [float(np.exp(-loss * L)) for L, _ in sections]
    ns = len(sections)
    R = [np.zeros(x) for x in d]   # right-going (towards the open end) delay lines
    Lw = [np.zeros(x) for x in d]  # left-going
    p = [0] * ns
    lp = 0.0
    y = np.zeros(n)
    for t in range(n):
        rout = [R[i][p[i]] * g[i] for i in range(ns)]
        lout = [Lw[i][p[i]] * g[i] for i in range(ns)]
        x = 1.0 if t == 0 else 0.0
        R[0][p[0]] = x + r_port * lout[0]
        for i in range(ns - 1):
            R[i + 1][p[i + 1]] = (1 + k[i]) * rout[i] - k[i] * lout[i + 1]
            Lw[i][p[i]] = k[i] * rout[i] + (1 - k[i]) * lout[i + 1]
        # open end: low frequencies reflect (inverted), high frequencies radiate
        lp += 0.35 * (rout[-1] - lp)
        refl = r_end * lp
        Lw[-1][p[-1]] = refl
        y[t] = rout[-1] + refl
        for i in range(ns):
            p[i] = (p[i] + 1) % d[i]
    return y


def exhaust_irs(e):
    """One IR per cylinder (its own header + the shared system), low-passed for the viscothermal wall losses."""
    return [lowpass(tube_ir(h + e["system"], e["c_gas"], e["r_port"], e["r_end"], e["loss"]), e["ir_fc"], 2)
            for h in e["headers"]]


# ====================================================================== excitation

NOISE_SPAN = 8192


def noise_table(rng, count):
    """Band-limited noise rows for the turbulent part of each blowdown."""
    t = rng.normal(0, 1, (count, NOISE_SPAN))
    sos = signal.butter(2, (600, 8000), "band", fs=SR, output="sos")
    return signal.sosfilt(sos, t, axis=1) * 1.6


def add_pulses(buf, events, noise, rasp, sign=1.0):
    """events: (t samples, amplitude, width samples, noise row, rasp scale, rise ms).
    Blowdown pressure pulse: a steep front (the port/valve snapping open under pressure) and an exponential decay over
    the blowdown, plus a turbulent noise burst riding on it."""
    n = len(buf)
    for t, amp, w, ni, rs, rise_ms in events:
        if amp == 0:
            continue
        tr = max(0.02, rise_ms) * 1e-3 * SR
        td = w / 2.5
        tp = tr * np.log(1 + td / tr)
        norm = 1.0 / ((1 - np.exp(-tp / tr)) * np.exp(-tp / td))
        n0 = int(np.floor(t))
        span = min(NOISE_SPAN, int(np.ceil(7 * td + 6 * tr)) + 2)
        idx = np.arange(n0, n0 + span)
        dt = np.maximum(idx - t, 0)
        front = 1 - np.exp(-dt / tr)
        q = front * np.exp(-dt / td) * norm
        e = front * np.exp(-dt / (0.45 * td))
        v = amp * (sign * q + rasp * rs * noise[ni % len(noise)][:span] * e)
        ok = (idx >= 0) & (idx < n)
        buf[idx[ok]] += v[ok]


def add_clicks(buf, times, amps):
    n = len(buf)
    for t, a in zip(times, amps):
        i = int(np.floor(t))
        f = t - i
        if 0 <= i < n - 1:
            buf[i] += a * (1 - f)
            buf[i + 1] += a * f


class Excitation:
    """Event lists of one render: exhaust pulses per cylinder, intake pulses, block strikes, valve ticks."""

    def __init__(self, n, ncyl):
        self.n = n
        self.exhaust = [[] for _ in range(ncyl)]
        self.intake = []
        self.strike_t, self.strike_a = [], []
        self.tick_t, self.tick_a = [], []
        self.whine_phase = None


def cycle_deg(e):
    return 360.0 * e["stroke"] / 2


def width_samples(e, deg, rpm):
    return max(2.0, deg / (6.0 * rpm) * SR)


def smoothstep(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3 - 2 * t)


def mode_params(e, mode, rpm):
    frac = rpm / e["redline"]
    pb = smoothstep(e["powerband"][0], e["powerband"][1], frac)   # on the pipe / in the torque band
    if mode in ("on", "limiter"):
        return dict(amp=0.55 + 0.45 * frac ** 0.5, sigma=0.07, wsig=0.07, jitter=1.2, misfire=0.0, throttle=1.0,
                    drive=e["drive"] * (0.8 + 0.4 * pb), rise=e["rise"] * (1.5 - 0.6 * pb),
                    rasp=e["rasp"] * (0.6 + 0.6 * pb) * (1 + e.get("rasp_top", 0.0) * smoothstep(0.55, 1.0, frac)),
                    bark=e.get("bark", 0.0) * smoothstep(0.35, 1.0, frac), bed=0.25, mod=0.05)
    if mode == "off":
        return dict(amp=e["off_amp"], sigma=e["off_sigma"], wsig=0.12, jitter=3.0, misfire=e["off_misfire"],
                    throttle=0.12, drive=1.0, rise=e["rise"] * 2.5, rasp=e["rasp"] * 0.6, bed=0.35, mod=0.10)
    return dict(amp=e["idle_amp"], sigma=e["idle_sigma"], wsig=0.10, jitter=e["idle_jitter"] * cycle_deg(e),
                misfire=e["idle_misfire"], throttle=0.25, drive=1.2, rise=e["rise"] * 2.0, rasp=e["rasp"] * 0.6, bed=1.0,
                mod=0.12)


def periodic_mod(rng, L, hz_list=(3.1, 6.7)):
    """Slow load wobble with a whole number of periods in the loop: f(sample index) -> -1..1."""
    parts = []
    for i, hz in enumerate(hz_list):
        k = max(1, int(round(hz * L / SR)))
        parts.append((k, rng.uniform(0, 2 * np.pi), 0.6 if i == 0 else 0.4))
    return lambda t: sum(a * np.sin(2 * np.pi * k * (t % L) / L + ph) for k, ph, a in parts)


def build_events_periodic(e, rpm, mode, m, periods, rng):
    """Constant-rpm events (the limiter: dips and recovers), every random draw indexed by cycle % m, so the excitation
    is exactly periodic with m cycles per loop."""
    cyc = cycle_deg(e)
    P0 = SR * 60.0 / rpm * (cyc / 360.0)
    nf = len(e["fires"])
    par = mode_params(e, mode, rpm)
    cps = rpm / 60.0 * 360.0 / cyc                             # combustion cycles per second
    cut, rfac = limiter_pattern(m, rng, cps, e["limiter"]) if mode == "limiter" else (None, None)
    # per-cycle periods: constant, or the limiter's sawtooth (falls while cut, recovers while firing)
    if cut is None:
        per = np.full(m, P0)
    else:
        per = SR * 60.0 / (rpm * rfac) * (cyc / 360.0)
    L = int(round(per.sum()))
    per *= L / per.sum()
    starts = np.concatenate([[0.0], np.cumsum(per)])          # cycle start times within one loop
    rpm_exact = SR * 60.0 / (L / m) * (cyc / 360.0)
    n = L * periods
    ex = Excitation(n, nf)
    amps = np.clip(rng.normal(par["amp"], par["amp"] * par["sigma"], (m, nf)), 0.0, None)
    wid = np.clip(rng.normal(1.0, par["wsig"], (m, nf)), 0.6, 1.5)
    jit = rng.normal(0, par["jitter"] / cyc, (m, nf))
    miss = rng.random((m, nf))
    rasp_v = np.exp(rng.normal(0, 0.35, (m, nf)))
    tick_v = 1 + 0.15 * rng.normal(0, 1, (m, nf, 2))
    for c in range(m):
        for j in range(nf):
            p = par["misfire"]
            if e["alt_misfire"] and p > 0:
                p = min(0.95, p * (1.8 if c % 2 else 0.3))   # two-stroke "four-stroking": every other rev misses
            if miss[c, j] < p:
                amps[c, j] *= 0.08
    wob = periodic_mod(rng, L)
    for c in range(m * periods):
        cm = c % m
        base = (c // m) * L + starts[cm]
        P = per[cm]
        for j, ph in enumerate(e["fires"]):
            t = base + (ph / cyc + jit[cm, j]) * P
            w_mod = wob(t)
            a = amps[cm, j] * (1 + par["mod"] * w_mod) * e.get("cyl_amp", (1.0, 1.0))[j]
            if cut is not None and cut[cm]:
                a = e["limiter"]["cut_amp"] * par["amp"]      # ignition / fuel cut: pumping, the odd weak burn
            arel = a / max(par["amp"], 1e-6)
            w_ex = width_samples(e, e["blowdown"], SR * 60.0 / P * (cyc / 360.0)) * wid[cm, j] * (1 - 0.4 * par["mod"] * w_mod)
            rise = par["rise"] / (0.55 + 0.45 * min(1.5, arel)) * e.get("cyl_rise", (1.0, 1.0))[j]  # harder: steeper
            rs = rasp_v[cm, j] * min(2.0, arel) ** 1.5 * e.get("cyl_rasp", (1.0, 1.0))[j]   # ...and much rougher
            ex.exhaust[j].append((t, a, w_ex, cm * nf + j, rs, rise))
            ex.intake.append((t + e["intake_deg"] / cyc * P, par["throttle"] * (0.6 + 0.4 * min(1.5, arel)),
                              width_samples(e, 150, rpm), cm * nf + j + 7, 0.6, 1.2))
            ex.strike_t.append(t)
            ex.strike_a.append(0.35 + 0.65 * min(1.0, arel))
            if e["stroke"] == 4 and e["valve"] > 0:
                for q, (vdeg, va) in enumerate(((ph + 380, 1.0), (ph + 590, 0.8))):
                    ex.tick_t.append(base + (vdeg / cyc) * P)
                    ex.tick_a.append(va * tick_v[cm, j, q] * e.get("cyl_tick", (1.0, 1.0))[j])
    # gear whine: whole number of tooth periods per loop (it follows the crank, through the limiter dips too)
    revs = m * cyc / 360.0
    idx = np.arange(n)
    ex.whine_phase = np.interp(idx % L, starts * 1.0, np.arange(m + 1) * cyc / 360.0) + (idx // L) * revs
    ex.whine_phase = ex.whine_phase * e["teeth"]
    return ex, L, rpm_exact, starts


def limiter_pattern(m, rng, cps, lim):
    """Rev limiter: cut bursts then firing bursts. lim: bounce (s per cut-and-recover), cut (share of it cut), dip (rpm
    lost per average cut), spread (irregularity of the burst lengths, 0..1), cut_amp (what still burns while cut).
    Sized from the engine's cycle rate, so the bounce rate is the vehicle's, not its rpm's. Returns the pattern and the
    rpm factor at each cycle start; the loop ends fully recovered."""
    b = max(3.0, lim["bounce"] * cps)                      # cycles per bounce
    nc = max(1.0, lim["cut"] * b)
    nfire = max(2.0, b - nc)
    sp = lim["spread"]
    pat, fac = [], []
    while True:                                            # (cut, recover) groups; the loop ends fully recovered
        c = max(1, int(round(nc * rng.uniform(1 - sp, 1 + sp))))
        f = max(2, int(round(nfire * rng.uniform(1 - sp, 1 + sp))))
        if pat and len(pat) + c + f > m:
            break
        d = lim["dip"] * c / nc                            # longer cut, deeper dip
        pat += [True] * c + [False] * f
        fac += [1 - d * k / c for k in range(c)]           # rpm at each cycle start: falls while cut...
        rec = max(1, int(round(0.8 * f)))                  # ...climbs back while firing, then holds at the limit
        fac += [1 - d * (1 - min(1.0, k / rec)) for k in range(f)]
    pad = max(0, m - len(pat))
    return np.array(pat[:m] + [False] * pad), np.array(fac[:m] + [1.0] * pad)


def build_events_sweep(e, rpm, amp, throttle, rng, misfire=0.0, sigma=0.08, jitter=0.006, rise_scale=1.5):
    """Time-varying rpm (per-sample array); amp/throttle per-sample arrays. For one-shots."""
    n = len(rpm)
    nf = len(e["fires"])
    ex = Excitation(n, nf)
    cyc = cycle_deg(e)
    theta = np.cumsum(rpm / 60.0 * 360.0 / SR)
    ex.whine_phase = theta / 360.0 * e["teeth"]
    nrow = 0
    for j, ph in enumerate(e["fires"]):
        cnt = np.floor((theta - ph) / cyc)
        idx = np.nonzero(np.diff(cnt) > 0)[0]
        for i in idx:
            r = max(rpm[i], 60.0)
            a = max(0.0, amp[i] * (1 + sigma * rng.normal()))
            if rng.random() < misfire:
                a *= 0.08
            t = i + jitter * rng.normal() * SR * 60.0 / r
            w = width_samples(e, e["blowdown"], r) * float(np.clip(rng.normal(1, 0.08), 0.7, 1.3))
            ex.exhaust[j].append((t, a, w, nrow, float(np.exp(rng.normal(0, 0.35))), e["rise"] * rise_scale))
            ti = t + e["intake_deg"] / 360.0 * SR * 60.0 / r
            ex.intake.append((ti, throttle[i], width_samples(e, 150, r), nrow + 3, 0.6, 1.2))
            ex.strike_t.append(t)
            ex.strike_a.append(0.35 + 0.65 * min(1.0, a))
            if e["stroke"] == 4 and e["valve"] > 0:
                for vdeg, va in ((380, 1.0), (590, 0.8)):
                    ex.tick_t.append(t + vdeg / 360.0 * SR * 60.0 / r)
                    ex.tick_a.append(va)
            nrow += 1
    return ex


# ====================================================================== the chain

VALVE_MODES = ((2300, 0.0015, 1.0), (3600, 0.0010, 0.8), (5200, 0.0006, 0.35))


def render(e, ex, par, noise, ref, irs, rush_noise=None, bed_noise=None):
    n = ex.n
    # --- exhaust: each cylinder through its own header, then summed (the shared system is in each IR)
    x = np.zeros(n)
    raw = np.zeros(n)
    for j, ir in enumerate(irs):
        xj = np.zeros(n)
        add_pulses(xj, ex.exhaust[j], noise, par["rasp"])
        raw += xj
        x += signal.fftconvolve(xj, ir)[:n]
    # pressure-dependent saturation: positive peaks steepen (even harmonics), then soft limiting
    u = x / ref
    u = u + e["asym"] * u * u
    x = np.tanh(u * par["drive"]) * ref / par["drive"]
    for f, q, g in e["muffler_peaks"]:
        x = peaking(x, f, q, g)
    x = lowpass(x, e["muffler_fc"], 2)
    fire_hz = par.get("fire_hz", e["idle"] / 60.0 / (e["stroke"] / 2) * len(e["fires"]))
    bh = e.get("bass_harm", 0) * min(1.0, max(0.0, (80.0 - fire_hz) / 40.0))
    if bh > 0:
        # large, slow pressure swings are not linear either: while the firing rate is below ~80 Hz, the pulse train
        # clipped and rectified puts its 2nd-6th harmonics in the 90-450 Hz range (body on small speakers too)
        lo = lowpass(x, 120, 2) / ref
        h = np.abs(lo) + 0.5 * np.tanh(3.0 * lo)
        x = x + bandpass(h, 90, 450, 2) * ref * bh
    x = x + np.diff(x, prepend=x[0]) * (SR / (2 * np.pi * 1200))   # tailpipe radiation: +6 dB/oct above ~1.2 kHz
    # leaked rasp: the high-frequency part of the blowdown turbulence that the packing does not stop
    x += e["rasp_hf"] * highpass(raw, 2500) * (par["rasp"] / max(e["rasp"], 1e-6)) * ref * 4.0
    # bark: the hard blowdown front and its turbulence, heard straight through the shell and packing (900 Hz-3 kHz)
    if par.get("bark", 0) > 0:
        x += par["bark"] * bandpass(raw, 900, 3000) * ref * 4.0

    # --- intake
    y = np.zeros(n)
    add_pulses(y, ex.intake, noise, 0.5, sign=-1.0)
    if rush_noise is not None:
        env = np.abs(lowpass(y, 60, 1))
        y += rush_noise[:n] * (0.15 + env / (np.max(env) + 1e-9)) * par["throttle"] * 0.35
    y = comb(y, e["intake_len"], 0.55, 0.35, C_AIR)
    y = bandpass(y, *e["intake_bp"])
    y = np.tanh(y * 1.5 * par["throttle"] + y * 0.5) * 0.8         # airbox growl gets coarser when wide open

    # --- mechanics
    s = np.zeros(n)
    add_clicks(s, ex.strike_t, ex.strike_a)
    mech = modal(s, e["modes"]) * 40.0
    if e["valve"] > 0:
        v = np.zeros(n)
        add_clicks(v, ex.tick_t, ex.tick_a)
        mech += e["valve"] / e["mech"] * modal(v, VALVE_MODES) * 60.0
    whine = np.sin(2 * np.pi * ex.whine_phase) + 0.35 * np.sin(4 * np.pi * ex.whine_phase)
    if bed_noise is not None and e.get("bed", 0) > 0:
        # continuous mechanical bed: cam chain, valve train, piston slap twice a revolution; rises with rpm
        revs = ex.whine_phase / e["teeth"]
        slap = 0.35 + 0.65 * np.abs(np.cos(2 * np.pi * revs)) ** 6   # clatter bunched at the dead centres
        mech = mech + bed_noise[:n] * slap * (e["bed"] / e["mech"]) * par.get("bed", 0.0) * 6.0

    out = x + e["intake"] * y * ref * 3.0 + e["mech"] * mech * ref + e["whine"] * whine * ref * 0.6
    return highpass(out, 28, 2)


def periodic_noise(rng, L, periods, lo=300, hi=3000):
    """Noise that repeats every L samples (so loops stay seamless)."""
    base = bandpass(np.tile(rng.normal(0, 1, L), 3), lo, hi)[L:2 * L]
    return np.tile(base, periods)


def render_loop(e, rpm, mode, ref, irs, rng):
    seconds = ON_SECONDS if mode == "on" else LONG_SECONDS
    m = max(8, int(round(seconds * rpm / 60.0 / (e["stroke"] / 2))))
    periods = 3
    ex, L, rpm_exact, starts = build_events_periodic(e, rpm, mode, m, periods, rng)
    noise = noise_table(rng, m * len(e["fires"]) + 16)
    par = mode_params(e, mode, rpm_exact)
    par["rpm_frac"] = rpm_exact / e["redline"]
    par["fire_hz"] = rpm_exact / 60.0 / (e["stroke"] / 2) * len(e["fires"])
    y = render(e, ex, par, noise, ref, irs, periodic_noise(rng, L, periods), periodic_noise(rng, L, periods, 250, 1800))
    seg = y[L:2 * L]   # second period: settled (IRs are 0.25 s) and away from the buffer ends
    # check periodicity against the third period, minus the tail of the buffer
    seam = np.max(np.abs(y[L:2 * L - SR // 2] - y[2 * L:3 * L - SR // 2])) / (np.max(np.abs(seg)) + 1e-12)
    # start the loop START_DEG before cylinder 1 fires in cycle 0 (all layers share this crank angle)
    P0 = L / m
    start = int(round(-START_DEG / cycle_deg(e) * P0)) % L
    loop = np.roll(seg, -start)
    return loop, rpm_exact, seam, m


def ref_level(e, irs, rng):
    """Pre-saturation scale of the top on-load layer: shared by all layers so their levels stay physical."""
    rpm = e["on"][-1]
    m = 24
    ex, L, _, _ = build_events_periodic(e, rpm, "on", m, 2, rng)
    noise = noise_table(rng, m * len(e["fires"]) + 16)
    par = mode_params(e, "on", rpm)
    x = np.zeros(ex.n)
    for j, ir in enumerate(irs):
        xj = np.zeros(ex.n)
        add_pulses(xj, ex.exhaust[j], noise, par["rasp"])
        x += signal.fftconvolve(xj, ir)[:ex.n]
    return 2.5 * np.sqrt(np.mean(x[L:] ** 2))


# ====================================================================== one-shots

def env_curve(t, pts):
    ts, vs = zip(*pts)
    return np.interp(t, ts, vs)


def cranking(e, base_rpm, dur, rng):
    """Crank speed while the starter turns the engine over: it slows into every compression stroke and surges after."""
    n = int(dur * SR)
    rpm = np.zeros(n)
    theta = 0.0
    cyc = cycle_deg(e)
    for i in range(n):
        spin_up = min(1.0, i / (0.08 * SR))
        comp = 0.0
        for ph in e["fires"]:
            a = (theta - ph) % cyc        # degrees since this cylinder's firing point; compression peaks just before it
            to_tdc = cyc - a
            comp = max(comp, float(np.exp(-((to_tdc - 15.0) / 30.0) ** 2)))
        r = base_rpm * spin_up * (1.0 - 0.45 * comp) * (1 + 0.03 * rng.normal())
        rpm[i] = max(r, 20.0)
        theta += rpm[i] / 60.0 * 360.0 / SR
    return rpm


def render_start(e, ref, irs, rng):
    dur = 2.1
    n = int(dur * SR)
    t = np.arange(n) / SR
    idle, red = e["idle"], e["redline"]
    out = np.zeros(n)
    st = e["start"]
    sputter = []
    if st["kind"] == "kick":
        catch = 0.30
        rpm = env_curve(t, [(0, 0), (0.06, 420), (catch, 520), (catch + 0.06, 3200), (0.55, 0.52 * red),
                            (0.85, 1.6 * idle), (1.25, idle), (dur, idle)])
        k = np.zeros(n)
        k[int(0.035 * SR)] = 1.0
        out += modal(k, ((95, 0.05, 1.0), (240, 0.03, 0.6), (780, 0.015, 0.5), (2100, 0.006, 0.3))) * ref * 3.0
    else:
        catch = 0.70
        crank = cranking(e, st["crank"], catch + 0.05, rng)
        after = env_curve(t, [(catch + 0.05, st["crank"]), (catch + 0.13, 2600), (1.0, 0.40 * red),
                              (1.3, 1.4 * idle), (1.65, idle), (dur, idle)])
        rpm = np.concatenate([crank, after[len(crank):]])
        # starter motor: armature whine and commutator buzz, both following the crank speed through the reduction
        stw = t < catch + 0.04
        motor = np.cumsum(np.where(stw, rpm * st["ratio"] / 60.0, 0) / SR)
        whine = np.sin(2 * np.pi * st["slots"] * motor) + 0.5 * np.sin(2 * np.pi * 2 * st["slots"] * motor)
        buzz = signal.sawtooth(2 * np.pi * 2 * motor)
        hiss = bandpass(rng.normal(0, 1, n), 2000, 7000) * 0.15
        m_env = np.clip(t / 0.03, 0, 1) * np.clip((catch + 0.04 - t) / 0.04, 0, 1)
        load = 0.7 + 0.3 * (1 - np.minimum(1.0, rpm / max(1.0, st["crank"])))   # the motor works harder into compression
        mot = (0.5 * whine + st["motor_q"] * 0.4 * buzz + hiss) * load * m_env
        out += bandpass(mot, 120, 6000) * ref * 0.10
        sputter = [catch - 0.17, catch - 0.07]   # weak, incomplete combustions just before it catches
    fired = (t > catch).astype(float)
    amp = fired * env_curve(t, [(0, 0.03), (catch, 0.05), (catch + 0.01, 0.9), (0.95, 0.7), (1.35, e["idle_amp"]),
                                (dur, e["idle_amp"])]) + (1 - fired) * 0.05
    for s0 in sputter:
        amp = amp + 0.35 * np.exp(-((t - s0) / 0.02) ** 2)
    thr = env_curve(t, [(0, 0.05), (catch, 0.1), (catch + 0.05, 0.9), (0.95, 0.3), (1.35, 0.25), (dur, 0.25)])
    ex = build_events_sweep(e, rpm, amp, thr, rng, sigma=0.15, jitter=0.01)
    noise = noise_table(rng, sum(len(x) for x in ex.exhaust) + 8)
    par = dict(rasp=e["rasp"], drive=e["drive"], throttle=0.6)
    out += render(e, ex, par, noise, ref, irs)
    return out * np.clip((dur - t) / 0.45, 0, 1)


def render_stop(e, ref, irs, rng):
    dur = 1.4
    n = int(dur * SR)
    t = np.arange(n) / SR
    idle = e["idle"]
    rpm = env_curve(t, [(0, idle), (0.12, idle * 0.9), (0.55, idle * 0.45), (0.85, idle * 0.15), (1.0, 0), (dur, 0)])
    amp = env_curve(t, [(0, e["idle_amp"]), (0.15, 0.8 * e["idle_amp"]), (0.5, 0.45 * e["idle_amp"]),
                        (0.8, 0.2 * e["idle_amp"]), (1.0, 0.0), (dur, 0)])
    ex = build_events_sweep(e, rpm, amp, np.full(n, 0.15), rng, misfire=0.35, sigma=0.4, jitter=0.02, rise_scale=2.5)
    noise = noise_table(rng, sum(len(x) for x in ex.exhaust) + 8)
    par = dict(rasp=e["rasp"] * 0.6, drive=1.0, throttle=0.15)
    out = render(e, ex, par, noise, ref, irs)
    # the last compression rocks the crank back, the engine shudders on its mounts and the chassis settles
    k = np.zeros(n)
    k[int(0.98 * SR)] = 1.0
    k[int(1.05 * SR)] = -0.45
    out += modal(k, ((70, 0.07, 1.0), (180, 0.035, 0.6), (520, 0.012, 0.3))) * ref * 1.2
    return out * np.clip(t / 0.01, 0, 1)


POP_KINDS = (
    # (events, rise ms, width samples, rasp, gap s, where in the system it lights off: 0 = header .. 1 = tail)
    # peak: the file's peak level (each pop is set to it; the game scales by its own random volume)
    dict(count=1, rise=(0.02, 0.05), width=(8, 14), rasp=(1.2, 1.6), gap=(0.02, 0.05), at=0.0, peak=0.6),   # sharp crack
    dict(count=2, rise=(0.15, 0.30), width=(28, 45), rasp=(0.6, 0.9), gap=(0.03, 0.06), at=0.45, peak=0.5), # dull thud
    dict(count=6, rise=(0.03, 0.10), width=(4, 9), rasp=(1.8, 2.6), gap=(0.006, 0.02), at=0.7, peak=0.4),   # crackle
    dict(count=3, rise=(0.06, 0.15), width=(14, 24), rasp=(1.0, 1.5), gap=(0.03, 0.08), at=0.2, peak=0.55), # double bang
)


def pop_ir(e, at):
    """Exhaust IR from a point part way down the system (an afterfire lights off in the pipe, not at the port)."""
    sec = e["headers"][0] + e["system"]
    k = min(len(sec) - 1, int(round(at * (len(sec) - 1))))
    return lowpass(tube_ir(sec[k:], e["c_gas"], 0.3, e["r_end"], e["loss"]), e["ir_fc"] * 1.3, 2)


def render_pop(e, ref, irs, rng, variant):
    """Afterfire on the overrun: unburnt mixture lighting off in the hot pipe: a short, violent pressure spike (not a
    combustion blowdown). Each variant is a different event: a single crack, a dull thud further down the pipe, a
    crackle of small bangs near the end, a double bang. Starts 3 ms into the file."""
    dur = 0.4
    n = int(dur * SR)
    k = POP_KINDS[variant % len(POP_KINDS)]
    x = np.zeros(n)
    noise = noise_table(rng, k["count"] + 2)
    t0 = 0.003
    ev = []
    for i in range(k["count"]):
        a = (1.0 if i == 0 else rng.uniform(0.35, 0.9)) * rng.uniform(0.8, 1.2)
        ev.append((t0 * SR, a, rng.uniform(*k["width"]), i, rng.uniform(*k["rasp"]), rng.uniform(*k["rise"])))
        t0 += rng.uniform(*k["gap"])
    add_pulses(x, ev, noise, 1.0)
    y = signal.fftconvolve(x, pop_ir(e, k["at"]))[:n]
    y = np.tanh(y / ref * 3.0) * ref / 3.0
    y = lowpass(y, min(7000, e["muffler_fc"] * 2.0), 2)
    y = y + np.diff(y, prepend=0) * (SR / (2 * np.pi * 1200))
    return highpass(y, 60, 2) * np.clip((dur - np.arange(n) / SR) / 0.1, 0, 1)


SHIFT_PEAK = 0.2   # the gear change is a muted thunk under the engine, not a click (was 0.35)


def render_shift(e, ref, rng):
    """Gear change: the selector drum turning and the dogs engaging, felt more than heard through the cases: a soft
    3 ms strike (no click transient), the gearbox's low modes, a little damped grind, and nothing above ~2.5 kHz."""
    sh = e["shift"]
    n = int(0.3 * SR)
    k = np.zeros(n)
    w = np.hanning(int(0.003 * SR))
    k[20:20 + len(w)] += w / w.sum()
    if sh["second"] > 0:
        a = 20 + int(sh["second"] * SR)
        k[a:a + len(w)] += 0.5 * w / w.sum()   # second dog engaging
    modes = [(f, d, g * (1.0 if f < 1000 else 0.4)) for f, d, g in sh["modes"]]
    y = modal(k, modes)
    y += bandpass(rng.normal(0, 1, n), 600, 2200) * np.exp(-np.arange(n) / (0.006 * SR)) * sh["noise"] * 0.3
    return lowpass(y, 2500, 2) * ref * 15.0


# ====================================================================== output

def write(path, x):
    # written in blocks: libsndfile's Vorbis encoder overflows its stack on one big write (long previews)
    x = np.clip(x, -1, 1).astype(np.float32)
    with sf.SoundFile(path, "w", SR, 1, format="OGG", subtype="VORBIS") as f:
        for i in range(0, len(x), 16384):
            f.write(x[i:i + 16384])


def softlimit(x, ceiling=0.84, knee=0.6):
    """Leaves everything below `knee` alone and bends the rest smoothly under `ceiling`."""
    a = np.abs(x)
    over = a > knee
    y = x.copy()
    room = ceiling - knee
    y[over] = np.sign(x[over]) * (knee + room * np.tanh((a[over] - knee) / room))
    return y


def rms(x):
    return float(np.sqrt(np.mean(x ** 2)))


def level_db(e, layer):
    """Loudness of a loop in dB re the top on-load loop. On-load rises by `span` from the lowest to the highest band,
    a share `pipe` of it as the engine comes into its powerband; overrun sits `off` below the top and falls `off_span`
    towards the bottom; idle is `idle` below the lowest on-load loop."""
    lv = e["level"]
    lo, hi = e["on"][0], e["on"][-1]

    def x(r):
        return min(1.0, max(0.0, np.log(r / lo) / np.log(hi / lo)))

    def on(r):
        pb = smoothstep(e["powerband"][0], e["powerband"][1], r / e["redline"])
        return -lv["span"] * (1 - ((1 - lv["pipe"]) * x(r) + lv["pipe"] * pb))
    if layer == "idle":
        return on(lo) + lv["idle"]
    if layer == "limiter":
        return lv["limiter"]
    kind, r = layer.split("-")
    return on(float(r)) if kind == "on" else lv["off"] - lv["off_span"] * (1 - x(float(r)))


def build(name):
    e = ENGINES[name]
    rng = np.random.default_rng(e["seed"])
    irs = exhaust_irs(e)
    ref = ref_level(e, irs, rng)
    if e.get("recorded"):
        # its loops, start and stop come from recordings (tools/sample_engine.py); only shift and pops are made here
        d = os.path.join(OUT, name)
        top = 0.2
        z = render_shift(e, ref, rng)
        write(os.path.join(d, "shift.ogg"), z * (SHIFT_PEAK / np.max(np.abs(z))))
        pe = ENGINES[e.get("pops_like", name)]   # whose exhaust the afterfire goes through
        if pe is not e:
            irs = exhaust_irs(pe)
            ref = ref_level(pe, irs, np.random.default_rng(pe["seed"]))
        for i in range(4):
            z = render_pop(pe, ref, irs, rng, i)
            write(os.path.join(d, f"pop{i + 1}.ogg"), z * (POP_KINDS[i % len(POP_KINDS)]["peak"] / np.max(np.abs(z))))
        print(f"== {name}: recorded / rendered engine, wrote shift and pops only (top level {top})")
        return {}
    loops = {}
    for r in e["on"]:
        loops[f"on-{r}"] = render_loop(e, r, "on", ref, irs, rng)
    for r in e["off"]:
        loops[f"off-{r}"] = render_loop(e, r, "off", ref, irs, rng)
    loops["idle"] = render_loop(e, e["idle"], "idle", ref, irs, rng)
    loops["limiter"] = render_loop(e, e["redline"], "limiter", ref, irs, rng)
    shots = {"start": render_start(e, ref, irs, rng), "stop": render_stop(e, ref, irs, rng), "shift": render_shift(e, ref, rng)}
    for i in range(4):
        shots[f"pop{i + 1}"] = render_pop(e, ref, irs, rng, i)

    # Level staging: every loop gets an explicit loudness (level_db), the top on-load loop at RMS 0.2; the odd spike
    # (misfire re-light, pop) is soft-limited below -1.5 dBFS (memoryless: loops stay seamless). One-shots share the
    # top loop's gain; the gear change is set to a -9 dBFS peak.
    top = rms(loops[f"on-{e['on'][-1]}"][0])
    gains = {k: 0.2 * 10 ** (level_db(e, k) / 20) / rms(v[0]) for k, v in loops.items()}
    g = 0.2 / top
    d = os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith(".ogg"):
            os.remove(os.path.join(d, f))
    report = {}
    for k, (y, rpm_exact, seam, m) in loops.items():
        z = softlimit(y * gains[k])
        write(os.path.join(d, k + ".ogg"), z)
        report[k] = dict(rpm=round(rpm_exact, 1), cycles=m, rms=round(rms(z), 4), peak=round(float(np.max(np.abs(z))), 3),
                         seam=float(f"{seam:.1e}"), seconds=round(len(z) / SR, 3))
    for k, y in shots.items():
        if k == "shift":
            z = y * (SHIFT_PEAK / np.max(np.abs(y)))
        elif k.startswith("pop"):
            z = y * (POP_KINDS[(int(k[3:]) - 1) % len(POP_KINDS)]["peak"] / np.max(np.abs(y)))
        else:
            z = softlimit(y * g)
        write(os.path.join(d, k + ".ogg"), z)
        report[k] = dict(rms=round(rms(z), 4), peak=round(float(np.max(np.abs(z))), 3), seconds=round(len(z) / SR, 3))
    print(f"== {name}  (idle {e['idle']}, redline {e['redline']}, on {list(e['on'])}, off {list(e['off'])})")
    for k, v in report.items():
        print(f"  {k:12s} {v}")
    return report


# ====================================================================== analysis

BANDS = ((0, 80), (80, 250), (250, 800), (800, 2000), (2000, 22050))


def metrics(y, sr=SR, cycle_hz=None):
    """The listening review's measurements, for any mono signal: level, crest factor, energy per band, what an 80 Hz
    high-pass (a small speaker) takes away, the spread of 50 ms RMS (5th to 95th percentile), the strongest spectral
    lines below 3 kHz and, given the engine-cycle rate (or estimated from the autocorrelation), the correlation of
    each full cycle with the next."""
    y = np.asarray(y, float)
    if y.ndim > 1:
        y = y.mean(axis=1)
    r = rms(y) + 1e-12
    pk = float(np.max(np.abs(y))) + 1e-12
    f, P = signal.welch(y, sr, nperseg=min(len(y), 8192))
    tot = P.sum() + 1e-30
    bands = [100 * P[(f >= lo) & (f < hi)].sum() / tot for lo, hi in BANDS]
    hp = signal.sosfilt(signal.butter(2, 80, "high", fs=sr, output="sos"), y)
    win = int(0.05 * sr)
    seg = np.sqrt(np.mean(y[: len(y) // win * win].reshape(-1, win) ** 2, axis=1)) + 1e-12
    spread = 20 * np.log10(np.percentile(seg, 95) / np.percentile(seg, 5))
    sel = f < 3000
    idx, _ = signal.find_peaks(P[sel])
    top = sorted(idx, key=lambda i: -P[sel][i])[:5]
    peaks = [(float(f[sel][i]), 10 * np.log10(P[sel][i] / P[sel][top[0]])) for i in top] if top else []
    if cycle_hz is None:
        # strongest autocorrelation peak between 8 and 120 Hz (one engine cycle)
        n = min(len(y), sr * 2)
        ac = signal.fftconvolve(y[:n], y[:n][::-1])[n - 1:]
        lo, hi = int(sr / 120), int(sr / 8)
        cycle_hz = sr / (lo + int(np.argmax(ac[lo:hi])))
    Pc = sr / cycle_hz
    cs = []
    for c in range(int(len(y) / Pc) - 2):
        a0 = int(round(c * Pc))
        A = y[a0:a0 + int(Pc)]
        best = -1.0
        for sft in range(-3, 4):
            b0 = int(round((c + 1) * Pc)) + sft
            B = y[b0:b0 + int(Pc)]
            if len(B) == len(A) and np.std(A) > 0 and np.std(B) > 0:
                best = max(best, float(np.corrcoef(A, B)[0, 1]))
        cs.append(best)
    return dict(rms_db=20 * np.log10(r), crest_db=20 * np.log10(pk / r), bands=bands,
                hp80_db=20 * np.log10(rms(hp) / r), spread_db=spread, peaks=peaks,
                cycle_hz=cycle_hz, cycle_corr=float(np.mean(cs)) if cs else float("nan"))


def metrics_line(m):
    return (f"{m['rms_db']:6.1f} {m['crest_db']:5.1f} | " + " ".join(f"{p:5.1f}" for p in m["bands"]) +
            f" | {m['hp80_db']:5.1f} {m['spread_db']:5.1f} | {m['cycle_corr']:.3f} | " +
            ", ".join(f"{hz:.0f}" for hz, _ in m["peaks"][:3]))


METRICS_HEAD = ("RMS dB crest | band % <80 80-250 250-800 800-2k >2k | HP80 dB 50ms-spread dB | cycle corr | "
                "strongest lines Hz")


def analyze(name):
    """The reviewer's measurements of every loop, plus the one-shots that the review compared across variants."""
    e = ENGINES[name]
    d = os.path.join(OUT, name)
    cyc = cycle_deg(e)
    print(f"== {name}: {METRICS_HEAD}")
    for k in [f"on-{r}" for r in e["on"]] + ["idle"] + [f"off-{r}" for r in e["off"]] + ["limiter"]:
        y, _ = sf.read(os.path.join(d, k + ".ogg"))
        rpm = e["redline"] if k == "limiter" else e["idle"] if k == "idle" else float(k.split("-")[1])
        print(f"  {k:10s} " + metrics_line(metrics(y, SR, rpm / 60.0 * 360.0 / cyc)))
    pops = [sf.read(os.path.join(d, f"pop{i}.ogg"))[0][: int(0.03 * SR)] for i in range(1, 5)]
    cc = [abs(np.corrcoef(pops[i], pops[j])[0, 1]) for i in range(4) for j in range(i + 1, 4)]
    sh = sf.read(os.path.join(d, "shift.ogg"))[0]
    print(f"  pops: first 30 ms correlation between variants {min(cc):.2f}..{max(cc):.2f} (1 vs 3: {cc[1]:.2f}); "
          f"shift peak {20 * np.log10(np.max(np.abs(sh))):.1f} dBFS")


def measure(paths, rpm=None, stroke=None):
    """--measure FILE... [--rpm R --stroke 2|4]: the same numbers for any recording (a reference engine, a ride)."""
    print(METRICS_HEAD)
    for path in paths:
        y, sr = sf.read(path)
        hz = rpm / 60.0 / (stroke / 2) if rpm and stroke else None
        print(f"  {os.path.basename(path)}: " + metrics_line(metrics(y, sr, hz)))


# ====================================================================== ride preview (offline mixer)

PREVIEW_GAIN = 0.8


def preview(trace_path, out_path):
    """Mixes the layers the way the game does, from a SimHarness --engine-trace CSV (one row per frame). All layers
    start together at their crank-aligned start, so they stay phase-locked as in the game."""
    with open(trace_path) as f:
        head = f.readline().strip().split(",")
        rows = [list(map(float, ln.strip().split(","))) for ln in f if ln.strip() and not ln.startswith("#")]
    meta = json.loads(open(trace_path + ".json").read())
    vehicle = meta["vehicle"]
    d = meta.get("loops_dir") or os.path.join(OUT, vehicle)
    data = np.array(rows)
    col = {h: i for i, h in enumerate(head)}
    t = data[:, col["t"]]
    n = int((t[-1] + 1.5) * SR)
    ts = np.arange(n) / SR
    out = np.zeros(n)
    for layer in meta["layers"]:
        buf, sr = sf.read(os.path.join(d, layer + ".ogg"))
        w = np.interp(ts, t, data[:, col["w_" + layer]], right=0)
        if np.max(w) < 1e-4:
            continue
        p = np.interp(ts, t, data[:, col["p_" + layer]], right=1)
        pos = np.cumsum(p) % len(buf)
        i0 = np.floor(pos).astype(int)
        fr = pos - i0
        y = buf[i0] * (1 - fr) + buf[(i0 + 1) % len(buf)] * fr
        out += y * w
    for ev in meta["events"]:
        buf, sr = sf.read(os.path.join(d, ev["sound"] + ".ogg"))
        i = int(ev["t"] * SR)
        pitch = ev.get("pitch", 1.0)
        src = np.interp(np.arange(0, len(buf) - 1, pitch), np.arange(len(buf)), buf) * ev.get("volume", 1.0)
        j = min(n, i + len(src))
        out[i:j] += src[: j - i]
    # one fixed gain for every ride and vehicle (no normalisation), so loudness compares across files
    out *= PREVIEW_GAIN
    pk = float(np.max(np.abs(out)))
    out = softlimit(out, 0.98, 0.9)
    write(out_path, out)
    print("preview written", out_path, f"{len(out) / SR:.2f} s (ride {t[-1]:.1f} s + engine-off tail), "
          f"peak {20 * np.log10(pk):.1f} dBFS before the limiter")


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "--preview":
        preview(args[1], args[2])
    elif args and args[0] == "--analyze":
        for name in (args[1:] or ENGINES.keys()):
            analyze(name)
    elif args and args[0] == "--measure":
        opt = {k: float(args[args.index(k) + 1]) for k in ("--rpm", "--stroke") if k in args}
        files = [a for i, a in enumerate(args[1:], 1) if not a.startswith("--") and args[i - 1] not in ("--rpm", "--stroke")]
        measure(files, opt.get("--rpm"), opt.get("--stroke"))
    else:
        for name in (args or ENGINES.keys()):
            build(name)
