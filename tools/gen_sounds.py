"""
Physically informed engine sound synthesis for the three vehicles (OGG Vorbis, mono, 44.1 kHz).

The model, per firing event:
  combustion -> exhaust blowdown pulse (smooth pressure pulse + turbulent rasp noise burst)
             -> exhaust pipe as a digital waveguide (feedback combs: open-end and expansion-chamber reflections)
             -> soft saturation (louder load = more harmonics) -> muffler (low-pass + Helmholtz resonances)
             -> radiation from the tailpipe (first difference)
  + intake (suction pulses and air rush through the airbox snorkel, opens up with the throttle)
  + mechanics (engine block modes struck by each combustion, valve train ticks on four-strokes, primary gear whine)
Cycle-to-cycle variation (amplitude, timing, misfires) is what separates a real engine from a buzzer: a lumpy idle,
a two-stroke "ring-ding" off the throttle, a tight bark at full load.

Output per vehicle, assets/dirtbike/sounds/engine/<vehicle>/:
  idle.ogg, on-<rpm>.ogg, off-<rpm>.ogg, limiter.ogg   seamless loops recorded at fixed rpm (the game crossfades
                                                       between neighbouring rpm layers and pitches each one a little)
  start.ogg, stop.ogg, pop1..4.ogg, shift.ogg          one-shots

Loops are exactly periodic: every random choice is drawn per cycle from a table of `m` cycles, so the excitation
repeats after m cycles and the (linear + memoryless) chain settles into the same period. No crossfaded seam.

Run:
  python tools/gen_sounds.py                      # all vehicles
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
C_HOT = 520.0   # speed of sound in hot exhaust gas, m/s
C_AIR = 343.0
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
OUT = os.path.join(ROOT, "assets", "dirtbike", "sounds", "engine")
LOOP_SECONDS = 2.4


# ====================================================================== engines

ENGINES = {
    # 250 cc two-stroke single: fires every revolution, expansion chamber, raspy, "ring-ding" off the throttle
    "dirtbike": dict(
        stroke=2, fires=(0.0,), idle=1750, redline=11800,
        on=(2600, 4200, 6000, 8200, 10600), off=(2800, 4300, 6500, 9500),
        blowdown=70, k_on=0.22, rasp=0.32, rasp_hf=0.05, drive=2.4,
        pipes=((0.62, -0.50, 0.30), (1.05, 0.45, 0.45)),      # (length m, reflection, loss) header+diffuser, baffle return
        muffler_fc=2800, muffler_peaks=((150, 1.2, 2.0), (720, 1.5, 2.0)),
        intake=0.22, intake_len=0.33, intake_bp=(380, 1600), intake_deg=150,
        mech=0.10, modes=((1900, 0.004, 1.0), (3300, 0.003, 0.8), (5200, 0.002, 0.5)),
        valve=0.0, whine=0.010, teeth=21,
        off_amp=0.17, off_sigma=0.45, off_misfire=0.28, idle_amp=0.34, idle_sigma=0.20, idle_misfire=0.10,
        idle_jitter=0.030, alt_misfire=True,
        start="kick", pops=0.35, seed=1,
    ),
    # big four-stroke parallel twin with a 270-degree crank (uneven 270/450 firing): deep, lumpy, smooth on load
    "enduro": dict(
        stroke=4, fires=(0.0, 270.0), idle=1350, redline=9600,
        on=(2200, 3500, 5100, 7000, 9000), off=(2100, 3300, 5100, 7800),
        blowdown=105, k_on=0.40, rasp=0.15, rasp_hf=0.02, drive=1.7,
        pipes=((0.95, -0.72, 0.35), (0.45, -0.40, 0.40)),
        muffler_fc=1500, muffler_peaks=((82, 3.0, 6.0), (240, 2.0, 3.0)),
        intake=0.30, intake_len=0.55, intake_bp=(200, 900), intake_deg=380,
        mech=0.055, modes=((1400, 0.005, 1.0), (2600, 0.004, 0.7), (4100, 0.003, 0.5)),
        valve=0.014, whine=0.006, teeth=23,
        off_amp=0.20, off_sigma=0.30, off_misfire=0.05, idle_amp=0.36, idle_sigma=0.16, idle_misfire=0.0,
        idle_jitter=0.022, alt_misfire=False,
        start="electric", pops=0.75, seed=7,
    ),
    # 450 cc four-stroke single: a thumper, every other revolution, big intake honk, crackles on the overrun
    "atv": dict(
        stroke=4, fires=(0.0,), idle=1650, redline=10400,
        on=(2400, 3900, 5700, 7800, 10000), off=(2600, 4000, 6100, 9000),
        blowdown=95, k_on=0.30, rasp=0.24, rasp_hf=0.035, drive=2.1,
        pipes=((0.78, -0.75, 0.32), (0.30, -0.35, 0.40)),
        muffler_fc=2100, muffler_peaks=((110, 2.5, 5.0), (420, 1.8, 2.5)),
        intake=0.28, intake_len=0.42, intake_bp=(280, 1200), intake_deg=360,
        mech=0.06, modes=((1600, 0.004, 1.0), (2900, 0.003, 0.8), (4600, 0.002, 0.5)),
        valve=0.018, whine=0.008, teeth=22,
        off_amp=0.18, off_sigma=0.35, off_misfire=0.08, idle_amp=0.34, idle_sigma=0.22, idle_misfire=0.03,
        idle_jitter=0.030, alt_misfire=False,
        start="electric", pops=1.0, seed=11,
    ),
}


# ====================================================================== filters

def comb(x, length_m, refl, damp, c=C_HOT):
    """Pipe of `length_m` with a reflection at its far end: y[n] = x[n] + refl * lowpass(y[n - round trip])."""
    d = max(2, int(round(2 * length_m / c * SR)))
    b = np.array([1.0, -damp])
    a = np.zeros(d + 1)
    a[0] = 1.0
    a[1] -= damp
    a[d] -= refl * (1 - damp)
    return signal.lfilter(b, a, x)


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


# ====================================================================== excitation

NOISE_SPAN = 8192


def noise_table(rng, count):
    """Band-limited noise rows for the turbulent part of each blowdown."""
    t = rng.normal(0, 1, (count, NOISE_SPAN))
    sos = signal.butter(2, (700, 7000), "band", fs=SR, output="sos")
    return signal.sosfilt(sos, t, axis=1) * 1.6


def add_pulses(buf, events, rise_ms, noise, rasp, sign=1.0):
    """events: (t samples, amplitude, width samples, noise row, rasp scale).
    Blowdown pressure pulse: a steep front (`rise_ms`, the port/valve snapping open under pressure) and an exponential
    decay over the blowdown, plus a turbulent noise burst riding on it."""
    n = len(buf)
    tr = max(0.02, rise_ms) * 1e-3 * SR
    for t, amp, w, ni, rs in events:
        if amp == 0:
            continue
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
    """All event lists of one render: exhaust and intake pulses, block strikes, valve ticks."""

    def __init__(self, n):
        self.n = n
        self.exhaust = []   # (t, amp, width, noise row, rasp scale)
        self.intake = []
        self.strike_t, self.strike_a = [], []
        self.tick_t, self.tick_a = [], []
        self.rpm_track = None   # per-sample rpm (for the gear whine), or a constant


def cycle_deg(e):
    return 360.0 * e["stroke"] / 2


def width_samples(e, deg, rpm):
    return max(2.0, deg / (6.0 * rpm) * SR)


def build_events_periodic(e, rpm, mode, m, periods, rng):
    """Constant-rpm events, every random draw indexed by cycle % m: exactly periodic over m cycles."""
    cyc = cycle_deg(e)
    P = SR * 60.0 / rpm * (cyc / 360.0)       # samples per cycle
    L = int(round(P * m))
    P = L / m                                  # the loop length is exactly m cycles
    rpm = SR * 60.0 / P * (cyc / 360.0)
    n = L * periods
    ex = Excitation(n)
    ex.rpm_track = rpm
    nf = len(e["fires"])
    par = mode_params(e, mode, rpm)
    amps = np.clip(rng.normal(par["amp"], par["amp"] * par["sigma"], (m, nf)), 0.0, None)
    jit = rng.normal(0, par["jitter"], (m, nf))
    miss = rng.random((m, nf))
    rasp_v = np.clip(rng.normal(1.0, 0.25, (m, nf)), 0.2, None)
    tick_v = 1 + 0.15 * rng.normal(0, 1, (m, nf, 2))
    for c in range(m):
        for j in range(nf):
            p = par["misfire"]
            if e["alt_misfire"] and p > 0:
                p = min(0.95, p * (1.8 if c % 2 else 0.3))   # two-stroke "four-stroking": every other rev misses
            if miss[c, j] < p:
                amps[c, j] *= 0.08
    cut = limiter_pattern(m) if mode == "limiter" else None
    w_ex = width_samples(e, e["blowdown"], rpm)
    w_in = width_samples(e, 150, rpm)
    for c in range(m * periods):
        cm = c % m
        for j, ph in enumerate(e["fires"]):
            t = (c + ph / cyc + jit[cm, j]) * P
            a = amps[cm, j] * (0.0 if cut is not None and cut[cm] else 1.0)
            ex.exhaust.append((t, a, w_ex, cm * nf + j, rasp_v[cm, j]))
            ex.intake.append((t + e["intake_deg"] / cyc * P, par["throttle"] * (0.6 + 0.4 * a / max(par["amp"], 1e-6)),
                              w_in, cm * nf + j + 7, 0.6))
            ex.strike_t.append(t)
            ex.strike_a.append(0.35 + 0.65 * min(1.0, a))
            if e["stroke"] == 4 and e["valve"] > 0:
                for q, (vdeg, va) in enumerate(((ph + 380, 1.0), (ph + 590, 0.8))):
                    ex.tick_t.append((c + vdeg / cyc) * P)
                    ex.tick_a.append(va * tick_v[cm, j, q])
    return ex, L, rpm


def limiter_pattern(m):
    """Ignition cut: bursts of firing then 2-3 cut cycles (a rev limiter bouncing at 10-15 Hz)."""
    pat, r = [], np.random.default_rng(99)
    while len(pat) < m:
        pat += [False] * int(r.integers(4, 7)) + [True] * int(r.integers(2, 4))
    return np.array(pat[:m])


def mode_params(e, mode, rpm):
    frac = rpm / e["redline"]
    if mode in ("on", "limiter"):
        return dict(amp=0.55 + 0.45 * frac ** 0.5, sigma=0.06, jitter=0.004, misfire=0.0, throttle=1.0,
                    drive=e["drive"], k=e["k_on"], rasp=e["rasp"])
    if mode == "off":
        return dict(amp=e["off_amp"], sigma=e["off_sigma"], jitter=0.012, misfire=e["off_misfire"], throttle=0.12,
                    drive=1.0, k=e["k_on"] * 2.5, rasp=e["rasp"] * 0.7)
    return dict(amp=e["idle_amp"], sigma=e["idle_sigma"], jitter=e["idle_jitter"], misfire=e["idle_misfire"],
                throttle=0.25, drive=1.2, k=e["k_on"] * 2.0, rasp=e["rasp"] * 0.6)


def build_events_sweep(e, rpm, amp, throttle, rng, misfire=0.0, sigma=0.08, jitter=0.006):
    """Time-varying rpm (per-sample array); amp/throttle per-sample arrays. For one-shots."""
    n = len(rpm)
    ex = Excitation(n)
    ex.rpm_track = rpm
    cyc = cycle_deg(e)
    theta = np.cumsum(rpm / 60.0 * 360.0 / SR)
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
            ex.exhaust.append((t, a, width_samples(e, e["blowdown"], r), nrow, 1.0))
            ti = t + e["intake_deg"] / 360.0 * SR * 60.0 / r
            ex.intake.append((ti, throttle[i], width_samples(e, 150, r), nrow + 3, 0.6))
            ex.strike_t.append(t)
            ex.strike_a.append(0.35 + 0.65 * min(1.0, a))
            if e["stroke"] == 4 and e["valve"] > 0:
                for vdeg, va in ((380, 1.0), (590, 0.8)):
                    ex.tick_t.append(t + vdeg / 360.0 * SR * 60.0 / r)
                    ex.tick_a.append(va)
            nrow += 1
    return ex


# ====================================================================== the chain

def render(e, ex, par, noise, ref, rng, rush_noise=None):
    n = ex.n
    # --- exhaust
    x = np.zeros(n)
    add_pulses(x, ex.exhaust, par["k"], noise, par["rasp"])
    raw = x.copy()
    for length, refl, damp in e["pipes"]:
        x = comb(x, length, refl, damp)
    x = np.tanh(x / ref * par["drive"]) * ref / par["drive"]      # load-dependent saturation
    for f, q, g in e["muffler_peaks"]:
        x = peaking(x, f, q, g)
    x = lowpass(x, e["muffler_fc"], 2)
    x = x + np.diff(x, prepend=x[0]) * (SR / (2 * np.pi * 1200))  # tailpipe radiation: rises 6 dB/oct above ~1.2 kHz
    # leaked rasp: the high-frequency part of the blowdown noise that the packing does not stop
    x += e["rasp_hf"] * highpass(raw, 2500) * par["rasp"] / max(e["rasp"], 1e-6) * 4.0

    # --- intake
    y = np.zeros(n)
    add_pulses(y, ex.intake, 1.2, noise, 0.5, sign=-1.0)
    if rush_noise is not None:
        env = np.abs(lowpass(y, 60, 1))
        y += rush_noise[:n] * (0.15 + env / (np.max(env) + 1e-9)) * par["throttle"] * 0.35
    y = comb(y, e["intake_len"], 0.55, 0.35, C_AIR)
    y = bandpass(y, *e["intake_bp"])

    # --- mechanics
    s = np.zeros(n)
    add_clicks(s, ex.strike_t, ex.strike_a)
    mech = modal(s, e["modes"]) * 40.0
    if e["valve"] > 0:
        v = np.zeros(n)
        add_clicks(v, ex.tick_t, ex.tick_a)
        mech += e["valve"] / e["mech"] * modal(v, ((4700, 0.0012, 1.0), (6900, 0.0008, 0.7))) * 60.0
    rpm = ex.rpm_track
    if np.isscalar(rpm):
        phase = np.arange(n) * (rpm / 60.0 * e["teeth"] / SR)
    else:
        phase = np.cumsum(rpm / 60.0 * e["teeth"] / SR)
    whine = np.sin(2 * np.pi * phase) + 0.35 * np.sin(4 * np.pi * phase)

    out = x + e["intake"] * y * 3.0 + e["mech"] * mech + e["whine"] * whine * ref * 0.6
    return highpass(out, 28, 2)


def periodic_noise(rng, L, periods):
    """Air rush noise that repeats every L samples (so loops stay seamless)."""
    base = bandpass(np.tile(rng.normal(0, 1, L), 3), 300, 2600)[L:2 * L]
    return np.tile(base, periods)


def render_loop(e, rpm, mode, ref, rng):
    target_cycles = LOOP_SECONDS * rpm / 60.0 / (e["stroke"] / 2)
    m = max(8, int(round(target_cycles)))
    periods = 4   # take the third period: settled, and away from the buffer ends
    ex, L, rpm_exact = build_events_periodic(e, rpm, mode, m, periods, rng)
    noise = noise_table(rng, m * len(e["fires"]) + 16)
    par = mode_params(e, mode, rpm_exact)
    y = render(e, ex, par, noise, ref, rng, periodic_noise(rng, L, periods))
    seg = y[2 * L:3 * L]
    seam = np.max(np.abs(y[L:2 * L] - seg)) / (np.max(np.abs(seg)) + 1e-12)   # steady-state check
    # start the loop at the quietest point of a cycle (smallest codec error at the wrap)
    P = L / m
    env = np.convolve(np.abs(seg), np.ones(64) / 64, mode="same")
    start = int(np.argmin(env[: int(P)]))
    loop = np.roll(seg, -start)
    return loop, rpm_exact, seam


def ref_level(e, rng):
    """Pre-saturation scale of the top on-load layer: shared by all layers so their levels stay physical."""
    rpm = e["on"][-1]
    m = 24
    ex, L, rpm_exact = build_events_periodic(e, rpm, "on", m, 2, rng)
    noise = noise_table(rng, m * len(e["fires"]) + 16)
    x = np.zeros(ex.n)
    add_pulses(x, ex.exhaust, e["k_on"], noise, e["rasp"])
    for length, refl, damp in e["pipes"]:
        x = comb(x, length, refl, damp)
    return 2.5 * np.sqrt(np.mean(x[L:] ** 2))


# ====================================================================== one-shots

def env_curve(t, pts):
    """Piecewise-linear curve through (time, value) points."""
    ts, vs = zip(*pts)
    return np.interp(t, ts, vs)


def render_start(e, ref, rng):
    dur = 2.0
    n = int(dur * SR)
    t = np.arange(n) / SR
    idle, red = e["idle"], e["redline"]
    out = np.zeros(n)
    if e["start"] == "kick":
        catch = 0.30
        rpm = env_curve(t, [(0, 0), (0.06, 420), (catch, 520), (catch + 0.06, 3200), (0.55, 0.52 * red),
                            (0.85, 1.6 * idle), (1.25, idle), (dur, idle)])
        # the kick: a dull clunk through the frame
        k = np.zeros(n)
        k[int(0.035 * SR)] = 1.0
        out += modal(k, ((95, 0.05, 1.0), (240, 0.03, 0.6), (780, 0.015, 0.5), (2100, 0.006, 0.3))) * ref * 3.0
    else:
        catch = 0.62
        rpm = env_curve(t, [(0, 0), (0.05, 260), (catch, 330), (catch + 0.08, 2600), (0.95, 0.40 * red),
                            (1.25, 1.4 * idle), (1.55, idle), (dur, idle)])
        # starter motor: geared whine plus the commutator buzz, loaded by each compression
        st = t < catch + 0.04
        mot = np.cumsum(np.where(st, 3400.0 / 60 * 11, 0) / SR)
        whine = (np.sin(2 * np.pi * mot) + 0.5 * np.sin(2 * np.pi * 2.03 * mot)) * st
        buzz = signal.sawtooth(2 * np.pi * np.cumsum(np.where(st, 3400.0 / 60 * 2, 0) / SR)) * st
        comp = 0.6 + 0.4 * np.sin(2 * np.pi * np.cumsum(rpm / 60.0 / (e["stroke"] / 2) * len(e["fires"]) / SR)) ** 2
        m_env = np.clip(t / 0.03, 0, 1) * np.clip((catch + 0.04 - t) / 0.04, 0, 1)
        out += bandpass(0.6 * whine + 0.4 * buzz, 150, 3000) * comp * m_env * ref * 0.12
    fired = (t > catch).astype(float)
    amp = fired * env_curve(t, [(0, 0.03), (catch, 0.05), (catch + 0.01, 0.9), (0.9, 0.7), (1.3, e["idle_amp"]),
                                (dur, e["idle_amp"])]) + (1 - fired) * 0.05
    thr = env_curve(t, [(0, 0.05), (catch, 0.1), (catch + 0.05, 0.9), (0.9, 0.3), (1.3, 0.25), (dur, 0.25)])
    ex = build_events_sweep(e, rpm, amp, thr, rng, sigma=0.15, jitter=0.01)
    noise = noise_table(rng, len(ex.exhaust) + 8)
    par = dict(k=e["k_on"] * 1.5, rasp=e["rasp"], drive=e["drive"], throttle=0.6)
    out += render(e, ex, par, noise, ref, rng)
    fade = np.clip((dur - t) / 0.45, 0, 1)
    return out * fade


def render_stop(e, ref, rng):
    dur = 1.3
    n = int(dur * SR)
    t = np.arange(n) / SR
    idle = e["idle"]
    rpm = env_curve(t, [(0, idle), (0.12, idle * 0.9), (0.55, idle * 0.45), (0.85, idle * 0.15), (1.0, 0), (dur, 0)])
    amp = env_curve(t, [(0, e["idle_amp"]), (0.15, 0.8 * e["idle_amp"]), (0.5, 0.45 * e["idle_amp"]), (0.8, 0.2 * e["idle_amp"]),
                        (1.0, 0.0), (dur, 0)])
    ex = build_events_sweep(e, rpm, amp, np.full(n, 0.15), rng, misfire=0.35, sigma=0.4, jitter=0.02)
    noise = noise_table(rng, len(ex.exhaust) + 8)
    par = dict(k=e["k_on"] * 2.5, rasp=e["rasp"] * 0.6, drive=1.0, throttle=0.15)
    out = render(e, ex, par, noise, ref, rng)
    # the last compression rocks the crank back: a soft thump
    k = np.zeros(n)
    k[int(0.98 * SR)] = 1.0
    out += modal(k, ((70, 0.06, 1.0), (180, 0.03, 0.5))) * ref * 0.8
    return out * np.clip(t / 0.01, 0, 1)


def render_pop(e, ref, rng, variant):
    """Afterfire on the overrun: unburnt mixture lighting off in the hot pipe. Short, sharp, bright."""
    dur = 0.4
    n = int(dur * SR)
    count = (1, 2, 3, 5)[variant % 4]
    x = np.zeros(n)
    noise = noise_table(rng, count + 2)
    t0 = 0.01
    ev = []
    for i in range(count):
        a = (1.0 if i == 0 else rng.uniform(0.3, 0.8)) * rng.uniform(0.8, 1.2)
        ev.append((t0 * SR, a, rng.uniform(10, 22), i, 1.6))
        t0 += rng.uniform(0.018, 0.07)
    add_pulses(x, ev, 0.08, noise, 1.0)
    for length, refl, damp in e["pipes"]:
        x = comb(x, length, refl * 0.8, damp)
    x = np.tanh(x / ref * 3.0) * ref / 3.0
    x = lowpass(x, min(6000, e["muffler_fc"] * 2.2), 2)
    x = x + np.diff(x, prepend=0) * (SR / (2 * np.pi * 1200))
    return highpass(x, 60, 2) * np.clip((dur - np.arange(n) / SR) / 0.1, 0, 1)


def render_shift(e, ref, rng):
    """Gear change: the dogs engaging, felt through the frame more than heard."""
    n = int(0.25 * SR)
    k = np.zeros(n)
    k[40] = 1.0
    k[40 + int(rng.integers(60, 120))] = 0.4
    y = modal(k, ((210, 0.025, 1.0), (640, 0.014, 0.7), (1380, 0.008, 0.5), (2950, 0.004, 0.35)))
    y += bandpass(rng.normal(0, 1, n), 1500, 6000) * np.exp(-np.arange(n) / (0.004 * SR)) * 0.02
    return y * ref * 2.2


# ====================================================================== output

def write(path, x):
    # written in blocks: libsndfile's Vorbis encoder overflows its stack on one big write (long previews)
    x = np.clip(x, -1, 1).astype(np.float32)
    with sf.SoundFile(path, "w", SR, 1, format="OGG", subtype="VORBIS") as f:
        for i in range(0, len(x), 16384):
            f.write(x[i:i + 16384])


def rms(x):
    return float(np.sqrt(np.mean(x ** 2)))


def build(name):
    e = ENGINES[name]
    rng = np.random.default_rng(e["seed"])
    ref = ref_level(e, rng)
    loops = {}
    for r in e["on"]:
        loops[f"on-{r}"] = render_loop(e, r, "on", ref, rng)
    for r in e["off"]:
        loops[f"off-{r}"] = render_loop(e, r, "off", ref, rng)
    loops["idle"] = render_loop(e, e["idle"], "idle", ref, rng)
    loops["limiter"] = render_loop(e, e["redline"], "limiter", ref, rng)
    shots = {"start": render_start(e, ref, rng), "stop": render_stop(e, ref, rng), "shift": render_shift(e, ref, rng)}
    for i in range(4):
        shots[f"pop{i + 1}"] = render_pop(e, ref, rng, i)

    # Level staging: keep the physical order (idle quiet, full load loud) but compress it (exponent 0.75), the game
    # mixes on top. One gain for the whole vehicle, so the layers crossfade without level jumps.
    top = rms(loops[f"on-{e['on'][-1]}"][0])
    gains = {}
    for k, (y, _, _) in loops.items():
        gains[k] = (rms(y) / top) ** -0.25
    for k in shots:
        gains[k] = 1.0
    peak = max(np.max(np.abs(loops[k][0] * gains[k])) for k in loops)
    g = 0.92 / peak
    d = os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    report = {}
    for k, (y, rpm_exact, seam) in loops.items():
        z = y * gains[k] * g
        write(os.path.join(d, k + ".ogg"), z)
        report[k] = dict(rpm=round(rpm_exact, 1), rms=round(rms(z), 4), peak=round(float(np.max(np.abs(z))), 3),
                         seam=float(f"{seam:.2e}"), seconds=round(len(z) / SR, 3))
    for k, y in shots.items():
        z = y * g
        pk = np.max(np.abs(z))
        if pk > 0.95:
            z *= 0.95 / pk
        write(os.path.join(d, k + ".ogg"), z)
        report[k] = dict(rms=round(rms(z), 4), peak=round(float(np.max(np.abs(z))), 3), seconds=round(len(z) / SR, 3))
    print(f"== {name}  (idle {e['idle']}, redline {e['redline']}, on {list(e['on'])}, off {list(e['off'])})")
    for k, v in report.items():
        print(f"  {k:12s} {v}")
    return report


# ====================================================================== ride preview (offline mixer)

def preview(trace_path, out_path):
    """Mixes the layers the way the game does, from a SimHarness --engine-trace CSV (one row per frame)."""
    with open(trace_path) as f:
        head = f.readline().strip().split(",")
        rows = [list(map(float, ln.strip().split(","))) for ln in f if ln.strip() and not ln.startswith("#")]
    meta = json.loads(open(trace_path + ".json").read())
    vehicle = meta["vehicle"]
    d = os.path.join(OUT, vehicle)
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
    pk = np.max(np.abs(out))
    if pk > 0.98:
        out *= 0.98 / pk
    write(out_path, out)
    print("preview written", out_path, f"{t[-1]:.1f} s, peak {pk:.2f}")


if __name__ == "__main__":
    args = sys.argv[1:]
    if args and args[0] == "--preview":
        preview(args[1], args[2])
    else:
        for name in (args or ENGINES.keys()):
            build(name)
