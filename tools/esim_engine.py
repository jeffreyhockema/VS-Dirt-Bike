#!/usr/bin/env python3
"""
Engine layers rendered by Engine Simulator (AngeTheGreat's engine-sim, MIT: https://github.com/ange-yaghi/engine-sim).

Engine Simulator models the engine itself: crank, pistons, valves, combustion and the gas in the intake and exhaust,
and makes its sound from the exhaust flow. tools/esim/esrender (built by tools/esim/setup.sh) runs an engine script
(tools/esim/engines/*.mr) without a window, on a simulated dyno that holds the crank at a set rpm while the throttle is
wherever we put it. So each of the game's layers is the engine at exactly the layer's rpm, on full throttle (on-load)
or closed (overrun), and the crank angle is known at every sample: every loop is a whole number of engine cycles that
starts at the same crank angle, which is what the game's phase alignment (EngineSound.AlignPhase) assumes.

    python tools/esim_engine.py --build atv               # writes assets/dirtbike/sounds/engine/atv/ layers + start/stop
                                                           # (build atv first: dirtbike and enduro reuse its tone match)
    python tools/esim_engine.py --demo atv OUT.wav [IR..]  # a ride gesture per exhaust impulse response, to compare
    python tools/esim_engine.py --render atv SCHED OUT     # a raw render of a schedule (see tools/esim/esrender.cpp)

The renders are cached in tools/esim/.work by schedule and engine settings. Needs numpy, scipy, soundfile.
"""
import csv
import hashlib
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import soundfile as sf
from scipy import signal

HERE = os.path.dirname(os.path.abspath(__file__))
ESIM = os.path.join(HERE, "esim")
EXE = os.path.join(ESIM, ".build", "render", "Release", "esrender.exe")
LIB = os.path.join(ESIM, ".build", "engine-sim")      # the renderer's working folder: its es/ script library
WORK = os.path.join(ESIM, ".work")
OUT = os.path.join(HERE, "..", "assets", "dirtbike", "sounds", "engine")
SR = 44100

ENTITIES = os.path.join(HERE, "..", "assets", "dirtbike", "entities")

# Per vehicle: the engine script and how the layers are made. idle, redline, stroke and the on / off layer rpm come
# from the entity json's engine block (vehicle(name)), so the loops always match what the game asks for.
VEHICLES = {
    "atv": dict(
        script="atv450.mr", node="atv450",
        ir="minimal_muffling_02",          # exhaust impulse response (engine-sim sound library; picked by ear)
        idle_throttle=0.0,                 # idle: the dyno holds idle rpm with the throttle at its idle stop
        loop_s=4.0,                        # loop length (whole cycles)
        # cycle-to-cycle combustion variation (esrender --cycle-var: relative std. dev. of each combustion's burning
        # efficiency and flame speed), set for a 1.5-2 dB cycle energy spread on load (was 0.3 dB, perfectly regular)
        cycle_var=(0.04, 0.12),
        low_var=(2600, 0.8),               # the slowest loops were the roughest (a cycle 6.5 dB weak at 1900)
        # loudness re the top on-load loop: on-load rises lo -> hi over the band (log rpm), overrun off_drop below
        # on-load at its rpm (lo at the bottom of the band -> hi at the top: engine braking keeps more presence at high
        # rpm), idle and limiter fixed; gain_db: the whole vehicle
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 7.0), idle=-17.0, limiter=-1.0, gain_db=0.0),
        # the intake (simulated inflow -> airbox): its level re the exhaust at the top on-load loop, and the airbox's
        # resonant band (Hz); the simulation sets its level everywhere else
        intake=dict(db=-16.0, band=(250, 900)),
        # tone match: the long-term spectrum of a real quad's on-load cycles (eq.rpm) on our on-load layers near
        # eq.layers; the other vehicles reuse the curve this gives (same synthesizer, same exhaust response)
        eq=dict(file="bsb_0712.wav", trim=(0.0, 32.3), max_rpm=5000, rpm=(2600, 4700), layers=(3500, 4700),
                max_db=12.0),
    ),
    "dirtbike": dict(
        script="mx250.mr", node="mx250", ir="minimal_muffling_02", idle_throttle=0.0, loop_s=4.0,
        cycle_var=(0.06, 0.20),            # this engine needs more for the same spread (0.08 / 0.25 had odd 9 dB weak cycles)
        idle_var=0.3,
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 8.0), idle=-17.0, limiter=-1.0, gain_db=1.5),
        intake=dict(db=-12.0, band=(500, 2000)),   # airbox right under the rider
        eq="atv",
        # on top of the ATV's tone match: a small race single is leaner in the lows and raspier (Hz lo, Hz hi, dB)
        post_eq=((80, 160, -3), (160, 250, -3), (350, 600, 2), (800, 1500, 4), (1500, 3000, 5), (3000, 5000, 4),
                 (6000, 10000, 1)),
        # overrun only, on top: its overrun was 2-3x brighter than on-load (above 1 kHz 23-38 % vs 8-13 %)
        off_eq=((250, 500, 1), (1000, 2000, -1.5), (2000, 5000, -2.5)),
        # it has little power to spare at its redline and barely reaches a limiter there (one lazy cut a second):
        # the limiter is rendered cutting at this rpm, where it bounces hard, and pitched up to the redline
        limiter_rev=10600,
    ),
    "enduro": dict(
        script="twin890.mr", node="twin890", ir="minimal_muffling_02", idle_throttle=0.0, loop_s=4.0,
        cycle_var=(0.05, 0.15),
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 7.0), idle=-16.0, limiter=-1.0, gain_db=0.5),
        intake=dict(db=-12.0, band=(180, 800)),   # two runners into one big airbox
        eq="atv",
        # a big twin: less boom, more mid growl
        post_eq=((80, 160, -2), (160, 250, -3), (350, 600, 3), (800, 1500, 4), (1500, 3000, 3), (3000, 5000, 2),
                 (6000, 10000, 0)),
    ),
}


def vehicle(name, **override):
    """VEHICLES[name] plus the engine block of assets/dirtbike/entities/<name>.json (idle, redline, stroke, on, off)."""
    import re
    txt = open(os.path.join(ENTITIES, name + ".json"), encoding="utf-8").read()
    blk = txt[txt.index("engine: {"):]
    blk = blk[:blk.index("}")]
    blk = re.sub(r"//[^\n]*", "", blk)
    num = lambda k: float(re.search(k + r"\s*:\s*([0-9.]+)", blk).group(1))
    arr = lambda k: [int(x) for x in re.search(k + r"\s*:\s*\[([^\]]*)\]", blk).group(1).split(",")]
    v = dict(VEHICLES[name], name=name, idle=int(num("idle")), redline=int(num("redline")),
             stroke=int(num("stroke")), on=arr("on"), off=arr("off"))
    v["rev_limit"] = v["redline"] + 100
    v.update(override)
    return v


# ====================================================================== rendering

def _main_script(v, path, **args):
    a = dict(rev_limit=f"{args.get('rev_limit', v['rev_limit'])} * units.rpm",
             exhaust_ir=f"ir_lib.{args.get('ir', v['ir'])}")
    eng = os.path.join(ESIM, "engines", v["script"]).replace("\\", "/")
    with open(path, "w") as f:
        f.write('import "engine_sim.mr"\n'
                f'import "{eng}"\n'
                "units units()\n"
                "impulse_response_library ir_lib()\n"
                "public node main_render {\n"
                f"    set_engine({v['node']}({', '.join(f'{k}: {x}' for k, x in a.items())}))\n"
                f"    set_transmission({v['node']}_transmission())\n"
                f"    set_vehicle({v['node']}_vehicle())\n"
                "}\n"
                "main_render()\n")


def render(v, schedule, **args):
    """Runs a schedule (list of 'seconds hold|free|start|kill throttle [ramp]' lines). Returns (audio, frames):
    audio float32 at SR (unscaled synthesizer units), frames a dict of per-frame arrays (t, rpm, hold_rpm, throttle,
    dyno_torque, cycle_angle, audio_n). Cached by content."""
    if not os.path.exists(EXE):
        sys.exit(f"{EXE} is missing: run tools/esim/setup.sh")
    os.makedirs(WORK, exist_ok=True)
    with open(os.path.join(ESIM, "engines", v["script"]), "rb") as f:
        src = f.read()
    cv = list(args.pop("cycle_var", v.get("cycle_var", (0.0, 0.0))))
    key = hashlib.sha1(src + json.dumps([schedule, args, v["rev_limit"], v["ir"], v["node"], v["script"]]
                                        + ([cv] if any(cv) else [])).encode()
                       + open(EXE, "rb").read(65536)).hexdigest()[:16]
    pre = os.path.join(WORK, key)
    if not os.path.exists(pre + ".wav") or not os.path.exists(pre + ".intake.wav"):
        with open(pre + ".sched", "w") as f:
            f.write("\n".join(schedule) + "\n")
        _main_script(v, pre + ".mr", **args)
        cmd = [EXE, pre + ".mr", pre + ".sched", pre] + (["--cycle-var", str(cv[0]), str(cv[1])] if any(cv) else [])
        r = subprocess.run(cmd, cwd=LIB, capture_output=True, text=True)
        if r.returncode != 0 or not os.path.exists(pre + ".wav"):
            log = os.path.join(LIB, "error_log.log")
            sys.exit(f"esrender failed: {r.stderr.strip()}\n" + (open(log).read() if os.path.exists(log) else ""))
    x, sr = sf.read(pre + ".wav", dtype="float32")
    assert sr == SR
    with open(pre + ".csv") as f:
        rows = list(csv.DictReader(f))
    frames = {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    ink, _ = sf.read(pre + ".intake.wav", dtype="float32", always_2d=True)
    n = min(len(ink), len(x))
    frames["intake_flow"] = np.pad(ink[:n, 0].astype(np.float64), (0, len(x) - n), mode="edge")   # mol/s in
    frames["intake_press"] = np.pad(ink[:n, 1].astype(np.float64), (0, len(x) - n), mode="edge")  # Pa over 1 atm
    return x.astype(np.float64), frames


def render_many(v, jobs, **args):
    """jobs: {name: schedule}. Renders in parallel (each render is single-threaded)."""
    with ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) - 2)) as ex:
        futs = {k: ex.submit(render, v, s, **args) for k, s in jobs.items()}
        return {k: f.result() for k, f in futs.items()}


SETTLE = 1.4     # seconds on the dyno before a loop is taken (the gas dynamics settle)


def hold_schedule(v, rpm, throttle, length):
    return ["0.6 start 0.2", f"0.8 {rpm} {throttle} ramp", f"{SETTLE + length + 0.6:.3f} {rpm} {throttle}"]


# ====================================================================== loops

def wraps(fr, t0):
    """Audio sample positions (fractional) where the crank passes cycle angle 0, after time t0."""
    t, a, n = fr["t"], fr["cycle_angle"], fr["audio_n"]
    out = []
    for k in range(1, len(t)):
        if t[k] < t0 or a[k] >= a[k - 1]:
            continue
        w = (2 * np.pi * fr["rpm"][k]) / 60.0                 # rad/s
        tw = t[k - 1] + (4 * np.pi - a[k - 1]) / w            # crossing time (the crank speed barely changes in a frame)
        out.append(n[k - 1] + (tw - t[k - 1]) * SR)
    return np.array(out)


def _cut(x, s, L, F):
    """x[s:s+L] with its first F samples crossfaded from what came after it (x[s+L:s+L+F]): a seamless loop."""
    y = x[s:s + L].copy()
    fade = np.sin(np.linspace(0, np.pi / 2, F)) ** 2
    y[:F] = y[:F] * fade + x[s + L:s + L + F] * (1 - fade)
    return y


def hold_loop(v, x, fr, rpm, length, extra=None):
    """A loop of whole cycles from a dyno hold: starts where the crank passes cycle angle 0, lasts about `length`.
    The cycle count is chosen so the loop is a near-integer number of samples, and the last 15 ms crossfade into what
    the engine played next (so the wrap joins two real neighbouring cycles). `extra` (same clock, e.g. the intake) is
    cut at the same samples; returns (loop, cycles) or (loop, cycles, extra loop)."""
    period = SR * 60.0 * (v["stroke"] / 2) / rpm
    w = wraps(fr, fr["t"][0] + 1.4 + SETTLE)
    if len(w) == 0:
        raise RuntimeError(f"no crank cycle found at {rpm} rpm")
    s = int(round(w[0]))
    best = min(range(max(1, int(length * SR / period) - 3), int(length * SR / period) + 4),
               key=lambda c: abs(c * period - round(c * period)))
    L = int(round(best * period))
    F = int(0.015 * SR)
    if s + L + F > len(x):
        raise RuntimeError(f"render too short for a {best}-cycle loop at {rpm} rpm")
    if extra is not None:
        return _cut(x, s, L, F), best, _cut(extra, s, L, F)
    return _cut(x, s, L, F), best


def loops(v, **args):
    """Every loop, as {key: (exhaust loop, cycles, rpm)}, and the intake cut at the same samples {key: intake loop}."""
    jobs = {}
    for r in v["on"]:
        jobs[f"on-{r}"] = hold_schedule(v, r, 1.0, v["loop_s"])
    for r in v["off"]:
        jobs[f"off-{r}"] = hold_schedule(v, r, 0.0, v["loop_s"])
    hi = dict(args, rev_limit=v["redline"] + 1500)     # the dyno holds below the limiter
    cv = v.get("cycle_var", (0.0, 0.0))
    low = v.get("low_var")             # (rpm, share): loops below rpm get that share of the variation
    lowk = {k for k in jobs if low and float(k.split("-")[1]) < low[0]}
    res = render_many(v, {k: s for k, s in jobs.items() if k not in lowk}, **hi)
    if lowk:
        res.update(render_many(v, {k: jobs[k] for k in lowk}, **dict(hi, cycle_var=(cv[0] * low[1], cv[1] * low[1]))))
    res["idle"] = render(v, hold_schedule(v, v["idle"], v["idle_throttle"], v["loop_s"] * 1.5),
                         **dict(hi, cycle_var=(cv[0] * v.get("idle_var", IDLE_VAR), cv[1] * v.get("idle_var", IDLE_VAR))))
    out, ink = {}, {}
    for k, (x, fr) in res.items():
        rpm = v["idle"] if k == "idle" else float(k.split("-")[1])
        y, c, yi = hold_loop(v, x, fr, rpm, v["loop_s"] * (1.5 if k == "idle" else 1.0), intake_audio(v, fr, len(x)))
        out[k] = (y, c, rpm)
        ink[k] = yi
    # the limiter: pulled up to just under the cut on the dyno at full throttle, then let go into the limiter; a
    # stretch of bouncing, crossfaded round
    cut = v.get("limiter_rev", v["rev_limit"])
    x, fr = render(v, ["0.6 start 0.2", f"1.6 {cut - 400} 1.0 ramp", "0.3 free 1.0", "2.6 free 1.0"],
                   **dict(args, rev_limit=cut))
    t0 = 0.6 + 1.6 + 0.6
    s, L, F = int(t0 * SR), int(1.5 * SR), int(0.04 * SR)
    y = _cut(x, s, L, F)
    yi = _cut(intake_audio(v, fr, len(x)), s, L, F)
    lim = fr["rpm"][(fr["t"] > t0) & (fr["t"] < t0 + 1.5)]
    if lim.max() < cut - 400:
        raise RuntimeError(f"the engine does not reach its limiter ({lim.max():.0f} rpm)")
    if "limiter_rev" in v:
        # bouncing off a lower cut: pitch it up (circular resampling keeps the loop seamless) so its mean rpm sits
        # just under the redline, where the bounce of an engine that cuts at the redline sits
        k = lim.mean() / (v["redline"] - 100)
        y = signal.resample(y, int(round(len(y) * k)))
        yi = signal.resample(yi, len(y))
    out["limiter"] = (y, 1, float(v["redline"]))
    ink["limiter"] = yi
    return out, ink


def intake_audio(v, fr, n):
    """The intake's sound from the simulated air flowing in from the atmosphere (esrender's intake capture): a small
    opening radiates as a monopole, so the pressure it sends out follows the rate of change of the inflow. That goes
    through the airbox (`intake.band`: a second-order resonance between its Helmholtz low end and its snorkel, plus a
    gentle low-pass above), so each vehicle's induction roar has its own colour. Unscaled; same clock as the exhaust
    audio (both run on the simulation's time)."""
    q = fr["intake_flow"][:n]
    d = np.gradient(q) * SR
    lo, hi = v["intake"]["band"]
    d = signal.sosfilt(signal.butter(4, 9000, fs=SR, output="sos"), d)          # the simulation's step texture
    d = signal.sosfilt(signal.butter(1, (lo, hi), "band", fs=SR, output="sos"), d)
    return signal.sosfilt(signal.butter(1, hi * 2.5, fs=SR, output="sos"), d)


REGIONS = ((320, 650), (1000, 16000))     # the low-mid exhaust resonances; the rasp above


def region_db(y, lo, hi):
    """Share of the loop's energy between lo and hi Hz, in dB."""
    f, p = signal.welch(y, SR, nperseg=8192)
    return 10 * np.log10(p[(f >= lo) & (f < hi)].sum() / p.sum())


def even_brightness(lp, kind, strength=1.0, max_db=5.0):
    """One loop is only ever heard from about half-way to its neighbours, so a resonance that makes a single loop much
    brighter or duller than the loops either side makes the sound jump as the revs pass it (the ATV's 8000 rpm loop
    had 4-6 dB more at 400-500 Hz than its neighbours: its harmonics land on a pipe resonance). For each of REGIONS,
    pull each loop's share onto the straight-line trend over log rpm. Returns {key: (dB per region)}."""
    ks = [k for k in lp if k.startswith(kind + "-")]
    r = np.log([lp[k][2] for k in ks])
    out = {k: [] for k in ks}
    for lo, hi in REGIONS:
        h = np.array([region_db(lp[k][0], lo, hi) for k in ks])
        trend = np.polyval(np.polyfit(r, h, 1), r)
        for k, tr, hh in zip(ks, trend, h):
            out[k].append(float(np.clip(strength * (tr - hh), -max_db, max_db)))
    return out


def region_curve(c, gains):
    """Gain curve on the third-octave centres for a gain per REGIONS entry (0 dB below 200 Hz)."""
    bands = [(200, 200, 0.0)] + [(lo, hi, gd) for (lo, hi), gd in zip(REGIONS, gains)]
    return post_curve(c, bands)


def post_curve(c, bands):
    """A gentle EQ from (lo Hz, hi Hz, dB) bands: each band's gain at its centres, interpolated over log frequency
    between bands, flat beyond the first and last, then smoothed over a third of an octave either side."""
    xs, ys = [], []
    for lo, hi, db in bands:
        xs += [np.log(lo), np.log(hi)]
        ys += [db, db]
    g = np.interp(np.log(c), xs, ys, left=0.0, right=0.0)
    return np.convolve(np.pad(g, 1, mode="edge"), [0.25, 0.5, 0.25], mode="valid")


# ====================================================================== tone match

def _bands(f):
    return np.exp(np.arange(np.log(20), np.log(20000), np.log(2) / 3))


def _smooth_db(f, p, centres):
    """Third-octave power in dB at the centres."""
    out = []
    for c in centres:
        m = (f >= c / 2 ** (1 / 6)) & (f < c * 2 ** (1 / 6))
        out.append(10 * np.log10(np.mean(p[m]) + 1e-30) if m.any() else np.nan)
    return np.array(out)


def tone_match(v, lp):
    """Gain curve (dB per third octave) that gives the rendered on-load layers the long-term spectrum of a real
    recording of a quad at the same rpm (eq.file, its on-load cycles in eq.rpm). Clipped to +-max_db, flat outside
    30 Hz - 12 kHz, and level-neutral (the curve's power-weighted mean is 0 dB)."""
    e = v.get("eq")
    if not e:
        return None
    if isinstance(e, str):          # reuse the curve another vehicle's build found
        rec = json.load(open(os.path.join(ESIM, f"{e}-build.json")))["tone_match"]
        return np.array(rec["centres"]), np.array(rec["db"]), 0
    sys.path.insert(0, HERE)
    import sample_engine as se
    s = se.Source(os.path.join(se.REC, e["file"]), SR, v["stroke"] // 2, v["idle"], trim=e["trim"],
                  max_rpm=e.get("max_rpm"))
    m = (s.state == "on") & (s.rpm > e["rpm"][0]) & (s.rpm < e["rpm"][1]) & s.ok
    real = np.concatenate([s.y[s.ep[i]:s.ep[i] + int(s.P[i])] for i in np.where(m)[0]])
    ours = np.concatenate([lp[f"on-{r}"][0] for r in e["layers"]])
    n = 1 << 15
    f, pr = signal.welch(real, SR, nperseg=n)
    _, po = signal.welch(ours, SR, nperseg=n)
    c = _bands(f)
    g = _smooth_db(f, pr, c) - _smooth_db(f, po, c)
    ok = (c >= 30) & (c <= 12000) & np.isfinite(g)
    g = np.where(ok, g, np.nan)
    g = np.interp(np.arange(len(c)), np.where(ok)[0], g[ok])          # flat beyond the edges
    w = 10 ** (_smooth_db(f, po, c) / 10)
    w = np.where(np.isfinite(w), w, 0)
    g -= 10 * np.log10(np.sum(w * 10 ** (g / 10)) / np.sum(w))         # level-neutral on our spectrum
    return c, np.clip(g, -e["max_db"], e["max_db"]), int(m.sum())


def eq_gain(c, g, n):
    """Linear gain per rfft bin for an n-sample signal."""
    f = np.fft.rfftfreq(n, 1 / SR)
    gd = np.interp(np.log(np.maximum(f, 1.0)), np.log(c), g)
    return 10 ** (gd / 20)


def eq_loop(y, c, g):
    """Circular (seamless) filtering of a loop."""
    return np.fft.irfft(np.fft.rfft(y) * eq_gain(c, g, len(y)), len(y))


def eq_oneshot(y, c, g):
    pad = 1 << int(np.ceil(np.log2(len(y) + SR)))
    return np.fft.irfft(np.fft.rfft(y, pad) * eq_gain(c, g, pad), pad)[:len(y)]


# ====================================================================== build

# start: crank 0.7 s with the throttle cracked open (they all catch by about 0.65 s), run free 0.4 s, then the dyno
# eases the revs down to idle and holds them there; START_S = when idle is reached (the entity json's startTime).
# START_OVER: the catch flare is levelled to at most this much over the idle loop (unlevelled it is 19-28 dB over the
# dyno-held idle, which the mix lifts a long way)
START_S = 0.7 + 0.4 + 0.7
START_OVER = 8.0
IDLE_VAR = 0.4    # idle gets this share of the cycle variation (an idling engine is lumpy enough already)
POP_DB = -4.0     # afterfire pops this much under their old peak levels


def start_schedule(v):
    return ["0.7 start 0.25", "0.4 free 0.0", f"0.7 {v['idle']} 0.0 ramp", f"0.6 {v['idle']} 0.0"]


def level_ride(x, ceiling, gain_only=False):
    """A slow gain rider: holds the 50 ms RMS at or under `ceiling` (10 ms attack, 150 ms release)."""
    n = int(0.05 * SR)
    env = np.sqrt(np.convolve(x ** 2, np.ones(n) / n, mode="same")) + 1e-12
    want = np.minimum(1.0, ceiling / env)
    g = np.empty_like(want)
    a, r, cur = np.exp(-1 / (0.010 * SR)), np.exp(-1 / (0.150 * SR)), 1.0
    for i, w in enumerate(want):
        cur = w + (cur - w) * (a if w < cur else r)
        g[i] = cur
    return g if gain_only else x * g


def afterfire(v, c=None, g=None):
    """Afterfire pops sent through the vehicle's own exhaust: the pressure spikes of unburnt mixture lighting off in
    the pipe (tools/gen_sounds.py POP_KINDS: a crack, a dull double thud, a crackle, a triple bang), convolved with
    the same exhaust impulse response as the engine, then the same EQ, so they sit in the engine's sound."""
    sys.path.insert(0, HERE)
    import gen_sounds as gs
    ir, sr = sf.read(os.path.join(LIB, "es", "sound-library", "new", v["ir"] + ".wav"))
    if ir.ndim > 1:
        ir = ir.mean(axis=1)
    if sr != SR:
        ir = signal.resample(ir, int(round(len(ir) * SR / sr)))
    rng = np.random.default_rng(int(hashlib.sha1(v["name"].encode()).hexdigest()[:8], 16))
    out = []
    for k in gs.POP_KINDS:
        n = int(0.4 * SR)
        x = np.zeros(n)
        noise = gs.noise_table(rng, k["count"] + 2)
        t0, ev = 0.003, []
        for j in range(k["count"]):
            a = (1.0 if j == 0 else rng.uniform(0.35, 0.9)) * rng.uniform(0.8, 1.2)
            ev.append((t0 * SR, a, rng.uniform(*k["width"]), j, rng.uniform(*k["rasp"]), rng.uniform(*k["rise"])))
            t0 += rng.uniform(*k["gap"])
        gs.add_pulses(x, ev, noise, 1.0)
        y = signal.fftconvolve(x, ir)[:n]
        if c is not None:
            y = eq_oneshot(y, c, g)
        y = gs.highpass(y, 60, 2) * np.clip((0.4 - np.arange(n) / SR) / 0.1, 0, 1)
        out.append(y * (k["peak"] * 10 ** (POP_DB / 20) / np.max(np.abs(y))))
    return out


def _rms(x):
    return float(np.sqrt(np.mean(x ** 2)))


STARTER_DB = -9.0   # the starter motor's RMS while cranking, re the idle loop


def starter_motor(v, fr, caught, n):
    """The electric starter, which the simulation drives but does not sound: a DC motor geared to the crank (ratio
    `ratio`), so it slows and labours on every compression stroke, as the simulated cranking speed shows. Commutator
    whine (`bars` per motor turn), the pinion meshing with the ring gear (`teeth` per motor turn), brush noise riding
    on the commutation, and a solenoid clunk as it engages. Runs from the start until 0.1 s after the engine catches,
    then fades out over 80 ms. Unscaled."""
    p = v.get("starter", {})
    ratio, bars, teeth = p.get("ratio", 14.0), p.get("bars", 10), p.get("teeth", 9)
    t = np.arange(n) / SR
    rpm = np.interp(t, fr["t"], fr["rpm"])
    m = rpm * ratio / 60.0                                     # motor revolutions per second
    ph = np.cumsum(m) / SR
    mean = np.mean(m[t < caught]) if np.any(t < caught) else np.mean(m)
    load = np.clip(1 + 1.2 * (mean - m) / max(mean, 1e-6), 0.4, 2.2)   # slower = more current = louder
    rng = np.random.default_rng(int(hashlib.sha1((v["name"] + "starter").encode()).hexdigest()[:8], 16))
    whine = (np.sin(2 * np.pi * bars * ph) + 0.45 * np.sin(2 * np.pi * 2 * bars * ph + 0.7)
             + 0.2 * np.sin(2 * np.pi * 3 * bars * ph + 1.9))
    mesh = (np.sin(2 * np.pi * teeth * ph) + 0.6 * np.sign(np.sin(2 * np.pi * teeth * ph)) * 0.5)
    mesh = signal.sosfilt(signal.butter(2, (150, 700), "band", fs=SR, output="sos"), mesh)
    brush = signal.sosfilt(signal.butter(2, (2000, 6000), "band", fs=SR, output="sos"), rng.normal(0, 1, n))
    brush *= 0.5 + 0.5 * np.abs(np.sin(np.pi * bars * ph))
    y = (0.55 * whine + 1.0 * mesh / (np.std(mesh) + 1e-12) * 0.5 + 0.25 * brush) * load
    env = np.clip(t / 0.02, 0, 1) * np.clip(1 - (t - caught - 0.1) / 0.08, 0, 1)
    y *= env
    # the solenoid throwing the pinion in: a short dull clunk
    k = np.zeros(n)
    k[int(0.004 * SR)] = 1.0
    clunk = signal.sosfilt(signal.butter(2, (120, 900), "band", fs=SR, output="sos"), k)
    clunk *= np.exp(-t / 0.03)
    return y / (_rms(y[t < caught]) + 1e-12) + 2.5 * clunk / (np.max(np.abs(clunk)) + 1e-12)


def _play(buf, pitch, n):
    pos = (np.arange(n) * pitch) % len(buf)
    i0 = np.floor(pos).astype(int)
    fr = pos - i0
    return buf[i0] * (1 - fr) + buf[(i0 + 1) % len(buf)] * fr


def xfade_rho(out, v):
    """Per rpm interval, the correlation of its two loops as the game plays them at the crossfade's midpoint (both
    pitched to the interval's geometric middle, both from crank angle 0): the on-load bands, then idle and the
    overrun bands (EngineSpec.XfadeOn / XfadeOff)."""
    res = {}
    for kind, keys in (("on", [f"on-{r}" for r in v["on"]]), ("off", ["idle"] + [f"off-{r}" for r in v["off"]])):
        rr = []
        for ka, kb in zip(keys[:-1], keys[1:]):
            a, b = out[ka][2], out[kb][2]
            m, n = np.sqrt(a * b), 4 * SR
            x, y = _play(out[ka][0], m / a, n), _play(out[kb][0], m / b, n)
            rr.append(float(np.mean(x * y) / np.sqrt(np.mean(x ** 2) * np.mean(y ** 2))))
        res[kind] = rr
    return res


def write_xfade(name, rho):
    """Puts xfadeOn / xfadeOff into the entity json's engine block (after its off: line)."""
    import re
    path = os.path.join(ENTITIES, name + ".json")
    txt = open(path, encoding="utf-8", newline="").read()
    nl = "\r\n" if "\r\n" in txt else "\n"
    line = lambda ind: (f"{ind}xfadeOn: [{', '.join(f'{x:.2f}' for x in rho['on'])}], "
                        f"xfadeOff: [{', '.join(f'{x:.2f}' for x in rho['off'])}],")
    txt = re.sub(r"[ \t]*xfadeOn:[^\n]*\n", "", txt)
    m = re.search(r"([ \t]*)off\s*:\s*\[[^\]]*\],?[ \t]*\r?\n", txt[txt.index("engine: {"):])
    at = txt.index("engine: {") + m.end()
    txt = txt[:at] + line(m.group(1)) + nl + txt[at:]
    open(path, "w", encoding="utf-8", newline="").write(txt)


def off_curve(c, v):
    return post_curve(c, v["off_eq"]) if v.get("off_eq") else np.zeros(len(c))


def build(name, out_dir=None, parts="both", write_assets=True, **override):
    """Renders and writes every layer, start, stop and pops for a vehicle. parts: "both" (shipped), or "exhaust" /
    "intake" alone at their levels in the full mix (for listening to each source); only "both" records the build."""
    sys.path.insert(0, HERE)
    import gen_sounds as gs
    v = vehicle(name, **override)
    lp, ink = loops(v)
    tm = tone_match(v, lp)
    sh = {}
    c = g = None
    if tm:
        c, g, ncyc = tm
        print(f"  tone match ({v['eq'] if isinstance(v['eq'], str) else v['eq']['file']}, {ncyc} cycles):",
              " ".join(f"{cc:.0f}:{gg:+.0f}" for cc, gg in zip(c[::3], g[::3])))
        g_tone = g.copy()
        if v.get("post_eq"):
            g = g + post_curve(c, v["post_eq"])
            print("  + vehicle EQ:", " ".join(f"{cc:.0f}:{gg:+.1f}" for cc, gg in zip(c[::3], post_curve(c, v["post_eq"])[::3])))
        lp = {k: (eq_loop(y, c, g + (off_curve(c, v) if k.startswith("off-") else 0)), cy, r) for k, (y, cy, r) in lp.items()}
    # the intake, mixed under the exhaust: one gain per vehicle, so that at its loudest (re the exhaust) on full
    # throttle it sits intake.db under the exhaust; everywhere else the simulation decides how loud it is (closed
    # throttle: the plate chokes the flow and the intake goes nearly quiet; low revs: slower air, weaker pulses)
    topk = f"on-{v['on'][-1]}"
    peak = max((_rms(ink[k]) / _rms(lp[k][0]), k) for k in lp if k.startswith("on-"))
    k_in = 10 ** (v["intake"]["db"] / 20) / peak[0]
    ink = {k: y * k_in for k, y in ink.items()}
    rel = {k: 20 * np.log10(_rms(ink[k]) / _rms(lp[k][0]) + 1e-12) for k in lp}
    print("  intake re exhaust (dB):", " ".join(f"{k}:{d:+.0f}" for k, d in rel.items()))
    both = {k: (y + ink[k], cy, r) for k, (y, cy, r) in lp.items()}
    if tm:
        for kind in ("on", "off"):
            sh.update(even_brightness(both, kind))
        print("  evening (dB, 320-650 Hz / above 1 kHz):", " ".join(f"{k}:{a:+.1f}/{b:+.1f}" for k, (a, b) in sh.items()))
        for k, dd in sh.items():
            lp[k] = (eq_loop(lp[k][0], c, region_curve(c, dd)), lp[k][1], lp[k][2])
            ink[k] = eq_loop(ink[k], c, region_curve(c, dd))
            both[k] = (lp[k][0] + ink[k], lp[k][1], lp[k][2])
    lv = v["levels"]
    top = _rms(both[topk][0])
    lo, hi = np.log(v["on"][0]), np.log(v["on"][-1])

    def frac(r):
        return np.clip((np.log(r) - lo) / (hi - lo), 0, 1)

    def on_db(r):
        return lv["on"][0] + frac(r) * (lv["on"][1] - lv["on"][0])

    def off_drop(r):
        dd = lv["off_drop"]
        return dd[0] + frac(r) * (dd[1] - dd[0]) if isinstance(dd, (tuple, list)) else dd
    natural, scale = {}, {}
    for k, (y, cy, r) in list(both.items()):
        natural[k] = 20 * np.log10(_rms(y) / top)
        want = (lv["idle"] if k == "idle" else lv["limiter"] if k == "limiter"
                else on_db(r) - (off_drop(r) if k.startswith("off-") else 0.0))
        scale[k] = (top / _rms(y)) * 10 ** (want / 20)
    pick = {"both": lambda k: both[k][0], "exhaust": lambda k: lp[k][0], "intake": lambda k: ink[k]}[parts]
    gain = 0.2 / top * 10 ** (lv.get("gain_db", 0.0) / 20)
    d = out_dir or os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith(".ogg") and (f.startswith(("on-", "off-", "pop")) or f in ("idle.ogg", "limiter.ogg", "start.ogg", "stop.ogg")):
            os.remove(os.path.join(d, f))
    out = {}
    for k, (y, cy, r) in both.items():
        z = gs.softlimit(pick(k) * scale[k] * gain)
        out[k] = (z, cy, r)
        gs.write(os.path.join(d, k + ".ogg"), z)
        print(f"  {k:10s} {r:6.0f} rpm  cycles {cy:3d}  natural {natural[k]:6.1f} dB  intake {rel[k]:+5.0f} dB  rms {20 * np.log10(_rms(z) + 1e-12):5.1f} dB"
              f"  peak {np.max(np.abs(z)):.2f}  {len(z) / SR:.2f} s")
    # start: the starter cranks with the throttle cracked open, the engine catches and flares, and the dyno eases it
    # down to exactly idle rpm by START_S (the game's startTime: the idle loop fades in over its last 0.35 s while
    # this fades out); stop: ignition off from idle. Both at the idle loop's gain (same engine, same units), with the
    # intake; the start also gets the starter motor.
    k_idle = scale["idle"]
    idle_rms = _rms(both["idle"][0] * k_idle)
    x, fr = render(v, start_schedule(v))
    xi = intake_audio(v, fr, len(x)) * k_in
    if tm:
        x = eq_oneshot(x, c, g)
    caught = fr["t"][np.argmax(fr["rpm"] > 0.8 * v["idle"])]
    if fr["rpm"].max() < 0.8 * v["idle"] or caught > 1.0:
        raise RuntimeError(f"the engine does not catch on the starter (max {fr['rpm'].max():.0f} rpm)")
    n = int(START_S * SR)
    ride = level_ride((x + xi)[:n] * k_idle, idle_rms * 10 ** (START_OVER / 20), gain_only=True)   # from the full sound,
    eng = {"both": x + xi, "exhaust": x, "intake": xi}[parts][:n] * k_idle * ride             # so the parts add up
    mot = starter_motor(v, fr, caught, n) * idle_rms * 10 ** (STARTER_DB / 20)
    st = eng + (mot if parts == "both" else 0)
    st *= np.clip((START_S - np.arange(n) / SR) / 0.35, 0, 1) ** 0.5
    gs.write(os.path.join(d, "start.ogg"), gs.softlimit(st * gain))
    pre = ["0.6 start 0.2", f"0.8 {v['idle']} {v['idle_throttle']} ramp", f"{SETTLE:.3f} {v['idle']} {v['idle_throttle']}"]
    x, fr = render(v, pre + ["1.6 kill 0.0"])
    xi = intake_audio(v, fr, len(x)) * k_in
    if tm:
        x = eq_oneshot(x, c, g)
    s0 = int((0.6 + 0.8 + SETTLE - 0.05) * SR)
    sp = {"both": x + xi, "exhaust": x, "intake": xi}[parts][s0:s0 + int(1.5 * SR)] * k_idle
    sp *= np.clip(np.arange(len(sp)) / (0.02 * SR), 0, 1)
    gs.write(os.path.join(d, "stop.ogg"), gs.softlimit(sp * gain))
    print(f"  start (catches at {caught:.2f} s, starter motor {STARTER_DB:+.0f} dB re idle) / stop rendered; gain {gain:.3g}")
    for i, z in enumerate(afterfire(v, c, g if tm else None)):
        gs.write(os.path.join(d, f"pop{i + 1}.ogg"), z * (0 if parts == "intake" else 1))
    print("  pops rendered through the exhaust response")
    if parts == "both" and out_dir is None:
        rho = xfade_rho(out, v)
        write_xfade(name, rho)
        print("  crossfade correlation (written to the entity json): on", " ".join(f"{x:+.2f}" for x in rho["on"]),
              "/ idle+off", " ".join(f"{x:+.2f}" for x in rho["off"]))
        with open(os.path.join(ESIM, f"{name}-build.json"), "w") as f:   # what the layers were made from
            json.dump(dict(engine=v["script"], ir=v["ir"], levels=lv, cycle_var=v.get("cycle_var"), idle_var=v.get("idle_var"),
                           post_eq=v.get("post_eq"), off_eq=v.get("off_eq"), intake=v["intake"], intake_re_exhaust_db=rel,
                           brightness_db=sh, natural_db=natural,
                           tone_match=None if not tm else dict(centres=list(map(float, c)), db=list(map(float, g_tone)))), f,
                      indent=1)
    return out


# ====================================================================== demo

def demo_schedule(v):
    lo, hi = int(v["idle"] * 1.5), int(v["redline"] * 0.97)
    return ["0.6 start 0.2", "1.0 free 0.0",                                  # idle
            "0.25 free 0.6", "1.0 free 0.0", "0.35 free 1.0", "1.3 free 0.0",   # two blips
            f"0.5 {lo} 1.0 ramp", f"3.5 {hi} 1.0 ramp",                       # full-throttle pull under load
            f"2.5 {lo} 0.0 ramp", f"1.0 {lo} 0.0", "1.2 free 0.0"]            # off-throttle run-down, then idle


def demo(name, out_wav, irs=None):
    """The same ride gesture (idle, two blips, a loaded full-throttle pull to the redline, an overrun run-down) once per
    exhaust impulse response, 0.7 s apart, each loudness-normalised; prints the order."""
    v = vehicle(name)
    irs = irs or [v["ir"]]
    res = {ir: render(v, demo_schedule(v), ir=ir, rev_limit=v["redline"] + 1500) for ir in irs}
    parts = []
    for ir in irs:
        x = res[ir][0]
        x = x / (np.percentile(np.abs(x), 99.9) + 1e-30) * 0.7
        parts += [x, np.zeros(int(0.7 * SR))]
        print(f"  {sum(len(p) for p in parts[:-2]) / SR:6.1f} s  {ir}")
    sf.write(out_wav, np.clip(np.concatenate(parts), -1, 1).astype(np.float32), SR, subtype="PCM_16")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["--build"]:
        build(a[1])
    elif a[:1] == ["--demo"]:
        demo(a[1], a[2], a[3:] or None)
    elif a[:1] == ["--render"]:
        v = vehicle(a[1])
        x, fr = render(v, [ln.strip() for ln in open(a[2]) if ln.strip() and not ln.startswith("#")])
        sf.write(a[3] + ".wav", (x / np.max(np.abs(x)) * 0.9).astype(np.float32), SR, subtype="PCM_16")
    else:
        print(__doc__)
