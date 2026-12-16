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
        # loudness re the top on-load loop: on-load rises lo -> hi over the band (log rpm), overrun off_drop below
        # on-load at its rpm (lo at the bottom of the band -> hi at the top: engine braking keeps more presence at high
        # rpm), idle and limiter fixed; gain_db: the whole vehicle
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 7.0), idle=-17.0, limiter=-1.0, gain_db=0.0),
        # tone match: the long-term spectrum of a real quad's on-load cycles (eq.rpm) on our on-load layers near
        # eq.layers; the other vehicles reuse the curve this gives (same synthesizer, same exhaust response)
        eq=dict(file="bsb_0712.wav", trim=(0.0, 32.3), max_rpm=5000, rpm=(2600, 4700), layers=(3500, 4700),
                max_db=12.0),
    ),
    "dirtbike": dict(
        script="mx250.mr", node="mx250", ir="minimal_muffling_02", idle_throttle=0.0, loop_s=4.0,
        cycle_var=(0.08, 0.25),            # this engine needs more for the same spread
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 8.0), idle=-17.0, limiter=-1.0, gain_db=1.5),
        eq="atv",
        # on top of the ATV's tone match: a small race single is leaner in the lows and raspier (Hz lo, Hz hi, dB)
        post_eq=((80, 160, -3), (160, 250, -3), (350, 600, 2), (800, 1500, 4), (1500, 3000, 5), (3000, 5000, 4),
                 (6000, 10000, 1)),
        # it has little power to spare at its redline and barely reaches a limiter there (one lazy cut a second):
        # the limiter is rendered cutting at this rpm, where it bounces hard, and pitched up to the redline
        limiter_rev=10600,
    ),
    "enduro": dict(
        script="twin890.mr", node="twin890", ir="minimal_muffling_02", idle_throttle=0.0, loop_s=4.0,
        cycle_var=(0.05, 0.15),
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 7.0), idle=-16.0, limiter=-1.0, gain_db=0.5),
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
    if not os.path.exists(pre + ".wav"):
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


def hold_loop(v, x, fr, rpm, length):
    """A loop of whole cycles from a dyno hold: starts where the crank passes cycle angle 0, lasts about `length`.
    The cycle count is chosen so the loop is a near-integer number of samples, and the last 15 ms crossfade into what
    the engine played next (so the wrap joins two real neighbouring cycles)."""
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
    y = x[s:s + L].copy()
    fade = np.sin(np.linspace(0, np.pi / 2, F)) ** 2
    y[:F] = y[:F] * fade + x[s + L:s + L + F] * (1 - fade)
    return y, best


def loops(v, **args):
    jobs = {}
    for r in v["on"]:
        jobs[f"on-{r}"] = hold_schedule(v, r, 1.0, v["loop_s"])
    for r in v["off"]:
        jobs[f"off-{r}"] = hold_schedule(v, r, 0.0, v["loop_s"])
    hi = dict(args, rev_limit=v["redline"] + 1500)     # the dyno holds below the limiter
    res = render_many(v, {k: s for k, s in jobs.items()}, **hi)
    cv = v.get("cycle_var", (0.0, 0.0))
    res["idle"] = render(v, hold_schedule(v, v["idle"], v["idle_throttle"], v["loop_s"] * 1.5),
                         **dict(hi, cycle_var=(cv[0] * IDLE_VAR, cv[1] * IDLE_VAR)))
    out = {}
    for k, (x, fr) in res.items():
        rpm = v["idle"] if k == "idle" else float(k.split("-")[1])
        y, c = hold_loop(v, x, fr, rpm, v["loop_s"] * (1.5 if k == "idle" else 1.0))
        out[k] = (y, c, rpm)
    # the limiter: pulled up to just under the cut on the dyno at full throttle, then let go into the limiter; a
    # stretch of bouncing, crossfaded round
    cut = v.get("limiter_rev", v["rev_limit"])
    x, fr = render(v, ["0.6 start 0.2", f"1.6 {cut - 400} 1.0 ramp", "0.3 free 1.0", "2.6 free 1.0"],
                   **dict(args, rev_limit=cut))
    t0 = 0.6 + 1.6 + 0.6
    s, L, F = int(t0 * SR), int(1.5 * SR), int(0.04 * SR)
    y = x[s:s + L].copy()
    fade = np.sin(np.linspace(0, np.pi / 2, F)) ** 2
    y[:F] = y[:F] * fade + x[s + L:s + L + F] * (1 - fade)
    lim = fr["rpm"][(fr["t"] > t0) & (fr["t"] < t0 + 1.5)]
    if lim.max() < cut - 400:
        raise RuntimeError(f"the engine does not reach its limiter ({lim.max():.0f} rpm)")
    if "limiter_rev" in v:
        # bouncing off a lower cut: pitch it up (circular resampling keeps the loop seamless) so its mean rpm sits
        # just under the redline, where the bounce of an engine that cuts at the redline sits
        k = lim.mean() / (v["redline"] - 100)
        y = signal.resample(y, int(round(len(y) * k)))
    out["limiter"] = (y, 1, float(v["redline"]))
    return out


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


def level_ride(x, ceiling):
    """A slow gain rider: holds the 50 ms RMS at or under `ceiling` (10 ms attack, 150 ms release)."""
    n = int(0.05 * SR)
    env = np.sqrt(np.convolve(x ** 2, np.ones(n) / n, mode="same")) + 1e-12
    want = np.minimum(1.0, ceiling / env)
    g = np.empty_like(want)
    a, r, cur = np.exp(-1 / (0.010 * SR)), np.exp(-1 / (0.150 * SR)), 1.0
    for i, w in enumerate(want):
        cur = w + (cur - w) * (a if w < cur else r)
        g[i] = cur
    return x * g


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


def build(name, out_dir=None, **override):
    sys.path.insert(0, HERE)
    import gen_sounds as gs
    v = vehicle(name, **override)
    lp = loops(v)
    tm = tone_match(v, lp)
    sh = {}
    if tm:
        c, g, ncyc = tm
        print(f"  tone match ({v['eq'] if isinstance(v['eq'], str) else v['eq']['file']}, {ncyc} cycles):",
              " ".join(f"{cc:.0f}:{gg:+.0f}" for cc, gg in zip(c[::3], g[::3])))
        g_tone = g.copy()
        if v.get("post_eq"):
            g = g + post_curve(c, v["post_eq"])
            print("  + vehicle EQ:", " ".join(f"{cc:.0f}:{gg:+.1f}" for cc, gg in zip(c[::3], post_curve(c, v["post_eq"])[::3])))
        lp = {k: (eq_loop(y, c, g), cy, r) for k, (y, cy, r) in lp.items()}
        for kind in ("on", "off"):
            sh.update(even_brightness(lp, kind))
        print("  evening (dB, 320-650 Hz / above 1 kHz):", " ".join(f"{k}:{a:+.1f}/{b:+.1f}" for k, (a, b) in sh.items()))
        lp.update({k: (eq_loop(lp[k][0], c, region_curve(c, d)), lp[k][1], lp[k][2]) for k, d in sh.items()})
    lv = v["levels"]
    top = _rms(lp[f"on-{v['on'][-1]}"][0])
    lo, hi = np.log(v["on"][0]), np.log(v["on"][-1])

    def frac(r):
        return np.clip((np.log(r) - lo) / (hi - lo), 0, 1)

    def on_db(r):
        return lv["on"][0] + frac(r) * (lv["on"][1] - lv["on"][0])

    def off_drop(r):
        d = lv["off_drop"]
        return d[0] + frac(r) * (d[1] - d[0]) if isinstance(d, (tuple, list)) else d
    natural, scale = {}, {}
    for k, (y, cy, r) in list(lp.items()):
        natural[k] = 20 * np.log10(_rms(y) / top)
        want = (lv["idle"] if k == "idle" else lv["limiter"] if k == "limiter"
                else on_db(r) - (off_drop(r) if k.startswith("off-") else 0.0))
        scale[k] = (top / _rms(y)) * 10 ** (want / 20)
        lp[k] = (y * scale[k], cy, r)
    gain = 0.2 / top * 10 ** (lv.get("gain_db", 0.0) / 20)
    d = out_dir or os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith(".ogg") and (f.startswith(("on-", "off-", "pop")) or f in ("idle.ogg", "limiter.ogg", "start.ogg", "stop.ogg")):
            os.remove(os.path.join(d, f))
    for k, (y, cy, r) in lp.items():
        z = gs.softlimit(y * gain)
        gs.write(os.path.join(d, k + ".ogg"), z)
        print(f"  {k:10s} {r:6.0f} rpm  cycles {cy:3d}  natural {natural[k]:6.1f} dB  rms {20 * np.log10(_rms(z)):5.1f} dB"
              f"  peak {np.max(np.abs(z)):.2f}  {len(z) / SR:.2f} s")
    # start: the starter cranks with the throttle cracked open, the engine catches and flares, and the dyno eases it
    # down to exactly idle rpm by START_S (the game's startTime: the idle loop fades in over its last 0.35 s while
    # this fades out); stop: ignition off from idle. Both at the idle loop's gain (same engine, same units).
    k_idle = scale["idle"]
    x, fr = render(v, start_schedule(v))
    if tm:
        x = eq_oneshot(x, c, g)
    caught = fr["t"][np.argmax(fr["rpm"] > 0.8 * v["idle"])]
    if fr["rpm"].max() < 0.8 * v["idle"] or caught > 1.0:
        raise RuntimeError(f"the engine does not catch on the starter (max {fr['rpm'].max():.0f} rpm)")
    st = level_ride(x[:int(START_S * SR)] * k_idle, _rms(lp["idle"][0]) * 10 ** (START_OVER / 20))
    st *= np.clip((START_S - np.arange(len(st)) / SR) / 0.35, 0, 1) ** 0.5
    gs.write(os.path.join(d, "start.ogg"), gs.softlimit(st * gain))
    pre = ["0.6 start 0.2", f"0.8 {v['idle']} {v['idle_throttle']} ramp", f"{SETTLE:.3f} {v['idle']} {v['idle_throttle']}"]
    x, fr = render(v, pre + ["1.6 kill 0.0"])
    if tm:
        x = eq_oneshot(x, c, g)
    s = int((0.6 + 0.8 + SETTLE - 0.05) * SR)
    sp = x[s:s + int(1.5 * SR)] * k_idle
    sp *= np.clip(np.arange(len(sp)) / (0.02 * SR), 0, 1)
    gs.write(os.path.join(d, "stop.ogg"), gs.softlimit(sp * gain))
    print(f"  start (catches at {caught:.2f} s) / stop rendered; gain {gain:.3g}")
    for i, z in enumerate(afterfire(v, c if tm else None, g if tm else None)):
        gs.write(os.path.join(d, f"pop{i + 1}.ogg"), z)
    print("  pops rendered through the exhaust response")
    with open(os.path.join(ESIM, f"{name}-build.json"), "w") as f:   # what the layers were made from
        json.dump(dict(engine=v["script"], ir=v["ir"], levels=lv, cycle_var=v.get("cycle_var"), post_eq=v.get("post_eq"),
                       brightness_shelf_db=sh, natural_db=natural,
                       tone_match=None if not tm else dict(centres=list(map(float, c)), db=list(map(float, g_tone)))), f,
                  indent=1)
    return lp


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
