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
        low_var=((2000, 0.65), (2600, 0.8)),   # the slowest loops were the roughest (a cycle 6 dB weak at 1900)
        # loudness re the top on-load loop: on-load rises lo -> hi over the band (log rpm), overrun off_drop below
        # on-load at its rpm (lo at the bottom of the band -> hi at the top: engine braking keeps more presence at high
        # rpm), idle and limiter fixed; gain_db: the whole vehicle
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 7.0), idle=-17.0, limiter=-1.0, gain_db=0.0),
        # the intake (simulated inflow -> airbox): its level re the exhaust at the top on-load loop, and the airbox's
        # resonant band (Hz); the simulation sets its level everywhere else
        intake=dict(db=-15.0, band=(250, 1000), res=(1100, 1.0), top_db=2.0),
        # mechanical: valvetrain (dB re the exhaust at idle, at the redline; its band), the rest of the engine turning
        # (piston slap, primary gears, bearings: dB, band), and how fast struck parts ring down (s)
        mech=dict(valve=(-23.0, -28.0), valve_band=(1000, 4000), rot=-30.0, rot_band=(250, 1500), decay=(0.004, 0.010),
                  gear_teeth=23),
        # tone match: the long-term spectrum of a real quad's on-load cycles (eq.rpm) on our on-load layers near
        # eq.layers; the other vehicles reuse the curve this gives (same synthesizer, same exhaust response)
        eq=dict(file="bsb_0712.wav", trim=(0.0, 32.3), max_rpm=5000, rpm=(2600, 4700), layers=(3500, 4700),
                max_db=12.0),
    ),
    "dirtbike": dict(
        script="mx250.mr", node="mx250", ir="minimal_muffling_02", idle_throttle=0.0, loop_s=4.0,
        cycle_var=(0.06, 0.20),            # this engine needs more for the same spread (0.08 / 0.25 had odd 9 dB weak cycles)
        idle_var=0.3,
        low_var=(2600, 0.8),               # its 2500 rpm loop kept a cycle 5 dB weak
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 8.0), idle=-17.0, limiter=-1.0, gain_db=1.5),
        intake=dict(db=-12.0, band=(500, 2000), res=(2200, 2.0), top_db=4.0),   # airbox right under the rider
        mech=dict(valve=(-20.0, -24.0), valve_band=(1500, 6000), rot=-28.0, rot_band=(400, 2500), decay=(0.003, 0.007),
                  gear_teeth=19),
        eq="atv",
        # on top of the ATV's tone match: a small race single is leaner in the lows and raspier (Hz lo, Hz hi, dB)
        post_eq=((80, 160, -3), (160, 250, -3), (350, 600, 2), (800, 1500, 4), (1500, 3000, 5), (3000, 5000, 4),
                 (6000, 10000, 1)),
        # overrun only, on top: its overrun was 2-3x brighter than on-load. (rpm, bands): below the first rpm the
        # first set, above the last the last, in between interpolated over log rpm (more at low revs, where engine
        # braking sounded thin; the rasp kept at high revs)
        off_eq=((4000, ((250, 500, 1.5), (1000, 2000, -2.5), (2000, 5000, -3.5))),
                (8000, ((250, 500, 1.0), (1000, 2000, -1.5), (2000, 5000, -2.5)))),
        # it has little power to spare at its redline and barely reaches a limiter there (one lazy cut a second):
        # the limiter is rendered cutting at this rpm, where it bounces hard, and pitched up to the redline
        limiter_rev=10600,
    ),
    "enduro": dict(
        script="twin890.mr", node="twin890", ir="minimal_muffling_02", idle_throttle=0.0, loop_s=4.0,
        cycle_var=(0.05, 0.15),
        levels=dict(on=(-10.0, 0.0), off_drop=(10.0, 7.0), idle=-16.0, limiter=-1.0, gain_db=0.5),
        intake=dict(db=-12.0, band=(180, 800), res=(1200, 2.0), top_db=3.0),   # two runners into one big airbox
        mech=dict(valve=(-22.0, -26.0), valve_band=(1000, 5000), rot=-27.0, rot_band=(200, 1800), decay=(0.004, 0.012),
                  gear_teeth=25),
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


_EXE_HASH = []


def _exe_hash():
    """The renderer's own hash: a rebuilt esrender (or engine-sim patch) invalidates every cached render."""
    if not _EXE_HASH:
        _EXE_HASH.append(hashlib.sha1(open(EXE, "rb").read()).digest())
    return _EXE_HASH[0]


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
    cc = list(args.pop("cycle_corr", v.get("cycle_corr", CYCLE_CORR)))
    seed = args.pop("seed", None)
    key = hashlib.sha1(src + json.dumps([schedule, args, v["rev_limit"], v["ir"], v["node"], v["script"]]
                                        + ([cv, cc] if any(cv) else []) + ([seed] if seed is not None else [])).encode()
                       + _exe_hash()).hexdigest()[:16]
    pre = os.path.join(WORK, key)
    if not all(os.path.exists(pre + e) for e in (".wav", ".intake.wav", ".valves.wav")):
        with open(pre + ".sched", "w") as f:
            f.write("\n".join(schedule) + "\n")
        _main_script(v, pre + ".mr", **args)
        cmd = ([EXE, pre + ".mr", pre + ".sched", pre] + (["--cycle-var", str(cv[0]), str(cv[1]),
                                                           "--cycle-corr", str(cc[0]), str(cc[1])] if any(cv) else [])
               + (["--seed", str(seed)] if seed is not None else []))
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
    va, _ = sf.read(pre + ".valves.wav", dtype="float32", always_2d=True)
    n = min(len(va), len(x))
    frames["valves"] = np.pad(va[:n].astype(np.float64), ((0, len(x) - n), (0, 0)), mode="edge")   # angle, lifts (m)
    return x.astype(np.float64), frames


def render_many(v, jobs, **args):
    """jobs: {name: schedule}. Renders in parallel (each render is single-threaded)."""
    with ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) - 2)) as ex:
        futs = {k: ex.submit(render, v, s, **args) for k, s in jobs.items()}
        return {k: f.result() for k, f in futs.items()}


# combustion variation: the correlation of each combustion's efficiency and flame-speed draws (one shared "combustion
# quality"), and how much of a cylinder's last draw carries into its next cycle
CYCLE_CORR = (0.3, 0.2)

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
        if np.ndim(extra) == 2:
            return _cut(x, s, L, F), best, np.stack([_cut(e, s, L, F) for e in extra])
        return _cut(x, s, L, F), best, _cut(extra, s, L, F)
    return _cut(x, s, L, F), best


def loops(v, **args):
    """Every loop, as {key: (exhaust loop, cycles, rpm)}, the intake cut at the same samples {key: intake loop}, and
    the mechanical sound cut there too {key: (valvetrain, rotation)} (raw: physical scale, see mechanical_audio)."""
    jobs = {}
    for r in v["on"]:
        jobs[f"on-{r}"] = hold_schedule(v, r, 1.0, v["loop_s"])
    for r in v["off"]:
        jobs[f"off-{r}"] = hold_schedule(v, r, 0.0, v["loop_s"])
    hi = dict(args, rev_limit=v["redline"] + 1500)     # the dyno holds below the limiter
    cv = v.get("cycle_var", (0.0, 0.0))
    low = v.get("low_var") or ()       # (rpm, share), or several, lowest first: loops below rpm get that share
    if low and not isinstance(low[0], (tuple, list)):
        low = (low,)

    def share(k):
        r = float(k.split("-")[1])
        return next((sh for lr, sh in low if r < lr), 1.0)
    res = {}
    for sh in sorted({share(k) for k in jobs}):
        res.update(render_many(v, {k: s for k, s in jobs.items() if share(k) == sh},
                               **dict(hi, cycle_var=(cv[0] * sh, cv[1] * sh))))
    res["idle"] = render(v, hold_schedule(v, v["idle"], v["idle_throttle"], v["loop_s"] * 1.5),
                         **dict(hi, cycle_var=(cv[0] * v.get("idle_var", IDLE_VAR), cv[1] * v.get("idle_var", IDLE_VAR))))
    out, ink, mech = {}, {}, {}
    for k, (x, fr) in res.items():
        rpm = v["idle"] if k == "idle" else float(k.split("-")[1])
        vt, rot = mechanical_audio(v, fr, len(x), on=k.startswith("on-"))
        y, c, cut3 = hold_loop(v, x, fr, rpm, v["loop_s"] * (1.5 if k == "idle" else 1.0),
                               np.stack([intake_audio(v, fr, len(x)), vt, rot]))
        out[k] = (y, c, rpm)
        ink[k] = cut3[0]
        mech[k] = (cut3[1], cut3[2])
    # the limiter: pulled up to just under the cut on the dyno at full throttle, then let go into the limiter; a
    # stretch of bouncing, crossfaded round
    cut = v.get("limiter_rev", v["rev_limit"])
    x, fr = render(v, ["0.6 start 0.2", f"1.6 {cut - 400} 1.0 ramp", "0.3 free 1.0", "2.6 free 1.0"],
                   **dict(args, rev_limit=cut))
    t0 = 0.6 + 1.6 + 0.6
    s, L, F = int(t0 * SR), int(1.5 * SR), int(0.04 * SR)
    y = _cut(x, s, L, F)
    yi = _cut(intake_audio(v, fr, len(x)), s, L, F)
    vt, rot = mechanical_audio(v, fr, len(x), on=True)
    ym = [_cut(vt, s, L, F), _cut(rot, s, L, F)]
    lim = fr["rpm"][(fr["t"] > t0) & (fr["t"] < t0 + 1.5)]
    if lim.max() < cut - 400:
        raise RuntimeError(f"the engine does not reach its limiter ({lim.max():.0f} rpm)")
    if "limiter_rev" in v:
        # bouncing off a lower cut: pitch it up (circular resampling keeps the loop seamless) so its mean rpm sits
        # just under the redline, where the bounce of an engine that cuts at the redline sits
        k = lim.mean() / (v["redline"] - 100)
        y = signal.resample(y, int(round(len(y) * k)))
        yi = signal.resample(yi, len(y))
        ym = [signal.resample(z, len(y)) for z in ym]
    out["limiter"] = (y, 1, float(v["redline"]))
    ink["limiter"] = yi
    mech["limiter"] = tuple(ym)
    return out, ink, mech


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
    if v["intake"].get("res"):        # a second, smaller airbox / snorkel resonance
        sys.path.insert(0, HERE)
        import gen_sounds as gs
        d = gs.peaking(d, v["intake"]["res"][0], 2.0, v["intake"]["res"][1])
    return signal.sosfilt(signal.butter(1, hi * 2.5, fs=SR, output="sos"), d)


LASH = 0.15e-3   # m: valve clearance; the valve leaves / meets its seat where the cam's lift crosses it


def _modal_ir(rng, band, decay, n_modes=5):
    """A struck part's ring: a few decaying modes spread over the band (higher ones die faster), on a 0.5 ms noise
    tick; peak 1."""
    n = int(0.05 * SR)
    t = np.arange(n) / SR
    y = np.zeros(n)
    fs = np.exp(np.linspace(np.log(band[0] * 1.1), np.log(band[1] * 0.9), n_modes)) * rng.uniform(0.92, 1.08, n_modes)
    for i, f in enumerate(fs):
        tau = decay[1] + (decay[0] - decay[1]) * i / max(1, n_modes - 1)
        y += rng.uniform(0.5, 1.0) * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi)) * np.exp(-t / tau)
    tick = signal.sosfilt(signal.butter(2, band, "band", fs=SR, output="sos"), rng.normal(0, 1, n)) * np.exp(-t / 0.0005)
    y += 0.6 * tick / (np.max(np.abs(tick)) + 1e-12)
    return y / np.max(np.abs(y))


def mechanical_audio(v, fr, n, on=True):
    """The engine's mechanical sound from the simulated valves and crank (esrender's valve capture), which engine-sim
    does not sound itself. Valvetrain: every valve meets its seat with the cam's closing velocity where the lift crosses
    the lash, and is picked up by the cam (smaller) where it crosses it opening: those strike the head's modes
    (`mech.valve_band`, `mech.decay`); the springs and followers add a noise that follows the valve's acceleration.
    Rotation: piston slap at each cylinder's firing TDC (found from the valve overlap; weaker on the overrun), the
    primary gears' mesh (`gear_teeth` per crank turn) and bearing rumble, in `mech.rot_band`. Returns (valvetrain,
    rotation), each at a fixed physical scale (so a start or a limiter bounce comes out as loud as the valves move)."""
    m = v["mech"]
    va = fr["valves"][:n]
    ang = va[:, 0]
    rng = np.random.default_rng(int(hashlib.sha1((v["name"] + "mech").encode()).hexdigest()[:8], 16))
    ir_in = _modal_ir(rng, m["valve_band"], m["decay"])
    ir_ex = _modal_ir(rng, m["valve_band"], m["decay"])
    ev = np.random.default_rng(n)          # per-event scatter (struck parts never ring twice the same)
    imp = [np.zeros(n), np.zeros(n)]
    accn = np.zeros(n)
    ncyl = (va.shape[1] - 1) // 2
    tdc = []
    for c in range(ncyl):
        li, le = va[:, 1 + 2 * c].copy(), va[:, 2 + 2 * c].copy()
        h = int(0.005 * SR)              # the capture starts from zero lift: hold the first real value
        li[:h], le[:h] = li[h], le[h]
        for j, L in enumerate((li, le)):
            vel = np.gradient(L) * SR
            acc = np.gradient(vel) * SR
            up = (L > LASH).astype(int)
            closes = np.nonzero(np.diff(up) == -1)[0] + 1
            opens = np.nonzero(np.diff(up) == 1)[0] + 1
            imp[j][closes] += np.abs(vel[closes]) * ev.lognormal(0, 0.2, len(closes))
            imp[j][opens] += 0.45 * np.abs(vel[opens]) * ev.lognormal(0, 0.2, len(opens))
            accn += np.sqrt(np.abs(acc)) * (L > LASH)
        both = (li > LASH) & (le > LASH)        # overlap: the exhaust TDC; the firing TDC is a crank turn later
        if both.any():
            a = ang[both] * (2 * np.pi / (4 * np.pi))
            tdc.append((np.angle(np.mean(np.exp(1j * a))) * 2 + 2 * np.pi) % (4 * np.pi))
    vt = signal.fftconvolve(imp[0], ir_in)[:n] + signal.fftconvolve(imp[1], ir_ex)[:n]
    hiss = signal.sosfilt(signal.butter(2, m["valve_band"], "band", fs=SR, output="sos"), rng.normal(0, 1, n))
    vt += 0.0025 * hiss * accn
    # rotation
    rev = np.unwrap(ang, period=4 * np.pi) / (2 * np.pi)       # crank turns
    slap = np.zeros(n)
    for a0 in tdc:
        k = np.nonzero(np.diff(np.floor((rev * 2 * np.pi - a0) / (4 * np.pi))) > 0)[0] + 1
        slap[k] += (1.0 if on else 0.4) * ev.lognormal(0, 0.25, len(k))
    blk = _modal_ir(rng, m["rot_band"], (m["decay"][0] * 0.8, m["decay"][1] * 0.6), 4)
    slap = signal.fftconvolve(slap, blk)[:n]
    rpm = np.gradient(rev) * SR * 60
    whine = (np.sin(2 * np.pi * m["gear_teeth"] * rev) + 0.3 * np.sin(4 * np.pi * m["gear_teeth"] * rev + 1.1)) \
        * (1 + 0.3 * np.sin(2 * np.pi * rev)) * np.clip(rpm / 6000, 0.1, 2.0)
    rumble = signal.sosfilt(signal.butter(2, m["rot_band"], "band", fs=SR, output="sos"), rng.normal(0, 1, n)) \
        * (0.6 + 0.4 * np.abs(np.cos(2 * np.pi * rev))) * np.clip(rpm / 6000, 0.1, 2.0)
    rot = slap * 0.5 + 0.06 * whine + 0.12 * rumble
    rot = signal.sosfilt(signal.butter(1, m["rot_band"], "band", fs=SR, output="sos"), rot)
    return vt, rot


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


def start_schedule(v, crack=0.25):
    """crack: the throttle while cranking (less: a harder, later catch, like a cold engine)."""
    return [f"0.7 start {crack}", "0.4 free 0.0", f"0.7 {v['idle']} 0.0 ramp", f"0.6 {v['idle']} 0.0"]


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


POP_VARIANTS = 4   # per afterfire kind: pop1..pop4 the first kind's, pop5..pop8 the second's, ...


def afterfire(v, c=None, g=None):
    """Afterfire pops sent through the vehicle's own exhaust: the pressure spikes of unburnt mixture lighting off in
    the pipe (tools/gen_sounds.py POP_KINDS: a crack, a dull double thud, a crackle, a triple bang), convolved with
    the same exhaust impulse response as the engine, then the same EQ, so they sit in the engine's sound. POP_VARIANTS
    of each kind, each with its own draw of pulse widths, rise, rasp, spacing and levels."""
    sys.path.insert(0, HERE)
    import gen_sounds as gs
    ir, sr = sf.read(os.path.join(LIB, "es", "sound-library", "new", v["ir"] + ".wav"))
    if ir.ndim > 1:
        ir = ir.mean(axis=1)
    if sr != SR:
        ir = signal.resample(ir, int(round(len(ir) * SR / sr)))
    rng = np.random.default_rng(int(hashlib.sha1(v["name"].encode()).hexdigest()[:8], 16))
    out = []
    for k in [k for k in gs.POP_KINDS for _ in range(POP_VARIANTS)]:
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


MECH_MAX_DB = -12.0  # the mechanical sound at most this much under a loop's exhaust + intake (low-rpm overrun)
STARTER_DB = -9.0   # the starter motor's RMS while cranking, re the idle loop


def starter_motor(v, fr, caught, n):
    """The electric starter, which the simulation drives but does not sound: a DC motor geared to the crank (ratio
    `ratio`), so it slows and labours on every compression stroke, as the simulated cranking speed shows. Commutator
    whine (`bars` per motor turn), the pinion meshing with the ring gear (`teeth` per motor turn), brush noise riding
    on the commutation, and a solenoid clunk as it engages. 30 ms after the engine catches the overrunning clutch lets
    go: the pinion stops meshing, the solenoid clicks out, and the motor spins down on its own (it does not follow the
    engine's flare). Unscaled."""
    p = v.get("starter", {})
    ratio, bars, teeth = p.get("ratio", 14.0), p.get("bars", 10), p.get("teeth", 9)
    t = np.arange(n) / SR
    rpm = np.interp(t, fr["t"], fr["rpm"])
    m = rpm * ratio / 60.0                                     # motor revolutions per second
    off = caught + 0.03                                        # the overrunning clutch lets go
    i_off = min(n - 1, int(off * SR))
    spin = m[i_off] * np.exp(-(t - off) / 0.07)                # the motor alone, spinning down
    m = np.where(t < off, m, np.minimum(spin, m[i_off]))
    ph = np.cumsum(m) / SR
    mean = np.mean(m[t < caught]) if np.any(t < caught) else np.mean(m)
    load = np.clip(1 + 1.2 * (mean - m) / max(mean, 1e-6), 0.4, 2.2)   # slower = more current = louder
    load = np.where(t < off, load, 0.35 * m / max(m[i_off], 1e-6))      # free: little current, dying with the speed
    rng = np.random.default_rng(int(hashlib.sha1((v["name"] + "starter").encode()).hexdigest()[:8], 16))
    whine = (np.sin(2 * np.pi * bars * ph) + 0.45 * np.sin(2 * np.pi * 2 * bars * ph + 0.7)
             + 0.2 * np.sin(2 * np.pi * 3 * bars * ph + 1.9))
    mesh = (np.sin(2 * np.pi * teeth * ph) + 0.6 * np.sign(np.sin(2 * np.pi * teeth * ph)) * 0.5)
    mesh = signal.sosfilt(signal.butter(2, (150, 700), "band", fs=SR, output="sos"), mesh)
    mesh *= np.clip(1 - (t - off) / 0.005, 0, 1)                         # the pinion is out
    brush = signal.sosfilt(signal.butter(2, (2000, 6000), "band", fs=SR, output="sos"), rng.normal(0, 1, n))
    brush *= 0.5 + 0.5 * np.abs(np.sin(np.pi * bars * ph))
    y = (0.55 * whine + 1.0 * mesh / (np.std(mesh) + 1e-12) * 0.5 + 0.25 * brush) * load
    env = np.clip(t / 0.02, 0, 1) * np.clip(1 - (t - off - 0.06) / 0.04, 0, 1)
    y *= env
    # the solenoid throwing the pinion in: a short dull clunk
    k = np.zeros(n)
    k[int(0.004 * SR)] = 1.0
    clunk = signal.sosfilt(signal.butter(2, (120, 900), "band", fs=SR, output="sos"), k)
    clunk *= np.exp(-t / 0.03)
    # ... and dropping out: a lighter, brighter click
    k = np.zeros(n)
    k[min(n - 1, int((off + 0.002) * SR))] = 1.0
    click = signal.sosfilt(signal.butter(2, (400, 2500), "band", fs=SR, output="sos"), k) * np.exp(-np.maximum(t - off, 0) / 0.01)
    return (y / (_rms(y[t < caught]) + 1e-12) + 2.5 * clunk / (np.max(np.abs(clunk)) + 1e-12)
            + 0.9 * click / (np.max(np.abs(click)) + 1e-12))


def _play(buf, pitch, n):
    pos = (np.arange(n) * pitch) % len(buf)
    i0 = np.floor(pos).astype(int)
    fr = pos - i0
    return buf[i0] * (1 - fr) + buf[(i0 + 1) % len(buf)] * fr


XF_OFFSETS = 8     # relative loop positions the correlations are averaged over
# Hz: the bands whose phase is turned, one after the other, so neighbouring loops neither cancel nor bulge there
ALIGN_BANDS = ((40, 250), (250, 500), (500, 1000))


def _low_w(n, band):
    f = np.fft.rfftfreq(n, 1 / SR)
    lo, hi = band
    return np.clip((f - lo * 0.75) / (lo * 0.25), 0, 1) * np.clip((hi * 1.3 - f) / (hi * 0.3), 0, 1)


def rotate_low(y, theta, band=None):
    """Turns the phase of every component in a band by theta (tapered at the edges); circular, so a loop stays
    seamless; the level and everything else are untouched. theta: one angle (band), or one per ALIGN_BANDS."""
    th = [(band, theta)] if band else list(zip(ALIGN_BANDS, np.atleast_1d(theta)))
    ph = sum(t * _low_w(len(y), b) for b, t in th if t)
    if np.isscalar(ph):
        return y
    return np.fft.irfft(np.fft.rfft(y) * np.exp(1j * ph), len(y))


def low_band(y, band):
    return np.fft.irfft(np.fft.rfft(y) * _low_w(len(y), band), len(y))


def align_low(full, chains):
    """Neighbouring loops of one engine mostly cancel in the low band (40-250 Hz: correlation -0.5 to -0.7 at the
    crossfade, the bands above about 0), so a crossfade lost body there and a broadband correction could only lift
    the mids with it. Lining the low bands up instead would make them bulge (an equal-power crossfade is right for
    sounds that do not correlate). So, walking up each chain, turn each loop's low band by the phase that makes it
    uncorrelated with the loop below (already turned) as the game plays the two at the crossfade: rho(theta) = c1 cos
    + c2 sin is 0 a quarter turn either side of atan2(c2, c1); the smaller turn is taken. Then every band crossfades
    at equal power and the broadband correction has little left to do. Returns {key: theta}."""
    th = {k: np.zeros(len(ALIGN_BANDS)) for k in full}
    for keys in chains:
        for ka, kb in zip(keys[:-1], keys[1:]):
            (ya, ca, ra), (yb, cb, rb) = full[ka], full[kb]
            ya = rotate_low(ya, th[ka])
            at = np.sqrt(ra * rb)
            for j, band in enumerate(ALIGN_BANDS):
                la = low_band(ya, band)
                lb, hb = low_band(yb, band), low_band(rotate_low(yb, np.pi / 2, band), band)
                c1, _ = _pair({ka: (la, ca, ra), kb: (lb, cb, rb)}, ka, kb, at)
                c2, _ = _pair({ka: (la, ca, ra), kb: (hb, cb, rb)}, ka, kb, at)
                best = np.arctan2(c2, c1)
                th[kb][j] = float(min((np.angle(np.exp(1j * (best + s))) for s in (np.pi / 2, -np.pi / 2)), key=abs))
    return th


def _pair(out, ka, kb, at):
    """Correlation of loops ka and kb both pitched to `at` rpm, averaged over XF_OFFSETS relative positions (the loops
    hold different numbers of cycles, so in the game their relative position drifts by whole cycles as they wrap),
    and the RMS of kb over ka's."""
    (xa, ca, ra), (xb, cb, rb) = out[ka], out[kb]
    n = 2 * SR
    x = _play(xa, at / ra, n)
    rr = []
    for j in range(XF_OFFSETS):
        sh = int(round(round(j * cb / XF_OFFSETS) * len(xb) / cb))        # whole cycles: the crank stays aligned
        y = _play(np.roll(xb, -sh), at / rb, n)
        rr.append(np.mean(x * y) / np.sqrt(np.mean(x ** 2) * np.mean(y ** 2)))
    return float(np.mean(rr)), _rms(xb) / _rms(xa)


def xfade_rho(out, v):
    """Per rpm interval, its two loops as the game plays them at the crossfade's midpoint (both pitched to the
    interval's geometric middle, crank-aligned): their correlation and RMS ratio; the on-load bands, then idle and the
    overrun bands (EngineSpec.XfadeOn / XfadeOff and their ratios). Also, at each on-load loop's rpm, the same between
    the on-load loop and the overrun loop nearest it (the throttle crossfade: EngineSpec.XfadeLoad)."""
    res = {}
    for kind, keys in (("on", [f"on-{r}" for r in v["on"]]), ("off", ["idle"] + [f"off-{r}" for r in v["off"]])):
        pr = [_pair(out, ka, kb, np.sqrt(out[ka][2] * out[kb][2])) for ka, kb in zip(keys[:-1], keys[1:])]
        res[kind] = [p[0] for p in pr]
        res[kind + "_ratio"] = [p[1] for p in pr]
    offs = ["idle"] + [f"off-{r}" for r in v["off"]]
    pr = [_pair(out, f"on-{r}", min(offs, key=lambda k: abs(np.log(out[k][2] / r))), float(r)) for r in v["on"]]
    res["load"] = [p[0] for p in pr]
    res["load_ratio"] = [p[1] for p in pr]
    return res


def write_xfade(name, rho):
    """Puts xfadeOn / xfadeOff into the entity json's engine block (after its off: line)."""
    import re
    path = os.path.join(ENTITIES, name + ".json")
    txt = open(path, encoding="utf-8", newline="").read()
    nl = "\r\n" if "\r\n" in txt else "\n"
    arr = lambda k: f"[{', '.join(f'{x:.2f}' for x in rho[k])}]"
    line = lambda ind: (f"{ind}xfadeOn: {arr('on')}, xfadeOnRatio: {arr('on_ratio')},{nl}"
                        f"{ind}xfadeOff: {arr('off')}, xfadeOffRatio: {arr('off_ratio')},{nl}"
                        f"{ind}xfadeLoad: {arr('load')}, xfadeLoadRatio: {arr('load_ratio')},")
    txt = re.sub(r"[ \t]*xfade(On|Off|Load):[^\n]*\n", "", txt)
    m = re.search(r"([ \t]*)off\s*:\s*\[[^\]]*\],?[ \t]*\r?\n", txt[txt.index("engine: {"):])
    at = txt.index("engine: {") + m.end()
    txt = txt[:at] + line(m.group(1)) + nl + txt[at:]
    open(path, "w", encoding="utf-8", newline="").write(txt)


def off_curve(c, v, rpm):
    """The overrun-only EQ at an rpm: one band set, or (rpm, bands) points interpolated over log rpm."""
    e = v.get("off_eq")
    if not e:
        return np.zeros(len(c))
    if isinstance(e[0][1], (tuple, list)):
        pts = [(r, post_curve(c, b)) for r, b in e]
        f = np.clip((np.log(rpm) - np.log(pts[0][0])) / (np.log(pts[-1][0]) - np.log(pts[0][0])), 0, 1)
        return pts[0][1] + f * (pts[-1][1] - pts[0][1])
    return post_curve(c, e)


# start variants: start, start2, start3: (combustion seed, throttle while cranking): each its own catch; the third
# cranks with less throttle and catches later, like a cold engine
START_VARIANTS = ((None, 0.25), (7, 0.22), (13, 0.15))


def build(name, out_dir=None, parts="both", write_assets=True, **override):
    """Renders and writes every layer, start, stop and pops for a vehicle. parts: "both" (shipped: exhaust, intake and
    mechanical), or "exhaust" / "intake" / "mech" alone at their levels in the full mix (for listening to each
    source); only "both" records the build."""
    sys.path.insert(0, HERE)
    import gen_sounds as gs
    v = vehicle(name, **override)
    lp, ink, mech = loops(v)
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
        lp = {k: (eq_loop(y, c, g + (off_curve(c, v, r) if k.startswith("off-") else 0)), cy, r) for k, (y, cy, r) in lp.items()}
    # the intake, mixed under the exhaust: one gain per vehicle, so that at its loudest (re the exhaust) on full
    # throttle it sits intake.db under the exhaust; everywhere else the simulation decides how loud it is (closed
    # throttle: the plate chokes the flow and the intake goes nearly quiet; low revs: slower air, weaker pulses)
    topk = f"on-{v['on'][-1]}"
    peak = max((_rms(ink[k]) / _rms(lp[k][0]), k) for k in lp if k.startswith("on-"))
    k_in = 10 ** (v["intake"]["db"] / 20) / peak[0]
    ink = {k: y * k_in for k, y in ink.items()}
    rel = {k: 20 * np.log10(_rms(ink[k]) / _rms(lp[k][0]) + 1e-12) for k in lp}
    # past the loudest point the intake falls away with the engine's breathing near the redline; lift what falls
    # most, by at most intake.top_db
    pk_r, pk_db = peak[1], 20 * np.log10(peak[0] * k_in)
    top_lift = {}
    for k in list(ink):
        r = lp[k][2]
        if (k.startswith("on-") or k == "limiter") and r > lp[pk_r][2]:
            top_lift[k] = float(np.clip(pk_db - rel[k], 0, v["intake"].get("top_db", 0.0)))
            ink[k] = ink[k] * 10 ** (top_lift[k] / 20)
            rel[k] += top_lift[k]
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
    # the mechanical sound: load-independent, so set against the on-load sound at the same rpm (the overrun, quieter,
    # lets more of it through; idle against idle), valvetrain from mech.valve[0] dB at idle to [1] at the redline,
    # the rest at mech.rot (3 dB less on the overrun: no firing load on the pistons)
    mv = v["mech"]
    on_keys = [f"on-{r}" for r in v["on"]]
    on_db_now = [20 * np.log10(_rms(both[k][0]) * scale[k]) for k in on_keys]

    def ref_db(k, r):
        if k in ("idle", "limiter") or k.startswith("on-"):
            return 20 * np.log10(_rms(both[k][0]) * scale[k])
        return float(np.interp(np.log(r), np.log(v["on"]), on_db_now))

    def valve_db(r):
        f = np.clip((np.log(r) - np.log(v["idle"])) / (np.log(v["redline"]) - np.log(v["idle"])), 0, 1)
        return mv["valve"][0] + f * (mv["valve"][1] - mv["valve"][0])
    mfac, mech_db = {}, {}
    for k, (y, cy, r) in both.items():
        rd = ref_db(k, r)
        fv = 10 ** ((rd + valve_db(r)) / 20) / (_rms(mech[k][0]) + 1e-30)
        fr_ = 10 ** ((rd + mv["rot"] - (3.0 if k.startswith("off-") else 0.0)) / 20) / (_rms(mech[k][1]) + 1e-30)
        cap = 10 ** (MECH_MAX_DB / 20) * _rms(y) / np.sqrt((_rms(mech[k][0]) * fv) ** 2 + (_rms(mech[k][1]) * fr_) ** 2) \
            * scale[k]                                       # never more than MECH_MAX_DB re the loop's own sound
        fv, fr_ = fv * min(1.0, cap), fr_ * min(1.0, cap)
        mfac[k] = (fv / scale[k], fr_ / scale[k])          # in the loops' unscaled units, like lp and ink
        mech[k] = mech[k][0] * mfac[k][0] + mech[k][1] * mfac[k][1]
        mech_db[k] = 20 * np.log10(_rms(mech[k]) / _rms(y) + 1e-12)
    print("  mechanical re exhaust+intake (dB):", " ".join(f"{k}:{d:+.0f}" for k, d in mech_db.items()))
    full = {k: (y + mech[k], cy, r) for k, (y, cy, r) in both.items()}
    chains = ([f"on-{r}" for r in v["on"]], ["idle"] + [f"off-{r}" for r in v["off"]])
    theta = align_low(full, chains) if ALIGN_BANDS else {k: 0.0 for k in full}
    print("  band phase turns (deg, per ALIGN_BANDS):", " ".join(f"{k}:{'/'.join(f'{x:+.0f}' for x in np.degrees(t))}"
                                                               for k, t in theta.items() if np.any(t)))
    pick0 = {"both": lambda k: full[k][0], "exhaust": lambda k: lp[k][0], "intake": lambda k: ink[k],
             "mech": lambda k: mech[k]}[parts]
    pick = lambda k: rotate_low(pick0(k), theta[k])
    gain = 0.2 / top * 10 ** (lv.get("gain_db", 0.0) / 20)
    d = out_dir or os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith(".ogg") and (f.startswith(("on-", "off-", "pop", "start")) or f in ("idle.ogg", "limiter.ogg", "stop.ogg")):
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

    def oneshot_parts(x, fr):
        """exhaust, intake and mechanical of a one-shot render, in the loops' unscaled units (the idle's mix)."""
        xi = intake_audio(v, fr, len(x)) * k_in
        vt, rot = mechanical_audio(v, fr, len(x), on=False)
        if tm:
            x = eq_oneshot(x, c, g)
        return x, xi, vt * mfac["idle"][0] + rot * mfac["idle"][1]
    catches = []
    for si, (seed, crack) in enumerate(START_VARIANTS):
        x, fr = render(v, start_schedule(v, crack), **({} if seed is None else dict(seed=seed)))
        x, xi, xm = oneshot_parts(x, fr)
        caught = fr["t"][np.argmax(fr["rpm"] > 0.8 * v["idle"])]
        if fr["rpm"].max() < 0.8 * v["idle"] or caught > 1.0:
            raise RuntimeError(f"the engine does not catch on the starter (max {fr['rpm'].max():.0f} rpm)")
        catches.append(float(caught))
        n = int(START_S * SR)
        ride = level_ride((x + xi + xm)[:n] * k_idle, idle_rms * 10 ** (START_OVER / 20), gain_only=True)  # from the
        eng = {"both": x + xi + xm, "exhaust": x, "intake": xi, "mech": xm}[parts][:n] * k_idle * ride  # full sound
        mot = starter_motor(v, fr, caught, n) * idle_rms * 10 ** (STARTER_DB / 20)
        st = eng + (mot if parts == "both" else 0)
        st *= np.clip((START_S - np.arange(n) / SR) / 0.35, 0, 1) ** 0.5
        gs.write(os.path.join(d, "start.ogg" if si == 0 else f"start{si + 1}.ogg"), gs.softlimit(st * gain))
    caught = catches[0]
    pre = ["0.6 start 0.2", f"0.8 {v['idle']} {v['idle_throttle']} ramp", f"{SETTLE:.3f} {v['idle']} {v['idle_throttle']}"]
    x, fr = render(v, pre + ["1.6 kill 0.0"])
    x, xi, xm = oneshot_parts(x, fr)
    s0 = int((0.6 + 0.8 + SETTLE - 0.05) * SR)
    sp = {"both": x + xi + xm, "exhaust": x, "intake": xi, "mech": xm}[parts][s0:s0 + int(1.5 * SR)] * k_idle
    sp *= np.clip(np.arange(len(sp)) / (0.02 * SR), 0, 1)
    gs.write(os.path.join(d, "stop.ogg"), gs.softlimit(sp * gain))
    print(f"  starts (catch at {', '.join(f'{x:.2f}' for x in catches)} s, starter motor {STARTER_DB:+.0f} dB re idle) "
          f"/ stop rendered; gain {gain:.3g}")
    for i, z in enumerate(afterfire(v, c, g if tm else None)):
        gs.write(os.path.join(d, f"pop{i + 1}.ogg"), z * (0 if parts in ("intake", "mech") else 1))
    print("  pops rendered through the exhaust response")
    if parts == "both" and out_dir is None:
        rho = xfade_rho(out, v)
        write_xfade(name, rho)
        print("  crossfade correlation (written to the entity json): on", " ".join(f"{x:+.2f}" for x in rho["on"]),
              "/ idle+off", " ".join(f"{x:+.2f}" for x in rho["off"]), "/ load", " ".join(f"{x:+.2f}" for x in rho["load"]))
        with open(os.path.join(ESIM, f"{name}-build.json"), "w") as f:   # what the layers were made from
            json.dump(dict(engine=v["script"], ir=v["ir"], levels=lv, cycle_var=v.get("cycle_var"), idle_var=v.get("idle_var"),
                           cycle_corr=v.get("cycle_corr", CYCLE_CORR), low_var=v.get("low_var"),
                           post_eq=v.get("post_eq"), off_eq=v.get("off_eq"), intake=v["intake"], intake_re_exhaust_db=rel,
                           intake_top_lift_db=top_lift, mech=mv, mech_re_exhaust_db=mech_db, start_catch_s=catches,
                           crossfade=rho, align_bands=ALIGN_BANDS,
                           band_phase_deg={k: [float(x) for x in np.degrees(t)] for k, t in theta.items()},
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
