"""
Engine loops from real recordings (the counterpart of gen_sounds.py, which synthesises them).

A recording holds an engine at whatever rpm the rider chose; the game needs seamless loops at fixed rpm, on load, on
the overrun and at idle. This tool resynthesises them from the recording's own combustion events (granular /
pitch-synchronous overlap-add, as granular engine-audio tools do):
  1. track the crank revolution rate through the recording (harmonic sieve on a whitened spectrogram, smooth path by
     dynamic programming),
  2. find every combustion (one energy peak per engine cycle), and measure each cycle's rpm, level and rpm slope; a
     cycle on a rising rev is "on" (throttle open), on a falling one "off" (throttle shut), a steady low one "idle",
  3. for a target rpm and state, lay grains (one combustion each: its pressure pulse and the exhaust's ringing) from
     the nearest-rpm cycles of that state at the target cycle spacing, around a circle of m cycles (so the loop has
     no seam). The exhaust resonances keep their real frequencies; only the firing rate changes.
Start and stop are cut straight from the recording. Shift and pops stay synthesised (gen_sounds.py).

Run:
  python tools/sample_engine.py --track FILE [--png out.png]      # rpm track of a recording
  python tools/sample_engine.py --epochs FILE [--png out.png]     # combustions found, per-cycle rpm and state
  python tools/sample_engine.py --build atv                        # build the ATV's sounds from its recordings
Needs numpy, scipy, soundfile, matplotlib (plots only).
"""
import sys

import numpy as np
import soundfile as sf
from scipy import signal
from scipy.ndimage import median_filter


def load_mono(path):
    y, sr = sf.read(path, always_2d=True)
    return y.mean(axis=1), sr


def track_f0(y, sr, fmin=18.0, fmax=170.0, hop_s=0.01, win_s=0.17, max_step=0.07):
    """Crank-revolution frequency per frame (Hz) and a confidence. The harmonic sieve scores a candidate f by the
    whitened spectrum at its first multiples (weighted towards the low ones) minus the spectrum half-way between them,
    so f/2 and 2f lose to f. A four-stroke's half orders (its 720-degree cycle) are usually weaker than its whole
    orders, so this locks on the revolution rate; the cycle is found later by correlation."""
    nper = int(2 ** np.ceil(np.log2(win_s * sr)))
    hop = int(hop_s * sr)
    f, t, Z = signal.stft(y, sr, nperseg=nper, noverlap=nper - hop, boundary=None, padded=False)
    S = np.log(np.abs(Z) + 1e-9)
    df = f[1] - f[0]
    keep = f < 2500
    S = S[keep]
    f = f[keep]
    # whiten: remove the spectral envelope (median over ~120 Hz), keep the harmonic peaks
    env = median_filter(S, size=(max(3, int(120 / df)) | 1, 1), mode="nearest")
    W = np.clip(S - env, 0, None)
    cands = np.exp(np.linspace(np.log(fmin), np.log(fmax), 360))
    score = np.zeros((len(cands), W.shape[1]))
    for i, c in enumerate(cands):
        H = max(3, min(10, int(1200 / c)))
        h = np.arange(1, H + 1)
        wts = (1 / np.sqrt(h))[:, None]
        on_i = np.round(np.interp(h * c, f, np.arange(len(f)))).astype(int)
        off_i = np.round(np.interp((h + 0.5) * c, f, np.arange(len(f)))).astype(int)
        score[i] = ((W[on_i] - W[off_i]) * wts).sum(axis=0) / wts.sum()
    # Viterbi: best path with a smoothness cost on the log-frequency step
    lc = np.log(cands)
    step = lc[:, None] - lc[None, :]
    trans = -((step / max_step) ** 2) * 0.6
    trans[np.abs(step) > 3 * max_step] = -1e9
    n = score.shape[1]
    acc = score[:, 0].copy()
    back = np.zeros((len(cands), n), dtype=np.int32)
    for k in range(1, n):
        m = acc[None, :] + trans
        back[:, k] = np.argmax(m, axis=1)
        acc = m[np.arange(len(cands)), back[:, k]] + score[:, k]
    path = np.zeros(n, dtype=int)
    path[-1] = int(np.argmax(acc))
    for k in range(n - 1, 0, -1):
        path[k - 1] = back[path[k], k]
    f0 = cands[path]
    conf = score[path, np.arange(n)]
    return t, f0, conf


def rpm_from_f0(f0, stroke=4, cyl=1):
    """f0 is the crank revolution rate: rpm = 60 f0."""
    return f0 * 60.0


# ====================================================================== combustions

def _bp(x, sr, lo, hi):
    return signal.sosfiltfilt(signal.butter(2, (lo, hi), "band", fs=sr, output="sos"), x)


def _lp(x, sr, fc):
    return signal.sosfiltfilt(signal.butter(2, fc, "low", fs=sr, output="sos"), x)


def cycle_epochs(y, sr, t, frev, revs_per_cycle=2):
    """One sample index per engine cycle: the energy peak of each combustion pulse, followed cycle to cycle with the
    tracked rpm as the guide. Checks that it follows the firing revolution, not the other one."""
    e = _lp(_bp(y, sr, 30, 1500) ** 2, sr, 60)
    fs = np.interp(np.arange(len(y)) / sr, t, frev)
    P = revs_per_cycle * sr / np.maximum(fs, 5)

    def follow(i0):
        ep = [i0]
        i = i0
        while True:
            p = P[min(i, len(P) - 1)]
            a, b = int(i + 0.75 * p), int(i + 1.25 * p)
            if b >= len(e):
                break
            i = a + int(np.argmax(e[a:b]))
            ep.append(i)
        return np.array(ep)

    i0 = int(np.argmax(e[: int(P[0] * 1.5)]))
    ep = follow(i0)
    if revs_per_cycle == 2:
        half = follow(int(i0 + P[i0] / 2))
        if e[half].mean() > e[ep].mean():
            ep = half
    return ep


class Source:
    """A recording, resampled to the output rate, with its combustions classified."""

    def __init__(self, path, sr_out=44100, revs_per_cycle=2, idle_rpm=None, trim=(0.0, None)):
        y, sr = load_mono(path)
        a = int(trim[0] * sr)
        b = len(y) if trim[1] is None else int(trim[1] * sr)
        y = y[a:b]
        if sr != sr_out:
            g = np.gcd(sr, sr_out)
            y = signal.resample_poly(y, sr_out // g, sr // g)
        self.path, self.sr, self.y = path, sr_out, y
        t, frev, _ = track_f0(y, sr_out)
        ep = cycle_epochs(y, sr_out, t, frev, revs_per_cycle)
        P = np.diff(ep).astype(float)
        self.ep = ep[:-1]
        self.P = P                                        # samples in this cycle
        self.rpm = 60.0 * revs_per_cycle * sr_out / P
        self.level = np.array([np.sqrt(np.mean(y[a:a + int(p)] ** 2)) for a, p in zip(self.ep, P)])
        tt = self.ep / sr_out
        k = 2
        slope = np.zeros(len(tt))                         # rpm/s over +-2 cycles
        for i in range(len(tt)):
            lo, hi = max(0, i - k), min(len(tt) - 1, i + k)
            slope[i] = (self.rpm[hi] - self.rpm[lo]) / max(1e-3, tt[hi] - tt[lo])
        self.slope = slope
        idle = idle_rpm or float(np.percentile(self.rpm, 20))
        self.idle = idle
        st = np.full(len(tt), "", dtype=object)
        st[(self.rpm < idle * 1.25) & (np.abs(slope) < 900)] = "idle"
        st[slope > 1500] = "on"
        st[slope < -900] = "off"
        # a cycle whose length disagrees wildly with its neighbours is a detection slip
        if len(P) > 2:
            bad = np.abs(np.log(P[1:-1] / np.sqrt(P[:-2] * P[2:]))) > 0.25
            st[1:-1][bad] = ""
        self.state = st

    def grain(self, i, half):
        """Cycle i's combustion under a Hann window two cycles long centred on it (the pitch-synchronous grain:
        neighbouring grains at the same spacing sum back to the recording exactly)."""
        a, c = self.ep[i] - half, self.ep[i] + half
        if a < 0 or c > len(self.y):
            return None, None
        w = np.hanning(2 * half + 1)[:-1]
        return self.y[a:c] * w, w


# ====================================================================== resynthesis

def granular_loop(sources, state, rpm, seconds, rng, revs_per_cycle=2, pool=24, sr=44100, cut=None, rfac=None):
    """A seamless loop at `rpm`: m engine cycles, each one a recorded combustion of `state` from the cycles nearest
    in rpm, overlap-added around a circle. cut / rfac (limiter): per-cycle ignition cut and rpm factor."""
    cands = []
    for si, s in enumerate(sources):
        for i in np.nonzero(s.state == state)[0]:
            cands.append((abs(np.log(s.rpm[i] / rpm)), si, i))
    if not cands:
        raise ValueError(f"no '{state}' cycles in the recordings")
    cands.sort()
    use = cands[:max(pool, 1)]
    # drop outliers: a cycle much louder or quieter than its neighbours in the pool (a click, a misfire, a transition)
    lv = np.array([sources[si].level[i] for _, si, i in use])
    med = np.median(lv)
    keep = np.abs(np.log(lv / med)) < np.log(1.6)
    if keep.sum() >= 4:
        use = [u for u, k in zip(use, keep) if k]
    Pt = 60.0 * revs_per_cycle * sr / rpm
    m = max(4, int(round(seconds * sr / Pt)))
    per = np.full(m, Pt) if rfac is None else Pt / np.asarray(rfac[:m])
    N = int(round(per.sum()))
    per = per * N / per.sum()
    starts = np.concatenate([[0.0], np.cumsum(per)])[:-1]
    out = np.zeros(N)
    wsum = np.zeros(N)
    last = -1
    used_lv, used_rpm = [], []
    for k in range(m):
        j = int(rng.integers(len(use)))
        if len(use) > 1 and j == last:
            j = (j + 1) % len(use)
        last = j
        _, si, i = use[j]
        s = sources[si]
        half = int(round(s.P[i]))
        g, w = s.grain(i, half)
        if g is None:
            continue
        used_lv.append(s.level[i])
        used_rpm.append(s.rpm[i])
        if cut is not None and cut[k]:
            g = g * 0.08
        idx = (int(round(starts[k])) - half + np.arange(len(g))) % N
        np.add.at(out, idx, g)
        np.add.at(wsum, idx, w)
    # where grains pile up (target faster than the source) divide the overlap back out; where they thin out (slower)
    # leave the gaps quieter, as a slower engine has longer quiet between its pulses
    out /= np.maximum(wsum, 1.0)
    # loudness: the recorded cycles' own level, plus the extra pulses per second when fired faster than recorded
    target = np.median(used_lv) * np.sqrt(rpm / np.median(used_rpm))
    out *= target / (np.sqrt(np.mean(out ** 2)) + 1e-12)
    return out, m, 60.0 * revs_per_cycle * sr / (N / m)


# ====================================================================== vehicles

import os  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
REC = os.path.join(ROOT, "tools", "recordings")
OUT = os.path.join(ROOT, "assets", "dirtbike", "sounds", "engine")

# Every recording used, where it comes from and its license. --fetch downloads them into tools/recordings/ (not in git).
SOURCES = {
    "bsb_0711.wav": ("https://bigsoundbank.com/UPLOAD/bwf-en/0711.wav",
                     "Quad - stopped (start, idle, stop), Joseph Sardin, BigSoundBank.com, CC0"),
    "bsb_0712.wav": ("https://bigsoundbank.com/UPLOAD/bwf-en/0712.wav",
                     "Quad - Accelerations (idle and free revs), Joseph Sardin, BigSoundBank.com, CC0"),
}

VEHICLES = {
    # four-stroke single quad: a 40 s studio idle and a dozen free revs to ~4000 rpm
    "atv": dict(
        revs_per_cycle=2, idle=1450, redline=8000,
        on=(1900, 2500, 3200, 4100, 5200, 6500, 7800), off=(1800, 2600, 3600, 5000, 7000),
        sources=[dict(file="bsb_0711.wav", trim=(1.3, 39.6), idle_only=True, match_idle_of=1),
                 dict(file="bsb_0712.wav", trim=(0.0, 32.3))],
        start=dict(file="bsb_0711.wav", at=0.0, length=2.1, fade=0.45),
        stop=dict(file="bsb_0711.wav", at=-1.7, length=1.7),
        limiter=dict(bounce=0.12, cut=0.4, dip=0.05, spread=0.3),
        seed=5,
    ),
}


def fetch():
    import urllib.request
    os.makedirs(REC, exist_ok=True)
    for name, (url, credit) in SOURCES.items():
        dst = os.path.join(REC, name)
        if os.path.exists(dst):
            continue
        req = urllib.request.Request(url, headers={"User-Agent": "engine-sound-builder/1.0"})
        with urllib.request.urlopen(req) as r, open(dst, "wb") as f:
            f.write(r.read())
        print("fetched", name, "-", credit)


def limiter_pattern(m, rng, cps, lim):
    """Cut / recover groups sized from the cycle rate (see gen_sounds.limiter_pattern); rpm factor per cycle."""
    b = max(3.0, lim["bounce"] * cps)
    nc = max(1.0, lim["cut"] * b)
    nfire = max(2.0, b - nc)
    sp = lim["spread"]
    pat, fac = [], []
    while True:
        c = max(1, int(round(nc * rng.uniform(1 - sp, 1 + sp))))
        f = max(2, int(round(nfire * rng.uniform(1 - sp, 1 + sp))))
        if pat and len(pat) + c + f > m:
            break
        d = lim["dip"] * c / nc
        pat += [True] * c + [False] * f
        fac += [1 - d * k / c for k in range(c)]
        rec = max(1, int(round(0.8 * f)))
        fac += [1 - d * (1 - min(1.0, k / rec)) for k in range(f)]
    pad = max(0, m - len(pat))
    return np.array(pat[:m] + [False] * pad), np.array(fac[:m] + [1.0] * pad)


def _cut(path, at, length, sr_out=44100):
    y, sr = load_mono(path)
    a = int((at if at >= 0 else len(y) / sr + at) * sr)
    y = y[a:a + int(length * sr)]
    g = np.gcd(sr, sr_out)
    return signal.resample_poly(y, sr_out // g, sr // g) if sr != sr_out else y


def build(name):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gen_sounds as gs
    v = VEHICLES[name]
    rng = np.random.default_rng(v["seed"])
    srcs = []
    for sd in v["sources"]:
        s = Source(os.path.join(REC, sd["file"]), revs_per_cycle=v["revs_per_cycle"], idle_rpm=v["idle"], trim=sd["trim"])
        if sd.get("idle_only"):
            s.state[s.state != "idle"] = ""
        srcs.append(s)
        n = {k: int(np.sum(s.state == k)) for k in ("idle", "on", "off")}
        print(f"  {sd['file']}: {len(s.ep)} cycles {n}")
    # recordings made at different gains: scale one to match the other's idle level
    for sd, s in zip(v["sources"], srcs):
        if "match_idle_of" in sd:
            o = srcs[sd["match_idle_of"]]
            k = np.median(o.level[o.state == "idle"]) / np.median(s.level[s.state == "idle"])
            s.y = s.y * k
            s.level = s.level * k
            s.gain = k
    loops = {}
    for r in v["on"]:
        loops[f"on-{r}"] = granular_loop(srcs, "on", r, gs.ON_SECONDS, rng, v["revs_per_cycle"])
    for r in v["off"]:
        loops[f"off-{r}"] = granular_loop(srcs, "off", r, gs.LONG_SECONDS, rng, v["revs_per_cycle"])
    loops["idle"] = granular_loop(srcs, "idle", v["idle"], gs.LONG_SECONDS, rng, v["revs_per_cycle"], pool=200)
    cps = v["redline"] / 60.0 / v["revs_per_cycle"]
    m = int(round(gs.LONG_SECONDS * cps))
    cut, rfac = limiter_pattern(m, rng, cps, v["limiter"])
    loops["limiter"] = granular_loop(srcs, "on", v["redline"], gs.LONG_SECONDS, rng, v["revs_per_cycle"], cut=cut, rfac=rfac)
    top = gs.rms(loops[f"on-{v['on'][-1]}"][0])
    g = 0.2 / top
    d = os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):   # the layers and start / stop; shift and pops (synthesised) stay
        if f.endswith(".ogg") and (f.startswith(("on-", "off-")) or f in ("idle.ogg", "limiter.ogg", "start.ogg", "stop.ogg")):
            os.remove(os.path.join(d, f))
    for k, (y, mm, rpm_exact) in loops.items():
        z = gs.softlimit(y * g)
        gs.write(os.path.join(d, k + ".ogg"), z)
        print(f"  {k:10s} rpm {rpm_exact:7.1f}  cycles {mm:4d}  rms {gs.rms(z):.3f}  peak {np.max(np.abs(z)):.3f}  {len(z) / 44100:.2f} s")
    st = v["start"]
    y = _cut(os.path.join(REC, st["file"]), st["at"], st["length"])
    gains = {sd["file"]: getattr(s, "gain", 1.0) for sd, s in zip(v["sources"], srcs)}   # same level matching
    sc = gains.get(st["file"], 1.0)
    y = y * sc * g * np.clip((len(y) / 44100 - np.arange(len(y)) / 44100) / st["fade"], 0, 1)
    gs.write(os.path.join(d, "start.ogg"), gs.softlimit(y))
    sp = v["stop"]
    y = _cut(os.path.join(REC, sp["file"]), sp["at"], sp["length"]) * gains.get(sp["file"], 1.0) * g
    y = y * np.clip(np.arange(len(y)) / (0.03 * 44100), 0, 1)
    gs.write(os.path.join(d, "stop.ogg"), gs.softlimit(y))
    print(f"  start / stop from {st['file']}; gain {g:.2f}")


def replay(name, rec_file, t0, t1, out_prefix):
    """A/B check: the rpm and throttle of a stretch of a recording, played back through the game's layer mix (the
    same equal-power band and on/off crossfades as EngineAudio.Mix). Writes <prefix>-original.wav (the recording,
    loudness-matched), <prefix>-ours.wav and <prefix>-timeline.csv. Any difference is the loops or the mixing."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gen_sounds as gs
    v = VEHICLES[name]
    s = Source(os.path.join(REC, rec_file), revs_per_cycle=v["revs_per_cycle"], idle_rpm=v["idle"], trim=(t0, t1))
    sr = s.sr
    on, off = list(v["on"]), list(v["off"])
    layers = [f"on-{r}" for r in on] + ["idle"] + [f"off-{r}" for r in off] + ["limiter"]
    lrpm = on + [v["idle"]] + off + [v["redline"]]
    dt = 1 / 60
    T = len(s.y) / sr
    ft = np.arange(0, T, dt)
    ct = (s.ep + s.P / 2) / sr
    rpm = np.interp(ft, ct, s.rpm)
    rising = np.interp(ft, ct, (s.slope > 600).astype(float))
    load = np.zeros(len(ft))
    for k in range(1, len(ft)):
        load[k] = load[k - 1] + (rising[k] - load[k - 1]) * (1 - np.exp(-dt * 12))

    def bands(first, count, total, r, w):
        r0, rn = lrpm[first], lrpm[first + count - 1]
        if r <= r0:
            w[first] += total
            return
        if r >= rn:
            w[first + count - 1] += total
            return
        for i in range(first, first + count - 1):
            a, b = lrpm[i], lrpm[i + 1]
            if r > b:
                continue
            f = np.log(r / a) / np.log(b / a)
            w[i] += total * np.cos(f * np.pi / 2)
            w[i + 1] += total * np.sin(f * np.pi / 2)
            return

    rows = []
    for k in range(len(ft)):
        w = np.zeros(len(layers))
        bands(0, len(on), np.sin(load[k] * np.pi / 2), rpm[k], w)
        bands(len(on), len(off) + 1, np.cos(load[k] * np.pi / 2), rpm[k], w)
        p = np.clip(rpm[k] / np.array(lrpm), 0.5, 2.0)
        rows.append([ft[k], 0, rpm[k], 1, load[k], 0, 0] + list(w) + list(p))
    csv = out_prefix + "-trace.csv"
    with open(csv, "w") as f:
        f.write("t,speed,rpm,gear,load,limiter,air," + ",".join("w_" + x for x in layers) + "," +
                ",".join("p_" + x for x in layers) + "\n")
        for r in rows:
            f.write(",".join(f"{x:.5f}" for x in r) + "\n")
    import json
    with open(csv + ".json", "w") as f:
        json.dump({"vehicle": name, "layers": layers, "events": []}, f)
    gs.preview(csv, out_prefix + "-ours.ogg")
    ours, _ = sf.read(out_prefix + "-ours.ogg")
    ours = ours[: len(s.y)]
    orig = s.y * (gs.rms(ours) / gs.rms(s.y))
    sf.write(out_prefix + "-ours.wav", ours.astype(np.float32), sr, subtype="PCM_16")
    sf.write(out_prefix + "-original.wav", np.clip(orig, -1, 1).astype(np.float32), sr, subtype="PCM_16")
    os.remove(out_prefix + "-ours.ogg")
    with open(out_prefix + "-timeline.csv", "w") as f:
        f.write("t,rpm,load\n")
        for k in range(0, len(ft), 3):
            f.write(f"{ft[k]:.2f},{rpm[k]:.0f},{load[k]:.2f}\n")
    print(f"replay {rec_file} {t0}-{t1} s -> {out_prefix}-original.wav / -ours.wav")


def plot_epochs(path, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    s = Source(path)
    fig, axs = plt.subplots(2, 1, figsize=(15, 7), sharex=True)
    tt = s.ep / s.sr
    col = {"on": "r", "off": "b", "idle": "g", "": "0.7"}
    for st in ("", "idle", "on", "off"):
        mk = s.state == st
        axs[0].scatter(tt[mk], s.rpm[mk], s=4, c=col[st], label=st or "unused")
    axs[0].legend()
    axs[0].set_ylabel("rpm per cycle")
    axs[1].plot(np.arange(len(s.y)) / s.sr, s.y, lw=0.3)
    axs[1].plot(tt, s.y[s.ep], "r.", ms=2)
    axs[0].set_title(path)
    plt.tight_layout()
    plt.savefig(png, dpi=65)
    for st in ("idle", "on", "off"):
        r = s.rpm[s.state == st]
        print(f"  {st:5s} {len(r):5d} cycles" + (f", rpm {r.min():.0f}..{r.max():.0f}" if len(r) else ""))
    print(f"  unused {np.sum(s.state == ''):5d} cycles")


def plot_track(path, png, stroke, cyl):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    y, sr = load_mono(path)
    t, f0, conf = track_f0(y, sr)
    fr, tt, S = signal.spectrogram(y, sr, nperseg=8192, noverlap=8192 - 480)
    S = 10 * np.log10(S + 1e-14)
    fig, axs = plt.subplots(2, 1, figsize=(15, 7), sharex=True)
    vmax = np.percentile(S[fr < 1500], 99.5)
    axs[0].pcolormesh(tt, fr, S, shading="auto", vmin=vmax - 60, vmax=vmax, cmap="magma")
    for h in (1, 2, 3, 4):
        axs[0].plot(t, f0 * h, "c", lw=0.6, alpha=0.8)
    axs[0].set_ylim(0, 600)
    axs[0].set_title(path)
    rpm = rpm_from_f0(f0, stroke, cyl)
    axs[1].plot(t, rpm, "b", lw=0.8)
    w = int(0.05 * sr)
    env = np.sqrt(np.convolve(y ** 2, np.ones(w) / w, mode="same"))
    a2 = axs[1].twinx()
    a2.plot(np.arange(len(y)) / sr, 20 * np.log10(env + 1e-7), "orange", lw=0.5)
    a3 = axs[1].twinx()
    a3.plot(t, conf, "g", lw=0.4, alpha=0.6)
    a3.set_yticks([])
    axs[1].set_ylabel("rpm (blue)")
    a2.set_ylabel("level dB (orange)")
    plt.tight_layout()
    plt.savefig(png, dpi=65)
    print(f"{path}: rpm {np.percentile(rpm, 5):.0f}..{np.percentile(rpm, 95):.0f} (5-95%), median {np.median(rpm):.0f}")


if __name__ == "__main__":
    a = sys.argv[1:]
    opt = {k: a[a.index(k) + 1] for k in ("--stroke", "--cyl", "--png") if k in a}
    if a and a[0] == "--track":
        plot_track(a[1], opt.get("--png", "track.png"), int(opt.get("--stroke", 4)), int(opt.get("--cyl", 1)))
    elif a and a[0] == "--epochs":
        plot_epochs(a[1], opt.get("--png", "epochs.png"))
    elif a and a[0] == "--replay":   # --replay atv FILE T0 T1 OUTPREFIX
        replay(a[1], a[2], float(a[3]), float(a[4]), a[5])
    elif a and a[0] == "--fetch":
        fetch()
    elif a and a[0] == "--build":
        fetch()
        for nm in a[1:] or VEHICLES:
            print("==", nm)
            build(nm)
