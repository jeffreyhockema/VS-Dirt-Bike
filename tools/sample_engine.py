"""
Analysis of real engine recordings (used by tools/esim_engine.py to tone-match the rendered engines).

A recording holds an engine at whatever rpm the rider chose. Source(file) reads one and:
  1. tracks the firing rate through it (harmonic sieve on a whitened spectrogram, smooth path by dynamic programming,
     octave settled by how the combustion envelope repeats), and smooths it,
  2. finds every combustion near where the integrated firing rate predicts it, and gives each cycle the track's rpm,
     its level and the rpm slope; a cycle on a rising rev is "on" (throttle open), on a falling one "off" (throttle
     shut), a steady low one "idle"; a cycle whose length disagrees with the track is marked not ok.
Up to 0.303.0-pre.7 this file also built the ATV's loops from the recordings; that code is in the git history.

Run:
  python tools/sample_engine.py --fetch                           # download SOURCES into tools/recordings/ (not in git)
  python tools/sample_engine.py --track FILE [--png out.png]      # rpm track of a recording
  python tools/sample_engine.py --epochs FILE [--png out.png]     # combustions found, per-cycle rpm and state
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


def track_f0(y, sr, fmin=8.0, fmax=90.0, hop_s=0.01, win_s=0.17, max_step=0.07):
    """Firing frequency per frame (Hz: combustions per second, rpm / 120 for a four-stroke single) and a confidence.
    A single's sound is a pulse train at the firing rate, so its spectrum has every multiple of the firing frequency
    (for a four-stroke, the half orders of the crank). The harmonic sieve scores a candidate f by the whitened
    spectrum at its first multiples (weighted towards the low ones) minus the spectrum half-way between them, so f/2
    (whose odd multiples are empty) and 2f (whose half-way points are full) lose to f. Tracking the crank rate
    instead fails: the half orders sit exactly on its half-way points and push it down an octave."""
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


def resolve_octave(y, sr, t, f, switch=4.0):
    """The sieve cannot tell a firing rate f from 2f when each cycle holds two similar pulses (a four-stroke's
    second order is often its strongest), so its track can jump up an octave. The combustion envelope can: it repeats
    every true cycle, so it correlates better at lag 2/f than at 1/f when f is really twice the firing rate. Per
    frame, score "keep" by r(1/f) - r(2/f) and "halve" by the opposite; a two-state Viterbi with a switching cost
    picks the octave. Returns the corrected f."""
    fe = 1000
    e = _lp(_bp(y, sr, 30, 1500) ** 2, sr, 150)
    e = signal.resample_poly(e, fe, sr) if sr % fe == 0 else np.interp(np.arange(0, len(e) / sr, 1 / fe),
                                                                       np.arange(len(e)) / sr, e)
    e = e - _lp(e, fe, 3)

    def ncc(a, lag, n):
        u, v = e[a:a + n], e[a + lag:a + lag + n]
        return float(np.dot(u, v) / (np.sqrt(np.dot(u, u) * np.dot(v, v)) + 1e-12))

    step = 5
    idx = np.arange(0, len(t), step)
    d = np.zeros(len(idx))
    for j, k in enumerate(idx):
        L = fe / f[k]
        n = int(round(2 * L))
        a = int(t[k] * fe) - n
        if a < 0 or a + n + int(2.2 * L) >= len(e):
            continue
        r1 = max(ncc(a, lag, n) for lag in range(int(L * 0.92), int(np.ceil(L * 1.08)) + 1))
        r2 = max(ncc(a, lag, n) for lag in range(int(2 * L * 0.92), int(np.ceil(2 * L * 1.08)) + 1))
        d[j] = r2 - r1
    em = np.stack([-d, d]) * 10          # 0: keep, 1: halve
    acc = em[:, 0].copy()
    back = np.zeros((2, len(idx)), dtype=int)
    for j in range(1, len(idx)):
        stay, swap = acc, acc[::-1] - switch
        back[:, j] = np.where(stay >= swap, [0, 1], [1, 0])
        acc = np.maximum(stay, swap) + em[:, j]
    path = np.zeros(len(idx), dtype=int)
    path[-1] = int(np.argmax(acc))
    for j in range(len(idx) - 1, 0, -1):
        path[j - 1] = back[path[j], j]
    halve = np.interp(np.arange(len(t)), idx, path) > 0.5
    return np.where(halve, f / 2, f)


def rpm_from_f0(f0, stroke=4, cyl=1):
    """f0 is the firing frequency: rpm = 60 f0 x (revolutions per cycle) / cylinders."""
    return f0 * 60.0 * (2 if stroke == 4 else 1) / cyl


# ====================================================================== combustions

def _bp(x, sr, lo, hi):
    return signal.sosfiltfilt(signal.butter(2, (lo, hi), "band", fs=sr, output="sos"), x)


def _lp(x, sr, fc):
    return signal.sosfiltfilt(signal.butter(2, fc, "low", fs=sr, output="sos"), x)


def smooth_track(t, f, max_f=None, win_s=0.1):
    """Firing frequency without the sieve's frame-to-frame jitter: median over 90 ms, then a moving average of win_s.
    max_f: above it the track must be an octave too high (the recording's known top speed)."""
    f = f.copy()
    if max_f is not None:
        f = np.where(f > max_f, f / 2, f)
    dt = t[1] - t[0]
    f = median_filter(f, size=9, mode="nearest")
    n = max(1, int(round(win_s / dt)))
    return np.convolve(np.pad(f, n, mode="edge"), np.ones(n) / n, mode="same")[n:-n]


def cycle_epochs(y, sr, t, ffire, tol=0.18):
    """One sample index per engine cycle: the energy peak of each combustion pulse. Each is looked for within tol of
    where the smoothed firing rate predicts it (the integrated phase), so one missed or extra peak cannot double or
    halve the cycles that follow."""
    e = _lp(_bp(y, sr, 30, 1500) ** 2, sr, 60)
    P = sr / np.maximum(np.interp(np.arange(len(y)) / sr, t, ffire), 4)
    i0 = int(np.argmax(e[: int(P[0] * 1.2)]))
    ep, i = [i0], i0
    while True:
        p = P[min(i, len(P) - 1)]
        a, b = int(i + (1 - tol) * p), int(i + (1 + tol) * p)
        if b >= len(e):
            break
        j = a + int(np.argmax(e[a:b]))
        # a peak on the window's edge is no peak: keep the predicted position
        i = j if a < j < b - 1 else int(i + p)
        ep.append(i)
    return np.array(ep)


class Source:
    """A recording, resampled to the output rate, with its combustions classified.
    max_rpm: the recording's known top speed (octave guard). Per cycle: rpm (from the smoothed track), level (RMS),
    slope (rpm/s, from the smoothed track), ok (the cycle's measured length agrees with the track) and state."""

    def __init__(self, path, sr_out=44100, revs_per_cycle=2, idle_rpm=None, trim=(0.0, None), max_rpm=None):
        y, sr = load_mono(path)
        a = int(trim[0] * sr)
        b = len(y) if trim[1] is None else int(trim[1] * sr)
        y = y[a:b]
        if sr != sr_out:
            g = np.gcd(sr, sr_out)
            y = signal.resample_poly(y, sr_out // g, sr // g)
        self.path, self.sr, self.y = path, sr_out, y
        k_rpm = self.k_rpm = 60.0 * revs_per_cycle        # rpm per Hz of firing rate
        t, ffire, conf = track_f0(y, sr_out)
        ffire = resolve_octave(y, sr_out, t, ffire)
        fs = smooth_track(t, ffire, None if max_rpm is None else max_rpm / k_rpm)
        self.track = (t, fs, conf)
        ep = cycle_epochs(y, sr_out, t, fs)
        P = np.diff(ep).astype(float)
        self.ep = ep[:-1]
        self.P = P                                        # samples in this cycle
        tc = (self.ep + P / 2) / sr_out
        self.t = tc
        self.rpm = k_rpm * np.interp(tc, t, fs)
        Ptrack = sr_out * k_rpm / self.rpm
        self.ok = np.abs(np.log(P / Ptrack)) < 0.12
        self.level = np.array([np.sqrt(np.mean(y[a:a + int(p)] ** 2)) for a, p in zip(self.ep, P)])
        rpm_t = k_rpm * fs
        self.slope = np.interp(tc, t, np.gradient(rpm_t, t))
        idle = idle_rpm or float(np.percentile(self.rpm, 20))
        self.idle = idle
        st = np.full(len(tc), "", dtype=object)
        st[(self.rpm < idle * 1.25) & (np.abs(self.slope) < 900)] = "idle"
        # overrun: falling revs, and not the first cycles after the throttle shut (the exhaust is still loud there)
        since = np.zeros(len(tc))
        for i in range(1, len(tc)):
            since[i] = since[i - 1] + (tc[i] - tc[i - 1]) if self.slope[i] < 0 else 0.0
        st[(self.slope < -900) & (since >= 0.12)] = "off"
        # on-load: revs rising, or the top of a rev up to 0.12 s past its peak (the loudest, most open part of a
        # blip: the throttle is shutting but the cylinder still fills)
        st[(self.rpm > idle * 1.3) & (since < 0.12)] = "on"
        st[~self.ok] = ""
        self.state = st

    def throttle(self, dt=1 / 60, up=2000.0, attack=0.03, release=0.08, peak_hold=0.12):
        """Rpm and throttle (0-1) over time, for the replay, matching how the cycles are labelled. The rpm is the
        track smoothed over 160 ms, or 50 ms while it changes faster than 3000 rpm/s (a quick rev keeps its peak).
        The throttle opens when the revs climb faster than `up` rpm/s, go on to pass 1.25 x idle within 0.15 s and
        the engine gets at least 4 dB louder than its idle within 0.2 s (a wobble of the track at idle does not),
        and shuts `peak_hold` s after the revs start to fall, or near idle. Then
        smoothed, fast up, a little slower down."""
        t, fs, _ = self.track
        hop = t[1] - t[0]

        def avg(x, sec):
            n = max(1, int(round(sec / hop)))
            return np.convolve(np.pad(x, n, mode="edge"), np.ones(n) / n, mode="same")[n:-n]
        slow, fast = avg(fs, 0.16), avg(fs, 0.05)
        quick = np.abs(np.gradient(slow * self.k_rpm, hop)) > 3000
        f = np.where(avg(quick.astype(float), 0.1) > 0.5, fast, slow)
        tt = np.arange(0, len(self.y) / self.sr, dt)
        rpm = np.interp(tt, t, f * self.k_rpm)
        sl = np.gradient(rpm, dt)
        ahead = int(round(0.15 / dt))
        w = int(0.075 * self.sr)
        lev = 10 * np.log10(np.convolve(self.y ** 2, np.ones(w) / w, mode="same") + 1e-12)
        lev = np.interp(tt, np.arange(len(self.y)) / self.sr, lev)
        quiet = lev[rpm < 1.15 * self.idle]
        idle_db = np.median(quiet) if len(quiet) else np.percentile(lev, 20)
        louder = int(round(0.2 / dt))
        thr = np.zeros(len(rpm))
        state, x, falling = 0.0, 0.0, 0.0
        for k in range(len(rpm)):
            falling = falling + dt if sl[k] < 0 else 0.0
            if state == 0.0 and sl[k] > up and rpm[k:k + ahead + 1].max() > 1.25 * self.idle \
                    and lev[k:k + louder + 1].max() > idle_db + 4:
                state = 1.0
            elif state == 1.0 and (falling >= peak_hold or rpm[k] < 1.15 * self.idle):
                state = 0.0
            x += (state - x) * (1 - np.exp(-dt / (attack if state > x else release)))
            thr[k] = x
        return tt, rpm, thr

    def grain(self, i, half):
        """Cycle i's combustion under a Hann window two cycles long centred on it (the pitch-synchronous grain:
        neighbouring grains at the same spacing sum back to the recording exactly)."""
        a, c = self.ep[i] - half, self.ep[i] + half
        if a < 0 or c > len(self.y):
            return None, None
        w = np.hanning(2 * half + 1)[:-1]
        return self.y[a:c] * w, w


# ====================================================================== resynthesis

# ====================================================================== vehicles

import os  # noqa: E402

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
REC = os.path.join(ROOT, "tools", "recordings")

# Every recording used, where it comes from and its license. --fetch downloads them into tools/recordings/ (not in git).
SOURCES = {
    "bsb_0711.wav": ("https://bigsoundbank.com/UPLOAD/bwf-en/0711.wav",
                     "Quad - stopped (start, idle, stop), Joseph Sardin, BigSoundBank.com, CC0"),
    "bsb_0712.wav": ("https://bigsoundbank.com/UPLOAD/bwf-en/0712.wav",
                     "Quad - Accelerations (idle and free revs), Joseph Sardin, BigSoundBank.com, CC0"),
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
    f0 = smooth_track(t, resolve_octave(y, sr, t, f0))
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
    elif a and a[0] == "--fetch":
        fetch()
    else:
        print(__doc__)
