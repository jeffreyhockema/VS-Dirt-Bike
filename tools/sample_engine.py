"""
Engine loops from real recordings (the counterpart of gen_sounds.py, which synthesises them).

A recording holds an engine at whatever rpm the rider chose; the game needs seamless loops at fixed rpm, on load, on
the overrun and at idle. This tool rebuilds them from the recording's own combustion events (pitch-synchronous
overlap-add, as granular engine-audio tools do):
  1. track the firing rate through the recording (harmonic sieve on a whitened spectrogram, smooth path by dynamic
     programming, octave settled by how the combustion envelope repeats), and smooth it,
  2. find every combustion near where the integrated firing rate predicts it, and give each cycle the track's rpm,
     its level and the rpm slope; a cycle on a rising rev is "on" (throttle open), on a falling one "off" (throttle
     shut), a steady low one "idle"; a cycle whose length disagrees with the track is not used,
  3. for a target rpm and state, lay the recorded cycles nearest in rpm, in runs of up to 8 consecutive ones (so each
     keeps the exhaust ringing of the ones before it), one per cycle at the target spacing around a circle (so the
     loop has no seam). The exhaust resonances keep their real frequencies; only the firing rate changes.
The idle is a stretch of the idle recording itself, looped where its waveform repeats.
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

def _pool(sources, state, rpm, need):
    """The cycles of `state` nearest `rpm` (log distance), widening the window until there are `need` of them."""
    for win in (0.1, 0.2, 0.3, 0.45, 0.7):
        c = [(abs(np.log(s.rpm[i] / rpm)), si, i) for si, s in enumerate(sources)
             for i in np.nonzero((s.state == state) & s.ok)[0] if abs(np.log(s.rpm[i] / rpm)) < win]
        if len(c) >= need:
            break
    if not c:
        raise ValueError(f"no '{state}' cycles in the recordings")
    # drop outliers: a cycle much louder or quieter than the pool (a click, a misfire, a transition)
    lv = np.array([sources[si].level[i] for _, si, i in c])
    keep = np.abs(np.log(lv / np.median(lv))) < np.log(1.6)
    if keep.sum() >= 4:
        c = [x for x, k in zip(c, keep) if k]
    return c, win


def sequence_random(sources, state, rpm, m, rng, pool=24):
    """The first method (kept for comparison): m cycles drawn at random from the `pool` nearest in rpm."""
    c, _ = _pool(sources, state, rpm, pool)
    c.sort()
    c = c[:pool]
    seq, last = [], -1
    for _ in range(m):
        j = int(rng.integers(len(c)))
        if len(c) > 1 and j == last:
            j = (j + 1) % len(c)
        last = j
        seq.append(c[j][1:])
    return seq


def sequence_blocks(sources, state, rpm, m, rng, block=8, need=24):
    """m cycles as runs of consecutive recorded cycles (up to `block` long, in their recorded order), so that each
    combustion keeps the exhaust ringing of the ones before it. Runs are picked at random (never the same one twice
    in a row), the nearer in rpm and the longer the likelier."""
    c, win = _pool(sources, state, rpm, need)
    have = {(si, i): d for d, si, i in c}
    runs, seen = [], set()
    for d, si, i in sorted(c, key=lambda x: (x[1], x[2])):
        if (si, i) in seen:
            continue
        r = [(si, i)]
        seen.add((si, i))
        while (si, r[-1][1] + 1) in have and len(r) < block:
            r.append((si, r[-1][1] + 1))
            seen.add(r[-1])
        runs.append(r)
    wt = np.array([len(r) * np.exp(-(np.mean([have[x] for x in r]) / max(win, 0.1)) ** 2) for r in runs])
    wt = wt / wt.sum()
    seq, last = [], -1
    while len(seq) < m:
        j = int(rng.choice(len(runs), p=wt))
        if len(runs) > 1 and j == last:
            continue
        last = j
        seq += runs[j]
    return seq[:m]


def overlap_add(sources, seq, rpm, revs_per_cycle=2, sr=44100, cut=None, rfac=None):
    """Lay the cycles of seq one per engine cycle at `rpm` around a circle (a seamless loop): each is its combustion
    under a Hann window two of its own cycles long, so consecutive recorded cycles sum back to the recording.
    Returns the loop, its cycle count and its exact rpm."""
    m = len(seq)
    Pt = 60.0 * revs_per_cycle * sr / rpm
    per = np.full(m, Pt) if rfac is None else Pt / np.asarray(rfac[:m])
    N = int(round(per.sum()))
    per = per * N / per.sum()
    starts = np.concatenate([[0.0], np.cumsum(per)])[:-1]
    out = np.zeros(N)
    wsum = np.zeros(N)
    lv, rp = [], []
    for k, (si, i) in enumerate(seq):
        s = sources[si]
        half = int(round(s.P[i]))
        g, w = s.grain(i, half)
        if g is None:
            continue
        lv.append(s.level[i])
        rp.append(s.rpm[i])
        if cut is not None and cut[k]:
            g = g * 0.08
        idx = (int(round(starts[k])) - half + np.arange(len(g))) % N
        np.add.at(out, idx, g)
        np.add.at(wsum, idx, w)
    # where grains pile up (fired faster than recorded) divide the overlap back out; where they thin out leave the
    # gaps quieter, as a slower engine has longer quiet between its pulses
    out /= np.maximum(wsum, 1.0)
    # loudness: the recorded cycles' own level, plus the extra pulses per second when fired faster than recorded
    target = np.median(lv) * np.sqrt(rpm / np.median(rp))
    out *= target / (np.sqrt(np.mean(out ** 2)) + 1e-12)
    return out, m, 60.0 * revs_per_cycle * sr / (N / m)


def cycle_loop(sources, state, rpm, seconds, rng, revs_per_cycle=2, sr=44100, method="blocks", cut=None, rfac=None):
    Pt = 60.0 * revs_per_cycle * sr / rpm
    m = max(4, int(round(seconds * sr / Pt)))
    if cut is not None:
        m = len(cut)
    seq = (sequence_blocks if method == "blocks" else sequence_random)(sources, state, rpm, m, rng)
    return overlap_add(sources, seq, rpm, revs_per_cycle, sr, cut, rfac)


def contiguous_loop(src, t0, seconds, rpm, revs_per_cycle=2, sr=44100):
    """A stretch of the recording itself as a loop: from the combustion nearest t0 to the one about `seconds` later
    whose following cycle best matches the first, so the wrap lands where the waveform repeats; the cycle after the
    end is crossfaded into the start. Then resampled so its average rate is exactly `rpm`."""
    ep, y = src.ep, src.y
    s0 = int(np.argmin(np.abs(ep / sr - t0)))
    P = int(src.P[s0])
    ref = y[ep[s0]:ep[s0] + P]
    best, e1 = -2, None
    for j in np.nonzero(np.abs(ep / sr - (ep[s0] / sr + seconds)) < 0.6)[0]:
        seg = y[ep[j]:ep[j] + P]
        if len(seg) < P:
            continue
        r = np.dot(seg, ref) / (np.linalg.norm(seg) * np.linalg.norm(ref) + 1e-12)
        if r > best:
            best, e1 = r, j
    a, b = ep[s0], ep[e1]
    loop = y[a:b].copy()
    X = min(P, len(y) - b)
    fade = np.sin(np.linspace(0, np.pi / 2, X)) ** 2
    loop[:X] = loop[:X] * fade + y[b:b + X] * (1 - fade)
    cycles = e1 - s0
    r_seg = 60.0 * revs_per_cycle * sr * cycles / len(loop)
    n = int(round(len(loop) * r_seg / rpm))
    out = signal.resample(loop, n)
    return out, cycles, 60.0 * revs_per_cycle * sr * cycles / n, best


def source_runs(sources, state, rpm, need=24, max_block=12, wins=(0.12, 0.2, 0.3, 0.45, 0.7)):
    """Runs of consecutive usable recorded cycles of `state` near `rpm` (each at most max_block long), widening the
    rpm window until there are `need` cycles. Cycles much louder or quieter than the rest are dropped first."""
    c = []
    for win in wins:
        c = [(si, int(i)) for si, s in enumerate(sources) for i in np.nonzero((s.state == state) & s.ok)[0]
             if abs(np.log(s.rpm[i] / rpm)) < win]
        if len(c) >= need:
            break
    if not c:
        raise ValueError(f"no '{state}' cycles in the recordings")
    lv = np.array([sources[si].level[i] for si, i in c])
    keep = np.abs(np.log(lv / np.median(lv))) < np.log(1.6)
    if keep.sum() >= 4:
        c = [x for x, k in zip(c, keep) if k]
    cs = set(c)
    runs, seen = [], set()
    for si, i in sorted(c):
        if (si, i) in seen:
            continue
        r = [(si, i)]
        seen.add((si, i))
        while (si, r[-1][1] + 1) in cs and len(r) < max_block:
            r.append((si, r[-1][1] + 1))
            seen.add(r[-1])
        runs.append(r)
    return runs, win


def pick_runs(sources, runs, win, rpm, m, rng, joins=True):
    """Runs, picked at random until they hold m cycles (the last one cut to fit), never the same run twice in a
    row. Likelier: longer runs, nearer the target rpm, with less rpm change along them, used fewer times so far,
    and (joins) that join well onto the run before: the crossfade mixes the quiet before the outgoing run's next
    combustion with the quiet before the incoming run's first, so those two stretches should look alike (waveform
    correlation) and the cycles either side should be about as loud."""
    base = []
    for r in runs:
        rp = np.array([sources[si].rpm[i] for si, i in r])
        d = np.mean(np.abs(np.log(rp / rpm)))
        spread = abs(np.log(rp[-1] / rp[0]))
        base.append(len(r) * np.exp(-(d / max(win, 0.1)) ** 2) * np.exp(-(spread / 0.12) ** 2))
    base = np.array(base)

    def quiet(s, e, P, n=64):
        a, b = int(e - 0.75 * P), int(e - 0.25 * P)
        if a < 0 or b > len(s.y):
            return None
        x = np.interp(np.linspace(a, b, n), np.arange(len(s.y)), s.y)
        x = x - x.mean()
        return x / (np.linalg.norm(x) + 1e-12)
    head, tail = [], []
    for r in runs:
        s = sources[r[0][0]]
        i0, i1 = r[0][1], r[-1][1]
        head.append((quiet(s, s.ep[i0], s.P[i0]), s.level[i0]))
        tail.append((quiet(s, s.ep[i1] + s.P[i1], s.P[i1]), s.level[i1]))

    def compat(j_out, j_in):
        (qo, lo), (qi, li) = tail[j_out], head[j_in]
        c = float(np.dot(qo, qi)) if qo is not None and qi is not None else 0.0
        return np.exp(2.0 * c) * np.exp(-(np.log(lo / li) / 0.3) ** 2)

    uses = np.zeros(len(runs))
    seq, n, last = [], 0, -1
    while n < m:
        wt = base * 0.6 ** uses
        if joins and last >= 0:
            wt = wt * np.array([compat(last, j) for j in range(len(runs))])
        if len(runs) > 1 and last >= 0:
            wt[last] = 0.0
        j = int(rng.choice(len(runs), p=wt / wt.sum()))
        uses[j] += 1
        last = j
        r = runs[j][: m - n]
        seq.append(r)
        n += len(r)
    return seq


def loop_harmonics(y, cycles, H=12):
    """Complex amplitudes of firing harmonics 1..H of a loop holding a whole number of engine cycles (its
    cycle-locked average: the part that adds coherently with another loop), phase relative to the loop start."""
    X = np.fft.rfft(y / (np.sqrt(np.mean(y ** 2)) + 1e-12)) * 2 / len(y)
    return np.array([X[h * cycles] for h in range(1, H + 1)])


def align_layers(loops, pairs, fixed, H=8, steps=96, sweeps=12):
    """Rotates each loop (a circular shift by a fraction of its own cycle; the loop stays seamless) so that layers
    the game crossfades add up instead of cancelling: the strongest firing harmonics of each crossfaded pair should
    be in phase. Maximises sum over pairs of weight x sum_h Re(A_h conj(B_h)) by coordinate ascent; `fixed` keeps
    its phase. Returns {name: shift in cycles} and the per-pair worst-harmonic interference before and after."""
    Hs = {k: loop_harmonics(y, mm, H) for k, (y, mm, _) in loops.items()}
    h = np.arange(1, H + 1)
    tau = {k: 0.0 for k in Hs}
    grid = np.arange(steps) / steps

    def score(k, t):
        s = 0.0
        for a, b, w in pairs:
            if k not in (a, b):
                continue
            o = b if k == a else a
            A = Hs[k] * np.exp(2j * np.pi * h * t)
            B = Hs[o] * np.exp(2j * np.pi * h * tau[o])
            s += w * np.sum(np.real(A * np.conj(B)))
        return s
    for _ in range(sweeps):
        for k in Hs:
            if k == fixed:
                continue
            tau[k] = float(grid[int(np.argmax([score(k, t) for t in grid]))])

    def worst(shift):
        out = {}
        for a, b, w in pairs:
            A = Hs[a] * np.exp(2j * np.pi * h * shift[a])
            B = Hs[b] * np.exp(2j * np.pi * h * shift[b])
            pw = np.abs(A) ** 2 + np.abs(B) ** 2
            strong = pw > 0.25 * pw.max()          # harmonics within 6 dB of the pair's strongest
            gain = 10 * np.log10(np.abs(A + B) ** 2 / (pw + 1e-12) + 1e-12)
            out[(a, b)] = float(gain[strong].min())
        return out
    return tau, worst({k: 0.0 for k in Hs}), worst(tau)


def layer_pairs(v, loops):
    """The pairs of loops the game crossfades, with weights: neighbouring on-load loops, the idle and neighbouring
    overrun loops (by rpm), and each overrun / idle loop with the on-load loops nearest its rpm (by load)."""
    on = [f"on-{r}" for r in v["on"]]
    off = ["idle"] + [f"off-{r}" for r in v["off"]]
    rp = {f"on-{r}": sound_rpm(v, r) for r in v["on"]}
    rp.update({f"off-{r}": sound_rpm(v, r) for r in v["off"]})
    rp["idle"] = float(v["idle"])
    pairs = [(a, b, 1.0) for a, b in zip(on, on[1:])] + [(a, b, 1.0) for a, b in zip(off, off[1:])]
    for k in off:
        near = sorted(on, key=lambda x: abs(np.log(rp[x] / rp[k])))[:2]
        for x in near:
            pairs.append((k, x, 0.5 * np.exp(-(np.log(rp[x] / rp[k]) / 0.2) ** 2)))
    return [p for p in pairs if p[0] in loops and p[1] in loops]


def _upsampled(s, k=4):
    if getattr(s, "_up", None) is None:
        s._up = signal.resample_poly(s.y, k, 1)
    return s._up


def warp_render(sources, seq, rpm, revs_per_cycle=2, sr=44100, cut=None, rfac=None, fade=0.5):
    """A seamless loop from runs of recorded waveform: each run is kept whole and time-warped as one piece, so that
    its combustions land on the target spacing (piecewise-linear through its combustion times: within a run the
    exhaust's ringing carries on from one cycle into the next as recorded). Consecutive runs crossfade over `fade`
    of a cycle in the quiet before a combustion. Returns the loop, its cycles, its exact rpm and a manifest."""
    m = sum(len(r) for r in seq)
    Pt = 60.0 * revs_per_cycle * sr / rpm
    per = np.full(m, Pt) if rfac is None else Pt / np.asarray(rfac[:m])
    N = int(round(per.sum()))
    per = per * N / per.sum()
    starts = np.concatenate([[0.0], np.cumsum(per)])          # m + 1 combustion times in the output (last = N)
    out = np.zeros(N)
    wsum = np.zeros(N)
    lv, rp, manifest = [], [], []
    k0 = 0
    for ri, r in enumerate(seq):
        n = len(r)
        s = sources[r[0][0]]
        idx = [i for _, i in r]
        se_ = np.array([s.ep[i] for i in idx] + [s.ep[idx[-1]] + s.P[idx[-1]]], dtype=float)
        oe = starts[k0:k0 + n + 1]
        # knots extended by one cycle each side (linear extrapolation)
        ok_ = np.concatenate([[oe[0] - Pt], oe, [oe[-1] + Pt]])
        sk = np.concatenate([[se_[0] - (se_[1] - se_[0]) * Pt / max(oe[1] - oe[0], 1)], se_,
                             [se_[-1] + (se_[-1] - se_[-2]) * Pt / max(oe[-1] - oe[-2], 1)]])
        w = fade * Pt
        a = oe[0] - 0.5 * Pt - w / 2
        b = oe[-1] - 0.5 * Pt + w / 2
        x = np.arange(int(np.floor(a)), int(np.ceil(b)) + 1, dtype=float)
        pos = np.interp(x, ok_, sk)
        up = _upsampled(s)
        val = np.interp(pos * 4, np.arange(len(up)), up, left=0.0, right=0.0)
        g = np.ones(len(x))
        ra = np.clip((x - a) / w, 0, 1)
        rb = np.clip((b - x) / w, 0, 1)
        g *= np.sin(np.pi / 2 * ra) ** 2 * np.sin(np.pi / 2 * rb) ** 2
        ii = x.astype(int) % N
        np.add.at(out, ii, val * g)
        np.add.at(wsum, ii, g)
        lv += [s.level[i] for i in idx]
        rp += [s.rpm[i] for i in idx]
        manifest.append(dict(run=ri, source=os.path.basename(s.path), cycles=f"{idx[0]}-{idx[-1]}", n=n,
                             src_t0=se_[0] / sr, src_t1=se_[-1] / sr,
                             src_rpm0=s.rpm[idx[0]], src_rpm1=s.rpm[idx[-1]],
                             out_t0=(oe[0] % N) / sr, out_t1=(oe[-1] % N) / sr,
                             join_at=((oe[0] - 0.5 * Pt) % N) / sr,
                             stretch=(oe[-1] - oe[0]) / (se_[-1] - se_[0])))
        k0 += n
    out /= np.maximum(wsum, 1e-3)
    if cut is not None:
        gk = np.where(np.asarray(cut[:m]), 0.08, 1.0)
        tt = np.arange(N)
        out *= np.interp(tt, np.concatenate([starts[:m] - N, starts[:m], starts[:m] + N]), np.tile(gk, 3))
    target = np.median(lv) * np.sqrt(rpm / np.median(rp))
    out *= target / (np.sqrt(np.mean(out ** 2)) + 1e-12)
    return out, m, 60.0 * revs_per_cycle * sr / (N / m), manifest


def warp_loop(sources, state, rpm, seconds, rng, revs_per_cycle=2, sr=44100, cut=None, rfac=None, need=24):
    Pt = 60.0 * revs_per_cycle * sr / rpm
    m = len(cut) if cut is not None else max(4, int(round(seconds * sr / Pt)))
    runs, win = source_runs(sources, state, rpm, need)
    seq = pick_runs(sources, runs, win, rpm, m, rng)
    return warp_render(sources, seq, rpm, revs_per_cycle, sr, cut, rfac), seq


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
    # four-stroke single quad: a 40 s idle and a dozen free revs to about 4500 rpm. The game's engine revs to 8000,
    # so the sound runs from idle to sound_redline (atv.json soundRedline): every loop is made at sound_rpm(its rpm).
    "atv": dict(
        revs_per_cycle=2, idle=1450, redline=8000, sound_redline=5500, crossfade=0.25,   # = atv.json
        align=False,   # rotating loops to line up their average harmonics did not reduce the beating (diagnostic pack 4)
        on=(1900, 2500, 3200, 4100, 5200, 6500, 7800), off=(1800, 2600, 3600, 5000, 7000),
        sources=[dict(file="bsb_0711.wav", trim=(1.3, 39.6), idle_only=True, match_idle_of=1),
                 dict(file="bsb_0712.wav", trim=(0.0, 32.3), max_rpm=5000)],
        idle_loop=dict(source=0, at=5.0 - 1.3, seconds=6.0),     # steady stretch of the idle recording (5-11 s)
        # loudness of the loops relative to the top on-load loop (dB): on-load rises from on[0] at the lowest loop to
        # on[1] at the top (linear in log rpm); the overrun sits off_drop below on-load at the same rpm. The idle keeps
        # its recorded level. (The recording's own cycle levels are too uneven, and its overrun too loud, to use.)
        levels=dict(on=(-9.0, 0.0), off_drop=8.0),
        start=dict(file="bsb_0711.wav", at=0.0, length=2.1, fade=0.45),
        stop=dict(file="bsb_0711.wav", at=-1.7, length=1.7),
        limiter=dict(bounce=0.12, cut=0.4, dip=0.05, spread=0.3),
        seed=5,
    ),
}


def sound_rpm(v, rpm):
    """EngineSpec.SoundRpm: the rpm the engine sounds at for a game rpm."""
    sr_ = v.get("sound_redline", 0)
    if not sr_:
        return float(rpm)
    return v["idle"] + (rpm - v["idle"]) * (sr_ - v["idle"]) / (v["redline"] - v["idle"])


def game_rpm(v, srpm):
    sr_ = v.get("sound_redline", 0)
    if not sr_:
        return float(srpm)
    return v["idle"] + (srpm - v["idle"]) * (v["redline"] - v["idle"]) / (sr_ - v["idle"])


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


def _veh(name):
    """A vehicle's settings: its name in VEHICLES, or the settings themselves (for variants)."""
    return VEHICLES[name] if isinstance(name, str) else name


def load_sources(name):
    v = _veh(name)
    srcs = []
    for sd in v["sources"]:
        s = Source(os.path.join(REC, sd["file"]), revs_per_cycle=v["revs_per_cycle"], idle_rpm=v["idle"],
                   trim=sd["trim"], max_rpm=sd.get("max_rpm"))
        if sd.get("idle_only"):
            s.state[s.state != "idle"] = ""
        srcs.append(s)
    # recordings made at different gains: scale one to match the other's idle level
    for sd, s in zip(v["sources"], srcs):
        s.gain = 1.0
        if "match_idle_of" in sd:
            o = srcs[sd["match_idle_of"]]
            k = np.median(o.level[o.state == "idle"]) / np.median(s.level[s.state == "idle"])
            s.y = s.y * k
            s.level = s.level * k
            s.gain = k
    return srcs


def make_loops(name, srcs, rng, method="warp"):
    """All the loops of a vehicle. method: warp (whole runs of recorded waveform, time-warped), blocks (runs of
    single-cycle grains) or random (single cycles in random order). An on-load loop below the recorded on-load
    cycles (fewer than 12 within 20 %, below their median rpm) is made from the idle recording instead, warped up
    to its rpm; one above them is warped up from the highest."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gen_sounds as gs
    v = _veh(name)
    rpc = v["revs_per_cycle"]
    loops, manifests = {}, {}

    def one(key, state, r, seconds, cut=None, rfac=None):
        if method == "warp":
            (y, mm, rx, man), _ = warp_loop(srcs, state, r, seconds, rng, rpc, cut=cut, rfac=rfac)
            manifests[key] = man
            loops[key] = (y, mm, rx)
        else:
            loops[key] = cycle_loop(srcs, state, r, seconds, rng, rpc, method=method, cut=cut, rfac=rfac)

    for r in v["on"]:
        sr_ = sound_rpm(v, r)
        n_on = sum(int(np.sum((s.state == "on") & s.ok & (np.abs(np.log(np.maximum(s.rpm, 1) / sr_)) < 0.2))) for s in srcs)
        on_med = np.median(np.concatenate([s.rpm[(s.state == "on") & s.ok] for s in srcs]))
        low = n_on < 12 and sr_ < on_med
        one(f"on-{r}", "idle" if low else "on", sr_, gs.ON_SECONDS)
        if low:
            print(f"  on-{r}: only {n_on} on-load cycles near {sr_:.0f} rpm, made from the idle")
    for r in v["off"]:
        one(f"off-{r}", "off", sound_rpm(v, r), gs.LONG_SECONDS)
    il = v["idle_loop"]
    y, mm, rx, match = contiguous_loop(srcs[il["source"]], il["at"], il["seconds"], v["idle"], rpc)
    loops["idle"] = (y, mm, rx)
    top = sound_rpm(v, v["redline"])
    cps = top / 60.0 / rpc
    cut, rfac = limiter_pattern(int(round(gs.LONG_SECONDS * cps)), rng, cps, v["limiter"])
    one("limiter", "on", top, gs.LONG_SECONDS, cut=cut, rfac=rfac)
    return loops, match, manifests


def build(name, out_dir=None, **override):
    """Writes the vehicle's recorded layers and start / stop into its sound folder (or out_dir); override changes
    settings for a variant (e.g. sound_redline=5500)."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gen_sounds as gs
    v = dict(VEHICLES[name], **override)
    rng = np.random.default_rng(v["seed"])
    srcs = load_sources(v)
    for sd, s in zip(v["sources"], srcs):
        n = {k: int(np.sum(s.state == k)) for k in ("idle", "on", "off")}
        print(f"  {sd['file']}: {len(s.ep)} cycles {n}, {100 * s.ok.mean():.0f}% consistent")
    loops, match, manifests = make_loops(v, srcs, rng)
    print(f"  idle: contiguous, wrap match r = {match:.2f}")
    if v.get("align", True):
        al = {k: x for k, x in loops.items() if k != "limiter"}   # the limiter bounces: it has no fixed phase
        tau, before, after = align_layers(al, layer_pairs(v, al), fixed=f"on-{v['on'][-1]}")
        for k, t in tau.items():
            y, mm, rx = loops[k]
            loops[k] = (np.roll(y, -int(round(t * len(y) / mm))), mm, rx)
        manifests["_align"] = dict(shift=tau, before=before, after=after)
        bad0 = sorted(before.items(), key=lambda x: x[1])[:3]
        print("  phase alignment, worst strong-harmonic interference in a 50/50 crossfade (dB):",
              f"median {np.median(list(before.values())):.1f} -> {np.median(list(after.values())):.1f};",
              ", ".join(f"{a}/{b} {before[(a, b)]:.1f} -> {after[(a, b)]:.1f}" for (a, b), _ in bad0))
    top = gs.rms(loops[f"on-{v['on'][-1]}"][0])
    g = 0.2 / top
    lv = v.get("levels")
    if lv:
        lo, hi = np.log(sound_rpm(v, v["on"][0])), np.log(sound_rpm(v, v["on"][-1]))

        def on_db(r):
            f = np.clip((np.log(sound_rpm(v, r)) - lo) / (hi - lo), 0, 1)
            return lv["on"][0] + f * (lv["on"][1] - lv["on"][0])
        for k in list(loops):
            if k == "idle":
                continue
            y, mm, rx = loops[k]
            r = v["redline"] if k == "limiter" else float(k.split("-")[1])
            want = on_db(r) - (lv["off_drop"] if k.startswith("off-") else 0.0)
            loops[k] = (y * (top / gs.rms(y)) * 10 ** (want / 20), mm, rx)
    d = out_dir or os.path.join(OUT, name)
    os.makedirs(d, exist_ok=True)
    for f in os.listdir(d):   # the layers and start / stop; shift and pops (synthesised) stay
        if f.endswith(".ogg") and (f.startswith(("on-", "off-")) or f in ("idle.ogg", "limiter.ogg", "start.ogg", "stop.ogg")):
            os.remove(os.path.join(d, f))
    for k, (y, mm, rpm_exact) in loops.items():
        z = gs.softlimit(y * g)
        gs.write(os.path.join(d, k + ".ogg"), z)
        print(f"  {k:10s} sound rpm {rpm_exact:7.1f}  cycles {mm:4d}  rms {gs.rms(z):.3f} ({20 * np.log10(gs.rms(z)):5.1f} dB)"
              f"  peak {np.max(np.abs(z)):.3f}  {len(z) / 44100:.2f} s")
    st = v["start"]
    gains = {sd["file"]: s.gain for sd, s in zip(v["sources"], srcs)}   # same level matching
    y = _cut(os.path.join(REC, st["file"]), st["at"], st["length"])
    y = y * gains.get(st["file"], 1.0) * g * np.clip((len(y) / 44100 - np.arange(len(y)) / 44100) / st["fade"], 0, 1)
    gs.write(os.path.join(d, "start.ogg"), gs.softlimit(y))
    sp = v["stop"]
    y = _cut(os.path.join(REC, sp["file"]), sp["at"], sp["length"]) * gains.get(sp["file"], 1.0) * g
    y = y * np.clip(np.arange(len(y)) / (0.03 * 44100), 0, 1)
    gs.write(os.path.join(d, "stop.ogg"), gs.softlimit(y))
    print(f"  start / stop from {st['file']}; gain {g:.2f}")
    return manifests


def replay(name, rec_file, t0, t1, out_prefix, mode="mix"):
    """A/B check: the rpm and throttle of a stretch of a recording, played back through the game's layer mix (the
    same band and on/off crossfades as EngineAudio.Mix, the same sound-rpm map). Writes <prefix>-original.wav (the
    recording, loudness-matched), <prefix>-ours.wav and <prefix>-timeline.csv. Any difference is the loops or the mix.
    mode: mix (as the game), on (on-load loops only, at full weight), off (idle and overrun loops only), envelope
    (as mix, then given the original's loudness envelope: what is left is the loops' sound, not their level)."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import gen_sounds as gs
    v = VEHICLES[name]
    s = Source(os.path.join(REC, rec_file), revs_per_cycle=v["revs_per_cycle"], idle_rpm=v["idle"], trim=(t0, t1),
               max_rpm=next((sd.get("max_rpm") for sd in v["sources"] if sd["file"] == rec_file), None))
    sr = s.sr
    on, off = list(v["on"]), list(v["off"])
    layers = [f"on-{r}" for r in on] + ["idle"] + [f"off-{r}" for r in off] + ["limiter"]
    lrpm = on + [v["idle"]] + off + [v["redline"]]
    dt = 1 / 60
    ft, srpm, load = s.throttle(dt)
    rpm = np.array([game_rpm(v, x) for x in srpm])          # the game rpm that sounds at the recording's rpm
    if mode == "on":
        load = np.ones_like(load)
    elif mode == "off":
        load = np.zeros_like(load)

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
            f = np.clip((f - 0.5) / v.get("crossfade", 1.0) + 0.5, 0, 1)
            w[i] += total * np.cos(f * np.pi / 2)
            w[i + 1] += total * np.sin(f * np.pi / 2)
            return

    rows = []
    for k in range(len(ft)):
        w = np.zeros(len(layers))
        bands(0, len(on), np.sin(load[k] * np.pi / 2), rpm[k], w)
        bands(len(on), len(off) + 1, np.cos(load[k] * np.pi / 2), rpm[k], w)
        p = np.clip(srpm[k] / np.array([sound_rpm(v, x) for x in lrpm]), 0.5, 2.0)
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
    os.remove(out_prefix + "-ours.ogg")
    ours = ours[: len(s.y)]
    if mode == "envelope":
        w = int(0.075 * sr)

        def env(x):
            e = np.sqrt(np.convolve(x ** 2, np.ones(w) / w, mode="same") + 1e-10)
            return _lp(e, sr, 8)
        ours = ours * np.clip(env(s.y[:len(ours)]) / np.maximum(env(ours), 1e-6), 0, 20)
    orig = s.y[:len(ours)] * (gs.rms(ours) / gs.rms(s.y[:len(ours)]))
    sf.write(out_prefix + "-ours.wav", np.clip(ours, -1, 1).astype(np.float32), sr, subtype="PCM_16")
    sf.write(out_prefix + "-original.wav", np.clip(orig, -1, 1).astype(np.float32), sr, subtype="PCM_16")
    with open(out_prefix + "-timeline.csv", "w") as f:
        f.write("t,recording_rpm,game_rpm,load\n")
        for k in range(0, len(ft), 3):
            f.write(f"{ft[k]:.2f},{srpm[k]:.0f},{rpm[k]:.0f},{load[k]:.2f}\n")
    print(f"replay {rec_file} {t0}-{t1} s ({mode}) -> {out_prefix}-original.wav / -ours.wav")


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
    elif a and a[0] == "--replay":   # --replay atv FILE T0 T1 OUTPREFIX [mix|on|off|envelope]
        replay(a[1], a[2], float(a[3]), float(a[4]), a[5], a[6] if len(a) > 6 else "mix")
    elif a and a[0] == "--fetch":
        fetch()
    elif a and a[0] == "--build":
        fetch()
        for nm in a[1:] or VEHICLES:
            print("==", nm)
            build(nm)
