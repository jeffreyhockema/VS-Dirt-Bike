"""
Procedurally synthesizes the two-stroke engine sounds (OGG Vorbis).

  engine-loop.ogg  seamless loop, pitched at runtime by engine RPM
  engine-rev.ogg   a short "braap" rev, played when the engine starts
  engine-loop-enduro.ogg / engine-rev-enduro.ogg   big four-stroke twin (uneven 270-degree firing, deeper)
  engine-loop-atv.ogg / engine-rev-atv.ogg         sport-quad four-stroke single (thumper)

Run:  python tools/gen_sounds.py   (needs numpy + soundfile)
"""
import os

import numpy as np
import soundfile as sf

SR = 44100
OUT = os.path.join(os.path.dirname(__file__), "..", "assets", "dirtbike", "sounds")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(42)


def exhaust_ir(length=1400, fscale=1.0, dscale=1.0, rasp=0.55, rng=rng):
    """Impulse response of one exhaust 'pop': a few damped resonances plus a noise burst."""
    t = np.arange(length) / SR
    ir = np.zeros(length)
    for freq, decay, amp in ((165, 0.010, 1.0), (390, 0.006, 0.7), (870, 0.004, 0.45),
                             (1650, 0.0025, 0.25), (3100, 0.0015, 0.12)):
        ir += amp * np.sin(2 * np.pi * freq * fscale * t) * np.exp(-t / (decay * dscale))
    noise = rng.normal(0, 1, length) * np.exp(-t / 0.0022) * rasp
    # lightly low-pass the noise so it reads as "rasp" not hiss
    noise = np.convolve(noise, np.ones(4) / 4, mode="same")
    ir += noise
    return ir


def shape_output(x, drive=1.8, a=0.55):
    x = np.tanh(x * drive)  # soft clip for the two-stroke bark
    # gentle low-pass (one pole)
    y = np.empty_like(x)
    acc = 0.0
    for i, v in enumerate(x):
        acc += a * (v - acc)
        y[i] = acc
    y -= y.mean()
    return y / (np.max(np.abs(y)) + 1e-9)


def engine_loop():
    period = 630  # 70 Hz firing rate
    cycles = 100
    n = period * cycles
    pulses = np.zeros(n)
    for c in range(cycles):
        jitter = int(rng.integers(-12, 13))
        pos = (c * period + jitter) % n
        pulses[pos] += 1.0 + rng.normal(0, 0.12)
    ir = exhaust_ir()
    # circular convolution -> perfectly seamless loop
    spec = np.fft.rfft(pulses) * np.fft.rfft(np.pad(ir, (0, n - len(ir))))
    sig = np.fft.irfft(spec, n)
    # mechanical whine + intake rumble, both periodic over the loop length
    t = np.arange(n) / SR
    sig += 0.05 * np.sin(2 * np.pi * 70 * 6 * t) + 0.08 * np.sin(2 * np.pi * 35 * t)
    # shaping without a non-periodic filter state at the loop seam: run the filter twice over a doubled buffer
    doubled = shape_output(np.concatenate([sig, sig]))
    out = doubled[n:] * 0.85
    return out


def engine_rev(duration=1.1):
    n = int(SR * duration)
    t = np.arange(n) / SR
    # firing frequency envelope: idle -> blip -> settle
    f = 55 + 105 * np.exp(-((t - 0.32) / 0.16) ** 2) + 20 * np.clip(t / 0.15, 0, 1)
    phase = np.cumsum(f / SR)
    pulses = np.zeros(n)
    idx = np.nonzero(np.diff(np.floor(phase)) > 0)[0]
    pulses[idx] = 1.0 + rng.normal(0, 0.15, len(idx))
    sig = np.convolve(pulses, exhaust_ir(), mode="full")[:n]
    env = np.clip(t / 0.02, 0, 1) * np.clip((duration - t) / 0.25, 0, 1)
    return shape_output(sig * env) * 0.9


def four_stroke_loop(period, fires, ir, hum_hz, drive, a, rng, cycles=60):
    """Seamless loop of a four-stroke: `fires` = firing points within one 720-degree cycle (fractions)."""
    n = period * cycles
    pulses = np.zeros(n)
    for c in range(cycles):
        for k, ph in enumerate(fires):
            jitter = int(rng.integers(-10, 11))
            pos = (c * period + int(ph * period) + jitter) % n
            pulses[pos] += (1.0 if k == 0 else 0.85) + rng.normal(0, 0.1)
    spec = np.fft.rfft(pulses) * np.fft.rfft(np.pad(ir, (0, n - len(ir))))
    sig = np.fft.irfft(spec, n)
    t = np.arange(n) / SR
    f0 = SR / period
    sig += 0.04 * np.sin(2 * np.pi * f0 * 8 * t) + 0.12 * np.sin(2 * np.pi * f0 * t) + 0.06 * np.sin(2 * np.pi * hum_hz * t)
    doubled = shape_output(np.concatenate([sig, sig]), drive, a)
    return doubled[n:] * 0.85


def four_stroke_rev(base, blip, fires, ir, drive, a, rng, duration=1.2):
    n = int(SR * duration)
    t = np.arange(n) / SR
    f = base + blip * np.exp(-((t - 0.36) / 0.18) ** 2) + 0.3 * base * np.clip(t / 0.15, 0, 1)
    phase = np.cumsum(f / SR)  # cycles (720 degrees)
    pulses = np.zeros(n)
    for k, ph in enumerate(fires):
        idx = np.nonzero(np.diff(np.floor(phase - ph)) > 0)[0]
        pulses[idx] += (1.0 if k == 0 else 0.85) + rng.normal(0, 0.12, len(idx))
    sig = np.convolve(pulses, ir, mode="full")[:n]
    env = np.clip(t / 0.02, 0, 1) * np.clip((duration - t) / 0.25, 0, 1)
    return shape_output(sig * env, drive, a) * 0.9


def write(name, x):
    sf.write(os.path.join(OUT, name), x.astype(np.float32), SR, format="OGG", subtype="VORBIS")


loop = engine_loop()
sf.write(os.path.join(OUT, "engine-loop.ogg"), loop.astype(np.float32), SR, format="OGG", subtype="VORBIS")
rev = engine_rev()
sf.write(os.path.join(OUT, "engine-rev.ogg"), rev.astype(np.float32), SR, format="OGG", subtype="VORBIS")
# the variants use their own random streams, so the dirt bike sounds above stay byte-for-byte the same
r_en = np.random.default_rng(7)
ir_en = exhaust_ir(1800, fscale=0.68, dscale=1.5, rasp=0.3, rng=r_en)
write("engine-loop-enduro.ogg", four_stroke_loop(1400, (0.0, 0.375), ir_en, 21, 1.3, 0.38, r_en))   # 31.5 Hz cycle, 270-degree twin
write("engine-rev-enduro.ogg", four_stroke_rev(26, 50, (0.0, 0.375), ir_en, 1.3, 0.38, r_en))

r_atv = np.random.default_rng(11)
ir_atv = exhaust_ir(1600, fscale=0.82, dscale=1.25, rasp=0.45, rng=r_atv)
write("engine-loop-atv.ogg", four_stroke_loop(840, (0.0,), ir_atv, 26, 1.6, 0.46, r_atv, cycles=90))  # 52.5 Hz thumper
write("engine-rev-atv.ogg", four_stroke_rev(42, 80, (0.0,), ir_atv, 1.6, 0.46, r_atv))

print("sounds written to", os.path.abspath(OUT))
