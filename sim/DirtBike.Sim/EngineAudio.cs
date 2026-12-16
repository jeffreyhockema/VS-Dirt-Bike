using System;

namespace DirtBike.Sim
{
    /// <summary>
    /// One vehicle's engine sound set (0.303): which rpm each recorded loop was made at, the gearbox and the
    /// overrun behaviour. Read from the entity type's <c>attributes.vehicle.engine</c>; the defaults are the dirt bike.
    /// File names under <see cref="Sounds"/>: idle, on-&lt;rpm&gt;, off-&lt;rpm&gt;, limiter (loops), start, stop,
    /// start2..startN (variants), shift, pop1..popN (one-shots). tools/esim_engine.py and tools/gen_sounds.py make them.
    /// </summary>
    public sealed class EngineSpec
    {
        public string Sounds = "dirtbike:sounds/engine/dirtbike/";
        public float IdleRpm = 1750, RedlineRpm = 11800;
        /// <summary>2 (fires every revolution) or 4 (every other): one engine cycle is 360 * Stroke / 2 degrees.</summary>
        public int Stroke = 2;
        /// <summary>The rpm the full-throttle (on-load) loops were made at, ascending.</summary>
        public float[] OnRpm = { 2400, 3100, 4000, 5200, 6800, 8800, 11000 };
        /// <summary>The rpm the closed-throttle (overrun) loops were made at, ascending, all above idle.</summary>
        public float[] OffRpm = { 2400, 3500, 5000, 7200, 10000 };
        /// <summary>Road speed at the redline in each gear, as a fraction of the vehicle's boost top speed.</summary>
        public float[] Gears = { 0.22f, 0.34f, 0.47f, 0.62f, 0.80f, 1.06f };
        /// <summary>Seconds of cut power while the gear changes (the "braap - braap" gap).</summary>
        public float ShiftTime = 0.07f;
        /// <summary>Afterfire pops on the overrun: about 10 x this per second right after closing the throttle at the redline.</summary>
        public float PopRate = 0.25f;
        /// <summary>Afterfire files. A multiple of 4: four kinds (crack, dull thud, crackle, triple bang), Pops / 4
        /// variants of each, kind by kind (with 16: pop1..pop4 are the crack's). Otherwise picked evenly.</summary>
        public int Pops = 4;
        /// <summary>Start variants: start, start2, .. startN, one picked at random.</summary>
        public int Starts = 1;
        /// <summary>Seconds from the start one-shot to the idle loop taking over.</summary>
        public float StartTime = 1.3f;
        /// <summary>
        /// The rpm the sound plays at the redline, when the loops come from a recorded engine that revs lower than the
        /// game's (0: the same as the redline). The sound's rpm rises linearly from idle to this: every loop is made at
        /// SoundRpm(its rpm), so the files keep their game-rpm names and all layers fire together.
        /// </summary>
        public float SoundRedline = 0;
        /// <summary>
        /// The part of each rpm interval between two loops over which they crossfade (1: all of it). Two different
        /// recordings playing together beat against each other (their harmonics drift in and out of phase), so a
        /// recorded engine crossfades over a narrower stretch and plays one loop alone either side of it.
        /// </summary>
        public float Crossfade = 1;
        /// <summary>
        /// Per rpm interval (on-load bands; then idle and the overrun bands), the correlation of its two loops when
        /// both play at the same rpm and crank angle (tools/esim_engine.py measures it). Loops of one engine share
        /// strongly periodic harmonics, so an equal-power crossfade adds them to 1 + rho x sin(pi f) of the expected
        /// power: rho -0.6 dips the midpoint 4 dB. The crossfade divides that out (at most 3 dB either way). Empty: 0.
        /// The Ratio arrays: the upper loop's RMS over the lower's, per interval (empty: 1), so the correction weighs
        /// the two by how loud each really is.
        /// </summary>
        public float[] XfadeOn = new float[0], XfadeOff = new float[0], XfadeOnRatio = new float[0], XfadeOffRatio = new float[0];
        /// <summary>
        /// The same for the throttle crossfade (on-load against overrun), per on-load loop rpm: the correlation of the
        /// on-load loop and the overrun loop nearest it, and the overrun's RMS over the on-load's. Interpolated over rpm.
        /// </summary>
        public float[] XfadeLoad = new float[0], XfadeLoadRatio = new float[0];

        /// <summary>The rpm the engine sounds at for a game rpm (see <see cref="SoundRedline"/>).</summary>
        public float SoundRpm(float rpm) =>
            SoundRedline > 0 ? IdleRpm + (rpm - IdleRpm) * (SoundRedline - IdleRpm) / (RedlineRpm - IdleRpm) : rpm;

        public int LayerCount => OnRpm.Length + OffRpm.Length + 2;

        /// <summary>Loop volume while the start one-shot plays: 0, then up over the last 0.35 s of StartTime.</summary>
        public float StartFade(float sinceStart)
        {
            float f = (sinceStart - (StartTime - 0.35f)) / 0.35f;
            return f < 0 ? 0 : f > 1 ? 1 : f;
        }

        /// <summary>Layer file names, in mixer order: on bands, idle, off bands, limiter.</summary>
        public string LayerName(int i)
        {
            if (i < OnRpm.Length) return "on-" + (int)OnRpm[i];
            i -= OnRpm.Length;
            if (i == 0) return "idle";
            i--;
            if (i < OffRpm.Length) return "off-" + (int)OffRpm[i];
            return "limiter";
        }

        /// <summary>The rpm a layer was made at.</summary>
        public float LayerRpm(int i)
        {
            if (i < OnRpm.Length) return OnRpm[i];
            i -= OnRpm.Length;
            if (i == 0) return IdleRpm;
            i--;
            if (i < OffRpm.Length) return OffRpm[i];
            return RedlineRpm;
        }

        /// <summary>Throws on a spec the mixer cannot use.</summary>
        public void Validate()
        {
            if (!(IdleRpm > 0) || !(RedlineRpm > IdleRpm)) throw new ArgumentException("engine: idle must be > 0 and below redline");
            if (Stroke != 2 && Stroke != 4) throw new ArgumentException("engine: stroke must be 2 or 4");
            if (SoundRedline != 0 && !(SoundRedline > IdleRpm)) throw new ArgumentException("engine: soundRedline must be above idle");
            if (!(Crossfade > 0) || Crossfade > 1) throw new ArgumentException("engine: crossfade must be in (0, 1]");
            if (OnRpm == null || OnRpm.Length == 0 || OffRpm == null || Gears == null || Gears.Length == 0)
                throw new ArgumentException("engine: on, off and gears must be non-empty arrays");
            for (int i = 1; i < OnRpm.Length; i++) if (!(OnRpm[i] > OnRpm[i - 1])) throw new ArgumentException("engine: on rpm must ascend");
            for (int i = 0; i < OffRpm.Length; i++)
                if (!(OffRpm[i] > (i == 0 ? IdleRpm : OffRpm[i - 1]))) throw new ArgumentException("engine: off rpm must ascend from idle");
            for (int i = 0; i < Gears.Length; i++)
                if (!(Gears[i] > (i == 0 ? 0 : Gears[i - 1]))) throw new ArgumentException("engine: gears must ascend");
            XfadeOn ??= new float[0];
            XfadeOff ??= new float[0];
            XfadeOnRatio ??= new float[0];
            XfadeOffRatio ??= new float[0];
            XfadeLoad ??= new float[0];
            XfadeLoadRatio ??= new float[0];
            if (Starts < 1) Starts = 1;
            if (XfadeOn.Length != 0 && XfadeOn.Length != OnRpm.Length - 1) throw new ArgumentException("engine: xfadeOn needs one value per on interval");
            if (XfadeOff.Length != 0 && XfadeOff.Length != OffRpm.Length) throw new ArgumentException("engine: xfadeOff needs one value per idle/off interval");
            if (XfadeOnRatio.Length != 0 && XfadeOnRatio.Length != XfadeOn.Length) throw new ArgumentException("engine: xfadeOnRatio needs one value per xfadeOn");
            if (XfadeOffRatio.Length != 0 && XfadeOffRatio.Length != XfadeOff.Length) throw new ArgumentException("engine: xfadeOffRatio needs one value per xfadeOff");
            if (XfadeLoad.Length != 0 && XfadeLoad.Length != OnRpm.Length) throw new ArgumentException("engine: xfadeLoad needs one value per on rpm");
            if (XfadeLoadRatio.Length != 0 && XfadeLoadRatio.Length != XfadeLoad.Length) throw new ArgumentException("engine: xfadeLoadRatio needs one value per xfadeLoad");
        }
    }

    /// <summary>What the engine sound needs from the ride each frame.</summary>
    public struct EngineInput
    {
        public float Speed, Throttle, RearSlip, EngineLoad;
        public bool Airborne, Boosting, Skimming;
        /// <summary>The vehicle's boost top speed (gear speeds are fractions of it).</summary>
        public float TopSpeed;
    }

    /// <summary>
    /// Engine rpm, gearbox and the layer mix, without the game engine: the renderer plays it, the harness traces it.
    /// The rpm follows the rear wheel through a sequential gearbox (shifts up near the redline on the throttle, down
    /// when the revs sag), a slipping clutch at launch, and the engine free-revs when the rear wheel is unloaded
    /// (in the air, planing). The mix crossfades the two loops recorded nearest the rpm (equal power), each pitched
    /// by rpm / its own rpm (so a layer is never pitched far), and the throttle crossfades on-load against overrun.
    /// </summary>
    public sealed class EngineAudio
    {
        public readonly EngineSpec Spec;
        public float Rpm, Load, Limiter;
        /// <summary>Engine cycles turned so far (crank phase; the loops all start at the same crank angle, so a layer
        /// started late can join in step with the others).</summary>
        public double Phase;
        public int Gear;
        /// <summary>Per layer (Spec.LayerName order): volume weight 0..1 and pitch.</summary>
        public readonly float[] Weight, Pitch;

        // events of the last Update
        public int ShiftedBy;            // +1 up, -1 down, 0 none
        public int PopVariant = -1;      // 0-based, -1 none
        public float PopPitch, PopVolume;

        float shiftTimer, sinceShift = 10, overrunTime = 10, hadLoad, slip;
        bool wasFree;
        readonly Random rng;

        public EngineAudio(EngineSpec spec, int seed = 1)
        {
            Spec = spec ?? new EngineSpec();
            Weight = new float[Spec.LayerCount];
            Pitch = new float[Spec.LayerCount];
            rng = new Random(seed);
            Rpm = Spec.IdleRpm;
        }

        static float Exp1(float dt, float rate) => 1f - (float)Math.Exp(-dt * rate);
        static float Clamp(float v, float a, float b) => v < a ? a : v > b ? b : v;

        float WheelRpm(int gear, float v, float top) => v / (Spec.Gears[gear] * top) * Spec.RedlineRpm;

        public void Update(float dt, in EngineInput inp)
        {
            ShiftedBy = 0;
            PopVariant = -1;
            if (!(dt > 0)) return;
            dt = Math.Min(dt, 0.1f);
            float idle = Spec.IdleRpm, red = Spec.RedlineRpm;
            float top = Math.Max(1f, inp.TopSpeed);
            float thr = Clamp(inp.Throttle, 0, 1);
            if (inp.Boosting) thr = 1;
            int last = Spec.Gears.Length - 1;
            // effective rear wheel speed: wheelspin turns the wheel faster than the bike moves. The slip is smoothed:
            // a tyre scrabbling up a block step for a few frames does not flare the revs (driveline inertia), steady
            // wheelspin still does
            float slipNow = Clamp(inp.RearSlip, 0, 1);
            slip += (slipNow - slip) * Exp1(dt, slipNow > slip ? 3f : 6f);
            float v = Math.Abs(inp.Speed) * (1f + 2.5f * slip);
            bool free = inp.Airborne || (inp.Skimming && thr > 0.3f);
            sinceShift += dt;

            float target;
            if (free)
            {
                target = thr > 0.3f ? red * 1.02f : idle * 1.15f;
            }
            else
            {
                if (wasFree)
                {
                    // touching down: the gearbox is in whatever gear suits the road speed
                    while (Gear < last && WheelRpm(Gear, v, top) > red * 0.9f) Gear++;
                    while (Gear > 0 && WheelRpm(Gear, v, top) < red * 0.4f) Gear--;
                }
                if (shiftTimer <= 0 && sinceShift > 0.3f)
                {
                    float r = WheelRpm(Gear, v, top);
                    float up = red * (0.6f + 0.37f * thr);   // flat out it revs to 97 % of the redline before the shift
                    if (thr > 0.6f && Gear < last && r > up) { Gear++; shiftTimer = Spec.ShiftTime; sinceShift = 0; ShiftedBy = 1; }
                    else if (Gear > 0 && r < red * 0.38f) { Gear--; sinceShift = 0; ShiftedBy = -1; }
                }
                float wheel = WheelRpm(Gear, v, top);
                // slipping clutch: the engine holds launch revs until the wheel catches up
                float clutch = idle + thr * 0.42f * (red - idle);
                target = Math.Max(wheel, clutch);
                if (target > red) target = red * 1.02f;
            }
            wasFree = free;

            bool shifting = shiftTimer > 0;
            if (shifting) shiftTimer -= dt;
            // a gear change slides the revs to the new gear over ~0.2 s (clutch and driveline take it up) instead of
            // snapping them
            float rate = free ? (target > Rpm ? 7f : 3.5f) : sinceShift < 0.4f ? 8f : 20f;
            Rpm += (target - Rpm) * Exp1(dt, rate);
            Rpm = Clamp(Rpm, idle * 0.85f, red);
            Phase = (Phase + Spec.SoundRpm(Rpm) / 60.0 / (Spec.Stroke / 2) * dt) % 1e6;

            // load: throttle, plus a working engine on climbs; it dips (not to nothing) while the gear changes
            float loadTarget = Clamp(thr + 0.25f * inp.EngineLoad * thr, 0, 1);
            if (shifting) loadTarget *= 0.45f;
            if (free) loadTarget *= 0.65f;   // free-revving: wide open but nothing to push against
            // the exhaust answers the throttle opening in ~80 ms but dies away over ~200 ms when it shuts (the pipe
            // stays full and hot for a moment)
            Load += (loadTarget - Load) * Exp1(dt, shifting ? 18f : sinceShift < 0.4f ? 8f : loadTarget > Load ? 12f : 5f);
            bool atLimiter = Rpm >= red * 0.985f && thr > 0.5f && target >= red;
            Limiter += ((atLimiter ? 1f : 0f) - Limiter) * Exp1(dt, 14f);

            Pops(dt, thr, red);
            Mix();
        }

        void Pops(float dt, float thr, float red)
        {
            if (Spec.Pops <= 0) return;
            float hi = (Rpm / red - 0.3f) / 0.7f;
            float p;
            if (thr > 0.1f)
            {
                // armed by sustained wide-open throttle (a hot pipe full of rich exhaust); feathering a part-throttle
                // cruise lets it cool and does not set it off
                if (thr > 0.85f) hadLoad = Math.Min(1f, hadLoad + dt * 1.6f);
                else if (thr < 0.6f) hadLoad = Math.Max(0f, hadLoad - dt * 0.8f);
                overrunTime = 0;
                p = 0f;   // no pops on gear changes: only the overrun sets them off
            }
            else
            {
                overrunTime += dt;   // throttle shut
                if (overrunTime > 2.2f) hadLoad = 0;
                // the first ~80 ms after shutting the throttle the pipe still has burning exhaust in it: no afterfire yet
                p = hi <= 0 || hadLoad <= 0.2f || overrunTime < 0.08f ? 0f
                    : Spec.PopRate * 10f * hi * (1f - overrunTime / 2.2f) * hadLoad * dt;
            }
            if (p > 0 && rng.NextDouble() < p)
            {
                PopVariant = PickPop(Math.Max(0f, Math.Min(1f, hi)));
                PopPitch = 0.9f + 0.22f * (float)rng.NextDouble();
                PopVolume = (0.45f + 0.55f * (float)rng.NextDouble()) * (0.5f + 0.5f * Math.Max(0f, hi));
            }
        }

        /// <summary>
        /// Which afterfire: with the usual four (crack, dull double thud, crackle, triple bang), sharp cracks get likelier
        /// at high revs, dull thuds at low revs, and the multi-bang ones stay rare. hi: 0 (low revs) .. 1 (redline).
        /// </summary>
        int PickPop(float hi)
        {
            if (Spec.Pops < 4 || Spec.Pops % 4 != 0) return rng.Next(Spec.Pops);
            // crack 25 -> 70 %, thud 55 -> 10 %, crackle 12 %, triple bang 8 % (always 100 %)
            float w0 = 0.25f + 0.45f * hi, w1 = 0.55f - 0.45f * hi, w2 = 0.12f;
            float u = (float)rng.NextDouble();
            int kind = u < w0 ? 0 : u < w0 + w1 ? 1 : u < w0 + w1 + w2 ? 2 : 3;
            int per = Spec.Pops / 4;
            return kind * per + rng.Next(per);
        }

        /// <summary>The start one-shot to play (a random variant).</summary>
        public string PickStart()
        {
            int i = Spec.Starts > 1 ? rng.Next(Spec.Starts) : 0;
            return i == 0 ? "start" : "start" + (i + 1);
        }

        void Mix()
        {
            Array.Clear(Weight, 0, Weight.Length);
            int nOn = Spec.OnRpm.Length, nOff = Spec.OffRpm.Length;
            float wOn = (float)Math.Sin(Load * Math.PI / 2), wOff = (float)Math.Cos(Load * Math.PI / 2);
            // the limiter loop only near the redline (the revs fall faster than the flag when the wheel bites)
            float lim = Clamp(Limiter, 0, 1) * Clamp((Rpm / Spec.RedlineRpm - 0.9f) / 0.07f, 0, 1);
            // the throttle crossfade, corrected like the rpm crossfades for how the on-load and overrun sounds correlate
            if (Spec.XfadeLoad.Length == nOn && wOn > 0 && wOff > 0)
            {
                float rho = Interp(Spec.XfadeLoad), k = Spec.XfadeLoadRatio.Length == nOn ? Interp(Spec.XfadeLoadRatio) : 1f;
                float g = XfadeGain(wOn, wOff, rho, k);
                wOn *= g; wOff *= g;
            }
            Bands(0, nOn, wOn * (float)Math.Cos(lim * Math.PI / 2), Spec.XfadeOn, Spec.XfadeOnRatio);
            Bands(nOn, nOff + 1, wOff, Spec.XfadeOff, Spec.XfadeOffRatio);   // idle + off bands
            Weight[Weight.Length - 1] = wOn * (float)Math.Sin(lim * Math.PI / 2);
            float sound = Spec.SoundRpm(Rpm);
            for (int i = 0; i < Weight.Length; i++) Pitch[i] = Clamp(sound / Spec.SoundRpm(Spec.LayerRpm(i)), 0.5f, 2f);
        }

        /// <summary>A per-on-rpm value at the current rpm (linear over log rpm, held at the ends).</summary>
        float Interp(float[] v)
        {
            float[] r = Spec.OnRpm;
            if (Rpm <= r[0]) return v[0];
            for (int i = 0; i < r.Length - 1; i++)
                if (Rpm <= r[i + 1]) return v[i] + (v[i + 1] - v[i]) * (float)(Math.Log(Rpm / r[i]) / Math.Log(r[i + 1] / r[i]));
            return v[r.Length - 1];
        }

        /// <summary>
        /// Gain for two sounds mixed at weights a and b whose RMS are 1 and k and which correlate rho: brings the mix to
        /// the power they would have uncorrelated, a^2 + b^2 k^2 (within 3 dB).
        /// </summary>
        static float XfadeGain(float a, float b, float rho, float k)
        {
            float p = a * a + b * b * k * k;
            if (!(p > 1e-9f)) return 1f;
            float q = 1f + 2f * a * b * rho * k / p;
            return 1f / (float)Math.Sqrt(Clamp(q, 0.5f, 2f));
        }

        /// <summary>Equal-power crossfade of the two layers (of a run of ascending rpm) around the rpm, corrected for
        /// how the two loops correlate (rho and RMS ratio, per interval; see <see cref="EngineSpec.XfadeOn"/>).</summary>
        void Bands(int first, int count, float total, float[] rho, float[] ratio)
        {
            if (total <= 0) return;
            float r0 = Spec.LayerRpm(first), rn = Spec.LayerRpm(first + count - 1);
            if (Rpm <= r0) { Weight[first] += total; return; }
            if (Rpm >= rn) { Weight[first + count - 1] += total; return; }
            for (int i = first; i < first + count - 1; i++)
            {
                float a = Spec.LayerRpm(i), b = Spec.LayerRpm(i + 1);
                if (Rpm > b) continue;
                float f = (float)(Math.Log(Rpm / a) / Math.Log(b / a));
                f = Clamp((f - 0.5f) / Spec.Crossfade + 0.5f, 0, 1);
                int j = i - first;
                float wa = (float)Math.Cos(f * Math.PI / 2), wb = (float)Math.Sin(f * Math.PI / 2);
                float g = XfadeGain(wa, wb, j < rho.Length ? rho[j] : 0f, j < ratio.Length ? ratio[j] : 1f);
                Weight[i] += total * g * wa;
                Weight[i + 1] += total * g * wb;
                return;
            }
        }

        /// <summary>Back to idle in first gear (engine started).</summary>
        public void Reset()
        {
            Rpm = Spec.IdleRpm; Load = 0; Limiter = 0; Gear = 0;
            shiftTimer = 0; sinceShift = 10; overrunTime = 10; hadLoad = 0; slip = 0; wasFree = false;
            Mix();
        }
    }
}
