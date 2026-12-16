using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>
    /// Engine sound (0.303), offline: reads the <c>engine</c> block of a vehicle's entity json, rides a scripted lap
    /// through <see cref="EngineAudio"/> and writes the per-frame layer mix (weights and pitches) plus the one-shot
    /// events. <c>python tools/gen_sounds.py --preview trace.csv out.ogg</c> turns that into audio, mixed the way
    /// the game mixes it.
    /// </summary>
    static class EngineTrace
    {
        public static string AssetsDir
        {
            get
            {
                string d = AppContext.BaseDirectory;
                for (int i = 0; i < 10 && d != null; i++)
                {
                    string c = Path.Combine(d, "assets", "dirtbike");
                    if (Directory.Exists(c)) return c;
                    d = Path.GetDirectoryName(d.TrimEnd(Path.DirectorySeparatorChar));
                }
                return Path.Combine("assets", "dirtbike");
            }
        }

        /// <summary>The engine spec of a vehicle, read like VehicleProfile reads it (missing keys keep the defaults).</summary>
        public static EngineSpec Spec(string vehicle)
        {
            string text = Regex.Replace(File.ReadAllText(Path.Combine(AssetsDir, "entities", vehicle + ".json")), @"//[^\n]*", "");
            var m = Regex.Match(text, @"\bengine\s*:\s*\{");
            var s = new EngineSpec();
            if (!m.Success) return s;
            int start = m.Index + m.Length, depth = 1, i = start;
            for (; i < text.Length && depth > 0; i++) depth += text[i] == '{' ? 1 : text[i] == '}' ? -1 : 0;
            string b = text.Substring(start, i - 1 - start);
            float Num(string k, float d)
            {
                var x = Regex.Match(b, @"\b" + k + @"\s*:\s*(-?\d+(?:\.\d+)?)");
                return x.Success ? float.Parse(x.Groups[1].Value, CultureInfo.InvariantCulture) : d;
            }
            float[] Arr(string k, float[] d)
            {
                var x = Regex.Match(b, @"\b" + k + @"\s*:\s*\[([^\]]*)\]");
                return x.Success ? x.Groups[1].Value.Split(',').Select(v => float.Parse(v.Trim(), CultureInfo.InvariantCulture)).ToArray() : d;
            }
            var snd = Regex.Match(b, @"\bsounds\s*:\s*""([^""]+)""");
            if (snd.Success) s.Sounds = snd.Groups[1].Value;
            s.IdleRpm = Num("idle", s.IdleRpm);
            s.Stroke = (int)Num("stroke", s.Stroke);
            s.RedlineRpm = Num("redline", s.RedlineRpm);
            s.OnRpm = Arr("on", s.OnRpm);
            s.OffRpm = Arr("off", s.OffRpm);
            s.Gears = Arr("gears", s.Gears);
            s.ShiftTime = Num("shiftTime", s.ShiftTime);
            s.PopRate = Num("popRate", s.PopRate);
            s.Pops = (int)Num("pops", s.Pops);
            s.StartTime = Num("startTime", s.StartTime);
            s.SoundRedline = Num("soundRedline", s.SoundRedline);
            s.Crossfade = Num("crossfade", s.Crossfade);
            s.XfadeOn = Arr("xfadeOn", s.XfadeOn);
            s.XfadeOff = Arr("xfadeOff", s.XfadeOff);
            s.XfadeOnRatio = Arr("xfadeOnRatio", s.XfadeOnRatio);
            s.XfadeOffRatio = Arr("xfadeOffRatio", s.XfadeOffRatio);
            s.XfadeLoad = Arr("xfadeLoad", s.XfadeLoad);
            s.XfadeLoadRatio = Arr("xfadeLoadRatio", s.XfadeLoadRatio);
            s.Starts = (int)Num("starts", s.Starts);
            s.Validate();
            return s;
        }

        /// <summary>Where a sound of the spec lives on disk ("dirtbike:sounds/x/" -> assets/dirtbike/sounds/x/name.ogg).</summary>
        public static string FilePath(EngineSpec s, string name)
        {
            string p = s.Sounds.Substring(s.Sounds.IndexOf(':') + 1);
            return Path.Combine(AssetsDir, p.Replace('/', Path.DirectorySeparatorChar), name + ".ogg");
        }

        /// <summary>Flat soil with a 6-block kicker at x = 330..336 (dropping back to flat).</summary>
        static TestTerrain Lap() => new FnTerrain("enginelap", (x, z) => x >= 330 && x < 336 ? x - 329 : 0);

        sealed class Frame { public float T, Speed, Rpm, Load, Limiter; public int Gear; public float[] W, P; public bool Air; }

        /// <summary>The scripted rides of --engine-trace (--scenario name).</summary>
        public static readonly string[] ScenarioNames = { "lap", "idle", "fullthrottle", "gentle", "cruise", "blips", "uphill", "airborne", "downshift" };

        public static string ScenarioText(string name) => name switch
        {
            "lap" => "idle, full throttle through the gears, overrun, boost over a kicker (free revs in the air), land, overrun, brake, idle",
            "idle" => "20 s of idle",
            "fullthrottle" => "full throttle with boost from a standstill through every gear to top speed, then a 3 s roll-off",
            "gentle" => "slow acceleration: the rider feathers the throttle to follow a speed that rises over 18 s",
            "cruise" => "sustained part throttle: holds about 65% of normal top speed for 12 s by feathering",
            "blips" => "six short throttle blips from a standstill, rolling at walking pace",
            "uphill" => "full throttle up a long 1-in-6 stepped climb (engine under load)",
            "airborne" => "boost over two kickers: throttle held, released and blipped in the air, then land and pull away",
            "downshift" => "boost to high speed, roll off (engine braking through the gears), then brake to a stop and idle",
            _ => null,
        };

        /// <summary>
        /// Rides a scenario through <see cref="EngineAudio"/> as the game would: the engine starts, the rider (keyboard
        /// throttle, as in the game: forward key on or off, smoothed by the sim) follows the script, the engine stops.
        /// </summary>
        static (List<Frame> frames, List<(float t, string sound, float pitch, float vol)> events, EngineSpec spec) RunScenario(string vehicle, string scenario)
        {
            EngineSpec spec = Spec(vehicle);
            SimTuning tuning = Vehicles.Make(vehicle);
            TestTerrain terrain = scenario switch
            {
                "uphill" => new FnTerrain("uphill", (x, z) => x < 20 ? 0 : Math.Floor((x - 20) / 6.0)),
                "airborne" => new FnTerrain("kickers", (x, z) => x >= 150 && x < 156 ? x - 149 : x >= 330 && x < 336 ? x - 329 : 0),
                _ => Lap(),
            };
            var ride = new Ride(terrain, tuning, 0.5, 0.5, Scenarios.East);
            // each ride its own random stream (pops, start variant), as each vehicle in the game has (its entity id)
            var eng = new EngineAudio(spec, scenario.Aggregate(3, (h, c) => unchecked(h * 31 + c)));
            eng.Reset();
            var frames = new List<Frame>();
            var events = new List<(float, string, float, float)> { (0f, eng.PickStart(), 1f, 1f) };
            const int End = 99;
            int phase = 0, count = 0; double mark = 0, airT = 0; bool flew = false;
            float normal = tuning.MaxSpeed, boost = tuning.BoostMaxSpeed;
            // bang-bang speed hold with a little hysteresis, as a rider on a key does
            bool held = false;
            bool Hold(float speed, float target) => held = held ? speed < target + 0.4f : speed < target - 0.4f;
            Func<double, BikeState, BikeInput> rider = scenario switch
            {
                "idle" => (t, s) => { if (t > 20) phase = End; return default; },
                "fullthrottle" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (phase == 0) { if (t > 1.8) { phase = 1; mark = t; } }
                    else if (phase == 1) { i.Forward = i.Sprint = true; if (s.Speed > boost * 0.96f || t > mark + 16) { phase = 2; mark = t; } }
                    else if (t > mark + 3) phase = End;
                    return i;
                },
                "gentle" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (phase == 0) { if (t > 1.8) { phase = 1; mark = t; } }
                    else if (phase == 1) { i.Forward = Hold(s.Speed, (float)Math.Min(1, (t - mark) / 18) * normal * 0.95f); if (t > mark + 19) { phase = 2; mark = t; } }
                    else if (t > mark + 2.5) phase = End;
                    return i;
                },
                "cruise" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (phase == 0) { if (t > 1.8) phase = 1; }
                    else if (phase == 1) { i.Forward = true; if (s.Speed > normal * 0.62f) { phase = 2; mark = t; } }
                    else if (phase == 2) { i.Forward = Hold(s.Speed, normal * 0.65f); if (t > mark + 12) { phase = 3; mark = t; } }
                    else if (t > mark + 2.5) phase = End;
                    return i;
                },
                "blips" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (t > 1.8 && count < 6)
                    {
                        double k = (t - 1.8) % 1.5;
                        i.Forward = k < 0.22;
                        if (k >= 1.45) count = (int)((t - 1.8) / 1.5) + 1;
                    }
                    if (count >= 6) { i.Backward = s.Speed > 0.3f; if (phase == 0) { phase = 1; mark = t; } else if (t > mark + 2.5) phase = End; }
                    return i;
                },
                "uphill" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (phase == 0) { if (t > 1.8) { phase = 1; mark = t; } }
                    else if (phase == 1) { i.Forward = true; if (t > mark + 14) { phase = 2; mark = t; } }
                    else if (t > mark + 2) phase = End;
                    return i;
                },
                "airborne" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (phase == 0) { if (t > 1.8) phase = 1; return i; }
                    if (s.Airborne)
                    {
                        if (!flew) { flew = true; airT = t; }
                        double a = t - airT;
                        i.Forward = a < 0.45 || a > 0.85;   // held, released, blipped again before landing
                        i.Sprint = i.Forward;
                        return i;
                    }
                    if (flew) { flew = false; count++; mark = t; }
                    if (count >= 2) { i.Forward = t < mark + 1.2; if (t > mark + 3.5) phase = End; return i; }
                    i.Forward = i.Sprint = true;
                    return i;
                },
                "downshift" => (t, s) =>
                {
                    var i = new BikeInput();
                    if (phase == 0) { if (t > 1.8) phase = 1; }
                    else if (phase == 1) { i.Forward = i.Sprint = true; if (s.Speed > boost * 0.85f) { phase = 2; mark = t; } }
                    else if (phase == 2) { if (s.Speed < normal * 0.35f || t > mark + 6) phase = 3; }   // roll off: engine braking
                    else if (phase == 3) { i.Backward = s.Speed > 0.5f; if (s.Speed <= 0.5f) { phase = 4; mark = t; } }
                    else if (t > mark + 2.5) phase = End;
                    return i;
                },
                _ => (t, s) =>   // lap
                {
                    var i = new BikeInput();
                    switch (phase)
                    {
                        case 0: if (t > 1.8) phase = 1; break;                                       // idle
                        case 1: i.Forward = true; if (t > 9) { phase = 2; mark = t; } break;          // through the gears
                        case 2: if (t > mark + 2.2) phase = 3; break;                                 // overrun
                        case 3:                                                                       // boost over the kicker
                            i.Forward = true; i.Sprint = true;
                            if (s.Airborne) flew = true;
                            if (flew && !s.Airborne) { phase = 4; mark = t; }
                            break;
                        case 4: i.Forward = true; if (t > mark + 1.2) { phase = 5; mark = t; } break; // pull away
                        case 5: if (t > mark + 1.6) phase = 6; break;                                 // overrun
                        case 6: i.Backward = s.Speed > 0.5f; if (s.Speed <= 0.5f) { phase = 7; mark = t; } break; // brake
                        case 7: if (t > mark + 2.2) phase = End; break;                               // idle
                    }
                    return i;
                },
            };
            ride.Rider = rider;
            float dt = (float)ride.Dt;
            while (phase != End && ride.T < 70)
            {
                ride.Run(dt);
                BikeState c = ride.Sim.Cur;
                var inp = new EngineInput
                {
                    Speed = c.Speed, Throttle = c.Throttle, RearSlip = c.RearSlip, EngineLoad = c.EngineLoad,
                    Airborne = c.Airborne, Boosting = c.Boosting, Skimming = c.Skimming, TopSpeed = ride.Tuning.BoostMaxSpeed,
                };
                eng.Update(dt, inp);
                float t = (float)ride.T;
                float fade = spec.StartFade(t);
                if (eng.ShiftedBy != 0) events.Add((t, "shift", 1f, eng.ShiftedBy > 0 ? 0.35f : 0.22f));   // as EngineSound
                if (eng.PopVariant >= 0) events.Add((t, "pop" + (eng.PopVariant + 1), eng.PopPitch, eng.PopVolume));
                frames.Add(new Frame
                {
                    T = t, Speed = c.Speed, Rpm = eng.Rpm, Load = eng.Load, Limiter = eng.Limiter, Gear = eng.Gear, Air = c.Airborne,
                    W = eng.Weight.Select(w => w * fade).ToArray(), P = (float[])eng.Pitch.Clone(),
                });
            }
            float end = frames.Count > 0 ? frames[^1].T : 0;
            events.Add((end, "stop", 1f, 1f));
            return (frames, events, spec);
        }

        /// <summary>--engine-trace &lt;out.csv&gt; [--vehicle name] [--scenario name]: writes out.csv and out.csv.json.</summary>
        public static int Run(string vehicle, string outPath, string scenario = "lap")
        {
            if (ScenarioText(scenario) == null)
            {
                Console.Error.WriteLine("unknown scenario " + scenario + "; one of " + string.Join(", ", ScenarioNames));
                return 2;
            }
            var (frames, events, spec) = RunScenario(vehicle, scenario);
            var inv = CultureInfo.InvariantCulture;
            var sb = new StringBuilder("t,speed,rpm,gear,load,limiter,air");
            int n = spec.LayerCount;
            for (int i = 0; i < n; i++) sb.Append(",w_" + spec.LayerName(i));
            for (int i = 0; i < n; i++) sb.Append(",p_" + spec.LayerName(i));
            sb.Append('\n');
            foreach (Frame f in frames)
            {
                sb.Append(string.Format(inv, "{0:F4},{1:F2},{2:F0},{3},{4:F3},{5:F3},{6}", f.T, f.Speed, f.Rpm, f.Gear + 1, f.Load, f.Limiter, f.Air ? 1 : 0));
                foreach (float w in f.W) sb.Append(string.Format(inv, ",{0:F4}", w));
                foreach (float p in f.P) sb.Append(string.Format(inv, ",{0:F4}", p));
                sb.Append('\n');
            }
            File.WriteAllText(outPath, sb.ToString());
            var js = new StringBuilder();
            js.Append("{\"vehicle\":\"" + vehicle + "\",\"scenario\":\"" + scenario + "\",\"description\":\"" + ScenarioText(scenario) + "\",\"layers\":[");
            js.Append(string.Join(",", Enumerable.Range(0, n).Select(i => "\"" + spec.LayerName(i) + "\"")));
            js.Append("],\"events\":[");
            js.Append(string.Join(",", events.Select(e => string.Format(inv, "{{\"t\":{0:F4},\"sound\":\"{1}\",\"pitch\":{2:F3},\"volume\":{3:F3}}}", e.t, e.sound, e.pitch, e.vol))));
            js.Append("]}");
            File.WriteAllText(outPath + ".json", js.ToString());

            // summary: one line per gear change and per phase of interest
            Console.WriteLine($"{vehicle} {scenario}: {frames.Count} frames ({frames[^1].T:F1} s), {events.Count(e => e.sound == "shift")} shifts, {events.Count(e => e.sound.StartsWith("pop"))} pops");
            int lastGear = -1;
            foreach (Frame f in frames)
            {
                if (f.Gear != lastGear) Console.WriteLine($"  t {f.T,5:F2}  gear {f.Gear + 1}  speed {f.Speed,5:F1}  rpm {f.Rpm,6:F0}");
                lastGear = f.Gear;
            }
            Frame mx = frames.OrderByDescending(f => f.Rpm).First();
            Console.WriteLine($"  max rpm {mx.Rpm:F0} at t {mx.T:F2} (air {mx.Air}), limiter max {frames.Max(f => f.Limiter):F2}");
            return 0;
        }

        // ------------------------------------------------------------------ checks (Tests: S1)

        /// <summary>Problems with a vehicle's engine sound: missing files, pitches far from a layer's own rpm,
        /// non-equal-power mixes, rpm out of range, gears skipped.</summary>
        public static List<string> Check(string vehicle, out string summary)
        {
            var bad = new List<string>();
            EngineSpec spec = Spec(vehicle);
            var names = Enumerable.Range(0, spec.LayerCount).Select(spec.LayerName).Concat(new[] { "start", "stop", "shift" })
                                  .Concat(Enumerable.Range(2, Math.Max(0, spec.Starts - 1)).Select(i => "start" + i))
                                  .Concat(Enumerable.Range(1, spec.Pops).Select(i => "pop" + i));
            foreach (string nm in names)
                if (!File.Exists(FilePath(spec, nm))) bad.Add("missing " + nm + ".ogg");

            var (frames, events, _) = RunScenario(vehicle, "lap");
            // every scenario finishes and keeps the mix at constant power
            foreach (string sc in ScenarioNames.Where(x => x != "lap"))
            {
                var (fr, _, _) = RunScenario(vehicle, sc);
                if (fr.Count == 0 || fr[^1].T >= 69.9f) bad.Add(sc + " did not finish");
                foreach (Frame f in fr.Where(f => f.T > spec.StartTime + 0.1f))
                {
                    float pw = f.W.Sum(w => w * w);
                    if (!(pw > 0.9f && pw < 1.1f) || float.IsNaN(f.Rpm)) { bad.Add($"{sc}: mix power {pw:F2} at {f.T:F1} s"); break; }
                }
            }
            float maxPitchDev = 0, minPow = 9, maxPow = 0, maxRpm = 0;
            int maxGear = 0; bool skipped = false; int prevGear = 0;
            foreach (Frame f in frames.Where(f => f.T > spec.StartTime + 0.1f))
            {
                float pow = f.W.Sum(w => w * w);
                minPow = Math.Min(minPow, pow); maxPow = Math.Max(maxPow, pow);
                maxRpm = Math.Max(maxRpm, f.Rpm);
                maxGear = Math.Max(maxGear, f.Gear);
                if (Math.Abs(f.Gear - prevGear) > 1) skipped = true;
                prevGear = f.Gear;
                // a layer heard at more than 30% weight is pitched within 1/1.4..1.4 of its own rpm (above the idle range; the
                // limiter loop is made at a bouncing rpm)
                for (int i = 0; i < f.W.Length; i++)
                    if (f.W[i] > 0.3f && f.Rpm > spec.IdleRpm * 1.2f && i != f.W.Length - 1)
                        maxPitchDev = Math.Max(maxPitchDev, Math.Abs((float)Math.Log(f.P[i])));
            }
            if (minPow < 0.49f || maxPow > 2.01f) bad.Add($"mix power {minPow:F2}..{maxPow:F2}");
            if (maxRpm > spec.RedlineRpm + 1) bad.Add($"rpm {maxRpm:F0} above redline");
            if (maxPitchDev > Math.Log(1.4)) bad.Add($"pitch factor {Math.Exp(maxPitchDev):F2}");
            if (maxGear < spec.Gears.Length - 1) bad.Add($"top gear {maxGear + 1} of {spec.Gears.Length} never reached");
            if (skipped) bad.Add("gear skipped while riding");
            int shifts = events.Count(e => e.sound == "shift");
            summary = $"{vehicle}: {spec.LayerCount} layers, {shifts} shifts, top gear {maxGear + 1}/{spec.Gears.Length}, max rpm {maxRpm:F0}/{spec.RedlineRpm:F0}, pitch <= x{Math.Exp(maxPitchDev):F2}, power {minPow:F2}..{maxPow:F2}";
            return bad;
        }
    }

    static partial class Tests
    {
        static void S1_EngineSound()
        {
            var parts = new List<string>(); var bad = new List<string>();
            foreach (string v in Vehicles.Names)
            {
                bad.AddRange(EngineTrace.Check(v, out string sum).Select(b => v + ": " + b));
                parts.Add(sum);
            }
            Add("S1", "engine sound: files exist, gears, equal-power layer mix, small pitch factors", bad.Count == 0,
                string.Join("; ", parts) + (bad.Count > 0 ? " | " + string.Join(", ", bad) : ""),
                "all layer files, top gear reached, power 0.5..2 (equal power, within the 3 dB correlation corrections), pitch within x1.4");
        }
    }
}
