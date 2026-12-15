using System;
using System.Collections.Generic;
using DirtBike;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>
    /// SimHarness --camera: offline check of the riding camera's pure core (src/ChaseCameraCore.cs, compiled into
    /// this harness unchanged). Runs the camera along bike paths at 20 / 60 / 144 / 240 fps with frame-time
    /// jitter and hitches and compares every frame with a 2000 fps reference at the same instant:
    ///   * frame-rate independence (eye position, look-at point, view angles, FOV kick, free-look offset),
    ///   * no NaN / infinity, also for dt = 0, dt = 2 s and a NaN input frame,
    ///   * smoothness of the reference (camera relative to the bike, view angle rates),
    ///   * free-look: held for FreeLookReturn seconds after the last mouse input, then recentred,
    ///   * collision limit: snaps in at once, eases back out.
    /// Paths: a synthetic one (turns, climb, jump with pitch flips in the air, hard landing with a velocity kink,
    /// G-out load pulse, mouse free-look, an obstruction, at world coordinates ~500000) and recorded ones from the
    /// sim (hills at boost with weaving, gap jump), interpolated between 60 Hz ticks like the client does.
    /// </summary>
    static class CameraCheck
    {
        /// <summary>Position bounds were set for the 2.1.0 rig (4.5 back, 1.6 up). Errors that are angular grow with
        /// the eye's distance from the bike, so the position bounds scale with the rig arm.</summary>
        static double Arm(ChaseCameraParams p) => Math.Max(1, Math.Sqrt(p.Distance * p.Distance + p.Height * p.Height) / Math.Sqrt(4.5 * 4.5 + 1.6 * 1.6));

        struct Frame
        {
            public double T, Ex, Ey, Ez, Tx, Ty, Tz, Yaw, Pitch, Fov, FlYaw, FlPitch, Dist, RelX, RelY, RelZ;
            public bool Finite;
        }

        interface IPath
        {
            double Duration { get; }
            void Sample(double t, ref ChaseCameraInput i);
            /// <summary>Integral of the mouse input over [t0, t1] (rad).</summary>
            void Mouse(double t0, double t1, out double yaw, out double pitch);
            /// <summary>Collision limit (eye distance from the target) at t.</summary>
            double Limit(double t);
            double StartViewYaw { get; }
            double StartViewPitch { get; }
        }

        // ================================================================= synthetic path

        sealed class SyntheticPath : IPath
        {
            const double Hz = 4000;
            readonly double[] x, z, yaw, y, vy;
            public const double X0 = 512000.37, Z0 = -498000.21;
            public double Duration => 22;
            public double StartViewYaw => Math.PI / 2 + 1.5;
            public double StartViewPitch => Math.PI + 0.25;
            public const double JumpStart = 8.0, JumpEnd = 9.2, MouseOn = 14.0, MouseOff = 14.5, WallOn = 18.0, WallOff = 19.0;

            static double Speed(double t) => t < 4 ? 40 * (t / 4) * (t / 4) * (3 - 2 * t / 4) : 40;
            static double TurnRate(double t)
            {
                double r = 0.6 * Math.Sin(t * 0.9);
                if (t > 5.5 && t < 7.5) r += 2.4 * Math.Sin((t - 5.5) / 2 * Math.PI); // a hard left
                if (t > 10 && t < 10.6) r -= 3.0;                                    // abrupt (non-smooth) right flick
                return r;
            }
            static double Ground(double s) => 3 * Math.Sin(s / 23.0) + 1.2 * Math.Sin(s / 7.1);

            public SyntheticPath()
            {
                int n = (int)(Duration * Hz) + 2;
                x = new double[n]; z = new double[n]; yaw = new double[n]; y = new double[n]; vy = new double[n];
                double px = X0, pz = Z0, ps = 0, pyaw = Math.PI / 2;
                double dt = 1 / Hz;
                double airY = 0, airV = 0, offset = 0;
                bool inAir = false;
                for (int k = 0; k < n; k++)
                {
                    double t = k * dt;
                    x[k] = px; z[k] = pz; yaw[k] = pyaw;
                    double ground = 64 + Ground(ps);
                    if (t >= JumpStart && t < JumpEnd)
                    {
                        // ballistic from the take-off point (vertical speed 11 b/s up, gravity 22)
                        if (!inAir) { inAir = true; airY = ground + offset; airV = 11; }
                        y[k] = airY; vy[k] = airV;
                        airV -= 22 * dt; airY += airV * dt;
                    }
                    else
                    {
                        // landing: the ground continues from where the bike comes down (a hard landing at about
                        // 15 b/s: continuous position, a step in vertical speed - the worst case for the camera)
                        if (inAir) { inAir = false; offset = airY - ground; }
                        y[k] = ground + offset;
                        vy[k] = 0;
                    }
                    double v = Speed(t);
                    pyaw += TurnRate(t) * dt;
                    px += Math.Sin(pyaw) * v * dt; pz += Math.Cos(pyaw) * v * dt; ps += v * dt;
                }
            }

            static double Lerp(double[] a, double t)
            {
                double f = t * Hz;
                int k = (int)Math.Floor(f);
                if (k < 0) return a[0];
                if (k >= a.Length - 1) return a[a.Length - 1];
                double w = f - k;
                return a[k] + (a[k + 1] - a[k]) * w;
            }

            public void Sample(double t, ref ChaseCameraInput i)
            {
                i.X = Lerp(x, t); i.Z = Lerp(z, t); i.Y = Lerp(y, t);
                i.Yaw = CamMath.WrapPi(Lerp(yaw, t));
                i.Speed = Speed(t);
                bool air = t >= JumpStart && t < JumpEnd;
                i.Airborne = air;
                // rider-line pitch: the climb angle of the path on the ground, wild flips in the air (must be ignored)
                double ds = Speed(t) / Hz;
                double slope = Math.Atan2(Lerp(y, t + 1 / Hz) - Lerp(y, t), Math.Max(1e-3, ds));
                i.Slope = air ? 1.4 * Math.Sin(t * 9) : slope;
                // suspension load: landing pulse and a G-out later
                double load = 0;
                if (t >= JumpEnd) load += 0.95 * Math.Exp(-(t - JumpEnd) / 0.18) * Math.Min(1, (t - JumpEnd) / 0.03);
                if (t > 12.0 && t < 12.6) load += 0.7 * Math.Sin((t - 12.0) / 0.6 * Math.PI);
                i.Load = Math.Min(1, load);
            }

            public void Mouse(double t0, double t1, out double yawIn, out double pitchIn)
            {
                double a = Math.Max(t0, MouseOn), b = Math.Min(t1, MouseOff);
                double overlap = Math.Max(0, b - a);
                yawIn = 2.0 * overlap;      // +1.0 rad in total
                pitchIn = 0.6 * overlap;    // +0.3 rad (looking further down)
            }

            public double Limit(double t) => t >= WallOn && t < WallOff ? 1.8 : double.PositiveInfinity;
        }

        // ================================================================= recorded (sim) path

        sealed class RecordedPath : IPath
        {
            readonly List<BikeState> s = new List<BikeState>();
            readonly SimTuning tun;
            readonly double dur;
            public double Duration => dur;
            public double StartViewYaw => double.NaN;
            public double StartViewPitch => double.NaN;

            public RecordedPath(string scenario, double seconds, bool weave)
            {
                tun = new SimTuning();
                Ride r = Scenarios.Make(scenario, tun);
                r.Record = false;
                if (weave) r.Rider = Ride.Cruise(scenario.EndsWith("44") ? 44 : 28, Ride.Weave);
                double tt = 0;
                s.Add(r.Sim.Cur);
                int n = (int)(seconds * 60);
                for (int k = 0; k < n; k++)
                {
                    r.Sim.Tick(1f / 60f, r.Rider(tt, r.Sim.Cur));
                    r.Sim.ClearEvents();
                    tt += 1.0 / 60;
                    s.Add(r.Sim.Cur);
                }
                dur = seconds - 0.05;
            }

            public int AirFrames
            {
                get { int c = 0; foreach (var b in s) if (b.Airborne) c++; return c; }
            }

            public void Sample(double t, ref ChaseCameraInput i)
            {
                // the client shows lerp(Prev, Cur, alpha): a piecewise linear path through the tick states
                double f = t * 60;
                int k = Math.Min(s.Count - 2, Math.Max(0, (int)Math.Floor(f)));
                float a = (float)Math.Min(1, Math.Max(0, f - k));
                BikeState b = BikeState.Lerp(s[k], s[k + 1], a);
                i.X = b.X; i.Y = b.SeatY; i.Z = b.Z;
                i.Yaw = b.Yaw;
                i.Slope = b.SeatPitch;
                i.Speed = Math.Abs(b.Speed);
                i.Airborne = b.Airborne;
                // as BikePose.FromState
                double w = 2 * Math.PI * Math.Max(0.1, tun.SuspensionFrequency);
                double sag = tun.Gravity / (w * w);
                double room = Math.Max(0.02, tun.SuspensionTravel - sag);
                i.Load = Math.Max(0, Math.Min(1, (0.5 * (b.CompFront + b.CompRear) - sag) / room));
            }

            public void Mouse(double t0, double t1, out double yaw, out double pitch) { yaw = 0; pitch = 0; }
            public double Limit(double t) => double.PositiveInfinity;
        }

        // ================================================================= runner

        static List<Frame> Run(IPath path, double fps, bool hitches, int seed, ChaseCameraParams p)
        {
            var core = new ChaseCameraCore();
            core.Begin(path.StartViewYaw, path.StartViewPitch);
            var rnd = new Random(seed);
            var outp = new List<Frame>();
            double t = 0;
            double[] hitchAt = { 5.0, 9.13, 15.9, 18.4 };
            double[] hitchLen = { 0.25, 0.12, 0.33, 0.2 };
            int nextHitch = 0;
            var inp = new ChaseCameraInput();
            path.Sample(0, ref inp);
            inp.Dt = 0;
            core.Step(inp, p);
            core.ResolveDistance(path.Limit(0), 0, p);
            while (t < path.Duration)
            {
                double h = 1 / fps;
                if (fps < 1000) h *= 1 + 0.2 * (rnd.NextDouble() * 2 - 1);
                if (hitches && nextHitch < hitchAt.Length && t + h > hitchAt[nextHitch]) { h = hitchLen[nextHitch]; nextHitch++; }
                double t1 = Math.Min(path.Duration, t + h);
                h = t1 - t;
                inp = new ChaseCameraInput();
                path.Sample(t1, ref inp);
                inp.Dt = h;
                path.Mouse(t, t1, out inp.LookYaw, out inp.LookPitch);
                core.Step(inp, p);
                double used = core.ResolveDistance(path.Limit(t1), h, p);
                core.Eye(used, out double ex, out double ey, out double ez);
                var fr = new Frame
                {
                    T = t1, Ex = ex, Ey = ey, Ez = ez, Tx = core.TargetX, Ty = core.TargetY, Tz = core.TargetZ,
                    Yaw = core.ViewYaw, Pitch = core.ViewPitch, Fov = core.FovKickDeg, FlYaw = core.FreeLook.Yaw, FlPitch = core.FreeLook.Pitch,
                    Dist = used, RelX = ex - inp.X, RelY = ey - inp.Y, RelZ = ez - inp.Z,
                };
                fr.Finite = Fin(ex) && Fin(ey) && Fin(ez) && Fin(fr.Tx) && Fin(fr.Ty) && Fin(fr.Tz) && Fin(fr.Yaw) && Fin(fr.Pitch) && Fin(fr.Fov) && Fin(used);
                outp.Add(fr);
                t = t1;
            }
            return outp;
        }

        static bool Fin(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        static Frame At(List<Frame> r, double t)
        {
            int lo = 0, hi = r.Count - 1;
            if (t <= r[0].T) return r[0];
            if (t >= r[hi].T) return r[hi];
            while (hi - lo > 1) { int m = (lo + hi) / 2; if (r[m].T <= t) lo = m; else hi = m; }
            Frame a = r[lo], b = r[hi];
            double w = (t - a.T) / (b.T - a.T);
            Frame f = a;
            f.T = t;
            f.Ex = a.Ex + (b.Ex - a.Ex) * w; f.Ey = a.Ey + (b.Ey - a.Ey) * w; f.Ez = a.Ez + (b.Ez - a.Ez) * w;
            f.Tx = a.Tx + (b.Tx - a.Tx) * w; f.Ty = a.Ty + (b.Ty - a.Ty) * w; f.Tz = a.Tz + (b.Tz - a.Tz) * w;
            f.Yaw = a.Yaw + CamMath.WrapPi(b.Yaw - a.Yaw) * w; f.Pitch = a.Pitch + (b.Pitch - a.Pitch) * w;
            f.Fov = a.Fov + (b.Fov - a.Fov) * w; f.FlYaw = a.FlYaw + (b.FlYaw - a.FlYaw) * w; f.FlPitch = a.FlPitch + (b.FlPitch - a.FlPitch) * w;
            f.Dist = a.Dist + (b.Dist - a.Dist) * w;
            return f;
        }

        struct Err { public double Pos, Ang, Fov, Fl; public double PosT, AngT; }

        static Err Compare(List<Frame> run, List<Frame> reff, Func<double, bool> include)
        {
            var e = new Err();
            foreach (Frame f in run)
            {
                if (f.T < 0.3 || !include(f.T)) continue;
                Frame r = At(reff, f.T);
                double dp = Math.Sqrt(Sq(f.Ex - r.Ex) + Sq(f.Ey - r.Ey) + Sq(f.Ez - r.Ez));
                double dt = Math.Sqrt(Sq(f.Tx - r.Tx) + Sq(f.Ty - r.Ty) + Sq(f.Tz - r.Tz));
                double da = Math.Max(Math.Abs(CamMath.WrapPi(f.Yaw - r.Yaw)), Math.Abs(f.Pitch - r.Pitch));
                if (dp > e.Pos) { e.Pos = dp; e.PosT = f.T; }
                e.Pos = Math.Max(e.Pos, dt);
                if (da > e.Ang) { e.Ang = da; e.AngT = f.T; }
                e.Fov = Math.Max(e.Fov, Math.Abs(f.Fov - r.Fov));
                e.Fl = Math.Max(e.Fl, Math.Abs(CamMath.WrapPi(f.FlYaw - r.FlYaw)) + Math.Abs(f.FlPitch - r.FlPitch));
            }
            return e;
        }

        static double Sq(double v) => v * v;

        static int fails;
        static void Check(bool ok, string what)
        {
            Console.WriteLine((ok ? "  ok    " : "  FAIL  ") + what);
            if (!ok) fails++;
        }

        // ================================================================= main

        public static int Run(string[] args)
        {
            fails = 0;
            var p = new ChaseCameraParams();
            double[] fpsList = { 20, 60, 144, 240 };

            // ---------------- synthetic path
            Console.WriteLine("Camera core: synthetic path (turns, jump with pitch flips, hard landing, G-out, free-look, wall), X/Z ~ 5e5");
            var syn = new SyntheticPath();
            List<Frame> reff = Run(syn, 2000, false, 1, p);
            if (args.Length > 2 && args[1] == "--dump")
            {
                double fpsD = double.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture);
                double t0 = double.Parse(args[3], System.Globalization.CultureInfo.InvariantCulture), t1 = double.Parse(args[4], System.Globalization.CultureInfo.InvariantCulture);
                List<Frame> rd = Run(syn, fpsD, false, 5, p);
                foreach (Frame f in rd)
                {
                    if (f.T < t0 || f.T > t1) continue;
                    Frame r = At(reff, f.T);
                    Console.WriteLine($"t={f.T:F4} yaw {f.Yaw:F4}/{r.Yaw:F4} pitch {f.Pitch:F4}/{r.Pitch:F4} ey {f.Ey - r.Ey:F4} ty {f.Ty - r.Ty:F4} dist {f.Dist:F3}/{r.Dist:F3} rel {f.RelY:F3}/{r.RelY:F3}");
                }
                return 0;
            }
            Check(reff.TrueForAll(f => f.Finite), "reference finite");
            ReferenceSmoothness(reff, syn, p);

            double[] hAt = { 5.0, 9.13, 15.9, 18.4 };
            Func<double, bool> calm = t => { foreach (double a in hAt) if (t > a - 0.01 && t < a + 1.3) return false; return true; }; // a hitch error decays with the slowest spring (yaw, w = 6/s)
            // the wall appears as a step in the collision limit (by design the camera snaps in): the dense
            // reference cannot be interpolated across that instant
            // (and its release starts the ease-out at the first frame that sees it: up to one frame late, which is
            // inherent to sampling). The wall window is checked by WallChecks instead.
            Func<double, bool> noStep = t => t < SyntheticPath.WallOn - 0.002 || t > SyntheticPath.WallOff + 3.0; // hold + ease-out
            foreach (double fps in fpsList)
            {
                foreach (bool hitch in new[] { false, true })
                {
                    List<Frame> run = Run(syn, fps, hitch, (int)fps * 7 + (hitch ? 1 : 0), p);
                    bool fin = run.TrueForAll(f => f.Finite);
                    Err all = Compare(run, reff, noStep);
                    Err steady = Compare(run, reff, t => calm(t) && noStep(t));
                    // tolerances: first-order-hold error ~ h^2 * (input acceleration); the landing kink and the
                    // abrupt yaw flick are worst cases (an input-velocity step inside one frame)
                    double h = 1.2 / fps;
                    double tolPos = (0.035 + 20 * h * h) * Arm(p), tolAng = 0.006 + 4 * h * h; // 0.035 b at ~5 b = 0.4 deg (flag sampling: air/landing at frame boundaries)
                    // free-look: the end of the mouse input is only known to the frame (the return can start up to
                    // one frame late), so its tolerance is proportional to h
                    double tolFl = 0.005 + 0.8 * h;
                    string tag = $"{fps,3} fps{(hitch ? " +hitches" : "")}";
                    Console.WriteLine($"    {tag}: max |eye/target - ref| {all.Pos:F4} b (t={all.PosT:F2}), view angle {all.Ang:F4} rad (t={all.AngT:F2}), fov {all.Fov:F3} deg, free-look {all.Fl:F4} rad; outside hitch windows {steady.Pos:F4} b / {steady.Ang:F4} rad");
                    Check(fin, tag + ": no NaN");
                    Check(steady.Pos <= tolPos && steady.Ang <= tolAng && steady.Fov <= 0.05 && steady.Fl <= tolFl,
                        $"{tag}: frame-rate independent (tol {tolPos:F3} b, {tolAng:F4} rad, free-look {tolFl:F3} rad)");
                    if (hitch)
                        Check(all.Pos <= 0.35 && all.Ang <= 0.06 && all.Fl <= 0.06,
                            $"{tag}: after a hitch the camera is back on the reference (worst {all.Pos:F3} b / {all.Ang:F3} rad, bound 0.35 b / 0.06 rad)");
                    FreeLookChecks(run, tag);
                    WallChecks(run, tag);
                    AirChecks(run, reff, tag);
                }
            }

            // ---------------- recorded paths
            foreach (var (scen, secs, weave) in new[] { ("hills@44", 28.0, true), ("gap@28", 8.0, false), ("stairs@28", 10.0, false) })
            {
                RecordedPath rec;
                try { rec = new RecordedPath(scen, secs, weave); }
                catch (Exception e) { Console.WriteLine($"  skip  recorded {scen}: {e.Message}"); continue; }
                Console.WriteLine($"Camera core: recorded sim path {scen}{(weave ? " weaving" : "")}, {secs:F0} s, {rec.AirFrames} airborne ticks");
                List<Frame> rr = Run(rec, 2000, false, 3, p);
                Check(rr.TrueForAll(f => f.Finite), "reference finite");
                ReferenceSmoothness(rr, null, p);
                foreach (double fps in fpsList)
                {
                    List<Frame> run = Run(rec, fps, true, (int)fps, p);
                    Err all = Compare(run, rr, t => true);
                    Err steady = Compare(run, rr, calm);
                    double h = 1.2 / fps;
                    double tolPos = (0.035 + 20 * h * h) * Arm(p), tolAng = 0.006 + 4 * h * h; // 0.035 b at ~5 b = 0.4 deg (flag sampling: air/landing at frame boundaries)
                    Console.WriteLine($"    {fps,3} fps +hitches: max {all.Pos:F4} b / {all.Ang:F4} rad; outside hitch windows {steady.Pos:F4} b / {steady.Ang:F4} rad, fov {steady.Fov:F3} deg");
                    Check(run.TrueForAll(f => f.Finite) && steady.Pos <= tolPos && steady.Ang <= tolAng && all.Pos <= 0.35 && all.Ang <= 0.06,
                        $"{fps,3} fps: finite and frame-rate independent");
                }
            }

            // ---------------- degenerate frames
            {
                var core = new ChaseCameraCore();
                var i = new ChaseCameraInput { X = 500000.5, Y = 70, Z = -500000.5, Yaw = 1, Speed = 20, Dt = 1 / 60.0 };
                bool ok = true;
                core.Step(i, p); ok &= Fin(core.TargetX) && Fin(core.ViewYaw);
                i.Dt = 0; core.Step(i, p); ok &= Fin(core.TargetX) && Fin(core.ViewYaw) && Fin(core.ResolveDistance(double.PositiveInfinity, 0, p));
                i.Dt = 2; i.X += 30; core.Step(i, p); ok &= Fin(core.TargetX) && Fin(core.ViewPitch) && Fin(core.ResolveDistance(double.NaN, 2, p));
                var bad = i; bad.X = double.NaN; bad.Yaw = double.NaN; bad.Dt = 1 / 60.0; core.Step(bad, p); ok &= Fin(core.TargetX) && Fin(core.ViewYaw);
                i.Dt = 1 / 60.0; i.X += 10000; core.Step(i, p); ok &= Fin(core.TargetX) && Math.Abs(core.TargetX - i.X) < 2; // teleport -> restart
                i.Dt = 1 / 60.0; i.LookYaw = double.NaN; i.LookPitch = double.PositiveInfinity; core.Step(i, p); ok &= Fin(core.ViewYaw) && Fin(core.ViewPitch);
                Check(ok, "degenerate frames (dt 0, dt 2 s, NaN pose, NaN mouse, teleport) stay finite");
            }

            Console.WriteLine(fails == 0 ? "CAMERA: all checks passed" : $"CAMERA: {fails} check(s) FAILED");
            return fails == 0 ? 0 : 1;
        }

        static void ReferenceSmoothness(List<Frame> r, SyntheticPath syn, ChaseCameraParams p)
        {
            // camera relative to the bike: speed and acceleration of the offset, and view angle rates, at 2000 fps
            double maxRelV = 0, maxAngRate = 0, tV = 0, tA = 0;
            for (int k = 1; k < r.Count; k++)
            {
                double h = r[k].T - r[k - 1].T;
                if (r[k].T < 0.3 || !(h > 0)) continue;
                if (syn != null && ((r[k].T >= SyntheticPath.MouseOn && r[k].T < SyntheticPath.MouseOff + 0.01)
                    || Math.Abs(r[k].T - SyntheticPath.WallOn) < 0.01)) continue; // user input / the wall snap
                double v = Math.Sqrt(Sq(r[k].RelX - r[k - 1].RelX) + Sq(r[k].RelY - r[k - 1].RelY) + Sq(r[k].RelZ - r[k - 1].RelZ)) / h;
                double a = Math.Max(Math.Abs(CamMath.WrapPi(r[k].Yaw - r[k - 1].Yaw)), Math.Abs(r[k].Pitch - r[k - 1].Pitch)) / h;
                if (v > maxRelV) { maxRelV = v; tV = r[k].T; }
                if (a > maxAngRate) { maxAngRate = a; tA = r[k].T; }
            }
            Console.WriteLine($"    reference: max speed of the eye relative to the bike {maxRelV:F2} b/s (t={tV:F2}), max view angle rate {maxAngRate:F2} rad/s (t={tA:F2})");
            Check(maxRelV < 20 * Arm(p) && maxAngRate < 4.0, "reference smooth: no jumps (eye vs bike < 20 b/s, view < 4 rad/s outside mouse input)");
        }

        static void FreeLookChecks(List<Frame> run, string tag)
        {
            // evaluated at the run's own frames (a hitch frame may straddle the return start: no interpolation)
            double off = SyntheticPath.MouseOff, ret = off + 1.5;
            double heldErr = 0, earlyErr = 0, backMax = 0; int nHeld = 0, nBack = 0;
            foreach (Frame f in run)
            {
                if (f.T >= off + 0.02 && f.T <= ret) { heldErr = Math.Max(heldErr, Math.Abs(f.FlYaw - 1.0) + Math.Abs(f.FlPitch - 0.3)); nHeld++; }
                if (f.T > ret && f.T <= ret + 0.05) earlyErr = Math.Max(earlyErr, Math.Abs(f.FlYaw - 1.0));
                if (f.T >= ret + 1.4 && f.T < ret + 2.5) { backMax = Math.Max(backMax, Math.Abs(f.FlYaw) + Math.Abs(f.FlPitch)); nBack++; }
            }
            bool ok = nHeld > 0 && nBack > 0 && heldErr < 0.01 && earlyErr < 0.05 && backMax < 0.03;
            Check(ok, tag + $": free-look held 1.5 s after the last input (err {heldErr:F4}), starts back at rest (+0.05 s err {earlyErr:F3}), recentred 1.4 s later ({backMax:F3} rad)");
            // swing-in from the starting view: continuous at the start, behind the bike after 2 s
            Frame s0 = run[0];
            Frame s2 = At(run, 2.5);
            bool swing = Math.Abs(s0.FlYaw) > 1.0 && Math.Abs(s2.FlYaw) < 0.05;
            Check(swing, tag + $": mount swing-in starts from the old view ({s0.FlYaw:F2} rad) and settles behind the bike ({s2.FlYaw:F3})");
        }

        static void WallChecks(List<Frame> run, string tag)
        {
            Frame before = At(run, SyntheticPath.WallOn - 0.05);
            double inWall = 0; bool okIn = true;
            foreach (Frame f in run)
            {
                if (f.T >= SyntheticPath.WallOn && f.T < SyntheticPath.WallOff) { inWall = Math.Max(inWall, f.Dist); okIn &= f.Dist <= 1.8 + 1e-9; }
            }
            Frame after1 = At(run, SyntheticPath.WallOff + 0.1);
            Frame after2 = At(run, SyntheticPath.WallOff + 2.8); // hold 0.45 s, then a gentle critically damped ease-out
            bool ok = okIn && before.Dist > 4 && after1.Dist < before.Dist - 0.5 && after2.Dist > before.Dist - 0.1;
            Check(ok, tag + $": wall: snaps in at once (max {inWall:F2} <= 1.80), eases out ({after1.Dist:F2} at +0.1 s, {after2.Dist:F2} at +2.8 s)");
        }

        static void AirChecks(List<Frame> run, List<Frame> reff, string tag)
        {
            // in the air the slope input flips +-1.4 rad at 9 rad/s; the camera pitch must not follow it
            double lo = double.MaxValue, hi = double.MinValue;
            foreach (Frame f in run)
            {
                if (f.T < SyntheticPath.JumpStart + 0.1 || f.T > SyntheticPath.JumpEnd) continue;
                lo = Math.Min(lo, f.Pitch); hi = Math.Max(hi, f.Pitch);
            }
            Check(hi - lo < 0.12, tag + $": in the air the view pitch holds (range {hi - lo:F3} rad while the bike pitch swings 2.8 rad)");
        }
    }
}
