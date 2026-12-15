using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>
    /// Round 3 "feel" measurements (docs/v2.1-design.md section 2): ramp base compression and seat dip, lip pop,
    /// preload jumps, power-limited climbs, rollers. Shared by the tests and --feel.
    /// </summary>
    static class Feel
    {
        const double Dt = 1.0 / 60.0;

        public static Func<double, BikeState, BikeInput> Hold(double v)
            => v >= 43 ? (t, s) => new BikeInput { Forward = true, Sprint = true }
             : v >= 27.5 ? (t, s) => new BikeInput { Forward = true }
             : Ride.Cruise(v);

        public static Ride Run(string terr, double x0, double v, double secs, SimTuning tun = null, Func<double, BikeState, BikeInput> rider = null)
        {
            var r = new Ride(Scenarios.TerrainByName(terr), tun, x0, 0.5, Scenarios.East);
            r.WithSpeed(v);
            r.Rider = rider ?? Hold(v);
            r.Run(secs);
            return r;
        }

        /// <summary>Largest single-tick change of the seat line's vertical velocity (b/s per tick), whole ride.</summary>
        public static double SeatDv(List<Sample> s)
        {
            double m = 0;
            for (int i = 2; i < s.Count; i++)
            {
                double dt1 = s[i].T - s[i - 1].T, dt0 = s[i - 1].T - s[i - 2].T;
                double v1 = (s[i].SeatY - s[i - 1].SeatY) / dt1, v0 = (s[i - 1].SeatY - s[i - 2].SeatY) / dt0;
                m = Math.Max(m, Math.Abs(v1 - v0));
            }
            return m;
        }

        public struct Base
        {
            public double CompF, CompR, TF, TR, Dip, Recover, SeatDv, ChassisDip, MaxSeatA;
            public bool BottomOut;
        }

        /// <summary>Flat into a long 1:1 block staircase (soil45) at speed v: foot-of-slope G-out.</summary>
        public static Base RampBase(double v, SimTuning tun = null)
        {
            Ride r = Run("soil45", -30, v, 30.0 / v + 1.6, tun);
            double trav = r.Tuning.SuspensionTravel;
            var b = new Base();
            var pre = r.S.Where(s => s.X > -16 && s.X < -10).ToList();
            double base0 = pre.Count > 0 ? pre.Average(s => s.G - s.SeatY) : 0, chBase = pre.Count > 0 ? pre.Average(s => s.G - s.Y) : 0;
            int peak = -1;
            for (int i = 0; i < r.S.Count; i++)
            {
                Sample s = r.S[i];
                if (s.X < -10 || s.X > 12) continue;
                if (s.CompF > b.CompF) { b.CompF = s.CompF; b.TF = s.T; }
                if (s.CompR > b.CompR) { b.CompR = s.CompR; b.TR = s.T; }
                if (s.BottomOut > 0 || s.CompF >= trav - 1e-4 || s.CompR >= trav - 1e-4) b.BottomOut = true;
                double d = s.G - s.SeatY - base0;
                if (d > b.Dip) { b.Dip = d; peak = i; }
                b.ChassisDip = Math.Max(b.ChassisDip, s.G - s.Y - chBase);
            }
            b.CompF /= trav; b.CompR /= trav;
            // recovery: from the deepest seat dip until the line is back within 0.05 of its slope offset for good
            // (the steady offset on the slope is taken over the last 0.5 s)
            var tail = r.S.Skip(r.S.Count - 30).ToList();
            double steady = tail.Average(s => s.G - s.SeatY) - base0;
            b.Recover = double.NaN;
            if (peak >= 0)
            {
                int last = peak;
                for (int i = peak; i < r.S.Count; i++) if (Math.Abs(r.S[i].G - r.S[i].SeatY - base0 - steady) > 0.05) last = i;
                b.Recover = (last - peak) * Dt;
            }
            b.SeatDv = SeatDv(r.S);
            double[] a = new double[r.S.Count];
            for (int i = 1; i < r.S.Count - 1; i++) b.MaxSeatA = Math.Max(b.MaxSeatA, Math.Abs(r.S[i + 1].SeatY - 2 * r.S[i].SeatY + r.S[i - 1].SeatY) / (Dt * Dt));
            return b;
        }

        public struct Flight { public double Air, Apex, TakeoffX, LandX; public bool Flew; }

        /// <summary>First flight that starts at x > xMin: air time, apex height and where it took off / landed.</summary>
        public static Flight FirstFlight(List<Sample> s, double xMin)
        {
            var f = new Flight { Apex = double.NegativeInfinity };
            int i0 = s.FindIndex(p => p.X > xMin && p.Airborne);
            if (i0 < 0) return f;
            f.Flew = true; f.TakeoffX = s[i0].X;
            int i = i0;
            while (i < s.Count && s[i].Airborne) { f.Apex = Math.Max(f.Apex, s[i].Y); i++; }
            f.Air = (i - i0) * Dt;
            f.LandX = i < s.Count ? s[i].X : double.NaN;
            return f;
        }

        /// <summary>Flat -> 6-block 1:1 stair ramp -> flat top (ramp6) or drop back to 0 (kicker6) at speed v.</summary>
        public static Flight Lip(string terr, double v, SimTuning tun = null, Func<double, BikeState, BikeInput> rider = null)
        {
            Ride r = Run(terr, -30, v, 30.0 / v + 3, tun, rider);
            return FirstFlight(r.S, 1);
        }

        /// <summary>Jump held while approaching releaseX (bike centre), released there; full throttle.</summary>
        public static Flight Preload(double v, double releaseX, SimTuning tun = null)
        {
            double lead = 0.7 * v;
            Func<double, BikeState, BikeInput> rider = (t, s) =>
            {
                var i = Hold(v)(t, s);
                double x = s.X - 0.0; // terrain has no offset
                i.Jump = x > releaseX - lead && x < releaseX;
                return i;
            };
            Ride r = Run("ramp6", -30, v, 30.0 / v + 3, tun, rider);
            return FirstFlight(r.S, -5);
        }

        /// <summary>Settled speed on a long 1:2 slope (full throttle / boost), measured over the 2nd half of the climb.</summary>
        public static double SlopeSettle(bool boost, SimTuning tun = null)
        {
            double v = boost ? 44 : 28;
            Ride r = Run("slope12", -10, v, 14, tun, Hold(v));
            var on = r.S.Where(s => s.X > 120 && s.X < 300 && !s.Airborne).ToList();
            if (on.Count < 30) on = r.S.Skip(r.S.Count * 2 / 3).ToList();
            return on.Average(s => s.Speed);
        }

        /// <summary>Flat top speed (full throttle / boost) on the run-up material of the slopes.</summary>
        public static double FlatTop(bool boost, SimTuning tun = null)
        {
            Ride r = Run("flatsoil", 0.5, 0, 16, tun, Hold(boost ? 44 : 28));
            return r.S.Where(s => s.T > 13).Average(s => s.Speed);
        }

        /// <summary>10-block 1:1 climb entered at speed v: horizontal speed 4 blocks past the top edge.</summary>
        public static double ClimbExit(double v, SimTuning tun = null)
        {
            Ride r = Run("climb10", -30, v, 30.0 / v + 3, tun);
            int i = r.S.FindIndex(s => s.X > 13);
            return i < 0 ? 0 : r.S[i].HSpeed;
        }

        /// <summary>Full throttle down a long 1:2 slope from 28 b/s: highest speed reached.</summary>
        public static double Descent(SimTuning tun = null)
        {
            var r = new Ride(Scenarios.TerrainByName("slope12"), tun, 200, 0.5, -Scenarios.East, Math.Floor(201 * 0.5));
            r.WithSpeed(28);
            r.Rider = (t, s) => new BikeInput { Forward = true };
            r.Run(5);
            return r.S.Max(s => s.Speed);
        }

        public struct Roll { public double Air, CompMax, SeatDv; }

        public static Roll Rollers(string terr, double v, SimTuning tun = null)
        {
            Ride r = Run(terr, -20, v, 200.0 / v, tun);
            var on = r.S.Where(s => s.X > 5 && s.X < 180).ToList();
            return new Roll
            {
                Air = on.Count(s => s.Airborne) / (double)Math.Max(1, on.Count),
                CompMax = on.Max(s => Math.Max(s.CompF, s.CompR)) / r.Tuning.SuspensionTravel,
                SeatDv = SeatDv(r.S),
            };
        }

        // ------------------------------------------------------------ water (design 4b)

        /// <summary>Speed through the 1-deep ford (x 30..55) over the speed on the same run without water, and whether it climbs out.</summary>
        public static (double ratio, double inFord, double exitX, bool deep) Ford(double v, SimTuning tun = null)
        {
            Ride r = Run("ford", 0.5, 0, 12, tun, Hold(v));
            Ride d = Run("flatsoil", 0.5, 0, 12, tun, Hold(v));
            var a = r.S.Where(s => s.X > 32 && s.X < 56).ToList();
            var b = d.S.Where(s => s.X > 32 && s.X < 56).ToList();
            double ratio = a.Count > 0 && b.Count > 0 ? a.Average(s => s.Speed) / b.Average(s => s.Speed) : double.NaN;
            return (ratio, a.Count > 0 ? a.Average(s => s.Speed) : double.NaN, r.S.Last().X, r.S.Any(s => s.InDeepWater));
        }

        /// <summary>Into the lake (shore x = 20) at speed v on full throttle: blocks of water crossed before dropping in.</summary>
        public static (double dist, double skimT, bool splash, bool deep) Skim(double v, SimTuning tun = null)
        {
            Ride r = Run("lake", -30, v, 6, tun, Hold(v));
            int i = r.S.FindIndex(s => s.X > 20 && s.Y < -0.5);
            double dist = i < 0 ? double.NaN : r.S[i].X - 20;
            return (dist, r.S.Count(s => s.Skimming) / 60.0, r.S.Any(s => s.SplashStrength > 0), r.S.Any(s => s.InDeepWater));
        }

        /// <summary>Riderless bike pushed into an 8-deep pond: sinks, lands on the bed, comes to rest.</summary>
        public static (bool rest, double tRest, double y, double minVy, bool deep) Sink(SimTuning tun = null)
        {
            Ride r = Run("pond", 5.5, 8, 25, tun, (t, s) => default);
            int i = r.S.FindIndex(s => s.AtRest);
            return (i >= 0 && r.S.Skip(i).All(s => s.AtRest), i >= 0 ? r.S[i].T : double.NaN, r.S.Last().Y, r.S.Min(s => s.Vy), r.S.Last().InDeepWater);
        }

        static string F(double v, int d = 2) => double.IsNaN(v) ? "NaN" : v.ToString("F" + d, CultureInfo.InvariantCulture);

        /// <summary>Prints every feel metric (before/after tables).</summary>
        public static void Report(SimTuning tun)
        {
            foreach (double v in new[] { 14.0, 28.0, 44.0 })
            {
                var b = RampBase(v, tun);
                Console.WriteLine($"ramp base @{v}: compF {F(100 * b.CompF, 0)}% (t {F(b.TF)}) compR {F(100 * b.CompR, 0)}% (t {F(b.TR)}) bottom-out {b.BottomOut} | seat dip {F(b.Dip)} recover {F(b.Recover)}s chassis dip {F(b.ChassisDip)} | seat dv {F(b.SeatDv)} max a {F(b.MaxSeatA / 22, 1)}g");
            }
            foreach (double v in new[] { 14.0, 28.0, 44.0 })
            {
                var a = Lip("ramp6", v, tun); var k = Lip("kicker6", v, tun);
                Console.WriteLine($"lip @{v}: ramp6 air {F(a.Air)}s apex {F(a.Apex - 6)} | kicker6 air {F(k.Air)}s apex {F(k.Apex - 6)} land x {F(k.LandX, 1)}");
            }
            foreach (double v in new[] { 28.0 })
            {
                var none = Lip("ramp6", v, tun);
                var lip = Preload(v, 5.0, tun); var mid = Preload(v, 2.0, tun); var flat = Preload(v, -6, tun);
                Console.WriteLine($"preload @{v}: none apex {F(none.Apex - 6)} air {F(none.Air)} | lip apex {F(lip.Apex - 6)} air {F(lip.Air)} | mid apex {F(mid.Apex - 6)} air {F(mid.Air)} | before ramp apex {F(flat.Apex - 6)} air {F(flat.Air)}");
            }
            double tn = FlatTop(false, tun), tb = FlatTop(true, tun), sn = SlopeSettle(false, tun), sb = SlopeSettle(true, tun);
            Console.WriteLine($"flat top {F(tn, 1)} / {F(tb, 1)} | 1:2 slope settle {F(sn, 1)} ({F(100 * sn / tn, 0)}%) / {F(sb, 1)} ({F(100 * sb / tb, 0)}%)");
            Console.WriteLine($"10-block 1:1 climb entered at 44: exit {F(ClimbExit(44, tun), 1)} b/s; at 28: {F(ClimbExit(28, tun), 1)} | 1:2 descent from 28 full throttle: max {F(Descent(tun), 1)}");
            foreach (double v in new[] { 14.0, 28.0, 44.0 })
            {
                var fo = Ford(v, tun);
                Console.WriteLine($"ford @{v}: speed in 1-deep ford {F(fo.inFord, 1)} = {F(100 * fo.ratio, 0)}% of dry, end x {F(fo.exitX, 1)}, deep flag {fo.deep}");
            }
            foreach (double v in new[] { 28.0, 44.0 })
            {
                var sk = Skim(v, tun);
                Console.WriteLine($"skim @{v}: {F(sk.dist, 1)} blocks of deep water, skimming {F(sk.skimT)}s, splash {sk.splash}, deep {sk.deep}");
            }
            var sk2 = Sink(tun);
            Console.WriteLine($"sink: rest {sk2.rest} at {F(sk2.tRest)}s, y {F(sk2.y)}, fastest fall {F(sk2.minVy)} b/s, InDeepWater {sk2.deep}");
            foreach (string rt in new[] { "rollers", "rollers2" })
                foreach (double v in new[] { 28.0, 44.0 })
                {
                    var q = Rollers(rt, v, tun);
                    Console.WriteLine($"{rt} @{v}: air {F(100 * q.Air, 1)}% comp max {F(100 * q.CompMax, 0)}% seat dv {F(q.SeatDv)}");
                }
        }
    }
}
