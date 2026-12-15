using System;
using System.Collections.Generic;
using System.Linq;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>Round 3 acceptance tests: suspension / hill feel (design 2), water (4b), obstacle hooks.</summary>
    static partial class Tests
    {
        // ================================================================== F. suspension and hill feel

        static void F1_RampBase()
        {
            var b14 = Feel.RampBase(14); var b28 = Feel.RampBase(28); var b44 = Feel.RampBase(44);
            double m14 = Math.Max(b14.CompF, b14.CompR), m28 = Math.Max(b28.CompF, b28.CompR);
            // design: ~30-50 % at 14, ~70-90 % at 28 ("≈": +-5 points), bottom-out with the BottomOut event at 44;
            // front loads before rear
            bool order = b28.TF <= b28.TR && b44.TF <= b44.TR;
            bool pass = m14 >= 0.25 && m14 <= 0.55 && m28 >= 0.65 && m28 <= 0.95 && b44.BottomOut && order && b14.CompF < b28.CompF;
            Add("F1a", "ramp foot (flat -> 1:1 stair): compression front/rear @14/28/44", pass,
                $"@14 {F(100 * b14.CompF, 0)}/{F(100 * b14.CompR, 0)}%, @28 {F(100 * b28.CompF, 0)}/{F(100 * b28.CompR, 0)}%, @44 {F(100 * b44.CompF, 0)}/{F(100 * b44.CompR, 0)}% bottom-out {b44.BottomOut}; front first {order}",
                "30-50% / 70-90% (+-5) / bottom-out, front first");
            bool dip = b28.Dip >= 0.1 && b28.Dip <= 0.35 && b28.Recover <= 0.45 && b44.Dip <= 0.7 && b44.Recover <= 0.45;
            Add("F1b", "ramp foot: seat line dips with the shocks and recovers", dip,
                $"dip @14 {F(b14.Dip, 2)} @28 {F(b28.Dip, 2)} (recovers {F(b28.Recover, 2)}s) @44 {F(b44.Dip, 2)} ({F(b44.Recover, 2)}s)",
                "@28 0.1-0.35 in <=0.4s; @44 <=0.7 (bottomed)");
            double dv = Math.Max(b14.SeatDv, Math.Max(b28.SeatDv, b44.SeatDv));
            Add("F1c", "ramp foot: seat velocity step per 60 Hz tick", dv <= 2.0, $"max {F(dv, 2)} b/s", "<=2");
        }

        static void F2_Lip()
        {
            var a28 = Feel.Lip("ramp6", 28); var a44 = Feel.Lip("ramp6", 44); var a14 = Feel.Lip("ramp6", 14);
            var k28 = Feel.Lip("kicker6", 28);
            // 0.302 MX feel: the lip throws the bike (the rider soaks only small kicks), and the arc hangs at the top
            bool pass = a28.Flew && a28.Air >= 0.8 && a28.Air <= 1.5 && a28.Apex - 6 >= 1.5 && a44.Air > a28.Air + 0.4 && a14.Air > 0.15 && a14.Air < a28.Air;
            Add("F2", "6-block 1:1 ramp, flat top: pop at the lip", pass,
                $"air @14 {F(a14.Air, 2)}s, @28 {F(a28.Air, 2)}s (apex {F(a28.Apex - 6, 2)} over the top), @44 {F(a44.Air, 2)}s; kicker6 @28 {F(k28.Air, 2)}s",
                "@14 > 0.15 s, @28 0.8-1.5 s apex >= 1.5, more with speed");
        }

        static void F3_Preload()
        {
            var none = Feel.Lip("ramp6", 28); var lip = Feel.Preload(28, 5.0); var mid = Feel.Preload(28, 2.0);
            bool pass = lip.Apex > mid.Apex + 0.5 && mid.Apex > none.Apex + 0.5;
            Add("F3", "preload @28: release at the lip vs mid-ramp vs none (apex over the top)", pass,
                $"lip {F(lip.Apex - 6, 2)} ({F(lip.Air, 2)}s), mid {F(mid.Apex - 6, 2)} ({F(mid.Air, 2)}s), none {F(none.Apex - 6, 2)} ({F(none.Air, 2)}s)",
                "lip > mid > none");
        }

        static void F4_Climbs()
        {
            double tn = Feel.FlatTop(false), tb = Feel.FlatTop(true), sn = Feel.SlopeSettle(false), sb = Feel.SlopeSettle(true);
            double rn = sn / tn, rb = sb / tb;
            Add("F4a", "power-limited engine: long 1:2 slope at full throttle / boost settles at", rn >= 0.55 && rn <= 0.70 && rb >= 0.55 && rb <= 0.70,
                $"{F(sn, 1)} ({F(100 * rn, 0)}%) / {F(sb, 1)} ({F(100 * rb, 0)}%) of flat {F(tn, 1)} / {F(tb, 1)}", "55-70 % of flat top speed");
            double ex = Feel.ClimbExit(44), d = Feel.Descent();
            Add("F4b", "10-block 1:1 climb entered at 44: exit speed; 1:2 descent at full throttle", ex >= 20 && ex <= 30 && d > 29,
                $"exit {F(ex, 1)} b/s; descent reaches {F(d, 1)} b/s", "exit 20-30; descent > 28 (gains)");
            // engine load: pulling up the slope vs cruising flat at top speed
            Ride up = Feel.Run("slope12", -10, 28, 10, null, Feel.Hold(28));
            Ride fl = Feel.Run("flatsoil", 0.5, 28, 10, null, Feel.Hold(28));
            double lu = up.S.Where(s => s.X > 60 && !s.Airborne).Average(s => s.EngineLoad);
            double lf = fl.S.Where(s => s.T > 6).Average(s => s.EngineLoad);
            Add("F4c", "EngineLoad: 1:2 climb vs flat cruise at top speed", lu > 0.8 && lf < 0.35, $"{F(lu, 2)} vs {F(lf, 2)}", "climb > 0.8, cruise < 0.35");
        }

        static void F5_Rollers()
        {
            var res = new List<string>(); bool pass = true;
            foreach (double v in new[] { 28.0, 44.0 })
            {
                var q = Feel.Rollers("rollers", v);
                // 0.302: planted at cruising speed, short air over the rollers at boost
                pass &= q.Air < (v > 40 ? 0.10 : 0.01) && q.SeatDv <= 2.0;
                res.Add($"@{v}: air {F(100 * q.Air, 1)}% comp max {F(100 * q.CompMax, 0)}% seat dv {F(q.SeatDv, 2)}");
            }
            Add("F5", "1-block rollers (wavelength 6): planted @28, short air @44", pass, string.Join("; ", res), "air < 1 % @28, < 10 % @44, dv <= 2");
        }

        // ================================================================== M. momentum climbing (0.302)

        static (bool up, double depth, double vIn, double vOut, double topX) Terrace(int h, double v, SimTuning tun = null)
        {
            var r = new Ride(Terrains.Terrace(h), tun, 0.5, 0.5, Scenarios.East);
            r.WithSpeed(v);
            r.Rider = Feel.Hold(v);
            r.Run(Math.Max(3, 45.0 / Math.Max(4, v)));
            bool up = r.S.Any(s => s.X > 33 && s.Y > h - 0.6 && !s.Airborne);
            double depth = WheelDepth(r);
            double vIn = r.S.Where(s => s.X > 20 && s.X < 24).Select(s => s.HSpeed).DefaultIfEmpty(double.NaN).Average();
            int i = r.S.FindIndex(s => s.X > 34);
            double vOut = i < 0 ? double.NaN : r.S[i].HSpeed;
            return (up, depth, vIn, vOut, r.S.Max(s => s.X));
        }

        static void M1_MomentumSteps()
        {
            var a = Terrace(2, 6); var b = Terrace(2, 20); var c = Terrace(3, 28); var d = Terrace(4, 44); var e = Terrace(3, 10);
            bool pass = !a.up && a.topX < 31 && b.up && c.up && !d.up && d.topX < 31 && !e.up
                        && b.depth < 0.6 && c.depth < 0.6 && b.vOut < b.vIn && c.vOut < c.vIn;
            Add("M1", "momentum steps: 2 blocks @6 / @20, 3 blocks @10 / @28, 4 blocks @44", pass,
                $"2@6 up={a.up}; 2@20 up={b.up} depth {F(b.depth, 2)} speed {F(b.vIn, 1)}->{F(b.vOut, 1)}; 3@10 up={e.up}; 3@28 up={c.up} depth {F(c.depth, 2)} speed {F(c.vIn, 1)}->{F(c.vOut, 1)}; 4@44 up={d.up} (max x {F(d.topX, 1)})",
                "wall / climbs / wall / climbs / wall; depth < 0.6, climbs cost speed");
        }

        // ================================================================== A. hang time (0.302)

        static void A1_HangTime()
        {
            (double air, double h) Jump(SimTuning tun)
            {
                var r = new Ride(Terrains.Flat(), tun, 0.5, 0.5, Scenarios.East);
                r.Run(1.0);
                double y0 = r.S.Last().Y, start = r.T;
                r.Rider = (t, s) => new BikeInput { Jump = t >= start && t < start + 0.8 };
                r.Run(3);
                var f = Feel.FirstFlight(r.S, -100);
                return (f.Air, f.Apex - y0);
            }
            var noHang = new SimTuning { HangGravityScale = 1, FallGravityScale = 1 };
            var with = Jump(null); var without = Jump(noHang);
            // same apex height costs more air time with the hang (time near the apex at reduced gravity)
            double perHeight = with.air / Math.Sqrt(with.h), basePerHeight = without.air / Math.Sqrt(without.h);
            bool pass = perHeight > basePerHeight * 1.08;
            Add("A1", "hang time: full jump air time per sqrt(height) vs plain ballistic", pass,
                $"hang {F(with.air, 2)} s / {F(with.h, 2)} blocks, ballistic {F(without.air, 2)} s / {F(without.h, 2)} blocks: {F(100 * (perHeight / basePerHeight - 1), 0)}% longer per height",
                ">8% longer");
        }

        // ================================================================== W. water (design 4b)

        static void W1_Ford()
        {
            var f28 = Feel.Ford(28); var f14 = Feel.Ford(14);
            bool pass = f28.ratio >= 0.35 && f28.ratio <= 0.60 && f28.exitX > 70 && f14.exitX > 70 && !f28.deep;
            Add("W1", "1-deep ford: speed vs dry, drives out onto land", pass,
                $"@28 {F(f28.inFord, 1)} b/s = {F(100 * f28.ratio, 0)}% of dry, end x {F(f28.exitX, 0)}; @14 {F(100 * f14.ratio, 0)}%, end x {F(f14.exitX, 0)}; deep flag {f28.deep}",
                "35-60 %, exits (bank at x=60)");
        }

        static void W2_Skim()
        {
            var s44 = Feel.Skim(44); var s28 = Feel.Skim(28);
            bool pass = s44.dist >= 8 && s44.dist <= 18 && s28.dist >= 0 && s28.dist <= 4 && s44.splash && s44.deep;
            Add("W2", "skimming into a 4-deep lake: water crossed before dropping in @44 / @28", pass,
                $"@44 {F(s44.dist, 1)} blocks ({F(s44.skimT, 2)}s planing), @28 {F(s28.dist, 1)} blocks; splash {s44.splash}, InDeepWater after {s44.deep}",
                "8-18 / 0-4");
        }

        static void W3_Sink()
        {
            var s = Feel.Sink();
            bool pass = s.rest && Math.Abs(s.y - (-8)) < 0.15 && s.minVy > -8 && s.deep;
            Add("W3", "riderless bike into an 8-deep pond: sinks, rests on the bed", pass,
                $"AtRest {s.rest} at {F(s.tRest, 2)}s, y {F(s.y, 2)} (bed -8), fastest fall {F(s.minVy, 1)} b/s, InDeepWater {s.deep}",
                "AtRest on the bed, slowed fall");
        }

        // ================================================================== O. obstacle hooks

        static void O1_Obstacles()
        {
            Ride Base(Action<BikeSim, double> hook, double secs = 6)
            {
                var r = new Ride(Terrains.Flat(Mat.Soil), null, 0.5, 0.5, Scenarios.East);
                r.WithSpeed(28);
                var inner = Feel.Hold(28);
                r.Rider = (t, s) => { hook(r.Sim, t); return inner(t, s); };
                r.Run(secs);
                return r;
            }
            double MaxDrop(Ride r) { double m = 0; for (int i = 1; i < r.S.Count; i++) m = Math.Max(m, r.S[i - 1].Speed - r.S[i].Speed); return m; }
            Ride free = Base((s, t) => { });
            Ride res = Base((s, t) => s.ObstacleResistance = t > 1 && t < 3 ? 12 : 0);
            Ride cap = Base((s, t) => s.ObstacleSpeedCap = t > 1 && t < 4 ? 6 : float.PositiveInfinity);
            Ride wob = Base((s, t) => s.ObstacleWobble = t > 1 && t < 4 ? 1 : 0);
            Ride wob2 = Base((s, t) => s.ObstacleWobble = t > 1 && t < 4 ? 1 : 0);
            float jolt = 0; bool struck = false;
            Ride hit = Base((s, t) => { if (!struck && t >= 2) { s.ObstacleHit(10); struck = true; } });
            jolt = hit.S.Max(s => s.ObstacleJolt);
            double vFree = free.S.Where(s => s.T > 2.5 && s.T < 3).Average(s => s.Speed);
            double vRes = res.S.Where(s => s.T > 2.5 && s.T < 3).Average(s => s.Speed);
            double vCap = cap.S.Where(s => s.T > 3.2 && s.T < 4).Average(s => s.Speed);
            double capOsc = PeakToPeak(cap.S.Where(s => s.T > 3.2 && s.T < 4).Select(s => s.Speed));
            double yawDev = wob.S.Max(s => Math.Abs(BikeState.WrapPi(s.Yaw - Scenarios.East))) * 180 / Math.PI;
            bool same = wob.S.Count == wob2.S.Count && wob.S.Zip(wob2.S, (a, b) => a.X == b.X && a.Yaw == b.Yaw && a.Y == b.Y).All(x => x);
            double before = hit.S.First(s => s.T > 1.98).Speed, after = hit.S.First(s => s.T > 2.4).Speed;
            double recovered = res.S.Last().Speed;
            bool pass = vRes < vFree - 8 && MaxDrop(res) < 12 * Dt * 1.6 && vCap > 5 && vCap < 8 && capOsc < 0.5
                        && yawDev > 0.5 && yawDev < 15 && same && before - after > 7 && jolt == 10 && Math.Abs(recovered - free.S.Last().Speed) < 1;
            Add("O1", "obstacle hooks: resistance 12 / soft cap 6 / wobble 1 / hit 10 (flat @28)", pass,
                $"resist: {F(vFree, 1)} -> {F(vRes, 1)} b/s, max drop {F(MaxDrop(res), 3)}/tick; cap: {F(vCap, 2)} (p-p {F(capOsc, 2)}); wobble: yaw dev {F(yawDev, 1)}deg, repeatable {same}; hit: {F(before, 1)} -> {F(after, 1)}, jolt event {F(jolt, 1)}",
                "smooth, deterministic, bounded");
        }
    }
}
