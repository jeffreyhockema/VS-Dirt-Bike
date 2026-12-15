using System;
using System.Collections.Generic;
using System.Linq;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>Metrics of one ride on recorded terrain (definitions as in the headless server test).</summary>
    sealed class RideMetrics
    {
        public string Route; public double Commanded;
        public int Ticks;
        public double SeatRms, SeatP99, SeatMax;      // |seat accel|, b/s², on the ground away from landings
        public double JerkRms, JerkP99;                // |seat jerk|, b/s³, same ticks
        public double MaxDv;                          // largest single-tick seat velocity change, b/s, all ticks
        public double Airborne;                       // fraction of ticks
        public double DepthP99, DepthMax;             // wheel below the true block top, ground ticks
        public double StuckLongest;
        public double SpeedMedian, SpeedRatio, SettledRatio;   // SettledRatio: median only >= 2.5 s after a sharp turn / slow-down / wall (steady state)        // |Speed| median over clear stretches, / commanded
        public int WallHits; public double StuckTime; public bool Finite = true;
        public double SeatBelowGround;                // worst SeatY below the ground line under the centre
        public int Flights;                           // airborne stretches longer than 0.25 s (real jumps)
        public double HopShare;                       // share of airborne ticks in stretches of 0.25 s or less (hops)
        public double SeatLag;                        // p99 |SeatY - Y| on the ground
        public double Distance;

        public string Line(double g) => string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "seat a rms {0:0.00}g p99 {1:0.00}g max {2:0.00}g | dv max {3:0.00} | jerk p99 {4:0}g/s | air {5:0.0}% | depth p99 {6:0.00} max {7:0.00} | speed {8:0.0} ({9:0}%, settled {15:0}%) | walls {10} stuck {11:0.0}s (longest {16:0.0}s) | seat-y p99 {12:0.00} below-ground {13:0.00} | {14:0} blocks | jumps {17} hops {18:0}% of air",
            SeatRms / g, SeatP99 / g, SeatMax / g, MaxDv, JerkP99 / g, 100 * Airborne, DepthP99, DepthMax, SpeedMedian, 100 * SpeedRatio, WallHits, StuckTime, SeatLag, SeatBelowGround, Distance, 100 * SettledRatio, StuckLongest, Flights, 100 * HopShare);
    }

    /// <summary>Scripted rides on recorded real terrain: a terrain-aware autopilot follows a route like a rider would.</summary>
    static class RealRides
    {
        const double Dt = 1.0 / 60.0;
        public static bool DebugDepth = Environment.GetEnvironmentVariable("SIM_DEBUG_DEPTH") == "1";

        // ------------------------------------------------------------------ terrain analysis

        /// <summary>Centre of the least rough window (mostly dry land), like the server test's FlattestWindow.</summary>
        public static (int x, int z) Flattest(RecordedTerrain t, int half)
        {
            double best = double.MaxValue; (int, int) at = (t.MinX + t.SizeX / 2, t.MinZ + t.SizeZ / 2);
            for (int cx = t.MinX + half + 8; cx <= t.MinX + t.SizeX - half - 8; cx += 16)
                for (int cz = t.MinZ + half + 8; cz <= t.MinZ + t.SizeZ - half - 8; cz += 16)
                {
                    double rough = 0; int n = 0;
                    for (int x = cx - half; x < cx + half; x += 4)
                        for (int z = cz - half; z < cz + half; z += 4)
                        {
                            double h = t.SurfaceTop(x, z), hx = t.SurfaceTop(x + 1, z), hz = t.SurfaceTop(x, z + 1);
                            if (double.IsNaN(h) || double.IsNaN(hx) || double.IsNaN(hz)) { rough += 10; n++; continue; }
                            rough += Math.Abs(h - hx) + Math.Abs(h - hz); n++;
                        }
                    double score = rough / n;
                    if (score < best) { best = score; at = (cx, cz); }
                }
            return at;
        }

        /// <summary>Steepest hillside: window centre with the largest mean height drop over 24 blocks, and the downhill direction.</summary>
        public static (int x, int z, double yaw) Steepest(RecordedTerrain t)
        {
            double best = -1; (int, int, double) at = (t.MinX + t.SizeX / 2, t.MinZ + t.SizeZ / 2, 0);
            for (int cx = t.MinX + 40; cx <= t.MinX + t.SizeX - 40; cx += 8)
                for (int cz = t.MinZ + 40; cz <= t.MinZ + t.SizeZ - 40; cz += 8)
                {
                    double h0 = t.SurfaceTop(cx, cz);
                    if (double.IsNaN(h0)) continue;
                    for (int a = 0; a < 8; a++)
                    {
                        double yaw = a * Math.PI / 4, hx = Math.Sin(yaw), hz = Math.Cos(yaw);
                        double h1 = t.SurfaceTop((int)(cx + hx * 12), (int)(cz + hz * 12)), h2 = t.SurfaceTop((int)(cx - hx * 12), (int)(cz - hz * 12));
                        if (double.IsNaN(h1) || double.IsNaN(h2)) continue;
                        double drop = h2 - h1;
                        // a hillside the bike can actually ride: no step on the line taller than StepHeight
                        if (drop > best && Rideable(t, cx - hx * 12, cz - hz * 12, yaw, 24, 1.25)) { best = drop; at = (cx, cz, yaw); }
                    }
                }
            return at;
        }

        static bool Rideable(RecordedTerrain t, double x, double z, double yaw, int len, double step)
        {
            double hx = Math.Sin(yaw), hz = Math.Cos(yaw), prev = t.SurfaceTop((int)Math.Floor(x), (int)Math.Floor(z));
            for (int k = 1; k <= len; k++)
            {
                double h = t.SurfaceTop((int)Math.Floor(x + hx * k), (int)Math.Floor(z + hz * k));
                if (double.IsNaN(h) || Math.Abs(h - prev) > step) return false;
                prev = h;
            }
            return true;
        }

        /// <summary>How far (blocks, up to len) a bike could ride along a heading: steps up over 1.25 or a low ceiling stop it.</summary>
        public static double Passable(RecordedTerrain t, double x, double y, double z, double yaw, int len)
        {
            double hx = Math.Sin(yaw), hz = Math.Cos(yaw), h = y;
            for (int k = 1; k <= len; k++)
            {
                double px = x + hx * k, pz = z + hz * k;
                if (t.InsideSolid(px, h + 1.35, pz) || t.InsideSolid(px, h + 2.0, pz)) return k - 1;
                double top = t.TrueTopUnder(px, pz, h, 1.3);
                if (double.IsNaN(top)) return k - 1;
                if (top < h - 3) return k - 0.5;
                h = top;
            }
            return len;
        }

        // ------------------------------------------------------------------ routes

        public sealed class Route
        {
            public string Name, Terrain; public double X, Z, Yaw;
            /// <summary>Creates the (stateful) desired-heading function for one ride: (t, bike state) -> heading.</summary>
            public Func<Func<double, BikeState, double>> MakeHeading;
            public double Seconds;
            /// <summary>Set by the heading function while the route itself turns (waypoint switch): excluded from the speed metric.</summary>
            public double TurningUntil;
        }

        /// <summary>Waypoint follower: heads for points[i], switches to the next one within `reach` blocks.</summary>
        static Func<Func<double, BikeState, double>> Waypoints(Route r, (double x, double z)[] pts, double reach)
            => () =>
            {
                int i = 0;
                return (t, s) =>
                {
                    double dx = pts[i].x - s.X, dz = pts[i].z - s.Z;
                    if (dx * dx + dz * dz < reach * reach) { i = (i + 1) % pts.Length; r.TurningUntil = t + 2.5; dx = pts[i].x - s.X; dz = pts[i].z - s.Z; }
                    return Math.Atan2(dx, dz);
                };
            };

        public static List<Route> Routes()
        {
            var list = new List<Route>();
            var spawn = RecordedTerrain.Load("terrain_spawn");
            var (fx, fz) = Flattest(spawn, 60);
            // gentle area: straight chords through the window (a star of 8 chords, radius 52)
            {
                var r = new Route { Name = "gentle-straight", Terrain = "terrain_spawn", X = fx + 0.5, Z = fz + 0.5, Yaw = 0.7, Seconds = 45 };
                var pts = new (double, double)[8];
                for (int k = 0; k < 8; k++) { double a = 0.7 + k * (Math.PI + 0.55); pts[k] = (fx + 0.5 + 52 * Math.Sin(a), fz + 0.5 + 52 * Math.Cos(a)); }
                r.MakeHeading = Waypoints(r, pts, 8);
                list.Add(r);
            }
            // gentle area: long curves (lap of radius ~45 around the centre with a slow weave)
            list.Add(new Route { Name = "gentle-curves", Terrain = "terrain_spawn", X = fx + 45.5, Z = fz + 0.5, Yaw = 0, Seconds = 45,
                MakeHeading = () => (t, s) =>
                {
                    double dx = s.X - (fx + 0.5), dz = s.Z - (fz + 0.5), r = Math.Sqrt(dx * dx + dz * dz), th = Math.Atan2(dx, dz);
                    return th + Math.PI / 2 + Math.Max(-0.7, Math.Min(0.7, 0.04 * (r - 45))) + 0.25 * Math.Sin(t * 0.6);
                } });
            // steep hillside: down it, turn, up it, repeatedly
            {
                var (hx, hz, hyaw) = Steepest(spawn);
                double ex = hx + Math.Sin(hyaw) * 16, ez = hz + Math.Cos(hyaw) * 16, sx = hx - Math.Sin(hyaw) * 16, sz = hz - Math.Cos(hyaw) * 16;
                var r = new Route { Name = "hillside", Terrain = "terrain_spawn", X = sx + 0.5, Z = sz + 0.5, Yaw = hyaw, Seconds = 45 };
                r.MakeHeading = Waypoints(r, new[] { (ex + 0.5, ez + 0.5), (sx + 0.5, sz + 0.5) }, 4);
                list.Add(r);
            }
            // second region (another location of the same world): wander with long curves
            var r2 = RecordedTerrain.Load("terrain_region2");
            var (gx, gz) = Flattest(r2, 50);
            list.Add(new Route { Name = "region2-lap", Terrain = "terrain_region2", X = gx + 60.5, Z = gz + 0.5, Yaw = 0, Seconds = 45,
                MakeHeading = () => (t, s) =>
                {
                    double dx = s.X - (gx + 0.5), dz = s.Z - (gz + 0.5), r = Math.Sqrt(dx * dx + dz * dz), th = Math.Atan2(dx, dz);
                    return th + Math.PI / 2 + Math.Max(-0.7, Math.Min(0.7, 0.04 * (r - 60))) + 0.3 * Math.Sin(t * 0.45);
                } });
            return list;
        }

        // ------------------------------------------------------------------ ride + metrics

        public static RideMetrics RideRoute(Route route, double speed, SimTuning tuning, List<Sample> trace = null)
        {
            var terr = RecordedTerrain.Load(route.Terrain);
            var tun = tuning ?? Ride.NewTuning();
            var sim = new BikeSim(terr, tun);
            // SIM_ROUTE_SHIFT=d: start d blocks off (robustness runs over several starts; chaotic routes)
            double shift = double.TryParse(Environment.GetEnvironmentVariable("SIM_ROUTE_SHIFT"), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double sh) ? sh : 0;
            double sx0 = route.X + shift, sz0 = route.Z + 0.7 * shift;
            double y0 = terr.TrueTopUnder(sx0, sz0, 400, 0, true);
            sim.Reset(sx0, y0, sz0, (float)route.Yaw);
            bool boost = speed > 40;
            int n = (int)(route.Seconds / Dt);
            var S = new List<BikeState>(n); var E = new List<BikeEvents>(n); var In = new List<BikeInput>(n);
            double planned = route.Yaw, nextPlan = 0, stuckT = 0, escapeT = 0, stuckTime = 0, stuckRun = 0, stuckLongest = 0;
            var heading = route.MakeHeading();
            route.TurningUntil = 0;
            var turning = new List<bool>(n);
            for (int i = 0; i < n; i++)
            {
                double t = i * Dt;
                BikeState c = sim.Cur;
                var inp = new BikeInput { Forward = true, Sprint = boost };
                if (t >= nextPlan)
                {
                    nextPlan = t + 0.2;
                    double want = heading(t, c), best = double.NegativeInfinity;
                    for (int a = -6; a <= 6; a++)
                    {
                        double cand = want + a * 0.3;
                        double score = Passable(terr, c.X, c.Y, c.Z, cand, 14) - 0.8 * Math.Abs(a) - 0.5 * Math.Abs(BikeState.WrapPi(cand - c.Yaw));
                        if (score > best) { best = score; planned = cand; }
                    }
                }
                double err = BikeState.WrapPi(planned - c.Yaw);
                if (err > 0.06) inp.Left = true; else if (err < -0.06) inp.Right = true;
                if (Math.Abs(c.Speed) < 1 && t > 2 && escapeT <= 0)
                {
                    stuckT += Dt; stuckTime += Dt;
                    if (stuckT > 1.5) { escapeT = 1.2; stuckT = 0; }
                }
                else stuckT = 0;
                // an episode lasts until the bike rolls again (> 2 b/s), escapes included: the longest one says whether it
                // ever stayed trapped, the total mostly counts the autopilot's 1.5 s detection delay per wall contact
                if (t > 2 && Math.Abs(c.Speed) < 1) { stuckRun += Dt; if (stuckRun > stuckLongest) stuckLongest = stuckRun; }
                else if (Math.Abs(c.Speed) > 2) stuckRun = 0;
                if (escapeT > 0) { escapeT -= Dt; inp = new BikeInput { Backward = true, Right = true }; }
                sim.Tick((float)Dt, inp);
                S.Add(sim.Cur); E.Add(sim.Events); In.Add(inp); turning.Add(t < route.TurningUntil || Math.Abs(err) > 0.35 || escapeT > 0);
                if (trace != null) trace.Add(Capture(terr, sim));
                sim.ClearEvents();
            }
            var res = Metrics(route.Name, speed, terr, tun, S, E, In, turning, stuckTime);
            res.StuckLongest = stuckLongest;
            return res;
        }

        static Sample Capture(RecordedTerrain terr, BikeSim sim)
        {
            BikeState c = sim.Cur;
            return new Sample
            {
                T = 0, X = c.X, Y = c.Y, Z = c.Z, SeatY = c.SeatY, Pitch = c.Pitch, Speed = c.Speed,
                HSpeed = Math.Sqrt(c.VelX * c.VelX + c.VelZ * c.VelZ), Vy = c.VelY, CompF = c.CompFront, CompR = c.CompRear, Yaw = c.Yaw,
                OnGround = c.OnGround, Airborne = c.Airborne, LandImpact = sim.Events.LandImpact, WallImpact = sim.Events.WallImpact,
                RawTop = terr.TrueTopUnder(c.X, c.Z, c.Y, 1.3), G = 0.5 * (sim.GroundFront + sim.GroundRear), GF = sim.GroundFront, GR = sim.GroundRear,
                WheelF = c.WheelFrontY, WheelR = c.WheelRearY, H = sim.DebugSeatTarget, Lean = sim.DebugSeatNeed, Finite = SimHarness.Ride.IsFinite(c),
            };
        }

        static double Pct(List<double> v, double p) => v.Count == 0 ? 0 : v[Math.Min(v.Count - 1, (int)Math.Floor(p * (v.Count - 1)))];

        static RideMetrics Metrics(string name, double cmd, RecordedTerrain terr, SimTuning tun, List<BikeState> S, List<BikeEvents> E, List<BikeInput> In, List<bool> turning, double stuck)
        {
            var m = new RideMetrics { Route = name, Commanded = cmd, Ticks = S.Count, StuckTime = stuck };
            int n = S.Count, air = 0;
            double lastLand = -10, lastWall = -10;
            var acc = new List<double>(); var jerk = new List<double>(); var depth = new List<double>(); var lag = new List<double>(); var spd = new List<double>(); var settled = new List<double>(); double lastSharp = -10;
            for (int i = 0; i < n; i++)
            {
                BikeState s = S[i];
                if (!SimHarness.Ride.IsFinite(s)) m.Finite = false;
                if (s.Airborne) air++;
                double ti = i * Dt;
                if (i > 0) m.Distance += Math.Sqrt((s.X - S[i - 1].X) * (s.X - S[i - 1].X) + (s.Z - S[i - 1].Z) * (s.Z - S[i - 1].Z));
                if (E[i].WallImpact > 0) { if (ti - lastWall > 0.5) m.WallHits++; lastWall = ti; }
                if (E[i].LandImpact > 2) lastLand = ti;
                if (i > 0 && i < n - 1)
                {
                    double dv = Math.Abs(S[i + 1].SeatY - 2 * s.SeatY + S[i - 1].SeatY) * 60;
                    m.MaxDv = Math.Max(m.MaxDv, dv);
                    bool quiet = !s.Airborne && !S[i - 1].Airborne && !S[i + 1].Airborne && ti - lastLand > 0.4;
                    if (quiet)
                    {
                        acc.Add(dv * 60);
                        if (i < n - 2) jerk.Add(Math.Abs(S[i + 2].SeatY - 3 * S[i + 1].SeatY + 3 * s.SeatY - S[i - 1].SeatY) * 216000);
                    }
                }
                if (!s.Airborne)
                {
                    double cp = Math.Cos(s.Pitch), hx = Math.Sin(s.Yaw), hz = Math.Cos(s.Yaw);
                    for (int w = 0; w < 2; w++)
                    {
                        double arm = w == 0 ? tun.WheelFront : tun.WheelRear, wy = w == 0 ? s.WheelFrontY : s.WheelRearY;
                        double top = terr.TrueTopUnder(s.X + hx * arm * cp, s.Z + hz * arm * cp, wy, tun.StepHeight, s.Skimming);
                        if (!double.IsNaN(top)) { depth.Add(Math.Max(0, top - wy)); if (top - wy > 0.6 && DebugDepth) Console.WriteLine($"DEPTH t={ti:0.000} w={w} d={top - wy:0.00} x={s.X + hx * arm * cp:0.00} z={s.Z + hz * arm * cp:0.00} wy={wy:0.00} y={s.Y:0.00} spd={s.Speed:0.0} wall={E[i].WallImpact:0.0}"); }
                    }
                    lag.Add(Math.Abs(s.SeatY - s.Y));
                    double ground = terr.TrueTopUnder(s.X, s.Z, s.Y, 0.6, s.Skimming);
                    if (!double.IsNaN(ground)) m.SeatBelowGround = Math.Max(m.SeatBelowGround, ground - 0.6 - s.SeatY);
                }
                // speed on clear stretches: after 4 s, forward, no wall hit within 1 s, not stuck/escaping
                if (ti > 4 && In[i].Forward && ti - lastWall > 1 && !turning[i]) spd.Add(Math.Abs(s.Speed));
                if (i > 0 && (turning[i] || !In[i].Forward || Math.Abs(s.Speed) < 10 || ti - lastWall < 1
                    || Math.Abs(BikeState.WrapPi(s.Yaw - S[i - 1].Yaw)) / Dt > 0.5)) lastSharp = ti;
                if (ti > 4 && ti - lastSharp > 2.5) settled.Add(Math.Abs(s.Speed));
            }
            acc.Sort(); jerk.Sort(); depth.Sort(); lag.Sort(); spd.Sort();
            m.Airborne = air / (double)Math.Max(1, n);
            {
                int run = 0, hopTicks = 0;
                for (int i = 0; i <= n; i++)
                {
                    if (i < n && S[i].Airborne) { run++; continue; }
                    if (run > 0) { if (run * Dt > 0.25) m.Flights++; else hopTicks += run; }
                    run = 0;
                }
                m.HopShare = air > 0 ? hopTicks / (double)air : 0;
            }
            m.SeatRms = acc.Count > 0 ? Math.Sqrt(acc.Sum(v => v * v) / acc.Count) : 0;
            m.SeatP99 = Pct(acc, 0.99); m.SeatMax = acc.Count > 0 ? acc[acc.Count - 1] : 0;
            m.JerkRms = jerk.Count > 0 ? Math.Sqrt(jerk.Sum(v => v * v) / jerk.Count) : 0; m.JerkP99 = Pct(jerk, 0.99);
            m.DepthP99 = Pct(depth, 0.99); m.DepthMax = depth.Count > 0 ? depth[depth.Count - 1] : 0;
            m.SeatLag = Pct(lag, 0.99);
            m.SpeedMedian = Pct(spd, 0.5);
            double vmax = cmd > 40 ? tun.BoostMaxSpeed : tun.MaxSpeed;
            m.SpeedRatio = m.SpeedMedian / vmax;
            settled.Sort(); m.SettledRatio = settled.Count >= 60 ? Pct(settled, 0.5) / vmax : double.NaN;
            return m;
        }
    }
}
