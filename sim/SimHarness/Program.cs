using System;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;
using System.Linq;
using System.Collections.Generic;
using DirtBike.Sim;

namespace SimHarness
{
    static class Program
    {
        static int Main(string[] args)
        {
            Thread.CurrentThread.CurrentCulture = CultureInfo.InvariantCulture;
            string vehicleName = "dirtbike";
            int vi = Array.IndexOf(args, "--vehicle");
            if (vi >= 0 && vi + 1 < args.Length)
            {
                string vname = args[vi + 1];
                vehicleName = vname;
                Vehicles.Make(vname); // fail early on a bad name / key
                Ride.NewTuning = () => Vehicles.Make(vname);
                Console.WriteLine("vehicle: " + vname);
                args = args.Take(vi).Concat(args.Skip(vi + 2)).ToArray();
            }
            if (args.Length >= 1 && args[0] == "--vehicles") { Vehicles.Report(args); return 0; }
            if (args.Length >= 2 && args[0] == "--engine-trace")
            {
                int si = Array.IndexOf(args, "--scenario");
                return EngineTrace.Run(vehicleName, args[1], si >= 0 && si + 1 < args.Length ? args[si + 1] : "lap");
            }
            if (args.Length >= 1 && args[0] == "--camera") return CameraCheck.Run(args);
            if (args.Length >= 2 && args[0] == "--trace")
            {
                string outPath = null;
                double secs = -1; string rider = null; double startX = double.NaN, startY = double.NaN;
                for (int i = 2; i < args.Length - 1; i++)
                {
                    if (args[i] == "--out") outPath = args[i + 1];
                    if (args[i] == "--seconds") secs = double.Parse(args[i + 1], CultureInfo.InvariantCulture);
                    if (args[i] == "--rider") rider = args[i + 1];
                    if (args[i] == "--x") startX = double.Parse(args[i + 1], CultureInfo.InvariantCulture);
                    if (args[i] == "--y") startY = double.Parse(args[i + 1], CultureInfo.InvariantCulture);
                }
                return Trace(args[1], outPath, secs, rider, startX, startY);
            }
            if (args.Length >= 3 && args[0] == "--profile")
            {
                // --profile <terrain> <speed> [s0 s1 [yref [x z yaw]]]: H and G along the heading through (x, z),
                // s = distance along the heading, reference height yref (default: floor under the point)
                TestTerrain ter = Scenarios.TerrainByName(args[1]);
                double sp = double.Parse(args[2], CultureInfo.InvariantCulture);
                double P(int i, double d) => args.Length > i ? double.Parse(args[i], CultureInfo.InvariantCulture) : d;
                double x0 = P(3, -8), x1 = P(4, 8), yr = P(5, double.NaN), bx = P(6, 0), bz = P(7, 0.5), yawp = P(8, 90) * Math.PI / 180;
                double hx = Math.Sin(yawp), hz = Math.Cos(yawp);
                var surf = new Surface(ter, new SimTuning());
                Console.WriteLine("s,top,H,G,slope");
                for (double s = x0; s <= x1 + 1e-9; s += 0.125)
                {
                    double px = bx + hx * s, pz = bz + hz * s;
                    double top = ter.Floor((int)Math.Floor(px), (int)Math.Floor(pz));
                    double yref = double.IsNaN(yr) ? top : yr;
                    surf.SetReference(px, pz, yref, hx, hz);
                    double h = surf.H(px, pz);
                    surf.Wheels(px, pz, hx, hz, sp, 0, 0, 0.0001, out double ga, out _, out double ma, out _);
                    Console.WriteLine($"{s:F3},{top:F2},{h:F4},{ga:F4},{ma:F3}");
                }
                return 0;
            }
            if (args.Length >= 4 && args[0] == "--peek")
            {
                // --peek <terrain> <x> <z> [r]: surface tops (and span count) around a world column
                var rt = RecordedTerrain.Load(args[1]);
                int px = int.Parse(args[2]), pz = int.Parse(args[3]), rr = args.Length > 4 ? int.Parse(args[4]) : 6;
                for (int z = pz + rr; z >= pz - rr; z--)
                {
                    var sbp = new StringBuilder($"{z,7}: ");
                    for (int x = px - rr; x <= px + rr; x++) { double tp = rt.SurfaceTop(x, z); sbp.Append(double.IsNaN(tp) ? "   . " : tp.ToString("000.0").Substring(1) + " "); }
                    Console.WriteLine(sbp.ToString());
                }
                return 0;
            }
            if (args.Length >= 1 && args[0] == "--real")
            {
                // --real [--set Tunable=value]...: recorded-terrain validation + every route at 28 and 44 b/s
                var tun = Ride.NewTuning();
                for (int i = 1; i < args.Length - 1; i++)
                    if (args[i] == "--set") { string[] kv = args[i + 1].Split('='); var f = typeof(SimTuning).GetField(kv[0]); f.SetValue(tun, Convert.ChangeType(kv[1], f.FieldType, CultureInfo.InvariantCulture)); }
                foreach (string tn in new[] { "terrain_spawn", "terrain_region2" })
                {
                    var rt = RecordedTerrain.Load(tn);
                    var v = rt.Validate(System.IO.Path.Combine(RecordedTerrain.Dir, tn + "_checks.csv"));
                    Console.WriteLine($"{tn}: {rt.SizeX}x{rt.SizeZ} at {rt.MinX},{rt.MinZ}; validation {v.n} queries, {v.bad} mismatches, {v.deepLiquid} deep-liquid{v.first}");
                }
                foreach (var route in RealRides.Routes())
                    foreach (double sp in new[] { 28.0, 44.0 })
                    {
                        var m = RealRides.RideRoute(route, sp, tun);
                        Console.WriteLine($"{route.Name,-16} @{sp}: {m.Line(tun.Gravity)}");
                    }
                return 0;
            }
            if (args.Length >= 1 && args[0] == "--feel")
            {
                // --feel [--set Tunable=value]...: round 3 ramp / lip / preload / climb / roller metrics
                var tun = Ride.NewTuning();
                for (int i = 1; i < args.Length - 1; i++)
                    if (args[i] == "--set") { string[] kv = args[i + 1].Split('='); var f = typeof(SimTuning).GetField(kv[0]); f.SetValue(tun, Convert.ChangeType(kv[1], f.FieldType, CultureInfo.InvariantCulture)); }
                Feel.Report(tun);
                return 0;
            }
            if (args.Length >= 1 && args[0] == "--bench")
            {
                var tun = Ride.NewTuning();
                for (int i = 1; i < args.Length - 1; i++)
                    if (args[i] == "--set") { string[] kv = args[i + 1].Split('='); var f = typeof(SimTuning).GetField(kv[0]); f.SetValue(tun, Convert.ChangeType(kv[1], f.FieldType, CultureInfo.InvariantCulture)); }
                Ride r = Scenarios.Make("hills@44", tun); r.Record = false; r.Rider = Ride.Cruise(44, Ride.Weave);
                r.Run(20);
                var sw = System.Diagnostics.Stopwatch.StartNew(); long q0 = r.Terrain.Queries; int n = 20000; double tt = r.T;
                for (int k = 0; k < n; k++) { r.Sim.Tick(1f / 60f, r.Rider(tt, r.Sim.Cur)); tt += 1.0 / 60; }
                Console.WriteLine($"{sw.Elapsed.TotalMilliseconds * 1000 / n:F1} us/tick, {(r.Terrain.Queries - q0) / (double)n:F0} queries/tick");
                return 0;
            }
            if (args.Length >= 1 && args[0] == "--help")
            {
                Console.WriteLine("SimHarness                     run all acceptance tests (exit code 1 on any failure)");
                Console.WriteLine("SimHarness --quick                     same, long run shortened to 4 min");
                Console.WriteLine("SimHarness --trace <scenario> [--seconds s] [--out file.csv] [--rider full|boost|none|weave] [--x x0] [--y y0] [--set Tunable=value]...");
                Console.WriteLine("SimHarness --profile <terrain> <speed> [s0 s1 [yref [x z yawDeg]]]   H and G along a line");
                Console.WriteLine("SimHarness --bench [--set Tunable=value]...   us/tick boosting over hills");
                Console.WriteLine("  scenario = <terrain>@<speed>, terrain one of: " + string.Join(", ", Scenarios.Suite) + ", sidewall, soil45, snow45, ice30, step, stepdown");
                Console.WriteLine("  CSV columns: t,x,y,z,seatY,pitch,lean,speed,vy,compF,compR,onGround,rawTop,H,G,gF,gR,wall,land,air,yaw,wheelF,wheelR,topF,topR,bottomOut,engineLoad,skim,deep,splash");
                Console.WriteLine("  feel scenarios: ramp6@v / kicker6@v / climb10@v / slope12@v / rollers@v / soil45@v (--x -30 for a run-up), ford, lake, pond");
                Console.WriteLine("SimHarness --vehicles   side-by-side comparison of dirtbike / enduro / atv (entity json profiles)");
                Console.WriteLine("  --vehicle <name> anywhere: every ride uses that vehicle's profile (--set values override it)");
                Console.WriteLine("SimHarness --engine-trace <out.csv> [--vehicle name] [--scenario name]   engine sound mix over a scripted ride (+ out.csv.json events);");
                Console.WriteLine("    scenarios: " + string.Join(", ", EngineTrace.ScenarioNames) + " (default lap);");
                Console.WriteLine("  python tools/gen_sounds.py --preview out.csv out.ogg   renders it to audio");
                Console.WriteLine("SimHarness --feel [--set Tunable=value]...   ramp / lip / preload / climb / roller / water metrics (round 3)");
                return 0;
            }
            return Tests.RunAll(args.Length >= 1 && args[0] == "--quick");
        }

        static int Trace(string scenario, string outPath, double secs, string rider, double startX, double startY)
        {
            var tun = Ride.NewTuning();
            for (int i = 2; i < Environment.GetCommandLineArgs().Length - 1; i++)
            {
                string[] a = Environment.GetCommandLineArgs();
                if (a[i] != "--set") continue;
                string[] kv = a[i + 1].Split('=');
                var f = typeof(SimTuning).GetField(kv[0]);
                if (f == null) { Console.Error.WriteLine("unknown tunable " + kv[0]); return 2; }
                f.SetValue(tun, Convert.ChangeType(kv[1], f.FieldType, CultureInfo.InvariantCulture));
            }
            if (scenario.StartsWith("real:"))
            {
                // real:<route>@<speed>
                string[] rp = scenario.Substring(5).Split('@');
                var route = RealRides.Routes().First(q => q.Name == rp[0]);
                var tr = new List<Sample>();
                double spd = rp.Length > 1 ? double.Parse(rp[1], CultureInfo.InvariantCulture) : 28;
                if (secs > 0) route.Seconds = secs;
                RealRides.RideRoute(route, spd, tun, tr);
                var sbr = new StringBuilder();
                sbr.AppendLine("t,x,y,z,seatY,pitch,lean,speed,vy,compF,compR,onGround,rawTop,H,G,gF,gR,wall,land,air,yaw");
                for (int k = 0; k < tr.Count; k++)
                {
                    Sample s = tr[k];
                    sbr.AppendLine(string.Join(",", new object[] { k / 60.0, s.X, s.Y, s.Z, s.SeatY, s.Pitch, s.Lean, s.Speed, s.Vy, s.CompF, s.CompR, s.OnGround ? 1 : 0, s.RawTop, s.H, s.G, s.GF, s.GR, s.WallImpact, s.LandImpact, s.Airborne ? 1 : 0, s.Yaw }
                        .Select(o => Convert.ToString(o, CultureInfo.InvariantCulture))));
                }
                if (outPath != null) File.WriteAllText(outPath, sbr.ToString()); else Console.Write(sbr.ToString());
                return 0;
            }
            Ride r = Scenarios.Make(scenario, tun, startX, startY);
            if (rider == "full") r.Rider = (t, s) => new BikeInput { Forward = true };
            if (rider == "boost") r.Rider = (t, s) => new BikeInput { Forward = true, Sprint = true };
            if (rider == "none") r.Rider = (t, s) => default;
            if (rider == "weave") r.Rider = Ride.Cruise(scenario.Contains("@") ? double.Parse(scenario.Split('@')[1], CultureInfo.InvariantCulture) : 28, Ride.Weave);
            string terr = scenario.Split('@')[0];
            double speed = scenario.Contains('@') ? double.Parse(scenario.Split('@')[1], CultureInfo.InvariantCulture) : 28;
            r.Run(secs > 0 ? secs : Scenarios.Duration(terr, speed));
            var sb = new StringBuilder();
            sb.AppendLine("t,x,y,z,seatY,pitch,lean,speed,vy,compF,compR,onGround,rawTop,H,G,gF,gR,wall,land,air,yaw,wheelF,wheelR,topF,topR,bottomOut,engineLoad,skim,deep,splash");
            foreach (Sample s in r.S)
            {
                sb.Append(s.T.ToString("F4")).Append(',').Append(s.X.ToString("F4")).Append(',').Append(s.Y.ToString("F4")).Append(',')
                  .Append(s.Z.ToString("F4")).Append(',').Append(s.SeatY.ToString("F4")).Append(',').Append(s.Pitch.ToString("F4")).Append(',')
                  .Append(s.Lean.ToString("F4")).Append(',').Append(s.Speed.ToString("F3")).Append(',').Append(s.Vy.ToString("F3")).Append(',')
                  .Append(s.CompF.ToString("F4")).Append(',').Append(s.CompR.ToString("F4")).Append(',').Append(s.OnGround ? 1 : 0).Append(',')
                  .Append(s.RawTop.ToString("F3")).Append(',').Append(s.H.ToString("F4")).Append(',').Append(s.G.ToString("F4")).Append(',').Append(s.GF.ToString("F4")).Append(',').Append(s.GR.ToString("F4")).Append(',').Append(s.WallImpact.ToString("F2")).Append(',').Append(s.LandImpact.ToString("F2")).Append(',').Append(s.Airborne ? 1 : 0).Append(',').Append(s.Yaw.ToString("F4"))
                  .Append(',').Append(s.WheelF.ToString("F4")).Append(',').Append(s.WheelR.ToString("F4")).Append(',').Append(s.TopF.ToString("F3")).Append(',').Append(s.TopR.ToString("F3"))
                  .Append(',').Append(s.BottomOut.ToString("F2")).Append(',').Append(s.EngineLoad.ToString("F3")).Append(',').Append(s.Skimming ? 1 : 0).Append(',').Append(s.InDeepWater ? 1 : 0).Append(',').Append(s.SplashStrength.ToString("F2")).AppendLine();
            }
            if (outPath != null) File.WriteAllText(outPath, sb.ToString());
            else Console.Write(sb.ToString());
            return 0;
        }
    }
}
