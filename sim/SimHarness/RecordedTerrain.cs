using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>
    /// Real Vintage Story terrain recorded by the headless test mod (scratchpad testmod/TerrainDump.cs, format
    /// "DBT1"): per column the solid spans sampled at the column centre (leaves pass, as with RideThroughLeaves)
    /// with the surface material of each span's top block, and the liquid runs. Column() mirrors
    /// src/VoxelTerrain.Column (same span resolution, WallClearance 1.2, CeilingCap 12, rideable liquids), but with
    /// the whole column known, so it does not depend on the per-tick scan band. Outside the recorded region every
    /// column is "not loaded".
    /// </summary>
    sealed class RecordedTerrain : ITerrain
    {
        public const double WallClearance = 1.2;
        public const int CeilingCap = 12;
        const double MergeEps = 1e-4;
        const double Scale = 4096;

        public readonly string Name;
        public readonly int MinX, MinZ, SizeX, SizeZ, MapSizeY;
        public long Queries;
        public bool AllowWater = true;

        readonly int[] spanStart, liqStart;      // per column, index into the pools; -1 = unloaded
        readonly byte[] spanN, liqN;
        readonly double[] sB, sT; readonly ushort[] sP;
        readonly int[] lY0, lY1; readonly double[] lTop; readonly bool[] lRide;
        readonly SurfaceProps[] props;
        readonly SurfaceProps water;
        static readonly SurfaceProps Hard = new SurfaceProps { Grip = 1.05f, Drag = 0.2f, Sink = 0f, Roughness = 0.15f, Kind = SurfaceKind.Hard };

        /// <summary>2.3 is what the recorded checks were taken with (Validate uses it); rides use the mod's 0.302 reach.</summary>
        public double ReachUp { get; set; } = DirtBike.Sim.Reach.Up;
        public double ReachDown => 5.0;
        public void BeginTick() { }

        public static string Dir
        {
            get
            {
                string d = AppContext.BaseDirectory;
                for (int i = 0; i < 8 && d != null; i++)
                {
                    string c = Path.Combine(d, "terrain");
                    if (File.Exists(Path.Combine(c, "terrain_spawn.dbt"))) return c;
                    c = Path.Combine(d, "sim", "SimHarness", "terrain");
                    if (File.Exists(Path.Combine(c, "terrain_spawn.dbt"))) return c;
                    d = Path.GetDirectoryName(d.TrimEnd(Path.DirectorySeparatorChar));
                }
                return Path.Combine("sim", "SimHarness", "terrain");
            }
        }

        static readonly Dictionary<string, RecordedTerrain> loaded = new Dictionary<string, RecordedTerrain>();

        public static RecordedTerrain Load(string name)
        {
            if (loaded.TryGetValue(name, out var t)) return t;
            t = new RecordedTerrain(name, Path.Combine(Dir, name + ".dbt"));
            loaded[name] = t;
            return t;
        }

        RecordedTerrain(string name, string path)
        {
            Name = name;
            using var fs = File.OpenRead(path);
            using var gz = new GZipStream(fs, CompressionMode.Decompress);
            using var r = new BinaryReader(gz);
            if (r.ReadInt32() != 0x31544244) throw new InvalidDataException("not a DBT1 file: " + path);
            MinX = r.ReadInt32(); MinZ = r.ReadInt32(); SizeX = r.ReadInt32(); SizeZ = r.ReadInt32(); MapSizeY = r.ReadInt32();
            int np = r.ReadInt32();
            props = new SurfaceProps[np];
            for (int i = 0; i < np; i++) props[i] = ReadProps(r);
            water = ReadProps(r);
            int n = SizeX * SizeZ;
            spanStart = new int[n]; liqStart = new int[n]; spanN = new byte[n]; liqN = new byte[n];
            var b = new List<double>(); var tp = new List<double>(); var pp = new List<ushort>();
            var y0 = new List<int>(); var y1 = new List<int>(); var lt = new List<double>(); var lr = new List<bool>();
            for (int c = 0; c < n; c++)
            {
                byte ns = r.ReadByte();
                if (ns == 255) { spanStart[c] = -1; continue; }
                spanStart[c] = b.Count; spanN[c] = ns;
                for (int k = 0; k < ns; k++) { b.Add(r.ReadInt32() / Scale); tp.Add(r.ReadInt32() / Scale); pp.Add(r.ReadUInt16()); }
                byte nl = r.ReadByte();
                liqStart[c] = y0.Count; liqN[c] = nl;
                for (int k = 0; k < nl; k++) { y0.Add(r.ReadInt16()); y1.Add(r.ReadInt16()); lt.Add(r.ReadInt32() / Scale); lr.Add(r.ReadByte() != 0); }
            }
            sB = b.ToArray(); sT = tp.ToArray(); sP = pp.ToArray();
            lY0 = y0.ToArray(); lY1 = y1.ToArray(); lTop = lt.ToArray(); lRide = lr.ToArray();
        }

        static SurfaceProps ReadProps(BinaryReader r)
            => new SurfaceProps { Grip = r.ReadSingle(), Drag = r.ReadSingle(), Sink = r.ReadSingle(), Roughness = r.ReadSingle(), Kind = (SurfaceKind)r.ReadByte() };

        int Index(int bx, int bz)
        {
            int x = bx - MinX, z = bz - MinZ;
            if (x < 0 || z < 0 || x >= SizeX || z >= SizeZ) return -1;
            int c = z * SizeX + x;
            return spanStart[c] < 0 ? -1 : c;
        }

        public ColumnInfo Column(int bx, int bz, double refY)
        {
            Queries++;
            ColumnInfo info = default;
            info.CeilingY = double.PositiveInfinity;
            info.LiquidY = double.NaN;
            int c = Index(bx, bz);
            if (c < 0) { info.Props = Hard; return info; }
            info.Loaded = true;
            int s0 = spanStart[c], n = spanN[c];
            double h = refY + ReachUp, lowest = refY - ReachDown;
            int floorIdx = -1;
            bool wall = false;
            for (int i = 0; i < n; i++)
            {
                double bot = sB[s0 + i], top = sT[s0 + i];
                if (bot > h) break;
                if (top > h)
                {
                    if (bot < refY + WallClearance) wall = true;
                    break;
                }
                if (top >= lowest) floorIdx = i;
            }
            if (wall) { info.Wall = true; info.Props = Hard; return info; }
            double baseY = floorIdx >= 0 ? sT[s0 + floorIdx] : lowest;
            double ceil = double.PositiveInfinity;
            for (int i = floorIdx + 1; i < n; i++)
                if (sB[s0 + i] >= baseY - MergeEps) { ceil = sB[s0 + i]; break; }
            if (ceil > baseY + CeilingCap) ceil = double.PositiveInfinity;
            info.CeilingY = ceil;
            double liquidY = double.NaN;
            if (AllowWater)
            {
                int l0 = liqStart[c];
                for (int i = 0; i < liqN[c]; i++)
                {
                    int k = l0 + i;
                    if (!lRide[k] || lY0[k] > h || lTop[k] <= lowest) continue;
                    if (floorIdx >= 0 && lTop[k] <= baseY) continue;
                    if (lY0[k] >= ceil - MergeEps) continue;
                    if (double.IsNaN(liquidY) || lTop[k] > liquidY) liquidY = lTop[k];
                }
            }
            if (floorIdx >= 0) { info.HasFloor = true; info.FloorY = sT[s0 + floorIdx]; info.Props = props[sP[s0 + floorIdx]]; }
            else info.Props = Hard;
            if (!double.IsNaN(liquidY)) { info.LiquidY = liquidY; info.Props = water; }
            return info;
        }

        // ------------------------------------------------------------------ helpers for routes and metrics

        /// <summary>Highest solid top (or rideable liquid surface) in the column, NaN if unloaded / empty.</summary>
        public double SurfaceTop(int bx, int bz)
        {
            int c = Index(bx, bz);
            if (c < 0 || spanN[c] == 0) return double.NaN;
            double top = sT[spanStart[c] + spanN[c] - 1];
            for (int i = 0; i < liqN[c]; i++) { int k = liqStart[c] + i; if (lRide[k] && lTop[k] > top) top = lTop[k]; }
            return top;
        }

        /// <summary>True walkable top under (x, z): the highest span top at most maxAbove over y; a liquid surface counts
        /// only with liquid = true (2.1: the bike drives on the bed, it rides on the surface only while skimming).</summary>
        public double TrueTopUnder(double x, double z, double y, double maxAbove, bool liquid = false)
        {
            int c = Index((int)Math.Floor(x), (int)Math.Floor(z));
            if (c < 0) return double.NaN;
            double best = double.NaN;
            for (int i = 0; i < spanN[c]; i++)
            {
                double top = sT[spanStart[c] + i];
                if (top <= y + maxAbove && (double.IsNaN(best) || top > best)) best = top;
            }
            if (liquid)
                for (int i = 0; i < liqN[c]; i++)
                {
                    int k = liqStart[c] + i;
                    if (lRide[k] && lTop[k] <= y + maxAbove && (double.IsNaN(best) || lTop[k] > best)) best = lTop[k];
                }
            return best;
        }

        /// <summary>Is (x, y, z) inside a solid span?</summary>
        public bool InsideSolid(double x, double y, double z)
        {
            int c = Index((int)Math.Floor(x), (int)Math.Floor(z));
            if (c < 0) return false;
            for (int i = 0; i < spanN[c]; i++) { int k = spanStart[c] + i; if (y > sB[k] && y < sT[k]) return true; }
            return false;
        }

        /// <summary>Compares Column() with real VoxelTerrain answers recorded next to the dump. Returns (queries, mismatches, first lines).</summary>
        public (int n, int bad, int deepLiquid, string first) Validate(string checksPath)
        {
            int n = 0, bad = 0, deep = 0;
            double keepReach = ReachUp;
            ReachUp = 2.3;
            var sb = new System.Text.StringBuilder();
            foreach (string line in File.ReadLines(checksPath))
            {
                if (line.StartsWith("bx")) continue;
                string[] f = line.Split(',');
                int bx = int.Parse(f[0]), bz = int.Parse(f[1]);
                double refY = D(f[2]);
                bool L = f[3] == "1", W = f[4] == "1", F = f[5] == "1";
                double fy = D(f[6]), cy = D(f[7]), ly = D(f[8]);
                int kind = int.Parse(f[9]);
                ColumnInfo a = Column(bx, bz, refY);
                n++;
                bool okBase = a.Loaded == L && a.Wall == W && a.HasFloor == F && (!F || Same(a.FloorY, fy)) && Same(a.CeilingY, cy);
                bool ok = okBase && Same(a.LiquidY, ly) && (int)a.Props.Kind == kind;
                // adapter contract: a liquid run is only followed 32 blocks past the scanned band
                if (!ok && okBase && !double.IsNaN(a.LiquidY) && a.LiquidY > refY + 30) { deep++; continue; }
                if (!ok)
                {
                    bad++;
                    if (bad <= 5)
                        sb.AppendFormat(CultureInfo.InvariantCulture, "\n    ({0},{1} ref {2:0.000}) game: L{3} W{4} F{5}:{6:0.000} C{7:0.000} Q{8:0.000} k{9} | rec: L{10} W{11} F{12}:{13:0.000} C{14:0.000} Q{15:0.000} k{16}",
                            bx, bz, refY, L, W, F, fy, cy, ly, kind, a.Loaded, a.Wall, a.HasFloor, a.FloorY, a.CeilingY, a.LiquidY, (int)a.Props.Kind);
                }
            }
            ReachUp = keepReach;
            return (n, bad, deep, sb.ToString());
        }

        static double D(string s)
        {
            if (s == "NaN") return double.NaN;
            if (s == "∞" || s == "Infinity") return double.PositiveInfinity;
            if (s == "-∞" || s == "-Infinity") return double.NegativeInfinity;
            return double.Parse(s, CultureInfo.InvariantCulture);
        }

        static bool Same(double a, double b) => (double.IsNaN(a) && double.IsNaN(b)) || (double.IsPositiveInfinity(a) && double.IsPositiveInfinity(b)) || Math.Abs(a - b) < 1e-3;
    }
}
