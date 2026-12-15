using System;
using DirtBike.Sim;

namespace SimHarness
{
    static class Mat
    {
        static SurfaceProps P(float grip, float drag, float sink, float rough, SurfaceKind k)
            => new SurfaceProps { Grip = grip, Drag = drag, Sink = sink, Roughness = rough, Kind = k };

        // design section 5
        public static readonly SurfaceProps Hard = P(1.05f, 0.2f, 0f, 0.2f, SurfaceKind.Hard);
        public static readonly SurfaceProps Soil = P(1.10f, 0.5f, 0.03f, 0.4f, SurfaceKind.Soil);
        public static readonly SurfaceProps Gravel = P(0.85f, 1.0f, 0.05f, 0.7f, SurfaceKind.Gravel);
        public static readonly SurfaceProps Sand = P(0.75f, 2.0f, 0.09f, 0.3f, SurfaceKind.Sand);
        public static readonly SurfaceProps Snow = P(0.50f, 2.4f, 0.12f, 0.2f, SurfaceKind.Snow);
        public static readonly SurfaceProps Ice = P(0.30f, 0.1f, 0f, 0.05f, SurfaceKind.Ice);
        public static readonly SurfaceProps Mud = P(0.60f, 2.2f, 0.10f, 0.5f, SurfaceKind.Mud);
        public static readonly SurfaceProps Wood = P(0.90f, 0.3f, 0f, 0.3f, SurfaceKind.Wood);
        public static readonly SurfaceProps Foliage = P(0.70f, 1.2f, 0.06f, 0.6f, SurfaceKind.Foliage);
        public static readonly SurfaceProps Water = P(0.55f, 3.0f, 0.05f, 0.1f, SurfaceKind.Water);

        public static readonly SurfaceProps[] All = { Hard, Soil, Gravel, Sand, Snow, Ice, Mud, Wood, Foliage };
    }

    /// <summary>
    /// Synthetic single-level voxel world: one solid column per (x, z) up to Floor(x, z), optional liquid, materials,
    /// unloaded regions. Translated by an integer offset (OffX, OffZ) to test far-from-origin behaviour.
    /// </summary>
    abstract class TestTerrain : ITerrain
    {
        public int OffX, OffZ;
        public long Queries;
        public string Name;
        public double ReachUp { get; set; } = DirtBike.Sim.Reach.Up;
        public double ReachDown => 5;
        public void BeginTick() { }

        /// <summary>Top of the solid column (relative coordinates).</summary>
        public abstract double Floor(int x, int z);
        public virtual SurfaceProps Material(int x, int z) => Mat.Soil;
        public virtual double Liquid(int x, int z) => double.NaN;
        public virtual bool IsLoaded(int x, int z) => true;
        public virtual double Ceiling(int x, int z) => double.PositiveInfinity;

        public ColumnInfo Column(int bx, int bz, double refY)
        {
            Queries++;
            int x = bx - OffX, z = bz - OffZ;
            var ci = new ColumnInfo { CeilingY = double.PositiveInfinity, LiquidY = double.NaN, Props = Mat.Hard };
            ci.Loaded = IsLoaded(x, z);
            if (!ci.Loaded) return ci;
            double f = Floor(x, z);
            double liq = Liquid(x, z);
            ci.CeilingY = Ceiling(x, z);
            if (f > refY + ReachUp) { ci.Wall = true; return ci; }
            if (f >= refY - ReachDown) { ci.HasFloor = true; ci.FloorY = f; ci.Props = Material(x, z); }
            // a liquid run from the floor up to liq (as VoxelTerrain: reported when the run reaches into the band)
            if (!double.IsNaN(liq) && liq > f && liq >= refY - ReachDown)
            {
                ci.LiquidY = liq;
                if (!ci.HasFloor) ci.Props = Mat.Water;
            }
            return ci;
        }

        /// <summary>True walkable top at world column (floor, or liquid surface when riding on water).</summary>
        public double TrueTop(double wx, double wz, bool water)
        {
            int x = (int)Math.Floor(wx) - OffX, z = (int)Math.Floor(wz) - OffZ;
            double f = Floor(x, z);
            double l = Liquid(x, z);
            if (water && !double.IsNaN(l) && l > f) return l;
            return f;
        }
    }

    sealed class FnTerrain : TestTerrain
    {
        readonly Func<int, int, double> floor;
        readonly Func<int, int, SurfaceProps> mat;
        readonly Func<int, int, double> liquid;
        readonly Func<int, int, bool> loaded;
        public FnTerrain(string name, Func<int, int, double> floor, Func<int, int, SurfaceProps> mat = null,
                         Func<int, int, double> liquid = null, Func<int, int, bool> loaded = null)
        {
            Name = name; this.floor = floor; this.mat = mat; this.liquid = liquid; this.loaded = loaded;
        }
        public override double Floor(int x, int z) => floor(x, z);
        public override SurfaceProps Material(int x, int z) => mat != null ? mat(x, z) : Mat.Soil;
        public override double Liquid(int x, int z) => liquid != null ? liquid(x, z) : double.NaN;
        public override bool IsLoaded(int x, int z) => loaded == null || loaded(x, z);
    }

    static class Terrains
    {
        public static TestTerrain Flat(SurfaceProps m) => new FnTerrain("flat", (x, z) => 0, (x, z) => m);
        public static TestTerrain Flat() => Flat(Mat.Hard);

        /// <summary>1:1 staircase up 30 then down 30, starting at x = 0.</summary>
        public static TestTerrain Stairs() => new FnTerrain("stairs", (x, z) => x < 0 ? 0 : x < 30 ? x + 1 : x < 60 ? 60 - x : 0);

        /// <summary>Value-noise hills, lattice 40, amplitude 12, quantised to whole (or half) blocks.</summary>
        public static TestTerrain Hills(bool half)
            => new FnTerrain(half ? "hills-half" : "hills", (x, z) => half ? Math.Round(2 * 12 * Noise(x, z)) / 2 : Math.Round(12 * Noise(x, z)));

        public static TestTerrain Washboard() => new FnTerrain("washboard", (x, z) => x >= 0 ? (x & 1) : 0);
        public static TestTerrain Bump() => new FnTerrain("bump", (x, z) => x == 20 ? 1 : 0);
        public static TestTerrain Pit() => new FnTerrain("pit", (x, z) => x == 20 ? -1 : 0);
        /// <summary>A wall (0.302: 4 high, taller than any momentum step; 3 blocks are climbable at speed now).</summary>
        public static TestTerrain Wall3() => new FnTerrain("wall", (x, z) => x >= 30 ? 4 : 0, (x, z) => Mat.Hard);
        /// <summary>Wall parallel to +x along z = 3 (for glancing hits), 4 high.</summary>
        public static TestTerrain SideWall() => new FnTerrain("sidewall", (x, z) => z >= 3 ? 4 : 0, (x, z) => Mat.Hard);
        /// <summary>Flat into a terrace of height h (blocks) at x = 30, flat on top (momentum climbing).</summary>
        public static TestTerrain Terrace(int h) => new FnTerrain("terrace" + h, (x, z) => x >= 30 ? h : 0, (x, z) => Mat.Soil);
        public static TestTerrain Cliff10() => new FnTerrain("cliff", (x, z) => x >= 20 ? -10 : 0);
        public static TestTerrain Gap3() => new FnTerrain("gap", (x, z) => x >= 20 && x < 23 ? -10 : 0);
        public static TestTerrain Strips() => new FnTerrain("strips", (x, z) => 0,
            (x, z) => Mat.All[(int)(((x < 0 ? 0 : x) / 25) % Mat.All.Length)]);
        /// <summary>Long uniform slope from x = 0: rise m per block, material m.</summary>
        public static TestTerrain Slope(string name, double rise, SurfaceProps m, SurfaceProps runUp)
            => new FnTerrain(name, (x, z) => x < 0 ? 0 : Math.Floor((x + 1) * rise + 1e-9), (x, z) => x < 0 ? runUp : m);
        public static TestTerrain Water() => new FnTerrain("water", (x, z) => x >= 20 && x < 80 ? -3 : 0, null,
            (x, z) => x >= 20 && x < 80 ? 0 : double.NaN);
        /// <summary>Ford: 1-deep water over a soil bed from x = 20 to 60, banks 1 block up on both sides.</summary>
        public static TestTerrain Ford() => new FnTerrain("ford", (x, z) => x >= 20 && x < 60 ? -1 : 0, (x, z) => Mat.Soil,
            (x, z) => x >= 20 && x < 60 ? 0 : double.NaN);
        /// <summary>Lake: 4-deep water from x = 20 to 140.</summary>
        public static TestTerrain Lake() => new FnTerrain("lake", (x, z) => x >= 20 && x < 140 ? -4 : 0, (x, z) => Mat.Soil,
            (x, z) => x >= 20 && x < 140 ? 0 : double.NaN);
        /// <summary>Pond 8 deep (deeper than the adapter's 5-block floor search) from x = 10 to 40.</summary>
        public static TestTerrain Pond() => new FnTerrain("pond", (x, z) => x >= 10 && x < 40 ? -8 : 0, (x, z) => Mat.Soil,
            (x, z) => x >= 10 && x < 40 ? 0 : double.NaN);
        public static TestTerrain Unloaded() => new FnTerrain("unloaded", (x, z) => 0, null, null, (x, z) => x < 80);

        // ---- deterministic value noise
        static double Hash(int x, int z)
        {
            unchecked
            {
                uint h = (uint)x * 374761393u + (uint)z * 668265263u + 1013904223u;
                h = (h ^ (h >> 13)) * 1274126177u;
                h ^= h >> 16;
                return (h & 0xFFFFFF) / (double)0x1000000;
            }
        }

        public static double Noise(int x, int z)
        {
            const double L = 40;
            double fx = x / L, fz = z / L;
            int ix = (int)Math.Floor(fx), iz = (int)Math.Floor(fz);
            double tx = fx - ix, tz = fz - iz;
            tx = tx * tx * (3 - 2 * tx); tz = tz * tz * (3 - 2 * tz);
            double a = Hash(ix, iz), b = Hash(ix + 1, iz), c = Hash(ix, iz + 1), d = Hash(ix + 1, iz + 1);
            return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * tz;
        }
    }
}
