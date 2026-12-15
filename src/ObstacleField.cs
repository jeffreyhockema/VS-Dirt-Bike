using System;
using Vintagestory.API.Common;
using Vintagestory.API.MathTools;

namespace DirtBike
{
    /// <summary>
    /// Enumerates the blocks of a bike-shaped volume (oriented rectangle in plan x height range) with a 0..1
    /// overlap weight each. One instance per user, no allocation after construction. Used for the resistance
    /// model (<see cref="ObstacleField"/>) and for the server's break sweep (<see cref="ObstacleBreaker"/>).
    /// </summary>
    public sealed class FootprintScan
    {
        public const int MaxCells = 160;
        public int Count;
        public readonly int[] X = new int[MaxCells], Y = new int[MaxCells], Z = new int[MaxCells];
        public readonly float[] W = new float[MaxCells];

        /// <summary>
        /// Collects the cells overlapped by the rectangle u in [u0,u1] (along the heading from the centre),
        /// |w| &lt;= halfW (lateral), heights y0..y1. Cells with weight below <paramref name="minWeight"/> are dropped.
        /// </summary>
        public void Collect(double cx, double cz, double yaw, double u0, double u1, double halfW, double y0, double y1, float minWeight)
        {
            Count = 0;
            double hx = Math.Sin(yaw), hz = Math.Cos(yaw);
            double lx = hz, lz = -hx;
            // plan bounding box of the four corners
            double minX = double.MaxValue, maxX = double.MinValue, minZ = double.MaxValue, maxZ = double.MinValue;
            for (int i = 0; i < 4; i++)
            {
                double u = (i & 1) == 0 ? u0 : u1, w = (i & 2) == 0 ? -halfW : halfW;
                double px = cx + hx * u + lx * w, pz = cz + hz * u + lz * w;
                if (px < minX) minX = px; if (px > maxX) maxX = px;
                if (pz < minZ) minZ = pz; if (pz > maxZ) maxZ = pz;
            }
            int bx0 = (int)Math.Floor(minX), bx1 = (int)Math.Floor(maxX);
            int bz0 = (int)Math.Floor(minZ), bz1 = (int)Math.Floor(maxZ);
            int by0 = (int)Math.Floor(y0), by1 = (int)Math.Floor(y1);
            double e = 0.5 * (Math.Abs(hx) + Math.Abs(hz)); // half extent of a rotated cell on either axis
            for (int bx = bx0; bx <= bx1; bx++)
                for (int bz = bz0; bz <= bz1; bz++)
                {
                    double dx = bx + 0.5 - cx, dz = bz + 0.5 - cz;
                    double du = dx * hx + dz * hz, dw = dx * lx + dz * lz;
                    double ou = Math.Min(du + e, u1) - Math.Max(du - e, u0);
                    double ow = Math.Min(dw + e, halfW) - Math.Max(dw - e, -halfW);
                    if (ou <= 0 || ow <= 0) continue;
                    float wp = (float)(Math.Min(1.0, ou / 0.4) * Math.Min(1.0, ow / 0.4));
                    for (int by = by0; by <= by1; by++)
                    {
                        double oy = Math.Min(by + 1.0, y1) - Math.Max(by, y0);
                        if (oy <= 0) continue;
                        float w = wp * (float)Math.Min(1.0, oy / 0.4);
                        if (w < minWeight || Count >= MaxCells) continue;
                        X[Count] = bx; Y[Count] = by; Z[Count] = bz; W[Count] = w;
                        Count++;
                    }
                }
        }
    }

    /// <summary>
    /// The resistance side of the obstacle model: each sim tick, samples the blocks in the volume the bike is
    /// pushing through (about 0.6 wide x 1.8 long x 1.55 high, centred a little ahead in the direction of travel),
    /// sums per-class weights (<see cref="ObstacleClassifier"/>) and produces the three sim hooks
    /// (ObstacleResistance, ObstacleSpeedCap, ObstacleWobble) plus per-class densities for sounds and particles.
    /// Same code on whichever side simulates (rider client, server for riderless bikes), so both agree.
    /// Deterministic (pure function of block contents and the bike state), allocation free.
    /// </summary>
    public sealed class ObstacleField
    {
        /// <summary>Upper bound of the summed resistance (b/s², before FoliageDrag) so a crawl through is always possible.</summary>
        public const float MaxResistance = 40f;
        const float CapWeight = 0.3f;

        // ---- sim hook values of the last Update
        public float Resistance;
        public float SpeedCap = float.PositiveInfinity;
        public float Wobble;

        // ---- for effects
        /// <summary>Summed overlap weight per <see cref="ObstacleClass"/> (blocks).</summary>
        public readonly float[] Weight = new float[(int)ObstacleClass.Count];
        /// <summary>Foliage density: Leaves + Branchy + Bush weight plus a quarter of the Grass weight.</summary>
        public float Density;
        /// <summary>The heaviest foliage block in the volume (null when none), for sound / particle colour.</summary>
        public Block DominantBlock;
        public int DomX, DomY, DomZ;
        public ObstacleClass Dominant;

        readonly FootprintScan scan = new FootprintScan();
        readonly BlockPos pos = new BlockPos(0, 0, 0, 0);
        float prevBranchy, strikeCooldown, pendingStrike;

        public void Clear()
        {
            Resistance = 0; SpeedCap = float.PositiveInfinity; Wobble = 0; Density = 0;
            Array.Clear(Weight, 0, Weight.Length);
            DominantBlock = null; Dominant = ObstacleClass.None;
            prevBranchy = 0; pendingStrike = 0;
        }

        /// <summary>Branch-strike jolt strength (b/s) produced by the last updates, or 0. Consumed by reading.</summary>
        public float TakeStrike()
        {
            float s = pendingStrike;
            pendingStrike = 0;
            return s;
        }

        /// <param name="x">Bike centre (world), z likewise; y is the wheel line.</param>
        /// <param name="speed">Signed speed along the heading (b/s).</param>
        /// <param name="foliageDrag">The FoliageDrag config: overall scale of the resistance (0 = no resistance).</param>
        public void Update(IBlockAccessor ba, int dimension, double x, double y, double z, double yaw, float speed, float foliageDrag, float dt)
        {
            Array.Clear(Weight, 0, Weight.Length);
            DominantBlock = null; Dominant = ObstacleClass.None;
            Density = 0;
            if (strikeCooldown > 0) strikeCooldown -= dt;

            // the volume sits ahead of the centre in the direction of travel (the heading when almost stopped)
            bool reverse = speed < -0.5f;
            double u0 = reverse ? -1.1 : -0.7, u1 = reverse ? 0.7 : 1.1;
            scan.Collect(x, z, yaw, u0, u1, 0.3, y + 0.15, y + 1.7, 0.05f);
            pos.SetDimension(dimension);

            float domW = 0;
            for (int i = 0; i < scan.Count; i++)
            {
                pos.Set(scan.X[i], scan.Y[i], scan.Z[i]);
                Block b = ba.GetBlock(pos, BlockLayersAccess.MostSolid);
                if (b == null || b.Id == 0) continue;
                ObstacleClass c = ObstacleClassifier.Class(b, ba, pos);
                if (c == ObstacleClass.None || c == ObstacleClass.Hard) continue;
                float w = scan.W[i];
                Weight[(int)c] += w;
                if (c != ObstacleClass.Grass && c != ObstacleClass.Protected)
                {
                    float score = w * ObstacleClassifier.Params(c).Resist;
                    if (score > domW) { domW = score; DominantBlock = b; DomX = pos.X; DomY = pos.Y; DomZ = pos.Z; Dominant = c; }
                }
                else if (DominantBlock == null && c == ObstacleClass.Grass) { DominantBlock = b; DomX = pos.X; DomY = pos.Y; DomZ = pos.Z; Dominant = c; }
            }

            float res = 0, wob = 0, cap = float.PositiveInfinity;
            for (int k = 1; k < (int)ObstacleClass.Count; k++)
            {
                float w = Weight[k];
                if (w <= 0) continue;
                ref readonly ObstacleParams q = ref ObstacleClassifier.Params((ObstacleClass)k);
                res += q.Resist * w;
                wob += q.Wobble * w;
                if (q.Cap < cap && w >= CapWeight) cap = q.Cap;
            }
            Density = Weight[(int)ObstacleClass.Leaves] + Weight[(int)ObstacleClass.Branchy] + Weight[(int)ObstacleClass.Bush]
                + 0.25f * Weight[(int)ObstacleClass.Grass];
            Resistance = Math.Min(res, MaxResistance) * foliageDrag;
            Wobble = wob > 1f ? 1f : wob;
            SpeedCap = cap;

            // a branch strike: a branchy block newly entering the volume at speed (cooldown so a hedge is a few jolts, not a buzz)
            float bw = Weight[(int)ObstacleClass.Branchy];
            if (bw > 0.6f && prevBranchy < 0.35f && strikeCooldown <= 0 && Math.Abs(speed) > 5f)
            {
                pendingStrike = Math.Min(2.5f, 0.4f + 0.04f * Math.Abs(speed));
                strikeCooldown = 0.3f;
            }
            prevBranchy = bw;
        }
    }
}
