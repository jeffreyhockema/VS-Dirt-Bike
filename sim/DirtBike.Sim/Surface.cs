using System;

namespace DirtBike.Sim
{
    /// <summary>
    /// The ground as the tyres see it (design 3.2 - 3.4).
    ///
    /// Coordinates are LOCAL: x/z relative to the integer block origin (OriginX, OriginZ), y is world y. The sim
    /// keeps its position in this frame so that all math is identical at x=0 and at x=511873 (bit for bit).
    ///
    ///  * Node   per column: refY + f(floor - refY) (design 3.2: walls / tall steps contribute nothing, drops are
    ///           capped). refY is NOT the bike's own height but comes from a classification chain walked outwards
    ///           along the travel line from the bike (3 parallel chains): each column is judged against the
    ///           reachable height of the column before it. A staircase is a slope to any distance, a wall stays a
    ///           wall, and there is no feedback from the bike's pitch / heave into the ground shape.
    ///  * H(q)   smooth "dirt" heightfield: quadratic B-spline (C1) over the 3x3 nodes around q.
    ///  * E(q)   exact (mapped) block top of the column containing q; Ed = E as felt by a real tyre of radius R0
    ///           (used below ExactBlendSpeed, fully at standstill so a parked bike sits on block tops).
    ///  * Guard  exact top - SurfaceTolerance, falling off at 45° (equals H on a 1:1 staircase): the wheels never
    ///           sink deeper into blocks than the tolerance.
    ///  * G      the big-wheel filter, evaluated along the TRAVEL line (velocity direction) on a world-locked
    ///           sample grid: profile P = max(lerp(H, Ed, lowSpeedBlend), Guard), then a morphological closing with
    ///           a parabola of radius rc = v²/RideSmoothness (fills valleys, rounds concave corners: the suspension
    ///           pushes) followed by an opening with radius ro = v²/(g·GroundAdhesion·ConvexFollowFactor) (rounds
    ///           crests / step-downs so the bike can follow them). Exact O(n) parabolic morphology. Curvature is
    ///           bounded both ways and planar slopes are left exactly where they are. (The design's single dilation
    ///           would float the bike R·m²/2 above any slope of gradient m and leaves concave kinks; a closing
    ///           alone turns every rise into a kicker with a sharp lip.) A slightly looser guard is applied last.
    /// </summary>
    public sealed class Surface
    {
        readonly SimTuning t;
        public ITerrain Terrain;
        public int OriginX, OriginZ;
        /// <summary>Local point the big-wheel sample grid is locked to (moved along with ShiftOrigin).</summary>
        public double GridAnchorX, GridAnchorZ;
        /// <summary>Extra distance along the line at which Wheels also evaluates both wheels (LookA/LookB): rider anticipation.</summary>
        public double Lookahead;
        public double LookA, LookB;
        /// <summary>Extra distance ahead (blocks) the profile must cover (for RequiredUpAccel).</summary>
        public double AheadSpan;
        double phi;
        bool onLine;
        /// <summary>Diagnostics: ITerrain.Column calls made through this surface since construction.</summary>
        public long ColumnQueries;
        /// <summary>
        /// Water (round 3): the floor of a column with liquid is its BED (the wheels drive on it, the water above is
        /// depth that drags). Only while the bike skims (set by BikeSim before SetReference) the liquid surface is the
        /// floor instead.
        /// </summary>
        public bool Skim;

        // ---- reference line for the node mapping (set once per substep)
        double refPx, refPz, refY0, refHx, refHz;

        // ---- per-reference column cache (open addressing, generation stamped, no allocations after construction)
        const int CacheBits = 9, CacheSize = 1 << CacheBits, CacheMask = CacheSize - 1;
        readonly int[] cX = new int[CacheSize], cZ = new int[CacheSize], cGen = new int[CacheSize];
        readonly double[] cNode = new double[CacheSize];
        readonly bool[] cWater = new bool[CacheSize];
        readonly double[] cDepth = new double[CacheSize];
        readonly SurfaceProps[] cProps = new SurfaceProps[CacheSize];
        readonly ColumnInfo[] cInfo = new ColumnInfo[CacheSize];
        int gen = 1;

        // ---- profile buffers
        const int MaxSamples = 400;
        readonly double[] prof = new double[MaxSamples];
        readonly double[] dil = new double[MaxSamples], gs = new double[MaxSamples], gfin = new double[MaxSamples], pcopy = new double[MaxSamples];

        public Surface(ITerrain terrain, SimTuning tuning)
        {
            Terrain = terrain;
            t = tuning;
        }

        // Steps the collision admits (up to StepHeight) are fully supported by the surface; taller columns fade out
        // over the next StepFade blocks (continuous in the reference height) and count as walls beyond. (Round 1 used
        // StepHeight - 0.2: a 1.05..1.25 step was climbable but only partly "seen", wheels sank up to ~1 block.)
        double U0 => StepHeight > 0 ? StepHeight : t.StepHeight;

        /// <summary>
        /// Step height in force (blocks), set by BikeSim every substep: SimTuning.StepHeight at low speed, growing
        /// towards MomentumStepHeight with speed. 0 = SimTuning.StepHeight. Used by the classification (a taller
        /// column is a wall) and by Blocks, so the ground shape and the collision always agree.
        /// </summary>
        public double StepHeight;

        /// <summary>Largest vertical acceleration (blocks/s²) crests are rounded to at horizontal speed v: gravity times
        /// ConvexFollowFactor (the shocks unload but the wheels stay down), rising to CrestReleaseFactor above
        /// CrestReleaseSpeed so that fast crests release the bike into short air.</summary>
        public double ConvexAccel(double speed)
        {
            double f = t.ConvexFollowFactor;
            double v0 = t.CrestReleaseSpeed, v1 = Math.Max(v0 + 1, t.BoostMaxSpeed);
            if (t.CrestReleaseFactor > 1 && speed > v0)
            {
                double e = Math.Min(1, (speed - v0) / (v1 - v0));
                f *= 1 + (t.CrestReleaseFactor - 1) * e * e * (3 - 2 * e);
            }
            return Math.Min(t.RideSmoothness, t.Gravity * f);
        }

        /// <summary>Moves the local origin by whole blocks (the cache is keyed by local column, so drop it).</summary>
        public void ShiftOrigin(int dx, int dz)
        {
            OriginX += dx; OriginZ += dz;
            // the reference line lives in local coordinates too; the chain arrays are relative distances and stay valid
            refPx -= dx; refPz -= dz;
            NewRawGeneration();
            GridAnchorX -= dx; GridAnchorZ -= dz;
            gen++;
            if (gen == int.MaxValue) { Array.Clear(cGen, 0, CacheSize); gen = 1; }
        }

        /// <summary>
        /// Sets the travel line (point p, unit direction h) and the bike reference height y0 for the next queries.
        /// Clears the per-reference cache; the classification chains are walked lazily on the first query.
        /// </summary>
        public void SetReference(double px, double pz, double y0, double hx, double hz)
        {
            refPx = px; refPz = pz; refY0 = y0; refHx = hx; refHz = hz;
            gen++;
            if (gen == int.MaxValue) { Array.Clear(cGen, 0, CacheSize); gen = 1; }
            chainBuilt = false;
        }

        /// <summary>How far along the line (each way) the column classification chain is walked.</summary>
        public double ChainHalfLength = 30;

        /// <summary>How far (each way along the line) the big-wheel profile reaches at this speed.</summary>
        public double Reach(double speed)
        {
            double v2 = speed * speed;
            double rc = Math.Max(t.BigWheelMinRadius, v2 / Math.Max(1, t.RideSmoothness));
            double aConvex = ConvexAccel(speed);
            double ro = Math.Max(t.BigWheelMinRadius, v2 / Math.Max(1, aConvex));
            double sc = Math.Min(t.BigWheelMaxSpan, Math.Sqrt(2 * rc * U0));
            double so = Math.Min(t.BigWheelMaxSpan, Math.Sqrt(2 * ro * U0));
            return 2 * (sc + so) + Math.Max(0.05, t.BigWheelStep);
        }

        // ---- classification chains along the reference line (design 3.2 "y" made robust):
        // walking outwards from the bike, every column is judged against the reachable height of the column before
        // it, so a staircase is seen as a slope to any distance, a wall stays a wall (it never becomes the new
        // reference), and nothing depends on the bike's own pitch or vertical motion (no feedback loop).
        // Three parallel chains (lateral offset -1, 0, +1 block) so that columns beside the line are judged against
        // their own neighbours (on terraces a diagonal column can be 2 above the centre line but 1 above its
        // predecessor; judging it against the centre line would flip it in and out of the fade zone).
        const int MaxChain = 256, Bands = 3;
        readonly double[] chS = new double[MaxChain * Bands * 2], chR = new double[MaxChain * Bands * 2], chE = new double[MaxChain * Bands * 2];
        readonly int[] chN = new int[Bands * 2];
        bool chainBuilt;

        void BuildChain()
        {
            chainBuilt = true;
            for (int pass = 0; pass < 3; pass++)
            {
                int b = pass == 0 ? 1 : pass == 1 ? 0 : 2; // centre first: its classifications win in the cache
                double lat = b - 1;
                chN[b * 2] = Walk(+1, lat, (b * 2) * MaxChain);
                chN[b * 2 + 1] = Walk(-1, lat, (b * 2 + 1) * MaxChain);
            }
        }

        int Walk(int dir, double lat, int baseIndex)
        {
            double hx = refHx * dir, hz = refHz * dir, len = ChainHalfLength;
            double sx = refPx + refHz * lat, sz = refPz - refHx * lat;
            int ix = (int)Math.Floor(sx), iz = (int)Math.Floor(sz);
            int stepX = hx > 0 ? 1 : -1, stepZ = hz > 0 ? 1 : -1;
            double adx = Math.Abs(hx), adz = Math.Abs(hz);
            double tDX = adx > 1e-12 ? 1 / adx : double.PositiveInfinity;
            double tDZ = adz > 1e-12 ? 1 / adz : double.PositiveInfinity;
            double tMX = adx > 1e-12 ? (hx > 0 ? (ix + 1 - sx) : (sx - ix)) * tDX : double.PositiveInfinity;
            double tMZ = adz > 1e-12 ? (hz > 0 ? (iz + 1 - sz) : (sz - iz)) * tDZ : double.PositiveInfinity;
            // reference = highest of the last 3 accepted floors: a pit one or two columns wide never lowers it (from
            // a pit floor the far rim would be a "wall" and G across the pit would flip by blocks whenever the walk
            // happens to visit a pit cell), real descents are still followed one step at a time
            double r = refY0, cur = 0, a1 = double.NegativeInfinity, a2 = double.NegativeInfinity;
            int n = 0;
            double u0 = U0;
            while (n < MaxChain)
            {
                chS[baseIndex + n] = cur; chR[baseIndex + n] = r; n++;
                // classify this column against r and insert it into the cache with that reference
                int slot = FindOrInsert(ix, iz, r, out ColumnInfo ci, out _);
                chE[baseIndex + n - 1] = cNode[slot];
                if (ColumnTop(ci, out double top))
                {
                    double d = top - r;
                    if (d <= u0 && d >= -t.DropCap)
                    {
                        double m = Math.Max(top, Math.Max(a1, a2));
                        a2 = a1; a1 = top;
                        r = m;
                    }
                }
                double next = Math.Min(tMX, tMZ);
                if (next > len) break;
                cur = next;
                if (tMX < tMZ) { ix += stepX; tMX += tDX; } else { iz += stepZ; tMZ += tDZ; }
            }
            return n;
        }

        /// <summary>Reference height for a column whose centre is at (along s, lateral l) from the line origin.</summary>
        double ChainRef(double s, double l)
        {
            if (!chainBuilt) BuildChain();
            int b = l < -0.5 ? 0 : l > 0.5 ? 2 : 1;
            int k = b * 2 + (s >= 0 ? 0 : 1), baseIndex = k * MaxChain, n = chN[k];
            double a = Math.Abs(s);
            int lo = 0, hi = n - 1;
            while (lo < hi)
            {
                int mid = (lo + hi + 1) >> 1;
                if (chS[baseIndex + mid] <= a) lo = mid; else hi = mid - 1;
            }
            return chR[baseIndex + lo];
        }

        // ---- per-tick raw column cache: the same column asked again within a tick with (almost) the same reference
        // height gets the same answer without another ITerrain call (substeps move the bike by < 1 block)
        const int RawBits = 10, RawSize = 1 << RawBits, RawMask = RawSize - 1;
        readonly int[] rX = new int[RawSize], rZ = new int[RawSize], rGen = new int[RawSize];
        readonly double[] rRef = new double[RawSize];
        readonly ColumnInfo[] rInfo = new ColumnInfo[RawSize];
        int tickGen = 1;
        /// <summary>Diagnostics: column requests served from the per-tick cache.</summary>
        public long ColumnCacheHits;

        /// <summary>Starts a physics tick: forwards to ITerrain.BeginTick and drops the per-tick column cache.</summary>
        public void BeginTick()
        {
            Terrain.BeginTick();
            NewRawGeneration();
        }

        void NewRawGeneration()
        {
            tickGen++;
            if (tickGen == int.MaxValue) { Array.Clear(rGen, 0, RawSize); tickGen = 1; }
        }

        ColumnInfo RawColumn(int i, int j, double refY)
        {
            int s = ((i * 83492791) ^ (j * 2654435761u.GetHashCode())) & RawMask;
            for (int probe = 0; probe < 8; probe++)
            {
                if (rGen[s] != tickGen) break;
                if (rX[s] == i && rZ[s] == j)
                {
                    if (Math.Abs(rRef[s] - refY) <= 0.25) { ColumnCacheHits++; return rInfo[s]; }
                    break;
                }
                s = (s + 1) & RawMask;
            }
            ColumnQueries++;
            ColumnInfo ci = Terrain.Column(OriginX + i, OriginZ + j, refY);
            rX[s] = i; rZ[s] = j; rGen[s] = tickGen; rRef[s] = refY; rInfo[s] = ci;
            return ci;
        }

        /// <summary>Walkable top of a column (floor, or liquid surface when riding on water); false if none.</summary>
        bool ColumnTop(in ColumnInfo ci, out double top)
        {
            top = 0;
            if (!ci.Loaded || ci.Wall) return false;
            bool has = ci.HasFloor;
            top = ci.FloorY;
            if (Skim && !double.IsNaN(ci.LiquidY) && (!has || ci.LiquidY > top)) { top = ci.LiquidY; has = true; }
            if (!has) return false;
            if (ci.CeilingY - top < t.MinHeadroom) return false;
            return true;
        }

        int FindOrInsert(int i, int j, double refY, out ColumnInfo ci, out bool fresh)
        {
            int s0 = ((i * 73856093) ^ (j * 19349663)) & CacheMask;
            int s = s0;
            for (int n = 0; n < CacheSize; n++)
            {
                if (cGen[s] != gen) return InsertAt(s, i, j, refY, out ci, out fresh);
                if (cX[s] == i && cZ[s] == j) { ci = cInfo[s]; fresh = false; return s; }
                s = (s + 1) & CacheMask;
            }
            // table full for this generation: the cache is only an optimisation, evict the home slot
            return InsertAt(s0, i, j, refY, out ci, out fresh);
        }

        int InsertAt(int s, int i, int j, double refY, out ColumnInfo ci, out bool fresh)
        {
            ci = RawColumn(i, j, refY);
            cNode[s] = MapNode(ci, refY, out cWater[s], out cProps[s], out cDepth[s]);
            cInfo[s] = ci;
            cX[s] = i; cZ[s] = j; cGen[s] = gen;
            fresh = true;
            return s;
        }

        // ================================================================== columns

        /// <summary>Maps a column floor to its node height relative to refY (design 3.2, function f).</summary>
        double MapNode(in ColumnInfo ci, double refY, out bool water, out SurfaceProps props, out double depth)
        {
            water = false; depth = 0;
            props = t.HardProps;
            if (!ci.Loaded || ci.Wall) return refY;
            bool hasTop = ci.HasFloor;
            double top = ci.FloorY;
            props = ci.Props;
            if (!double.IsNaN(ci.LiquidY) && (!hasTop || ci.LiquidY > top))
            {
                water = true;
                if (Skim) { top = ci.LiquidY; hasTop = true; props = t.WaterProps; }
                else
                {
                    // the bed under the water: its own material, made muddy (less grip, sinks in); the water depth
                    // above it (ford drag, deep water) is reported separately
                    depth = hasTop ? ci.LiquidY - top : ci.LiquidY - (refY - t.DropCap);
                    if (!hasTop) props = t.WaterProps;
                    else
                    {
                        props.Grip = Math.Min(props.Grip, t.FordGrip);
                        props.Sink = Math.Max(props.Sink, t.WaterProps.Sink);
                        props.Drag = Math.Max(props.Drag, t.WaterProps.Drag);
                        props.Kind = SurfaceKind.Water;
                    }
                }
            }
            props = ApplyTerrainEffect(props);
            if (!hasTop) return refY - t.DropCap;
            if (ci.CeilingY - top < t.MinHeadroom) return refY;
            double d = top - refY, u0 = U0, u1 = u0 + Math.Max(0.05, t.StepFade);
            if (d < -t.DropCap) return refY - t.DropCap;
            if (d <= u0) return top;
            if (d < u1) return refY + u0 * (u1 - d) / (u1 - u0);
            return refY;
        }

        SurfaceProps ApplyTerrainEffect(SurfaceProps p)
        {
            float k = t.TerrainEffect;
            if (k >= 1) return p;
            SurfaceProps h = t.HardProps;
            p.Grip = h.Grip + (p.Grip - h.Grip) * k;
            p.Drag = h.Drag + (p.Drag - h.Drag) * k;
            p.Sink = h.Sink + (p.Sink - h.Sink) * k;
            p.Roughness = h.Roughness + (p.Roughness - h.Roughness) * k;
            if (k <= 0) p.Kind = SurfaceKind.Hard;
            return p;
        }

        /// <summary>Cached node of local column (i, j) for the current reference.</summary>
        int Slot(int i, int j)
        {
            int s0 = ((i * 73856093) ^ (j * 19349663)) & CacheMask;
            int s = s0;
            for (int n = 0; n < CacheSize; n++)
            {
                if (cGen[s] != gen) break;
                if (cX[s] == i && cZ[s] == j) return s;
                s = (s + 1) & CacheMask;
            }
            // miss (a free slot, or a full table whose home slot FindOrInsert evicts)
            if (!chainBuilt) { BuildChain(); return Slot(i, j); } // the walk fills the cache; look again
            double cx = i + 0.5, cz = j + 0.5;
            double refY = ChainRef((cx - refPx) * refHx + (cz - refPz) * refHz, (cx - refPx) * refHz - (cz - refPz) * refHx);
            return FindOrInsert(i, j, refY, out _, out _);
        }

        double Node(int i, int j) => cNode[Slot(i, j)];

        // ================================================================== H: smooth surface

        static void Weights(double s, out double w0, out double w1, out double w2)
        {
            double a = 0.5 - s, b = 0.5 + s;
            w0 = 0.5 * a * a; w1 = 0.75 - s * s; w2 = 0.5 * b * b;
        }

        /// <summary>Smooth surface height at local (x, z) for the current reference.</summary>
        // last 3x3 stencil (consecutive profile samples mostly share it)
        int stI = int.MinValue, stJ, stGen;
        double s00, s01, s02, s10, s11, s12, s20, s21, s22;

        public double H(double x, double z)
        {
            int i0 = (int)Math.Floor(x), j0 = (int)Math.Floor(z);
            if (i0 != stI || j0 != stJ || stGen != gen)
            {
                s00 = Node(i0 - 1, j0 - 1); s01 = Node(i0 - 1, j0); s02 = Node(i0 - 1, j0 + 1);
                s10 = Node(i0, j0 - 1); s11 = Node(i0, j0); s12 = Node(i0, j0 + 1);
                s20 = Node(i0 + 1, j0 - 1); s21 = Node(i0 + 1, j0); s22 = Node(i0 + 1, j0 + 1);
                stI = i0; stJ = j0; stGen = gen;
            }
            Weights(x - i0 - 0.5, out double x0, out double x1, out double x2);
            Weights(z - j0 - 0.5, out double z0, out double z1, out double z2);
            double r0 = s00 * z0 + s01 * z1 + s02 * z2;
            double r1 = s10 * z0 + s11 * z1 + s12 * z2;
            double r2 = s20 * z0 + s21 * z1 + s22 * z2;
            return r0 * x0 + r1 * x1 + r2 * x2;
        }

        /// <summary>Smooth surface height and its analytic gradient.</summary>
        public double H(double x, double z, out double gx, out double gz)
        {
            int i0 = (int)Math.Floor(x), j0 = (int)Math.Floor(z);
            double sx = x - i0 - 0.5, sz = z - j0 - 0.5;
            Weights(sx, out double x0, out double x1, out double x2);
            Weights(sz, out double z0, out double z1, out double z2);
            double dx0 = -(0.5 - sx), dx1 = -2 * sx, dx2 = 0.5 + sx;
            double dz0 = -(0.5 - sz), dz1 = -2 * sz, dz2 = 0.5 + sz;
            double h = 0; gx = 0; gz = 0;
            for (int a = 0; a < 3; a++)
            {
                double wx = a == 0 ? x0 : a == 1 ? x1 : x2;
                double dwx = a == 0 ? dx0 : a == 1 ? dx1 : dx2;
                for (int b = 0; b < 3; b++)
                {
                    double wz = b == 0 ? z0 : b == 1 ? z1 : z2;
                    double dwz = b == 0 ? dz0 : b == 1 ? dz1 : dz2;
                    double n = Node(i0 - 1 + a, j0 - 1 + b);
                    h += n * wx * wz; gx += n * dwx * wz; gz += n * wx * dwz;
                }
            }
            return h;
        }

        /// <summary>B-spline weighted surface material at (x, z) and the share of it that is water.</summary>
        public SurfaceProps Props(double x, double z, out float waterShare) => Props(x, z, out waterShare, out _);

        /// <summary>As above, also the B-spline weighted water depth over the floor (0 where dry, 0 while skimming).</summary>
        public SurfaceProps Props(double x, double z, out float waterShare, out double waterDepth)
        {
            int i0 = (int)Math.Floor(x), j0 = (int)Math.Floor(z);
            Weights(x - i0 - 0.5, out double x0, out double x1, out double x2);
            Weights(z - j0 - 0.5, out double z0, out double z1, out double z2);
            double grip = 0, drag = 0, sink = 0, rough = 0, water = 0, best = -1, dep = 0;
            SurfaceKind kind = SurfaceKind.Hard;
            for (int a = 0; a < 3; a++)
            {
                double wx = a == 0 ? x0 : a == 1 ? x1 : x2;
                for (int b = 0; b < 3; b++)
                {
                    double w = wx * (b == 0 ? z0 : b == 1 ? z1 : z2);
                    int s = Slot(i0 - 1 + a, j0 - 1 + b);
                    SurfaceProps p = cProps[s];
                    grip += w * p.Grip; drag += w * p.Drag; sink += w * p.Sink; rough += w * p.Roughness;
                    if (cWater[s]) { water += w; dep += w * cDepth[s]; }
                    if (w > best) { best = w; kind = p.Kind; }
                }
            }
            waterShare = (float)water;
            waterDepth = dep;
            return new SurfaceProps { Grip = (float)grip, Drag = (float)drag, Sink = (float)sink, Roughness = (float)rough, Kind = kind };
        }

        // ================================================================== exact tops along a line

        /// <summary>
        /// Walks the columns crossed by q + s·h, s in [-len, len], and returns
        /// mode 0: max(E - dist²/2R)  (exact tops as felt by a tyre of radius R, "Ed")
        /// mode 1: max(E - tol - dist) (45° cone guard)
        /// where dist is the distance along the line from q to the column.
        /// </summary>
        double LineMax(double qx, double qz, double hx, double hz, double len, int mode, double r, double tol)
        {
            double sx = qx - hx * len, sz = qz - hz * len;
            int ix = (int)Math.Floor(sx), iz = (int)Math.Floor(sz);
            int stepX = hx > 0 ? 1 : -1, stepZ = hz > 0 ? 1 : -1;
            double adx = Math.Abs(hx), adz = Math.Abs(hz);
            double tDX = adx > 1e-12 ? 1 / adx : double.PositiveInfinity;
            double tDZ = adz > 1e-12 ? 1 / adz : double.PositiveInfinity;
            double tMX = adx > 1e-12 ? (hx > 0 ? (ix + 1 - sx) : (sx - ix)) * tDX : double.PositiveInfinity;
            double tMZ = adz > 1e-12 ? (hz > 0 ? (iz + 1 - sz) : (sz - iz)) * tDZ : double.PositiveInfinity;
            double total = 2 * len, cur = 0, best = double.NegativeInfinity;
            double inv2r = 0.5 / r;
            for (int guard = 0; guard < 64; guard++)
            {
                double next = Math.Min(Math.Min(tMX, tMZ), total);
                double a = cur - len, b = next - len; // interval in s
                double dist = a > 0 ? a : (b < 0 ? -b : 0);
                double e = Node(ix, iz);
                double v = mode == 0 ? e - dist * dist * inv2r : e - tol - dist;
                if (v > best) best = v;
                if (next >= total) break;
                cur = next;
                if (tMX < tMZ) { ix += stepX; tMX += tDX; } else { iz += stepZ; tMZ += tDZ; }
            }
            return best;
        }

        /// <summary>Exact tops under a tyre of radius R0 with a lateral footprint (low speed contact).</summary>
        double Ed(double qx, double qz, double hx, double hz)
        {
            double r0 = t.BigWheelMinRadius;
            double s0 = Math.Sqrt(2 * r0 * U0);
            double fw = 0.15, nx = hz, nz = -hx;
            double m = LineMax(qx, qz, hx, hz, s0, 0, r0, 0);
            m = Math.Max(m, LineMax(qx + nx * fw, qz + nz * fw, hx, hz, s0, 0, r0, 0));
            m = Math.Max(m, LineMax(qx - nx * fw, qz - nz * fw, hx, hz, s0, 0, r0, 0));
            return m;
        }

        /// <summary>The surface the wheels may not sink below: exact top - tolerance, falling off at 45°.</summary>
        public double Guard(double qx, double qz, double hx, double hz)
        {
            return LineMax(qx, qz, hx, hz, 1.0, 1, 1, t.SurfaceTolerance);
        }

        public double Guard(double qx, double qz, double hx, double hz, double tol)
        {
            return LineMax(qx, qz, hx, hz, 1.0, 1, 1, tol);
        }

        /// <summary>
        /// The 45 deg cone guard for a point at distance s along the reference line, from the centre chain's cells
        /// (same result as Guard() on the line, without walking the cells again).
        /// </summary>
        double GuardOnLine(double s, double tol)
        {
            if (!chainBuilt) BuildChain();
            double best = double.NegativeInfinity;
            for (int dir = 0; dir < 2; dir++)
            {
                int k = 2 + dir, baseIndex = k * MaxChain, n = chN[k];
                double a = dir == 0 ? s : -s;
                double lo = a - 1, hi = a + 1;
                int l = 0, r = n - 1;
                while (l < r) { int m = (l + r + 1) >> 1; if (chS[baseIndex + m] <= lo) l = m; else r = m - 1; }
                for (int c = l; c < n; c++)
                {
                    double e0 = chS[baseIndex + c];
                    if (e0 > hi) break;
                    double e1 = c + 1 < n ? chS[baseIndex + c + 1] : ChainHalfLength;
                    if (e1 < lo) continue;
                    double dist = a < e0 ? e0 - a : a > e1 ? a - e1 : 0;
                    double v = chE[baseIndex + c] - tol - dist;
                    if (v > best) best = v;
                }
            }
            return best;
        }

        // centre-chain cells sorted along the line: [cellA, cellB] interval, cellE mapped top
        readonly double[] cellA = new double[MaxChain * 2], cellB = new double[MaxChain * 2], cellE = new double[MaxChain * 2];
        readonly double[] guardArr = new double[MaxSamples];

        /// <summary>Cone guard for every profile sample in one sweep (samples s_k = (k0+k)*step - phi, ascending).</summary>
        void GuardSweep(int k0, int count, double step, double tol)
        {
            if (!chainBuilt) BuildChain();
            int nb = chN[3], nf = chN[2], bb = 3 * MaxChain, fb = 2 * MaxChain, nc = 0;
            for (int c = nb - 1; c >= 0; c--)
            {
                double e0 = chS[bb + c], e1 = c + 1 < nb ? chS[bb + c + 1] : ChainHalfLength;
                cellA[nc] = -e1; cellB[nc] = -e0; cellE[nc] = chE[bb + c]; nc++;
            }
            for (int c = 0; c < nf; c++)
            {
                double e0 = chS[fb + c], e1 = c + 1 < nf ? chS[fb + c + 1] : ChainHalfLength;
                cellA[nc] = e0; cellB[nc] = e1; cellE[nc] = chE[fb + c]; nc++;
            }
            int p = 0;
            for (int k = 0; k < count; k++)
            {
                double s = (k0 + k) * step - phi, lo = s - 1, hi = s + 1, best = double.NegativeInfinity;
                while (p < nc && cellB[p] < lo) p++;
                for (int c = p; c < nc && cellA[c] <= hi; c++)
                {
                    double dist = s < cellA[c] ? cellA[c] - s : s > cellB[c] ? s - cellB[c] : 0;
                    double v = cellE[c] - tol - dist;
                    if (v > best) best = v;
                }
                guardArr[k] = best;
            }
        }

        double Smooth(double qx, double qz, double hx, double hz, double wExact)
        {
            double h = H(qx, qz);
            if (wExact > 0) h += (Ed(qx, qz, hx, hz) - h) * wExact;
            return h;
        }

        // ================================================================== G: big-wheel filter

        /// <summary>
        /// Big-wheel contact heights for two wheels on the line through (px, pz) along the heading (hx, hz), at
        /// signed offsets offA and offB. speed: horizontal speed (sets the radius); wExact: low speed blend 0..1.
        /// Call SetReference first. Returns heights before sink.
        /// </summary>
        public void Wheels(double px, double pz, double hx, double hz, double speed, double wExact,
                           double offA, double offB, out double gA, out double gB)
            => Wheels(px, pz, hx, hz, speed, wExact, offA, offB, out gA, out gB, out _, out _);

        /// <summary>As above, also returning the local gradient of G along the heading at each wheel.</summary>
        public void Wheels(double px, double pz, double hx, double hz, double speed, double wExact,
                           double offA, double offB, out double gA, out double gB, out double mA, out double mB)
        {
            onLine = px == refPx && pz == refPz && hx == refHx && hz == refHz;
            double v2 = speed * speed;
            // concave corners (valleys, foot of a slope): the suspension pushes, so up to RideSmoothness
            double rc = Math.Max(t.BigWheelMinRadius, v2 / Math.Max(1, t.RideSmoothness));
            // geometry radius (round 3): ramp feet / G-outs keep this curvature, so their load grows with v²
            double rg = Math.Max(t.BigWheelMinRadius, t.GeometryRadius);
            // convex corners (crests, step-downs): rounded so that gravity alone keeps the wheels loaded with
            // CrestFollow (< 1) of it: the shocks unload over a crest (release), only sharp lips and kickers that the
            // never-sink guard does not let it round launch the bike
            double aConvex = ConvexAccel(speed);
            double ro = Math.Max(t.BigWheelMinRadius, v2 / Math.Max(1, aConvex));
            // the final closing (rounds the deficit caps' feet) works at the geometry scale too
            double rf = Math.Min(rc, rg);
            // deficit lift (isolated bumps the opening cut away) is a quantisation tool: never more than that height
            double defCap = Math.Min(t.StepHeight, Math.Max(0.05, t.QuantisationHeight));
            double sc = Math.Min(t.BigWheelMaxSpan, Math.Sqrt(2 * rc * U0));
            double so = Math.Min(t.BigWheelMaxSpan, Math.Sqrt(2 * ro * U0));
            // sample step: BigWheelStep, finer at low speed so the parabolic scallops between samples (step^2/8R)
            // stay below 2 mm
            double step = Math.Max(0.05, Math.Min(t.BigWheelStep, Math.Sqrt(8 * Math.Min(Math.Min(rc, rg), ro) * 0.002)));
            double af = step * step / (2 * rf);

            // profile along the travel line, long enough for four morphology stages around both wheels
            double reach = 2 * (sc + so) + step;
            // world-locked sample grid along the line (anchored, so samples do not slide over the terrain as the
            // bike moves: G at a wheel is then a continuous function of its position, free of sampling jitter)
            double along = (px - GridAnchorX) * hx + (pz - GridAnchorZ) * hz;
            phi = along - Math.Floor(along / step) * step;
            double lo = Math.Min(offA, offB) - reach + Math.Min(0, Lookahead), hi = Math.Max(offA, offB) + reach + Math.Max(Math.Max(0, Lookahead), Math.Max(0, AheadSpan));
            int k0 = (int)Math.Floor((lo + phi) / step), k1 = (int)Math.Ceiling((hi + phi) / step);
            if (k1 - k0 + 1 > MaxSamples)
            {
                // very long spans (huge speeds / tunings): keep the window centred on the wheels
                int c = (int)Math.Round((0.5 * (offA + offB) + phi) / step);
                k0 = c - MaxSamples / 2 + 1; k1 = k0 + MaxSamples - 1;
            }
            int count = k1 - k0 + 1;
            if (onLine) GuardSweep(k0, count, step, t.SurfaceTolerance);
            for (int k = 0; k < count; k++)
            {
                double s = (k0 + k) * step - phi;
                double qx = px + hx * s, qz = pz + hz * s;
                prof[k] = Smooth(qx, qz, hx, hz, wExact);
                if (!(onLine && Math.Abs(s) < ChainHalfLength - 1.5)) guardArr[k] = Guard(qx, qz, hx, hz);
            }
            // 0. detrend: closing and opening with a parabola commute exactly with adding a linear function, so the
            //    morphology runs on the residual about the least-squares line of the profile. On a planar slope the
            //    residual is zero and G is exact; otherwise the finite profile (a few spans long, while a large radius
            //    "sees" R*slope blocks along a slope) would let the erosions float G blocks above long slopes.
            {
                double sw = 0, ss = 0, sp = 0, sss = 0, ssp = 0;
                for (int k = 0; k < count; k++) { double s = (k0 + k) * step - phi; sw += 1; ss += s; sp += prof[k]; sss += s * s; ssp += s * prof[k]; }
                double den = sw * sss - ss * ss;
                trendB = den > 1e-9 ? (sw * ssp - ss * sp) / den : 0;
                trendA = (sp - trendB * ss) / sw;
                for (int k = 0; k < count; k++) { double l = trendA + trendB * ((k0 + k) * step - phi); prof[k] -= l; guardArr[k] -= l; }
            }
            // 1. closing (dilate, erode): fills valleys, rounds concave corners to radius rc
            //    opening (erode, dilate): rounds convex corners / narrow peaks to radius ro
            //    => bounded curvature both ways, planar slopes unchanged (exact parabolic morphology, O(n))
            double ac = step * step / (2 * rc), ao = step * step / (2 * ro), ag = step * step / (2 * rg);
            // 1a. the two scales (round 3). The big closing (radius rc, grows with v²) removes block quantisation but
            //     would also fill a ramp foot or a G-out several blocks deep, which is exactly the load the suspension
            //     should feel. The geometry closing (radius rg, fixed) keeps those. Their difference is the fill depth
            //     the big wheel adds; up to about QuantisationHeight it is kept (steps, washboard, stair ripple stay
            //     smooth), beyond that it saturates (tanh: continuous, smooth), so hill-scale shapes come through
            //     with curvature ~1/rg and the suspension sees v²/rg.
            if (rg < rc)
            {
                Array.Copy(prof, pcopy, count);
                Parabolic(prof, dil, count, ac, +1);
                Parabolic(dil, prof, count, ac, -1);        // prof = big closing
                Parabolic(pcopy, dil, count, ag, +1);
                Parabolic(dil, pcopy, count, ag, -1);       // pcopy = geometry closing (<= big closing)
                double tq = Math.Max(0.05, t.QuantisationHeight);
                for (int k = 0; k < count; k++)
                {
                    double fill = prof[k] - pcopy[k];
                    prof[k] = pcopy[k] + tq * Math.Tanh(fill / tq);
                }
            }
            else
            {
                Parabolic(prof, dil, count, ac, +1);
                Parabolic(dil, prof, count, ac, -1);
            }
            Parabolic(prof, dil, count, ao, -1);
            Parabolic(dil, gs, count, ao, +1);
            // 2. where that left the surface deeper than the never-sink guard (an isolated block the opening cut away,
            //    a cut edge) lift it by the deficit, spread as a smooth cap of crest radius ro (dilation), and close
            //    again so the cap's base is rounded too: a block on flat ground becomes a mound the bike can follow.
            //    On a staircase the deficit is zero, nothing changes.
            //    Only deficits in the inner part of the profile count (near its ends the morphology sees one side only
            //    and cuts deep: spread with the large crest radius, such an artefact lifted G by many blocks on a
            //    long 45 deg slope), and a deficit is never more than a climbable step.
            double inLo = Math.Min(offA, offB) - (sc + so), inHi = Math.Max(offA, offB) + (sc + so);
            for (int k = 0; k < count; k++)
            {
                double s = (k0 + k) * step - phi, d = guardArr[k] - gs[k];
                prof[k] = s < inLo || s > inHi || d <= 0 ? 0 : Math.Min(d, defCap);
            }
            Parabolic(prof, dil, count, ao, +1);
            for (int k = 0; k < count; k++) prof[k] = gs[k] + dil[k];
            Parabolic(prof, dil, count, af, +1);
            // the closing's final erosion is evaluated off-grid at the wheels (continuous in their position)
            gA = FinalErode(px, pz, hx, hz, offA, k0, count, step, rf);
            gB = FinalErode(px, pz, hx, hz, offB, k0, count, step, rf);
            // slope over one sample step (averages the scallops out)
            double dd = Math.Max(0.05, step);
            mA = (FinalErode(px, pz, hx, hz, offA + dd, k0, count, step, rf) - FinalErode(px, pz, hx, hz, offA - dd, k0, count, step, rf)) / (2 * dd);
            mB = (FinalErode(px, pz, hx, hz, offB + dd, k0, count, step, rf) - FinalErode(px, pz, hx, hz, offB - dd, k0, count, step, rf)) / (2 * dd);
            if (Lookahead != 0)
            {
                LookA = FinalErode(px, pz, hx, hz, offA + Lookahead, k0, count, step, rf);
                LookB = FinalErode(px, pz, hx, hz, offB + Lookahead, k0, count, step, rf);
            }
            else { LookA = gA; LookB = gB; }
            lastK0 = k0; lastCount = count; lastStep = step;
            Parabolic(dil, gfin, count, af, -1); // grid values of G (the closing's erosion), for RequiredUpAccel
        }


        int lastK0, lastCount; double lastStep, trendA, trendB;

        /// <summary>
        /// For a point moving along the last Wheels() line from offset `from` at horizontal speed u (> 0) with height
        /// p and vertical speed v: the upward acceleration it needs NOW to stay above the ground (minus `margin`)
        /// at every sample ahead within `horizon` seconds: max of 2 (G_k - margin - p - v tau) / tau^2.
        /// Uses the grid values of G of the last Wheels() call.
        /// </summary>
        public double RequiredUpAccel(double from, double p, double v, double u, double horizon, double margin)
        {
            if (u < 1) return double.NegativeInfinity;
            double best = double.NegativeInfinity, step = lastStep;
            for (int k = 0; k < lastCount; k++)
            {
                double s = (lastK0 + k) * step - phi - from;
                if (s <= 0) continue;
                double tau = s / u;
                if (tau > horizon) break;
                if (tau < 0.1) continue;
                double gk = gfin[k] + trendA + trendB * (s + from);
                double need = 2 * (gk - margin - p - v * tau) / (tau * tau);
                if (need > best) best = need;
            }
            return best;
        }
        /// <summary>Last stage (erosion of the final closing) at one point: min over every grid sample, continuous in off.</summary>
        double FinalErode(double px, double pz, double hx, double hz, double off, int k0, int count, double step, double rc)
        {
            double inv2r = 0.5 / rc, bv = double.PositiveInfinity;
            for (int k = 0; k < count; k++)
            {
                double d = (k0 + k) * step - phi - off;
                double v = dil[k] + d * d * inv2r;
                if (v < bv) bv = v;
            }
            double qx = px + hx * off, qz = pz + hz * off;
            if (double.IsInfinity(bv)) bv = Smooth(qx, qz, hx, hz, 0) - (trendA + trendB * off);
            bv += trendA + trendB * off;
            // never-sink floor. Since 2.1 the deficit lift stops at QuantisationHeight, so at a sharp lip or crest that
            // the crest rounding would cut deeper this IS the shape (a corner the bike launches from), not only a net
            double tol = t.SurfaceTolerance + 0.04;
            bool line = onLine && Math.Abs(off) < ChainHalfLength - 1.5;
            double gd = line ? GuardOnLine(off, tol) : Guard(qx, qz, hx, hz, tol);
            return Math.Max(bv, gd);
        }

        readonly int[] envV = new int[MaxSamples + 1];
        readonly double[] envZ = new double[MaxSamples + 2];
        readonly double[] envC = new double[MaxSamples + 1];

        /// <summary>
        /// Exact sampled parabolic morphology (lower envelope of parabolas, Felzenszwalb-Huttenlocher):
        /// sign +1: dst[q] = max_j src[j] - a (q-j)²  (dilation)   sign -1: dst[q] = min_j src[j] + a (q-j)²  (erosion)
        /// </summary>
        void Parabolic(double[] src, double[] dst, int n, double a, int sign)
        {
            double[] c = envC; int[] v = envV; double[] z = envZ;
            for (int j = 0; j < n; j++) c[j] = sign > 0 ? -src[j] : src[j];
            int k = 0;
            v[0] = 0; z[0] = double.NegativeInfinity; z[1] = double.PositiveInfinity;
            for (int q = 1; q < n; q++)
            {
                double fq = c[q] + a * q * q;
                double s;
                while (true)
                {
                    int p = v[k];
                    s = (fq - (c[p] + a * p * p)) / (2 * a * (q - p));
                    if (s > z[k] || k == 0) break;
                    k--;
                }
                if (s <= z[k]) { v[k] = q; z[k + 1] = double.PositiveInfinity; continue; }
                k++;
                v[k] = q; z[k] = s; z[k + 1] = double.PositiveInfinity;
            }
            k = 0;
            for (int q = 0; q < n; q++)
            {
                while (z[k + 1] < q) k++;
                int p = v[k];
                double val = a * (q - p) * (q - p) + c[p];
                dst[q] = sign > 0 ? -val : val;
            }
        }

        // ================================================================== walls, ceilings, loading (3.4)

        /// <summary>Raw column under local (x, z) seen from refY (per-tick cached).</summary>
        public ColumnInfo Column(double x, double z, double refY)
        {
            return RawColumn((int)Math.Floor(x), (int)Math.Floor(z), refY);
        }

        /// <summary>
        /// Does the column at local (x, z) stop horizontal motion for a wheel at wheelY?
        /// Ground: taller than StepHeight, a wall, unloaded or too low a ceiling. Airborne: anything more than 0.5
        /// above the wheel, unless it is a mantle (within StepHeight while not rising fast).
        /// </summary>
        public bool Blocks(double x, double z, double wheelY, bool airborne, double vy)
        {
            ColumnInfo ci = Column(x, z, wheelY);
            if (!ci.Loaded || ci.Wall) return true;
            bool hasTop = ci.HasFloor;
            double top = ci.FloorY;
            if (Skim && !double.IsNaN(ci.LiquidY) && (!hasTop || ci.LiquidY > top)) { top = ci.LiquidY; hasTop = true; }
            double baseY = hasTop ? Math.Max(top, wheelY) : wheelY;
            if (ci.CeilingY - baseY < t.MinHeadroom) return true;
            if (!hasTop) return false;
            // Airborne uses the same threshold as the ground (deviation from design 3.4, which used 0.5 while
            // airborne): a bike flying low along a slope would otherwise hit every stair face as a wall. Anything up
            // to StepHeight is caught by the suspension on the big-wheel surface, i.e. it is always a "mantle".
            double d = top - wheelY;
            return d > U0;
        }
    }
}
