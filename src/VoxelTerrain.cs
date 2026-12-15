using System;
using System.Collections.Generic;
using DirtBike.Sim;
using Vintagestory.API.Common;
using Vintagestory.API.MathTools;

namespace DirtBike
{
    /// <summary>
    /// Vintage Story adapter for <see cref="ITerrain"/>. Scans a block column once per tick into a compact list of
    /// solid vertical spans (sampled at the column centre) plus liquid runs, and answers every later query for that
    /// column from the cache. Not thread safe: use one instance per thread/side.
    /// </summary>
    public sealed class VoxelTerrain : ITerrain
    {
        /// <summary>Open air above the floor is only searched this far for a ceiling; higher solids report +infinity.</summary>
        public const int CeilingCap = 12;
        const int LiquidExtraScan = 32;
        const double MergeEps = 1e-4;

        struct Span { public double Bottom, Top; public Block Block; }
        struct Liq { public int Y0, Y1; public double Top; public bool Rideable; }
        struct Col
        {
            public bool Loaded;
            public int Lo, Hi; // block Y range that has been scanned (inclusive)
            public int SpanStart, SpanN, LiqStart, LiqN;
        }

        readonly IBlockAccessor ba;
        readonly BlockPos pos = new BlockPos(0, 0, 0, 0);
        int dimension;

        Span[] spans = new Span[512];
        int spanCount;
        Liq[] liqs = new Liq[128];
        int liqCount;
        Col[] cols = new Col[128];
        int colCount;
        readonly Dictionary<long, int> index = new Dictionary<long, int>(128);

        readonly double[] boxB = new double[24];
        readonly double[] boxT = new double[24];

        public VoxelTerrain(IWorldAccessor world) : this(world.BlockAccessor) { }

        public VoxelTerrain(IBlockAccessor blockAccessor)
        {
            ba = blockAccessor;
        }

        /// <summary>Dimension to read blocks from. Set it before BeginTick/Column whenever the bike's dimension may change.</summary>
        public int Dimension
        {
            get => dimension;
            set { dimension = value; pos.SetDimension(value); }
        }

        public bool PassThroughLeaves { get; set; }
        public bool AllowWater { get; set; }
        /// <summary>0..1 blend from Hard (0) to the full material table (1).</summary>
        public float TerrainEffect { get; set; } = 1f;

        /// <summary>
        /// A solid covering refY+ReachUp counts as a Wall only if its underside is below refY + WallClearance
        /// (default 1.2, the minimum rideable headroom). Without this, any tunnel/bridge/canopy lower than
        /// ReachUp would turn the whole column into a Wall. Set to +infinity for the literal "solid at refY+ReachUp".
        /// </summary>
        public double WallClearance { get; set; } = 1.2;

        /// <summary>How far above refY a floor is still reported (0.302: room for momentum steps of up to 3 blocks).</summary>
        public double ReachUp { get; set; } = DirtBike.Sim.Reach.Up;
        public double ReachDown => 5.0;

        /// <summary>
        /// Scanned columns are kept for this many ticks (the bike moves under a block per tick, so nearly every
        /// column is asked for again next tick). Block changes show up after at most this long.
        /// </summary>
        public int KeepTicks { get; set; } = 8;
        int ticksKept;
        int keptDimension;
        bool keptLeaves, keptWater;

        public void BeginTick()
        {
            bool same = keptDimension == dimension && keptLeaves == PassThroughLeaves && keptWater == AllowWater;
            if (same && ++ticksKept < KeepTicks && colCount < 4096) return;
            ticksKept = 0;
            keptDimension = dimension; keptLeaves = PassThroughLeaves; keptWater = AllowWater;
            index.Clear();
            colCount = 0;
            spanCount = 0;
            liqCount = 0;
        }

        // ================================================================== query

        public ColumnInfo Column(int bx, int bz, double refY)
        {
            long key = ((long)bx << 32) | (uint)bz;
            int ci;
            if (!index.TryGetValue(key, out ci)) ci = Build(key, bx, bz, refY);
            else Ensure(ci, bx, bz, refY);

            ColumnInfo info = default;
            info.CeilingY = double.PositiveInfinity;
            info.LiquidY = double.NaN;
            if (!cols[ci].Loaded)
            {
                info.Props = SurfaceMaterials.For(null, TerrainEffect);
                return info;
            }
            info.Loaded = true;

            int maxY = ba.MapSizeY - 1;
            for (int attempt = 0; ; attempt++)
            {
                ref Col c = ref cols[ci];
                double h = refY + ReachUp, lowest = refY - ReachDown;
                int floorIdx = -1;
                bool wall = false;
                for (int i = 0; i < c.SpanN; i++)
                {
                    Span s = spans[c.SpanStart + i];
                    if (s.Bottom > h) break;
                    if (s.Top > h)
                    {
                        if (s.Bottom < refY + WallClearance) wall = true;
                        break;
                    }
                    if (s.Top >= lowest) floorIdx = i;
                }

                if (wall)
                {
                    info.Wall = true;
                    info.Props = SurfaceMaterials.For(null, TerrainEffect);
                    return info;
                }

                double baseY = floorIdx >= 0 ? spans[c.SpanStart + floorIdx].Top : lowest;

                // ceiling: first span whose underside is at or above the floor top
                double ceil = double.PositiveInfinity;
                for (int i = floorIdx + 1; i < c.SpanN; i++)
                {
                    Span s = spans[c.SpanStart + i];
                    if (s.Bottom >= baseY - MergeEps) { ceil = s.Bottom; break; }
                }
                if (double.IsPositiveInfinity(ceil))
                {
                    int needHi = Math.Min((int)Math.Floor(baseY) + CeilingCap + 1, maxY);
                    if (c.Hi < needHi && attempt == 0)
                    {
                        ExtendUp(ci, bx, bz, needHi);
                        continue;
                    }
                }
                else if (ceil > baseY + CeilingCap) ceil = double.PositiveInfinity;

                info.CeilingY = ceil;

                // liquid: highest rideable run reaching into the search zone, above the floor, below the ceiling
                double liquidY = double.NaN;
                if (AllowWater)
                {
                    for (int i = 0; i < c.LiqN; i++)
                    {
                        Liq l = liqs[c.LiqStart + i];
                        if (!l.Rideable || l.Y0 > h || l.Top <= lowest) continue;
                        if (floorIdx >= 0 && l.Top <= baseY) continue;
                        if (l.Y0 >= ceil - MergeEps) continue;
                        if (double.IsNaN(liquidY) || l.Top > liquidY) liquidY = l.Top;
                    }
                }

                if (floorIdx >= 0)
                {
                    Span f = spans[c.SpanStart + floorIdx];
                    info.HasFloor = true;
                    info.FloorY = f.Top;
                    info.Props = SurfaceMaterials.For(f.Block, TerrainEffect);
                }
                else
                {
                    info.Props = SurfaceMaterials.For(null, TerrainEffect);
                }
                if (!double.IsNaN(liquidY))
                {
                    info.LiquidY = liquidY;
                    info.Props = SurfaceMaterials.WaterFor(TerrainEffect);
                }
                return info;
            }
        }

        // ================================================================== cache building

        int Build(long key, int bx, int bz, double refY)
        {
            if (colCount == cols.Length) Array.Resize(ref cols, cols.Length * 2);
            int ci = colCount++;
            index[key] = ci;

            int maxY = ba.MapSizeY - 1;
            int cy = (int)Math.Floor(refY);
            int clampedY = cy < 0 ? 0 : (cy > maxY ? maxY : cy);
            pos.Set(bx, clampedY, bz);
            bool loaded = ba.GetChunkAtBlockPos(pos) != null;

            cols[ci] = new Col
            {
                Loaded = loaded,
                Lo = Math.Max(cy - 8, 0),
                Hi = Math.Max(cy - 9, -1),
                SpanStart = spanCount,
                LiqStart = liqCount,
            };
            if (loaded) Scan(ci, bx, bz, cols[ci].Lo, Math.Min(cy + 6, maxY));
            return ci;
        }

        void Ensure(int ci, int bx, int bz, double refY)
        {
            if (!cols[ci].Loaded) return;
            int maxY = ba.MapSizeY - 1;
            int cy = (int)Math.Floor(refY);
            int needLo = Math.Max((int)Math.Floor(refY - ReachDown) - 1, 0);
            int needHi = Math.Min((int)Math.Floor(refY + ReachUp) + 1, maxY);

            if (needLo < cols[ci].Lo)
            {
                // rebuild with a fresh band around the new height (old entries stay as garbage until BeginTick)
                int hi = Math.Max(cols[ci].Hi, Math.Min(cy + 6, maxY));
                cols[ci] = new Col
                {
                    Loaded = true,
                    Lo = Math.Max(cy - 8, 0),
                    Hi = Math.Max(cy - 9, -1),
                    SpanStart = spanCount,
                    LiqStart = liqCount,
                };
                Scan(ci, bx, bz, cols[ci].Lo, hi);
            }
            else if (needHi > cols[ci].Hi)
            {
                ExtendUp(ci, bx, bz, Math.Max(needHi, Math.Min(cy + 6, maxY)));
            }
        }

        void ExtendUp(int ci, int bx, int bz, int newHi)
        {
            // move this column's lists to the end of the pools so they can keep growing
            Col c = cols[ci];
            int sn = c.SpanN, ln = c.LiqN;
            EnsureSpanCap(spanCount + sn + 1);
            Array.Copy(spans, c.SpanStart, spans, spanCount, sn);
            c.SpanStart = spanCount;
            spanCount += sn;
            EnsureLiqCap(liqCount + ln + 1);
            Array.Copy(liqs, c.LiqStart, liqs, liqCount, ln);
            c.LiqStart = liqCount;
            liqCount += ln;
            cols[ci] = c;
            Scan(ci, bx, bz, c.Hi + 1, newHi);
        }

        void EnsureSpanCap(int n)
        {
            if (n > spans.Length) Array.Resize(ref spans, Math.Max(n, spans.Length * 2));
        }

        void EnsureLiqCap(int n)
        {
            if (n > liqs.Length) Array.Resize(ref liqs, Math.Max(n, liqs.Length * 2));
        }

        /// <summary>Appends blocks y = from..to (and further while a liquid run continues) to the column's lists. The column's
        /// lists must sit at the end of the pools.</summary>
        void Scan(int ci, int bx, int bz, int from, int to)
        {
            int maxY = ba.MapSizeY - 1;
            bool leavesPass = PassThroughLeaves;
            bool water = AllowWater;
            bool lastLiq = false;
            int y = from;
            {
                ref Col c0 = ref cols[ci];
                if (c0.LiqN > 0 && liqs[c0.LiqStart + c0.LiqN - 1].Y1 == from - 1) lastLiq = true;
            }

            for (; y <= maxY; y++)
            {
                if (y > to && !(lastLiq && y <= to + LiquidExtraScan)) break;
                pos.Set(bx, y, bz);

                Block s = ba.GetBlock(pos, BlockLayersAccess.MostSolid);
                // with RideThroughLeaves, leaves / branchy leaves / bushes / soft plants are not walls: the obstacle model
                // (ObstacleField) gives them resistance instead
                if (s != null && s.Id != 0 && !(leavesPass && ObstacleClassifier.PassThrough(s, ba, pos)))
                {
                    Cuboidf[] boxes = s.GetCollisionBoxes(ba, pos);
                    if (boxes != null && boxes.Length > 0) AddBlockSpans(ci, y, s, boxes);
                }

                lastLiq = false;
                if (water)
                {
                    Block f = ba.GetBlock(pos, BlockLayersAccess.Fluid);
                    if (f != null && f.Id != 0 && f.IsLiquid())
                    {
                        string lc = f.LiquidCode;
                        bool rideable = f.BlockMaterial != EnumBlockMaterial.Lava && lc != "lava" && lc != "boilingwater";
                        double top = y + Math.Max(1, f.LiquidLevel) / 8.0;
                        ref Col c = ref cols[ci];
                        int last = c.LiqStart + c.LiqN - 1;
                        if (c.LiqN > 0 && liqs[last].Y1 == y - 1 && liqs[last].Rideable == rideable)
                        {
                            liqs[last].Y1 = y;
                            liqs[last].Top = top;
                        }
                        else
                        {
                            EnsureLiqCap(liqCount + 1);
                            liqs[liqCount++] = new Liq { Y0 = y, Y1 = y, Top = top, Rideable = rideable };
                            c.LiqN++;
                        }
                        lastLiq = true;
                    }
                }
            }
            cols[ci].Hi = y - 1;
        }

        void AddBlockSpans(int ci, int y, Block block, Cuboidf[] boxes)
        {
            int n = 0;
            for (int i = 0; i < boxes.Length; i++)
            {
                Cuboidf b = boxes[i];
                if (b == null || b.Y2 <= b.Y1) continue;
                if (0.5f < b.X1 || 0.5f > b.X2 || 0.5f < b.Z1 || 0.5f > b.Z2) continue;
                if (n >= boxB.Length) break;
                // insertion sort by bottom
                int j = n++;
                while (j > 0 && boxB[j - 1] > b.Y1)
                {
                    boxB[j] = boxB[j - 1];
                    boxT[j] = boxT[j - 1];
                    j--;
                }
                boxB[j] = b.Y1;
                boxT[j] = b.Y2;
            }
            for (int i = 0; i < n; i++) AddSpan(ci, y + boxB[i], y + boxT[i], block);
        }

        void AddSpan(int ci, double bottom, double top, Block block)
        {
            ref Col c = ref cols[ci];
            if (c.SpanN > 0)
            {
                ref Span last = ref spans[c.SpanStart + c.SpanN - 1];
                if (bottom <= last.Top + MergeEps)
                {
                    if (top >= last.Top)
                    {
                        last.Top = top;
                        last.Block = block;
                    }
                    return;
                }
            }
            EnsureSpanCap(spanCount + 1);
            spans[spanCount++] = new Span { Bottom = bottom, Top = top, Block = block };
            c.SpanN++;
        }
    }
}
