using System;
using DirtBike.Sim;
using Vintagestory.API.Common;

namespace DirtBike
{
    /// <summary>
    /// Maps blocks to tyre-surface properties (design doc section 5). Lookup is O(1) per block id after the
    /// first call; the unblended table row is cached, TerrainEffect blending happens on return.
    /// Safe to call from several threads (client and server share the static cache).
    /// </summary>
    public static class SurfaceMaterials
    {
        static SurfaceProps Row(SurfaceKind kind, float grip, float drag, float sink, float roughness)
        {
            return new SurfaceProps { Kind = kind, Grip = grip, Drag = drag, Sink = sink, Roughness = roughness };
        }

        static readonly SurfaceProps[] Rows =
        {
            Row(SurfaceKind.Hard,    1.05f, 0.2f, 0.00f, 0.15f),
            Row(SurfaceKind.Soil,    1.10f, 0.5f, 0.03f, 0.30f),
            Row(SurfaceKind.Gravel,  0.85f, 1.0f, 0.05f, 0.60f),
            Row(SurfaceKind.Sand,    0.75f, 2.0f, 0.09f, 0.25f),
            Row(SurfaceKind.Snow,    0.50f, 2.4f, 0.12f, 0.20f),
            Row(SurfaceKind.Ice,     0.30f, 0.1f, 0.00f, 0.05f),
            Row(SurfaceKind.Mud,     0.60f, 2.2f, 0.10f, 0.35f),
            Row(SurfaceKind.Wood,    0.90f, 0.3f, 0.00f, 0.20f),
            Row(SurfaceKind.Foliage, 0.70f, 1.2f, 0.06f, 0.50f),
            Row(SurfaceKind.Water,   0.55f, 3.0f, 0.05f, 0.40f),
        };

        /// <summary>Unblended water row (blend with <see cref="Blend"/> / use <see cref="WaterFor"/>).</summary>
        public static SurfaceProps Water => Rows[(int)SurfaceKind.Water];

        /// <summary>The Hard row (what TerrainEffect 0 turns everything into).</summary>
        public static SurfaceProps Hard => Rows[(int)SurfaceKind.Hard];

        /// <summary>Unblended table row of a kind.</summary>
        public static SurfaceProps RowOf(SurfaceKind kind) { return Rows[(int)kind]; }

        public static SurfaceProps WaterFor(float terrainEffect) { return Blend(Water, terrainEffect); }

        /// <summary>Linear blend of every property from the Hard row (effect 0) to <paramref name="row"/> (effect 1).</summary>
        public static SurfaceProps Blend(SurfaceProps row, float terrainEffect)
        {
            float t = terrainEffect < 0f ? 0f : (terrainEffect > 1f ? 1f : terrainEffect);
            if (t >= 1f) return row;
            SurfaceProps h = Rows[0];
            return new SurfaceProps
            {
                Grip = h.Grip + (row.Grip - h.Grip) * t,
                Drag = h.Drag + (row.Drag - h.Drag) * t,
                Sink = h.Sink + (row.Sink - h.Sink) * t,
                Roughness = h.Roughness + (row.Roughness - h.Roughness) * t,
                Kind = t >= 0.5f ? row.Kind : SurfaceKind.Hard,
            };
        }

        public static SurfaceProps For(Block block, float terrainEffect)
        {
            return Blend(RowOf(KindOf(block)), terrainEffect);
        }

        // ------------------------------------------------------------------ cache

        sealed class Entry
        {
            public Block Block; // identity check: block ids are only stable within one world
            public SurfaceKind Kind;
        }

        static volatile Entry[] cache = new Entry[2048];
        static readonly object growLock = new object();

        /// <summary>Drops the per-block cache (call when a world unloads; stale entries are also detected by reference).</summary>
        public static void Reset()
        {
            lock (growLock) { cache = new Entry[2048]; }
        }

        public static SurfaceKind KindOf(Block block)
        {
            if (block == null) return SurfaceKind.Hard;
            int id = block.BlockId;
            if (id <= 0) return SurfaceKind.Hard;

            Entry[] arr = cache;
            if (id < arr.Length)
            {
                Entry e = arr[id];
                if (e != null && ReferenceEquals(e.Block, block)) return e.Kind;
            }
            else
            {
                lock (growLock)
                {
                    arr = cache;
                    if (id >= arr.Length)
                    {
                        Entry[] bigger = new Entry[Math.Max(id + 1, arr.Length * 2)];
                        Array.Copy(arr, bigger, arr.Length);
                        cache = bigger;
                        arr = bigger;
                    }
                }
            }
            SurfaceKind kind = Classify(block);
            arr[id] = new Entry { Block = block, Kind = kind };
            return kind;
        }

        // ------------------------------------------------------------------ classification

        static bool Starts(string path, string prefix)
        {
            return path.StartsWith(prefix, StringComparison.Ordinal);
        }

        static SurfaceKind Classify(Block block)
        {
            string path = block.Code?.Path ?? "";

            // Things the material enum cannot tell apart. Terrain slab variants (terrainslabs mod) reuse the
            // full block's code path ("soil-low-none", "snowblock", "glacierice", "clay-blue", ...) and the
            // same blockmaterial, so they land in the same class as the full blocks.
            if (path.IndexOf("path", StringComparison.Ordinal) >= 0 && block.BlockMaterial != EnumBlockMaterial.Wood) return SurfaceKind.Hard;
            if (Starts(path, "snowlayer") || Starts(path, "snowblock") || Starts(path, "snowslab")) return SurfaceKind.Snow;
            if (Starts(path, "glacierice") || Starts(path, "packedglacierice") || Starts(path, "lakeice")) return SurfaceKind.Ice;

            switch (block.BlockMaterial)
            {
                case EnumBlockMaterial.Snow: return SurfaceKind.Snow;
                case EnumBlockMaterial.Ice: return SurfaceKind.Ice;
                case EnumBlockMaterial.Sand: return SurfaceKind.Sand;
                case EnumBlockMaterial.Gravel: return SurfaceKind.Gravel;
                case EnumBlockMaterial.Wood: return SurfaceKind.Wood;
                case EnumBlockMaterial.Leaves:
                case EnumBlockMaterial.Plant: return SurfaceKind.Foliage;
                case EnumBlockMaterial.Soil: return ClassifySoil(path);
                default: return SurfaceKind.Hard; // stone, ore, brick, metal, ceramic, glass, cloth, unknown
            }
        }

        static SurfaceKind ClassifySoil(string path)
        {
            // hard-packed / built earth
            if (Starts(path, "packeddirt") || Starts(path, "drypackeddirt") || Starts(path, "rammed") ||
                Starts(path, "cob") || Starts(path, "mudbrick") || Starts(path, "peatbrick"))
                return SurfaceKind.Hard;
            // wet / soft earth
            if (Starts(path, "peat") || Starts(path, "clay") || Starts(path, "rawclay") || Starts(path, "farmland") ||
                Starts(path, "muddygravel") || Starts(path, "sludgygravel") || path.IndexOf("muddy", StringComparison.Ordinal) >= 0)
                return SurfaceKind.Mud;
            return SurfaceKind.Soil; // soil, forestfloor, bony soil, devastated soil, grass, ...
        }
    }
}
