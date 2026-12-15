using System;
using Vintagestory.API.Common;
using Vintagestory.API.MathTools;
using Vintagestory.GameContent;

namespace DirtBike
{
    /// <summary>What a block is to the bike (design 2.1 section 3, research R2). Order matters only for the table.</summary>
    public enum ObstacleClass : byte
    {
        /// <summary>Nothing the bike cares about (air, liquid, ordinary solid blocks that the terrain adapter handles).</summary>
        None = 0,
        /// <summary>Soft plants without a collision box: grass, flowers, ferns, reeds, mushrooms, vines.</summary>
        Grass = 1,
        /// <summary>Crops, saplings, cuttings, player-grown bushes: a tiny drag, never broken.</summary>
        Protected = 2,
        /// <summary>leaves-*, leavesnarrow-*, bambooleaves-*, foliage with Leaves material.</summary>
        Leaves = 3,
        /// <summary>leavesbranchy-*: the only vanilla foliage with a collision box.</summary>
        Branchy = 4,
        /// <summary>Wild berry bushes (vanilla fruitingbush-wild, Floral Zones berry bushes).</summary>
        Bush = 5,
        /// <summary>Foliage-like but with a full collision box that is not soft (stumps, bamboo...): a wall, as before.</summary>
        Hard = 6,
        Count = 7,
    }

    /// <summary>Per-class parameters of the obstacle model (resistance values are scaled by the FoliageDrag config).</summary>
    public struct ObstacleParams
    {
        /// <summary>Deceleration (b/s²) per fully overlapped block of the swept volume, before FoliageDrag.</summary>
        public float Resist;
        /// <summary>Soft speed cap while inside (b/s), +infinity = none.</summary>
        public float Cap;
        /// <summary>Wobble (0..1) per fully overlapped block.</summary>
        public float Wobble;
        /// <summary>Breaking: no chance below BreakMin (b/s), rising linearly to BreakMaxChance at BreakFull. 0 = never.</summary>
        public float BreakMin, BreakFull, BreakMaxChance;
        /// <summary>ObstacleHit strength (b/s taken out + jolt) of one break.</summary>
        public float Hit;
    }

    /// <summary>
    /// Classifies blocks for the obstacle model, once per block id (cached in a byte table, no allocation after
    /// warm-up). Rules are evaluated top to bottom, first match wins (research R2); the code PATH is matched, never
    /// the domain, so vanilla, wildcrafttree and Floral Zones blocks classify the same way. The runtime collision
    /// box decides "is a wall" (JSON defaults differ per species) and snow-covered variants (material Snow) are
    /// recognised by path, not by material.
    ///
    /// | Class     | Match                                                                                  |
    /// | Protected | crop-, deadcrop, sapling-, fruitingbushcutting-, fruittree-, pumpkin, aquatic, seaweed,|
    /// |           | waterlily, fruitingbush-grown-, bigberrybush-/smallberrybush- with a "grown" part     |
    /// | Bush      | fruitingbush-wild-, bigberrybush-, smallberrybush-, type name has BerryBush, or the    |
    /// |           | FruitingBush block behavior                                                            |
    /// | Branchy   | leavesbranchy-, leavesbranchystatic-                                                   |
    /// | Leaves    | leaves-, leavesnarrow-, bambooleaves-, BlockLeaves*, BlockDynamicTreeFoliage, or       |
    /// |           | material Leaves                                                                        |
    /// | Grass     | no collision box and (Plant/Snow material with a soft-plant path prefix, or Plant      |
    /// |           | material with Replaceable >= 3000, or Sounds.Inside set with Replaceable >= 3000); also|
    /// |           | hanginglichen- (box but soft)                                                          |
    /// | Hard      | collision box and material Plant/Leaves/Wood with Replaceable below 3000 (stumps, ...) |
    /// | None      | everything else                                                                        |
    /// </summary>
    public static class ObstacleClassifier
    {
        const byte Done = 0x20, Grown = 0x10, ClassMask = 0x0f;
        static byte[] cache = new byte[0];

        static readonly ObstacleParams[] table = BuildTable();

        static ObstacleParams[] BuildTable()
        {
            var t = new ObstacleParams[(int)ObstacleClass.Count];
            float inf = float.PositiveInfinity;
            t[(int)ObstacleClass.None] = new ObstacleParams { Cap = inf };
            t[(int)ObstacleClass.Hard] = new ObstacleParams { Cap = inf };
            t[(int)ObstacleClass.Grass] = new ObstacleParams { Resist = 0.12f, Cap = inf, Wobble = 0.0f };
            t[(int)ObstacleClass.Protected] = new ObstacleParams { Resist = 0.06f, Cap = inf };
            t[(int)ObstacleClass.Leaves] = new ObstacleParams
            {
                Resist = 5f, Cap = inf, Wobble = 0.1f,
                BreakMin = 12f, BreakFull = 44f, BreakMaxChance = 0.7f, Hit = 0.5f,
            };
            t[(int)ObstacleClass.Branchy] = new ObstacleParams
            {
                Resist = 8f, Cap = inf, Wobble = 0.45f,
                BreakMin = 24f, BreakFull = 46f, BreakMaxChance = 0.5f, Hit = 2.2f,
            };
            t[(int)ObstacleClass.Bush] = new ObstacleParams
            {
                Resist = 3f, Cap = 6f, Wobble = 0.25f,
                BreakMin = 20f, BreakFull = 44f, BreakMaxChance = 0.5f, Hit = 1.0f,
            };
            return t;
        }

        public static ref readonly ObstacleParams Params(ObstacleClass c) => ref table[(int)c];

        /// <summary>Forget everything (a different world has different block ids).</summary>
        public static void Reset() => cache = new byte[0];

        /// <summary>Class of a block (pos is only used to ask for collision boxes the first time an id is seen).</summary>
        public static ObstacleClass Class(Block b, IBlockAccessor ba, BlockPos pos)
        {
            return (ObstacleClass)(Entry(b, ba, pos) & ClassMask);
        }

        /// <summary>A natural (grown) block of a breakable class: not player-built (placed*) decoration.</summary>
        public static bool IsGrown(Block b, IBlockAccessor ba, BlockPos pos) => (Entry(b, ba, pos) & Grown) != 0;

        /// <summary>True for blocks the terrain adapter must treat as passable when RideThroughLeaves is on.</summary>
        public static bool PassThrough(Block b, IBlockAccessor ba, BlockPos pos)
        {
            switch ((ObstacleClass)(Entry(b, ba, pos) & ClassMask))
            {
                case ObstacleClass.Leaves:
                case ObstacleClass.Branchy:
                case ObstacleClass.Bush:
                case ObstacleClass.Grass:
                    return true;
                default:
                    return false;
            }
        }

        static byte Entry(Block b, IBlockAccessor ba, BlockPos pos)
        {
            int id = b.Id;
            if (id <= 0) return 0;
            byte[] c = cache;
            if ((uint)id < (uint)c.Length)
            {
                byte v = c[id];
                if (v != 0) return v;
            }
            byte e = Compute(b, ba, pos);
            if ((uint)id >= (uint)c.Length)
            {
                var n = new byte[Math.Max(id + 1, Math.Max(4096, c.Length * 2))];
                Array.Copy(c, n, c.Length);
                cache = c = n;
            }
            c[id] = e;
            return e;
        }

        static bool Has(string p, string prefix) => p.StartsWith(prefix, StringComparison.Ordinal);

        static byte Compute(Block b, IBlockAccessor ba, BlockPos pos)
        {
            string p = b.Code?.Path ?? "";
            ObstacleClass cls = Decide(b, p, ba, pos);

            // grown (natural, may break) versus placed (player-built decoration, never breaks)
            bool grown = false;
            if (cls == ObstacleClass.Leaves || cls == ObstacleClass.Branchy)
            {
                bool placed = false;
                string[] parts = p.Split('-');
                for (int i = 1; i < parts.Length; i++)
                {
                    if (parts[i].StartsWith("grown", StringComparison.Ordinal)) grown = true;
                    else if (parts[i].StartsWith("placed", StringComparison.Ordinal)) placed = true;
                }
                if (placed) grown = false;
            }
            else if (cls == ObstacleClass.Bush) grown = true; // the path rules already moved player-grown bushes to Protected

            return (byte)((byte)cls | Done | (grown ? Grown : 0));
        }

        static ObstacleClass Decide(Block b, string p, IBlockAccessor ba, BlockPos pos)
        {
            if (b.IsLiquid()) return ObstacleClass.None;
            Cuboidf[] boxes = null;
            try { boxes = b.GetCollisionBoxes(ba, pos); } catch { }
            bool solid = boxes != null && boxes.Length > 0;
            EnumBlockMaterial mat = b.BlockMaterial;
            string typeName = b.GetType().Name;

            // 2: things the player planted or that feed the player (never broken)
            if (Has(p, "crop-") || Has(p, "deadcrop") || Has(p, "sapling-") || Has(p, "fruitingbushcutting-")
                || Has(p, "fruittree-") || Has(p, "pumpkin") || Has(p, "aquatic") || Has(p, "seaweed")
                || Has(p, "waterlily") || Has(p, "fruitingbush-grown-"))
                return solid ? ObstacleClass.Hard : ObstacleClass.Protected;

            // 3: wild berry bushes (-free and -snow variants alike)
            bool bushPath = Has(p, "fruitingbush-wild-") || Has(p, "bigberrybush-") || Has(p, "smallberrybush-");
            if (bushPath || typeName.IndexOf("BerryBush", StringComparison.Ordinal) >= 0 || b.HasBehavior<BlockBehaviorFruitingBush>())
            {
                if (bushPath && p.IndexOf("-grown", StringComparison.Ordinal) >= 0) return ObstacleClass.Protected; // planted
                return ObstacleClass.Bush;
            }

            // 4, 5: leaves
            if (Has(p, "leavesbranchy-") || Has(p, "leavesbranchystatic-")) return ObstacleClass.Branchy;
            if (Has(p, "leaves-") || Has(p, "leavesnarrow-") || Has(p, "bambooleaves-") || b is BlockLeaves
                || b is BlockLeavesNarrow || typeName == "BlockDynamicTreeFoliage" || mat == EnumBlockMaterial.Leaves)
                return ObstacleClass.Leaves;

            // 6: soft plants without a collision box (and hanging lichen, which only has a selection box in some versions)
            if (Has(p, "hanginglichen-")) return ObstacleClass.Grass;
            if (!solid)
            {
                bool softPath = Has(p, "tallgrass-") || Has(p, "tallplant-") || Has(p, "tallfern") || Has(p, "fern-")
                    || Has(p, "flower-") || Has(p, "herb-") || Has(p, "mushroom-") || Has(p, "wildvine") || Has(p, "lichen-")
                    || Has(p, "fallenleaves");
                if ((mat == EnumBlockMaterial.Plant || mat == EnumBlockMaterial.Snow) && softPath) return ObstacleClass.Grass;
                if (mat == EnumBlockMaterial.Plant && b.Replaceable >= 3000) return ObstacleClass.Grass;
                if (b.Sounds != null && b.Sounds.Inside.Location != null && b.Replaceable >= 3000) return ObstacleClass.Grass;
                return ObstacleClass.None;
            }

            // 7, 8: solid things. Plant / wood material foliage-like blocks with a low Replaceable stay walls.
            if (mat == EnumBlockMaterial.Plant || mat == EnumBlockMaterial.Wood) return ObstacleClass.Hard;
            return ObstacleClass.None;
        }

        // ================================================================== break roll

        /// <summary>Deterministic [0,1) from a block position (splitmix-style integer hash), no allocation.</summary>
        public static float Roll(int x, int y, int z)
        {
            ulong h = (ulong)(uint)x * 0x9E3779B97F4A7C15UL ^ (ulong)(uint)y * 0xC2B2AE3D27D4EB4FUL ^ (ulong)(uint)z * 0x165667B19E3779F9UL;
            h ^= h >> 30; h *= 0xBF58476D1CE4E5B9UL;
            h ^= h >> 27; h *= 0x94D049BB133111EBUL;
            h ^= h >> 31;
            return (float)((h >> 40) / (double)(1UL << 24));
        }

        /// <summary>Chance that a block of this class breaks under a bike going <paramref name="speed"/> b/s (0 below the class threshold).</summary>
        public static float BreakChance(ObstacleClass c, float speed)
        {
            ref readonly ObstacleParams q = ref table[(int)c];
            if (q.BreakMaxChance <= 0 || speed <= q.BreakMin) return 0;
            float f = (speed - q.BreakMin) / Math.Max(1f, q.BreakFull - q.BreakMin);
            return q.BreakMaxChance * (f > 1f ? 1f : f);
        }
    }
}
