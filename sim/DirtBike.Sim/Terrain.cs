using System;

namespace DirtBike.Sim
{
    // CONTRACT FILE. The simulation core (BikeSim) only ever sees the world through ITerrain, so it can run
    // both inside Vintage Story and in the offline test harness. No Vintage Story types in this folder.

    public enum SurfaceKind : byte
    {
        Hard = 0,   // stone, brick, metal, packed paths
        Soil,       // dirt, grass
        Gravel,
        Sand,
        Snow,
        Ice,
        Mud,        // peat, clay, farmland, wet soil
        Wood,
        Foliage,    // leaves used as a floor
        Water,
    }

    /// <summary>What the tyres feel. All values are blended smoothly by the sim, never applied as steps.</summary>
    public struct SurfaceProps
    {
        /// <summary>Friction coefficient (1.0 = good dirt for a knobby tyre, 0.3 = ice).</summary>
        public float Grip;
        /// <summary>Extra rolling resistance, blocks/s² at full sink (0 = pavement, 3 = deep sand).</summary>
        public float Drag;
        /// <summary>How far the wheels sink in at a standstill, blocks (0 .. 0.15).</summary>
        public float Sink;
        /// <summary>Small-scale roughness 0..1 (drives chatter/particles, not ride height).</summary>
        public float Roughness;
        public SurfaceKind Kind;

        public static SurfaceProps Default => new SurfaceProps { Grip = 1f, Drag = 0.3f, Sink = 0f, Roughness = 0.2f, Kind = SurfaceKind.Hard };
    }

    /// <summary>One block column, as seen from a reference height (see ITerrain.Column).</summary>
    public struct ColumnInfo
    {
        /// <summary>False if the chunk is not loaded: the sim treats the column as an impassable wall.</summary>
        public bool Loaded;
        /// <summary>
        /// True if the column is solid at refY + ReachUp, i.e. whatever is here towers over the bike and cannot
        /// be climbed (cliff face, tree trunk, building). HasFloor is false in that case.
        /// </summary>
        public bool Wall;
        /// <summary>True if a walkable top was found between refY + ReachUp and refY - ReachDown.</summary>
        public bool HasFloor;
        /// <summary>World Y of that walkable top (top of the highest collision box under the sample point).</summary>
        public double FloorY;
        /// <summary>World Y of the underside of the first solid above FloorY; +infinity if open sky.</summary>
        public double CeilingY;
        /// <summary>World Y of the liquid surface if liquid stands above FloorY (or with no floor in range); NaN if none.</summary>
        public double LiquidY;
        /// <summary>Surface material of the floor block (snow layer on top wins). Water props if only liquid.</summary>
        public SurfaceProps Props;
    }

    /// <summary>Default column search band of the terrain adapters (0.302: momentum steps of up to 3 blocks need 3.6 up).</summary>
    public static class Reach
    {
        public const double Up = 3.6;
    }

    public interface ITerrain
    {
        /// <summary>How far above refY a floor is still reported (anything solid there or higher is a Wall).</summary>
        double ReachUp { get; }
        /// <summary>How far below refY the search for a floor goes.</summary>
        double ReachDown { get; }

        /// <summary>Called once at the start of every physics tick; implementations drop per-tick caches here.</summary>
        void BeginTick();

        /// <summary>
        /// Describes block column (bx, bz) as seen from height refY, sampled at the column centre.
        /// Must be cheap when called many times per tick for the same column with different refY
        /// (cache the column's solid spans, resolve refY against the cached spans).
        /// Must be a pure function of the world: same inputs, same answer.
        /// </summary>
        ColumnInfo Column(int bx, int bz, double refY);
    }
}
