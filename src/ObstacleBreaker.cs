using System;
using System.Collections.Generic;
using ProtoBuf;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.MathTools;
using Vintagestory.API.Server;

namespace DirtBike
{
    /// <summary>Server -> rider client: these blocks were just broken by your bike (the server excludes the rider from the break sound / particles).</summary>
    [ProtoContract]
    public class ObstacleBreakMsg
    {
        [ProtoMember(1)] public long BikeId;
        [ProtoMember(2)] public int[] X;
        [ProtoMember(3)] public int[] Y;
        [ProtoMember(4)] public int[] Z;
        /// <summary><see cref="ObstacleClass"/> of each block.</summary>
        [ProtoMember(5)] public int[] Class;
        /// <summary>Block id each position held before the break (the client may already have the air block).</summary>
        [ProtoMember(6)] public int[] BlockId;
    }

    /// <summary>Rider client -> server: the bike is in deep water, unmount everyone from it.</summary>
    [ProtoContract]
    public class DismountRequestMsg
    {
        [ProtoMember(1)] public long BikeId;
    }

    /// <summary>
    /// Server-authoritative breaking of foliage by a ridden bike (design 3). The rider's client simulates the
    /// bike and sends its position at about 15 Hz; each server physics tick this object looks at where the
    /// entity is now, and when it moved sweeps the bike's footprint along the segment since the last distinct
    /// position. For every grown leaf / branchy leaf block (bushes only with BreakBushes) in that sweep it rolls
    /// deterministically from (block position, segment speed): the chance is zero below a per-class speed and
    /// rises with speed (slow pushing never breaks). A winning block needs land-claim / privilege clearance for
    /// the rider (TestAccess BuildOrBreak, which BreakBlock itself does not check), then BreakBlock with the rider
    /// as the breaking player. At most <see cref="BreaksPerSecond"/> breaks per bike (token bucket); a block that
    /// is skipped for the rate limit stays solid and is simply tried again at the next position update.
    /// </summary>
    public sealed class ObstacleBreaker
    {
        public const float BreaksPerSecond = 8f;
        public const float Burst = 6f;
        public const int MaxPerUpdate = 8;
        const double MaxSegment = 12.0;

        /// <summary>Test seam: replaces the land-claim test (return true = may break).</summary>
        public System.Func<IPlayer, BlockPos, bool> AccessCheck;

        // ---- counters (diagnostics, test mod)
        public int Broken, Denied, RateLimited, Sweeps, Eligible;
        public readonly int[] BrokenByClass = new int[(int)ObstacleClass.Count];
        public float LastSpeed;

        readonly FootprintScan scan = new FootprintScan();
        readonly BlockPos pos = new BlockPos(0, 0, 0, 0);
        readonly HashSet<long> visited = new HashSet<long>();
        readonly long[] deniedKey = new long[16];
        readonly double[] deniedUntil = new double[16];
        int deniedNext;
        double lastX, lastY, lastZ;
        bool have;
        float acc, tokens = Burst;
        double clock;
        readonly int[] bx = new int[MaxPerUpdate], by = new int[MaxPerUpdate], bz = new int[MaxPerUpdate];
        readonly int[] bc = new int[MaxPerUpdate], bid = new int[MaxPerUpdate];

        /// <summary>Forget the last position (mount, dismount, teleport).</summary>
        public void Reset()
        {
            have = false; acc = 0;
        }

        static long Key(int x, int y, int z) => ((long)(x & 0x3FFFFFF) << 38) | ((long)(z & 0x3FFFFFF) << 12) | (long)(y & 0xFFF);

        /// <summary>
        /// Call once per server physics tick while a player drives the bike. <paramref name="rider"/> is the
        /// player used for the claim test and as the breaking player; <paramref name="notify"/> gets the batch of
        /// breaks of this call (for the rider's client). Returns the number of blocks broken.
        /// </summary>
        public int Update(ICoreServerAPI sapi, Entity bike, IPlayer rider, DirtBikeConfig cfg, float dt, Action<ObstacleBreakMsg> notify)
        {
            clock += dt;
            tokens = Math.Min(Burst, tokens + dt * BreaksPerSecond);
            acc += dt;
            EntityPos p = bike.Pos;
            if (!have)
            {
                lastX = p.X; lastY = p.Y; lastZ = p.Z; have = true; acc = 0;
                return 0;
            }
            double dx = p.X - lastX, dz = p.Z - lastZ;
            double d = Math.Sqrt(dx * dx + dz * dz);
            if (d < 1e-3)
            {
                if (acc > 0.5f) acc = 0.5f; // standing still: no movement to sweep (a resume then under-, never over-estimates the speed)
                return 0;
            }
            if (acc > 1.0f || d > MaxSegment)
            {
                // a gap in the updates or a teleport: do not sweep across it
                lastX = p.X; lastY = p.Y; lastZ = p.Z; acc = 0;
                return 0;
            }
            // d / acc alone is noisy: position packets (15 Hz) reach the server in bursts, so a segment of one packet
            // interval can be divided by a single tick. The networked Motion (blocks per 1/60 s, set by the driving
            // client every tick) is the real speed; the distance estimate (never over a 1/15 s window) only caps it.
            float byDist = (float)(d / Math.Max(1.0 / 15.0, acc));
            double mx = p.Motion.X * 60, mz = p.Motion.Z * 60;
            float byMotion = (float)Math.Sqrt(mx * mx + mz * mz);
            float speed = byMotion > 0.01f ? Math.Min(byMotion, byDist) : byDist;
            LastSpeed = speed;
            double sy = lastY, ey = p.Y;
            double fx = lastX, fz = lastZ;
            lastX = p.X; lastY = p.Y; lastZ = p.Z; acc = 0;

            if (cfg == null || !cfg.ObstacleBreaking || !cfg.RideThroughLeaves) return 0;
            Sweeps++;
            bool bushes = cfg.BreakBushes;
            IBlockAccessor ba = sapi.World.BlockAccessor;
            int dim = p.Dimension;
            pos.SetDimension(dim);
            visited.Clear();
            int n = 0;

            int steps = Math.Max(1, (int)Math.Ceiling(d / 0.5));
            for (int s = 1; s <= steps && n < MaxPerUpdate; s++)
            {
                double t = (double)s / steps;
                double cx = fx + dx * t, cz = fz + dz * t, cy = sy + (ey - sy) * t;
                scan.Collect(cx, cz, p.Yaw, -0.3, 1.0, 0.35, cy + 0.2, cy + 1.7, 0.4f);
                for (int i = 0; i < scan.Count && n < MaxPerUpdate; i++)
                {
                    int x = scan.X[i], y = scan.Y[i], z = scan.Z[i];
                    if (!visited.Add(Key(x, y, z))) continue;
                    pos.Set(x, y, z);
                    Block b = ba.GetBlock(pos, BlockLayersAccess.MostSolid);
                    if (b == null || b.Id == 0) continue;
                    ObstacleClass c = ObstacleClassifier.Class(b, ba, pos);
                    if (c != ObstacleClass.Leaves && c != ObstacleClass.Branchy && !(c == ObstacleClass.Bush && bushes)) continue;
                    if (!ObstacleClassifier.IsGrown(b, ba, pos)) continue;
                    Eligible++;
                    float chance = ObstacleClassifier.BreakChance(c, speed);
                    if (chance <= 0 || ObstacleClassifier.Roll(x, y, z) >= chance) continue;
                    if (IsDenied(Key(x, y, z))) continue;
                    if (!Allowed(sapi, rider, pos))
                    {
                        Deny(Key(x, y, z));
                        Denied++;
                        continue;
                    }
                    if (tokens < 1f) { RateLimited++; continue; }
                    tokens -= 1f;
                    ba.BreakBlock(pos, rider, 1f);
                    Broken++;
                    BrokenByClass[(int)c]++;
                    bx[n] = x; by[n] = y; bz[n] = z; bc[n] = (int)c; bid[n] = b.Id;
                    n++;
                }
            }

            if (n > 0 && notify != null)
            {
                var msg = new ObstacleBreakMsg
                {
                    BikeId = bike.EntityId,
                    X = new int[n], Y = new int[n], Z = new int[n], Class = new int[n], BlockId = new int[n],
                };
                Array.Copy(bx, msg.X, n); Array.Copy(by, msg.Y, n); Array.Copy(bz, msg.Z, n);
                Array.Copy(bc, msg.Class, n); Array.Copy(bid, msg.BlockId, n);
                notify(msg);
            }
            return n;
        }

        bool Allowed(ICoreServerAPI sapi, IPlayer rider, BlockPos at)
        {
            if (AccessCheck != null) return AccessCheck(rider, at);
            if (rider == null) return false;
            return sapi.World.Claims.TestAccess(rider, at, EnumBlockAccessFlags.BuildOrBreak) == EnumWorldAccessResponse.Granted;
        }

        bool IsDenied(long key)
        {
            for (int i = 0; i < deniedKey.Length; i++)
                if (deniedKey[i] == key && deniedUntil[i] > clock) return true;
            return false;
        }

        void Deny(long key)
        {
            deniedKey[deniedNext] = key;
            deniedUntil[deniedNext] = clock + 3.0; // do not ask the claim system about the same block at every position update
            deniedNext = (deniedNext + 1) % deniedKey.Length;
        }
    }
}
