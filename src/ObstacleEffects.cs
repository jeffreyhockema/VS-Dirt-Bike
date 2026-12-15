using System;
using DirtBike.Sim;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.MathTools;

namespace DirtBike
{
    /// <summary>
    /// Client-side feedback of the 2.1 obstacle and water model for the bike the local player drives:
    /// rustle / swish / twig one-shots (rate and volume from foliage density x speed), falling leaf debris,
    /// the break sound + debris + jolt the server cannot give the rider (it excludes the breaking player from its
    /// sound broadcast), and splash / fording sounds. Other players' bikes need nothing here: remote clients get
    /// the vanilla break sound and particles from the server.
    ///
    /// Everything is a one-shot (no loops, nothing to dispose): only <see cref="Update"/> runs per frame and it
    /// allocates nothing (static asset locations, one reused particle properties object).
    /// </summary>
    public sealed class ObstacleEffects : IDisposable
    {
        // vanilla assets (verified under assets\survival\sounds)
        static readonly AssetLocation[] Rustle =
        {
            new AssetLocation("game:sounds/walk/inside/leafy/bushrustle1"), new AssetLocation("game:sounds/walk/inside/leafy/bushrustle2"),
            new AssetLocation("game:sounds/walk/inside/leafy/bushrustle3"), new AssetLocation("game:sounds/walk/inside/leafy/bushrustle4"),
            new AssetLocation("game:sounds/walk/inside/leafy/bushrustle5"),
        };
        static readonly AssetLocation[] Swish =
        {
            new AssetLocation("game:sounds/walk/grass1"), new AssetLocation("game:sounds/walk/grass2"), new AssetLocation("game:sounds/walk/grass3"),
        };
        static readonly AssetLocation Plant = new AssetLocation("game:sounds/block/plant");
        static readonly AssetLocation StickBreak = new AssetLocation("game:sounds/block/stickbreak");
        static readonly AssetLocation SmallSplash = new AssetLocation("game:sounds/environment/smallsplash");
        static readonly AssetLocation MediumSplash = new AssetLocation("game:sounds/environment/mediumsplash");
        static readonly AssetLocation[] LargeSplash =
        {
            new AssetLocation("game:sounds/environment/largesplash1"), new AssetLocation("game:sounds/environment/largesplash2"),
        };
        static readonly AssetLocation[] Ford =
        {
            new AssetLocation("game:sounds/walk/water1"), new AssetLocation("game:sounds/walk/water2"),
        };

        readonly ICoreClientAPI capi;
        readonly EntityDirtBike bike;
        readonly SimpleParticleProperties leafProps;
        readonly Random rnd = new Random();
        readonly DirtBikeModSystem modSys;
        readonly BlockPos tmpPos = new BlockPos(0, 0, 0, 0);
        float rustleTimer, fordTimer, leafAccum, twigTimer;

        public ObstacleEffects(ICoreClientAPI capi, EntityDirtBike bike)
        {
            this.capi = capi;
            this.bike = bike;
            modSys = capi.ModLoader.GetModSystem<DirtBikeModSystem>();
            leafProps = new SimpleParticleProperties(1, 1, ColorUtil.ToRgba(230, 90, 130, 60), new Vec3d(), new Vec3d(),
                new Vec3f(), new Vec3f(), 1.4f, 0.35f, 0.12f, 0.3f, EnumParticleModel.Cube)
            {
                WindAffectednes = 0.4f,
                ShouldDieInLiquid = true,
            };
        }

        public void Dispose() { }

        static float Clamp01(float v) => v < 0 ? 0 : v > 1 ? 1 : v;

        float Rand() => (float)rnd.NextDouble();

        void Play(AssetLocation sound, double x, double y, double z, float volume, float pitch = 0)
        {
            if (volume <= 0.01f) return;
            if (pitch > 0) capi.World.PlaySoundAt(sound, x, y, z, null, pitch, 28, volume);
            else capi.World.PlaySoundAt(sound, x, y, z, null, true, 28, volume);
        }

        // ================================================================== per frame (rider's client)

        /// <summary>Called once per frame from the renderer. Does nothing unless the local player drives this bike.</summary>
        public void Update(BikePose pose, float dt, DirtBikeConfig cfg)
        {
            var phys = bike.Physics;
            if (phys == null || !phys.LocallySimulated || !phys.HasLiveSim || cfg.ObstacleSoundVolume <= 0) return;
            float vol = cfg.ObstacleSoundVolume;
            float speed = Math.Abs(pose.Speed);

            ObstacleField f = phys.Obstacles;
            float norm = Clamp01(speed / 24f);
            if (f.Density > 0.12f && speed > 1.5f && f.DominantBlock != null)
            {
                rustleTimer -= dt;
                ObstacleClass dom = f.Dominant;
                if (rustleTimer <= 0)
                {
                    float density = Math.Min(2.5f, f.Density);
                    rustleTimer = (0.62f - 0.34f * norm) * (0.85f + 0.3f * Rand());
                    float v = Clamp01(0.12f + 0.22f * density) * (0.35f + 0.65f * norm) * vol;
                    double px = pose.X, py = pose.BaseY + 0.9, pz = pose.Z;
                    if (dom == ObstacleClass.Grass)
                        Play(Swish[rnd.Next(Swish.Length)], px, pose.BaseY + 0.3, pz, v * 0.5f, 0.9f + 0.4f * norm);
                    else
                        Play(Rustle[rnd.Next(Rustle.Length)], px, py, pz, v, 0.85f + 0.3f * Rand());
                }
                if (dom == ObstacleClass.Branchy || dom == ObstacleClass.Bush)
                {
                    // twigs snapping and scraping: sparse, louder with speed
                    twigTimer -= dt;
                    if (twigTimer <= 0 && speed > 4f)
                    {
                        twigTimer = 0.25f + 0.5f * Rand();
                        Play(dom == ObstacleClass.Branchy ? StickBreak : Plant, pose.X, pose.BaseY + 0.9, pose.Z,
                            Clamp01(0.15f + 0.3f * norm) * vol, 0.8f + 0.5f * Rand());
                    }
                }
                if (cfg.Particles && dom != ObstacleClass.Grass) SpawnLeafDebris(pose, f, dt, norm);
            }
            else
            {
                rustleTimer = Math.Min(rustleTimer, 0.1f);
                leafAccum = 0;
            }

            // fording: splashing sounds while the wheels are in shallow water and the bike moves
            if (pose.OnWater && !pose.InDeepWater && speed > 2.5f && !pose.Airborne)
            {
                fordTimer -= dt;
                if (fordTimer <= 0)
                {
                    fordTimer = (0.5f - 0.3f * norm) * (0.8f + 0.4f * Rand());
                    float v = (pose.Skimming ? 0.5f : 0.3f) + 0.5f * norm;
                    Play(Ford[rnd.Next(Ford.Length)], pose.X, pose.BaseY + 0.1, pose.Z, Clamp01(v) * vol, 0.9f + 0.3f * Rand());
                }
            }
            else fordTimer = 0;
        }

        void SpawnLeafDebris(BikePose pose, ObstacleField f, float dt, float norm)
        {
            leafAccum += dt * Math.Min(2.5f, f.Density) * (3f + 14f * norm);
            if (leafAccum < 1f) return;
            int n = Math.Min(6, (int)leafAccum);
            leafAccum -= (int)leafAccum;
            Block b = f.DominantBlock;
            tmpPos.SetDimension(bike.Pos.Dimension);
            tmpPos.Set(f.DomX, f.DomY, f.DomZ);
            int color = b.GetRandomColor(capi, tmpPos, BlockFacing.UP);
            leafProps.Color = (color & 0x00ffffff) | (225 << 24);
            double fx = Math.Sin(pose.Yaw), fz = Math.Cos(pose.Yaw);
            leafProps.MinPos.Set(f.DomX + 0.15, f.DomY + 0.2, f.DomZ + 0.15);
            leafProps.AddPos.Set(0.7, 0.6, 0.7);
            float back = -0.12f * pose.Speed;
            leafProps.MinVelocity.Set((float)(fx * back) - 0.6f, 0.1f, (float)(fz * back) - 0.6f);
            leafProps.AddVelocity.Set(1.2f, 1.2f, 1.2f);
            leafProps.MinQuantity = n;
            leafProps.AddQuantity = 0;
            capi.World.SpawnParticles(leafProps);
        }

        // ================================================================== events

        /// <summary>The server broke these blocks for us: sound, debris, and a jolt through the sim.</summary>
        public void OnBreaks(ObstacleBreakMsg msg)
        {
            var phys = bike.Physics;
            if (msg?.X == null || phys == null || !phys.LocallySimulated) return;
            float vol = modSys?.Config.ObstacleSoundVolume ?? 1f;
            float hit = 0;
            int n = Math.Min(msg.X.Length, Math.Min(msg.Y.Length, Math.Min(msg.Z.Length, Math.Min(msg.Class.Length, msg.BlockId.Length))));
            for (int i = 0; i < n && i < 16; i++)
            {
                Block b = capi.World.GetBlock(msg.BlockId[i]);
                if (b == null || b.Id == 0) continue;
                var c = (ObstacleClass)msg.Class[i];
                double x = msg.X[i] + 0.5, y = msg.Y[i] + 0.5, z = msg.Z[i] + 0.5;
                if (vol > 0)
                {
                    if (b.Sounds != null && b.Sounds.Break.Location != null)
                        capi.World.PlaySoundAt(b.Sounds.Break, x, y, z, bike.Pos.Dimension, null, vol);
                    else Play(Plant, x, y, z, vol);
                    if (c == ObstacleClass.Branchy) Play(StickBreak, x, y, z, 0.7f * vol, 0.85f + 0.3f * Rand());
                }
                capi.World.SpawnCubeParticles(new Vec3d(x, y, z), new ItemStack(b), 0.45f, c == ObstacleClass.Branchy ? 14 : 9, 0.7f, null,
                    new Vec3f(0f, 0.6f, 0f));
                float h = ObstacleClassifier.Params(c).Hit;
                if (h > hit) hit = h;
            }
            if (hit > 0 && phys.HasLiveSim) phys.Sim.ObstacleHit(hit);
        }

        /// <summary>The sim reported a splash (entry, landing on water, end of a skim): sound by strength (b/s).</summary>
        public void OnSplash(BikePose pose, float strength, DirtBikeConfig cfg)
        {
            float v = Clamp01(0.25f + strength / 22f) * cfg.ObstacleSoundVolume;
            AssetLocation s = strength < 4f ? SmallSplash : strength < 11f ? MediumSplash : LargeSplash[rnd.Next(LargeSplash.Length)];
            Play(s, pose.X, pose.BaseY + 0.2, pose.Z, v);
        }
    }
}
