using System;
using DirtBike.Sim;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.MathTools;
using Vintagestory.GameContent;

namespace DirtBike
{
    /// <summary>
    /// Draws the bike from <see cref="EntityDirtBike.Pose"/> (latched once per frame, see EntityDirtBike for the
    /// timing), drives the wheel / steering animations, and owns all client-side feedback: engine sound,
    /// dust / roost / spray / exhaust particles, landing thumps and camera shake. (The riding camera is
    /// BikeChaseCamera, a Before-stage renderer of its own.)
    ///
    /// Nothing here feeds back into the physics or the camera position, and every per-frame filter is an exact
    /// exponential step (stable and frame-rate independent for any frame time).
    /// </summary>
    public class DirtBikeRenderer : EntityShapeRenderer
    {
        readonly EntityDirtBike bike;
        DirtBikeModSystem modSys;
        DirtBikeConfig Cfg => modSys?.Config ?? defaultCfg;
        static readonly DirtBikeConfig defaultCfg = new DirtBikeConfig();

        // cosmetic animation state
        double wheelAngleF, wheelAngleR;
        float rearWheelSpeed, steerVis;
        readonly BlockPos tmpPos = new BlockPos(0, 0, 0, 0);

        // sound
        ILoadedSound engineSound;
        bool engineSoundFailed;
        float rpm, wet, ford;
        bool wasOccupied;

        // particles
        float dustAccum, exhaustAccum, sprayAccum;
        readonly SimpleParticleProperties dustProps;
        readonly SimpleParticleProperties sprayProps;
        readonly SimpleParticleProperties exhaustProps;

        public DirtBikeRenderer(Entity entity, ICoreClientAPI api) : base(entity, api)
        {
            bike = entity as EntityDirtBike;
            modSys = api.ModLoader.GetModSystem<DirtBikeModSystem>();
            DoRenderHeldItem = false;
            shouldSwivelFromMotion = false;
            glitchAffected = false;

            dustProps = new SimpleParticleProperties(1, 1, ColorUtil.ToRgba(180, 120, 100, 80), new Vec3d(), new Vec3d(),
                new Vec3f(), new Vec3f(), 1.2f, 0.15f, 0.6f, 1.6f, EnumParticleModel.Quad)
            {
                SizeEvolve = EvolvingNatFloat.create(EnumTransformFunction.LINEAR, 1.5f),
                OpacityEvolve = EvolvingNatFloat.create(EnumTransformFunction.LINEAR, -180f),
                WindAffected = true,
            };
            sprayProps = new SimpleParticleProperties(1, 1, ColorUtil.ToRgba(200, 230, 240, 255), new Vec3d(), new Vec3d(),
                new Vec3f(), new Vec3f(), 0.7f, 0.9f, 0.3f, 0.8f, EnumParticleModel.Cube)
            {
                OpacityEvolve = EvolvingNatFloat.create(EnumTransformFunction.LINEAR, -150f),
                ShouldDieInLiquid = false,
            };
            exhaustProps = new SimpleParticleProperties(1, 1, ColorUtil.ToRgba(90, 70, 70, 70), new Vec3d(), new Vec3d(),
                new Vec3f(), new Vec3f(), 0.8f, -0.02f, 0.25f, 0.5f, EnumParticleModel.Quad)
            {
                SizeEvolve = EvolvingNatFloat.create(EnumTransformFunction.LINEAR, 1.2f),
                OpacityEvolve = EvolvingNatFloat.create(EnumTransformFunction.LINEAR, -90f),
                WindAffected = true,
            };
        }

        EntityPlayer Self => capi.World.Player?.Entity;

        protected override void determineSidewaysSwivel(float dt)
        {
            nowSwivelRad = 0;
        }

        static readonly float[] ScaleVec = new float[3];

        static float Exp1(float dt, float rate) => 1f - (float)Math.Exp(-dt * rate);

        // ================================================================== per frame (Before stage, 0.4)

        public override void BeforeRender(float dt)
        {
            base.BeforeRender(dt);
            if (bike == null || Self == null) return;
            if (capi.IsGamePaused || !(dt > 0))
            {
                bike.LatchRenderPose();
                return;
            }

            // hand-over checks, remote estimate, and the latch of this frame's pose (before the physics ticks)
            bike.FrameUpdate(dt);
            BikePose pose = bike.Pose;

            ConsumeEvents(pose);
            UpdateWheelsAndSteer(pose, dt);
            UpdateAnimations();
            UpdateSound(pose, dt);
            bike.Effects?.Update(pose, dt, Cfg);
            if (Cfg.Particles) SpawnParticles(pose, Math.Min(dt, 0.25f));
        }

        void ConsumeEvents(BikePose pose)
        {
            var phys = bike.Physics;
            bool mounted = bike.LocalPlayerMounted;
            if (phys != null && phys.LocallySimulated)
            {
                BikeEvents e = phys.TakeEvents();
                if (e.LandImpact > 0) OnLanded(pose, e.LandImpact, true);
                else if (e.BottomOut > 3) OnLanded(pose, e.BottomOut * 1.5f, true);
                if (e.WallImpact > 0) OnWallHit(pose, e.WallImpact, true);
                if (e.Splash)
                {
                    bike.Effects?.OnSplash(pose, e.SplashStrength, Cfg);
                    if (Cfg.Particles) SpawnSplash(pose, e.SplashStrength);
                }
            }
            else
            {
                float impact = bike.Estimator.LandImpact;
                bike.Estimator.LandImpact = 0;
                if (impact > 0) OnLanded(pose, impact, mounted);
            }
        }

        void UpdateWheelsAndSteer(BikePose pose, float dt)
        {
            float speed = pose.Speed;
            // rear wheel: spins up with wheelspin and when revving in the air (cosmetic)
            float target = speed * (1f + 2.5f * pose.RearSlip);
            if (pose.Airborne && pose.Throttle > 0.5f) target = Math.Max(Math.Abs(speed), 22f) * (speed < 0 ? -1 : 1);
            rearWheelSpeed += (target - rearWheelSpeed) * Exp1(dt, 8f);
            float wr = Math.Max(0.1f, pose.WheelRadius);
            wheelAngleF = GameMath.Mod(wheelAngleF + speed * dt / wr, GameMath.TWOPI);
            wheelAngleR = GameMath.Mod(wheelAngleR + rearWheelSpeed * dt / wr, GameMath.TWOPI);
            steerVis += (pose.Steer - steerVis) * Exp1(dt, 12f);
        }

        void UpdateAnimations()
        {
            var am = entity.AnimManager;
            if (am?.Animator == null) return;
            SetFrame(am, "wheelspinfront", (float)(wheelAngleF / GameMath.TWOPI * 35.0));
            SetFrame(am, "wheelspinrear", (float)(wheelAngleR / GameMath.TWOPI * 35.0));
            SetFrame(am, "steer", GameMath.Clamp(10f + steerVis * 10f, 0f, 19.99f));
        }

        static void SetFrame(IAnimationManager am, string code, float frame)
        {
            if (!am.IsAnimationActive(code)) am.StartAnimation(code);
            RunningAnimation state = am.GetAnimationState(code);
            if (state == null) return;
            state.CurrentFrame = GameMath.Clamp(frame, 0f, 34.999f);
            state.BlendedWeight = 1f;
            state.EasingFactor = 1f;
        }

        // ================================================================== events

        void OnLanded(BikePose pose, float impact, bool local)
        {
            if (impact < 6) return;
            float vol = GameMath.Clamp((impact - 6) / 14f, 0.15f, 1f);
            capi.World.PlaySoundAt(new AssetLocation("game:sounds/thud"), pose.X, pose.BaseY, pose.Z, null, true, 24, vol);
            if (local && Cfg.CameraShake) capi.World.AddCameraShake(Math.Min(0.3f, (impact - 6) * 0.025f));
            if (Cfg.Particles) SpawnImpactDust(pose, impact);
        }

        void OnWallHit(BikePose pose, float impact, bool local)
        {
            if (impact < 5) return;
            float vol = GameMath.Clamp((impact - 5) / 15f, 0.2f, 1f);
            capi.World.PlaySoundAt(new AssetLocation("game:sounds/thud"), pose.X, pose.BaseY + 0.5, pose.Z, null, true, 24, vol);
            if (local && Cfg.CameraShake) capi.World.AddCameraShake(Math.Min(0.35f, impact * 0.02f));
        }

        // ================================================================== model matrix

        public override void DoRender3DOpaque(float dt, bool isShadowPass)
        {
            EntityPlayer self = Self;
            if (isSpectator || bike == null || self == null)
            {
                base.DoRender3DOpaque(dt, isShadowPass);
                return;
            }

            BikePose pose = bike.Pose; // after the physics window: this frame's latch
            double dimY = entity.Pos.InternalY - entity.Pos.Y;

            // Reference point. When we sit on this bike the camera and our own model are on our seat, so draw the
            // bike relative to the render-time seat: bike and rider are then rigid by construction. Otherwise the
            // camera. Differences are taken in double before the cast (world coordinates can be ~500000).
            double rx, ry, rz;
            IMountableSeat mySeat = self.MountedOn;
            if (mySeat != null && mySeat.Entity == entity)
            {
                EntityPos sp = mySeat.SeatPosition;
                rx = sp.X; ry = sp.InternalY; rz = sp.Z;
            }
            else
            {
                Vec3d cam = self.CameraPos;
                rx = cam.X; ry = cam.Y; rz = cam.Z;
            }

            Mat4f.Identity(ModelMat);
            Mat4f.Translate(ModelMat, ModelMat, (float)(pose.X - rx), (float)(pose.BaseY + dimY - ry), (float)(pose.Z - rz));
            Mat4f.Mul(ModelMat, ModelMat, pose.Body.Values);
            float size = entity.Properties.Client.Size;
            ScaleVec[0] = ScaleVec[1] = ScaleVec[2] = size;
            Mat4f.Scale(ModelMat, ModelMat, ScaleVec);
            Mat4f.Translate(ModelMat, ModelMat, -0.5f, 0f, -0.5f);

            Vec3d cameraPos = self.CameraPos;
            OriginPos.Set((float)(pose.X - cameraPos.X), (float)(pose.BaseY + dimY - cameraPos.Y), (float)(pose.Z - cameraPos.Z));

            if (isShadowPass)
            {
                DoRender3DAfterOIT(dt, true);
            }
        }

        // ================================================================== sound

        void UpdateSound(BikePose pose, float dt)
        {
            bool occupied = bike.Rider != null;
            DirtBikeConfig cfg = Cfg;

            if (occupied && !wasOccupied)
            {
                capi.World.PlaySoundAt(new AssetLocation(bike.Profile.EngineRev), pose.X, pose.BaseY, pose.Z, null, true, 32, cfg.EngineVolume);
                rpm = 0.6f;
            }
            wasOccupied = occupied;

            if (occupied && engineSound == null && !engineSoundFailed && cfg.EngineVolume > 0)
            {
                engineSound = capi.World.LoadSound(new SoundParams
                {
                    Location = new AssetLocation(bike.Profile.EngineLoop),
                    ShouldLoop = true,
                    DisposeOnFinish = false,
                    Position = new Vec3f((float)pose.X, (float)pose.BaseY + 0.5f, (float)pose.Z),
                    Range = 48,
                    ReferenceDistance = 4,
                    Volume = 0.01f,
                    SoundType = EnumSoundType.Entity,
                });
                if (engineSound == null) engineSoundFailed = true;
                else engineSound.Start();
            }

            if (engineSound == null) return;

            if (!occupied)
            {
                StopEngineSound();
                return;
            }

            // Engine rpm: four virtual gears give the familiar rising/falling "braaap" while accelerating
            double max = cfg.MaxSpeed;
            double frac = Math.Abs(pose.Speed) / Math.Max(1, max);
            float throttle = pose.Throttle;
            float target;
            if (pose.Airborne && throttle > 0.5f) target = 1.05f;
            else
            {
                double g = frac * 4;
                int gear = Math.Min(3, (int)g);
                double inGear = gear >= 3 ? (frac * 4 - 3) / 1.6 : g - gear;
                target = (float)(0.42 + 0.55 * GameMath.Clamp(inGear, 0, 1.2));
                if (frac < 0.05) target = 0.2f + 0.25f * throttle; // idle / revving at a standstill
                else target += 0.08f * throttle;
                // wheelspin: the engine flares above what the road speed says
                if (pose.RearSlip > 0.1f && throttle > 0.3f) target = Math.Max(target, 0.6f + 0.55f * Math.Min(1f, pose.RearSlip));
                // lugging up a climb: the engine bogs down (lower revs) while working hard
                target -= 0.12f * pose.EngineLoad;
            }
            // planing across water the rear wheel has no bite: the engine screams on the throttle
            if (pose.Skimming && throttle > 0.3f) target = Math.Max(target, 0.95f);
            rpm += (target - rpm) * Exp1(dt, 9f);

            // water: muffled and lower while fording, cut once the bike is under (2.1)
            float wetTarget = pose.InDeepWater ? 1f : 0f;
            float fordTarget = pose.OnWater && !pose.Skimming && !pose.InDeepWater ? 1f : 0f;
            wet += (wetTarget - wet) * Exp1(dt, 12f);
            ford += (fordTarget - ford) * Exp1(dt, 6f);

            engineSound.SetPosition((float)pose.X, (float)pose.BaseY + 0.5f, (float)pose.Z);
            engineSound.SetPitch(GameMath.Clamp((0.55f + rpm * 1.45f) * (1f - 0.18f * ford) * bike.Profile.EnginePitch, 0.3f, 2.4f));
            float level = 0.45f + 0.55f * GameMath.Clamp(rpm, 0, 1) + 0.2f * pose.EngineLoad;
            engineSound.SetVolume(cfg.EngineVolume * level * (1f - 0.5f * ford) * (1f - wet));
        }

        /// <summary>
        /// The engine skips BeforeRender for a frustum-culled / out-of-range bike, so the loop would keep playing at
        /// its last place after the rider got off. Called from the bike's client game tick while it is not rendered:
        /// stops the loop when nobody sits on it, otherwise keeps it at the bike's position.
        /// </summary>
        public void UpdateSoundCulled()
        {
            if (engineSound == null) return;
            if (bike?.Rider == null)
            {
                wasOccupied = false;
                StopEngineSound();
                return;
            }
            EntityPos p = entity.Pos;
            engineSound.SetPosition((float)p.X, (float)p.Y + 0.5f, (float)p.Z);
        }

        void StopEngineSound()
        {
            if (engineSound == null) return;
            engineSound.Stop();
            engineSound.Dispose();
            engineSound = null;
        }

        // ================================================================== particles

        /// <summary>Topmost solid block at or just under a wheel contact point (the contact line may sit inside a block top).</summary>
        Block GroundBlockAt(double x, double y, double z, out BlockPos at)
        {
            IBlockAccessor ba = capi.World.BlockAccessor;
            tmpPos.SetDimension(entity.Pos.Dimension);
            int bx = (int)Math.Floor(x), bz = (int)Math.Floor(z);
            int top = (int)Math.Floor(y + 0.6), bottom = (int)Math.Floor(y - 1.2);
            for (int by = top; by >= bottom; by--)
            {
                tmpPos.Set(bx, by, bz);
                Block b = ba.GetBlock(tmpPos, BlockLayersAccess.MostSolid);
                if (b == null || b.Id == 0) continue;
                if (Cfg.RideThroughLeaves && ObstacleClassifier.PassThrough(b, ba, tmpPos)) continue;
                Cuboidf[] boxes = b.GetCollisionBoxes(ba, tmpPos);
                if (boxes == null || boxes.Length == 0) continue;
                at = tmpPos;
                return b;
            }
            at = null;
            return null;
        }

        bool WaterAt(double x, double y, double z)
        {
            tmpPos.SetDimension(entity.Pos.Dimension);
            tmpPos.Set((int)Math.Floor(x), (int)Math.Floor(y - 0.1), (int)Math.Floor(z));
            Block f = capi.World.BlockAccessor.GetBlock(tmpPos, BlockLayersAccess.Fluid);
            return f != null && f.IsLiquid();
        }

        static float DustFactor(SurfaceKind k)
        {
            switch (k)
            {
                case SurfaceKind.Ice: return 0f;
                case SurfaceKind.Water: return 0f;
                case SurfaceKind.Hard: return 0.3f;
                case SurfaceKind.Wood: return 0.25f;
                case SurfaceKind.Foliage: return 0.6f;
                case SurfaceKind.Mud: return 0.8f;
                case SurfaceKind.Gravel: return 1.1f;
                case SurfaceKind.Snow: return 1.2f;
                case SurfaceKind.Sand: return 1.4f;
                default: return 1f; // soil
            }
        }

        void SpawnParticles(BikePose pose, float dt)
        {
            if (bike.Rider == null) return;
            double fx = Math.Sin(pose.Yaw), fz = Math.Cos(pose.Yaw);
            float speed = pose.Speed;
            float abs = Math.Abs(speed);
            Vec3d motion = entity.Pos.Motion;

            // exhaust puffs from the muffler tip (the vehicle profile's model px; dirt bike: right rear)
            exhaustAccum += dt * (4 + 14 * pose.Throttle);
            if (exhaustAccum > 1)
            {
                VehicleProfile vp = bike.Profile;
                pose.BodyPoint((vp.ExhaustX - 8) / 16f, vp.ExhaustY / 16f, (vp.ExhaustZ - 8) / 16f, out double tx, out double ty, out double tz);
                exhaustProps.MinPos.Set(tx, ty, tz);
                exhaustProps.AddPos.Set(0.05, 0.05, 0.05);
                exhaustProps.MinVelocity.Set((float)(-fx * 0.6 + motion.X * 30), 0.15f, (float)(-fz * 0.6 + motion.Z * 30));
                exhaustProps.AddVelocity.Set(0.2f, 0.2f, 0.2f);
                exhaustProps.MinQuantity = (int)exhaustAccum;
                exhaustProps.AddQuantity = 0;
                capi.World.SpawnParticles(exhaustProps);
                exhaustAccum -= (int)exhaustAccum;
            }

            float slip = pose.RearSlip;
            if (pose.Airborne || (abs < 2.5f && slip < 0.15f)) return;

            // rear wheel contact point (model: rear axle -WheelRear behind the centre, wheel bottom at y = 0)
            float rearArm = -(bike.Physics?.Tuning.WheelRear ?? -0.72f);
            pose.BodyPoint(rearArm, 0f, 0f, out double rx, out double ry, out double rz);

            bool localSim = bike.Physics?.LocallySimulated == true;
            bool water = pose.OnWater || (localSim ? pose.Kind == SurfaceKind.Water : WaterAt(rx, ry, rz));
            if (water)
            {
                sprayAccum += dt * (abs * 3 + slip * 20) * (pose.Skimming ? 2.5f : 1f);
                if (sprayAccum > 1)
                {
                    sprayProps.MinPos.Set(rx - 0.3, ry, rz - 0.3);
                    sprayProps.AddPos.Set(0.6, 0.1, 0.6);
                    sprayProps.MinVelocity.Set((float)(-fx * abs * 0.15 - 1.2), 2.2f, (float)(-fz * abs * 0.15 - 1.2));
                    sprayProps.AddVelocity.Set(2.4f, 2.0f, 2.4f);
                    sprayProps.MinQuantity = (int)sprayAccum;
                    sprayProps.AddQuantity = (int)sprayAccum;
                    capi.World.SpawnParticles(sprayProps);
                    sprayAccum -= (int)sprayAccum;
                }
                return;
            }

            Block below = GroundBlockAt(rx, ry, rz, out BlockPos bp);
            if (below == null) return;
            SurfaceKind kind = localSim ? pose.Kind : SurfaceMaterials.KindOf(below);
            float factor = DustFactor(kind);
            if (factor <= 0) { dustAccum = 0; return; }

            // cruising dust grows with speed, roost (thrown back hard) with rear wheel slip
            dustAccum += dt * factor * (abs * 0.9f + pose.Throttle * 4f + slip * 45f);
            if (dustAccum > 1)
            {
                int color = below.GetRandomColor(capi, bp, BlockFacing.UP);
                dustProps.Color = (color & 0x00ffffff) | ((130 + (int)(90 * Math.Min(1f, slip))) << 24);
                double back = abs * 0.12 + slip * 5;
                dustProps.MinPos.Set(rx - 0.25, ry + 0.05, rz - 0.25);
                dustProps.AddPos.Set(0.5, 0.15, 0.5);
                dustProps.MinVelocity.Set((float)(-fx * back * Math.Sign(speed == 0 ? 1 : speed) - 0.5), 0.6f + 1.5f * slip, (float)(-fz * back * Math.Sign(speed == 0 ? 1 : speed) - 0.5));
                dustProps.AddVelocity.Set(1f, 1.2f + slip, 1f);
                dustProps.MinQuantity = Math.Min(40, (int)dustAccum);
                dustProps.AddQuantity = 0;
                capi.World.SpawnParticles(dustProps);
                dustAccum -= (int)dustAccum;
            }
        }

        void SpawnImpactDust(BikePose pose, float impact)
        {
            Block below = GroundBlockAt(pose.X, pose.BaseY, pose.Z, out BlockPos bp);
            if (below == null) return;
            if (DustFactor(SurfaceMaterials.KindOf(below)) <= 0) return;
            int color = below.GetRandomColor(capi, bp, BlockFacing.UP);
            dustProps.Color = (color & 0x00ffffff) | (170 << 24);
            dustProps.MinPos.Set(pose.X - 0.8, pose.BaseY + 0.05, pose.Z - 0.8);
            dustProps.AddPos.Set(1.6, 0.1, 1.6);
            dustProps.MinVelocity.Set(-1.5f, 0.3f, -1.5f);
            dustProps.AddVelocity.Set(3f, 1.2f, 3f);
            dustProps.MinQuantity = (int)Math.Min(30, impact * 1.2f);
            dustProps.AddQuantity = 4;
            capi.World.SpawnParticles(dustProps);
        }

        void SpawnSplash(BikePose pose, float strength)
        {
            float k = GameMath.Clamp(strength / 10f, 0.4f, 2.2f);
            sprayProps.MinPos.Set(pose.X - 0.8, pose.BaseY, pose.Z - 0.8);
            sprayProps.AddPos.Set(1.6, 0.1, 1.6);
            sprayProps.MinVelocity.Set(-2f * k, 2.5f * k, -2f * k);
            sprayProps.AddVelocity.Set(4f * k, 2.5f * k, 4f * k);
            sprayProps.MinQuantity = 25 * k;
            sprayProps.AddQuantity = 10 * k;
            capi.World.SpawnParticles(sprayProps);
        }

        public override void Dispose()
        {
            StopEngineSound();
            base.Dispose();
        }
    }
}
