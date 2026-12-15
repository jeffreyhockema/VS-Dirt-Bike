using System;
using DirtBike.Sim;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.Config;
using Vintagestory.API.MathTools;
using Vintagestory.API.Server;
using Vintagestory.GameContent;

namespace DirtBike
{
    /// <summary>
    /// The bike entity. Besides seats and interaction it owns the ONE pose (<see cref="Pose"/>) that the renderer,
    /// the seats (and through them the rider model and the camera) all read, so nothing can be drawn out of step.
    ///
    /// TIMING (local driver; every claim verified in the decompiled 1.22.7 code, see BikeRenderClock):
    ///   Per frame the engine runs, in this order: UpdateCameraYawPitch (reads SeatPosition.Yaw) -> game tick ->
    ///   Before stage: camera (0.0, CameraPos = lerp(prevPos, player.Pos, accum*60)) -> entity BeforeRender (0.4)
    ///   -> EntityBehaviorPlayerPhysics (1.0): while (accum >= 1/60) { player.SimPhysics: prevPos = Pos;
    ///   Pos = SeatPosition;  bike.OnPhysicsTick;  packets }, then PhysicsUpdateWatcher(accum, prevPos) on the
    ///   player (-> camera) AND on the mount (-> us) -> Opaque/shadow/OIT draw.
    ///
    ///   Alpha: the watcher hands us the engine's own accumulator, the very number the camera uses (no private
    ///   clock that could drift). It is stored when the tick loop ends and read in the NEXT frame, exactly when
    ///   the camera reads its copy.
    ///
    ///   Snapshot pair: the player tick reads the seat BEFORE our tick, so on its own the player (and camera) would
    ///   trail us by one tick. Our tick therefore ends by writing seat(Cur) into the player's Pos (behavior:
    ///   PushLocalRider). The next tick starts with prevPos = Pos = seat(Cur), then reads the seat again (still
    ///   Cur), then we tick and push seat(new Cur). After any number of ticks in a frame: player prevPos =
    ///   seat(Prev), player Pos = seat(Cur). So the camera shows lerp(seat(Prev), seat(Cur), alpha) and the pair in
    ///   phase with it is (Prev, Cur) with the same alpha: Pose = lerp(Prev, Cur, accum*60). (Without the push it
    ///   would be (Prev2, Prev): equally consistent, one tick more latency.)
    ///
    ///   Latch: the draw calls run after this frame's ticks, when Prev/Cur and the watcher's accum are already one
    ///   frame ahead of the camera. So the pose is latched before the ticks (renderer BeforeRender at 0.4, and the
    ///   0.999 marker for a culled bike) and every read after the tick window uses the latch. Inside the window
    ///   (player tick, our push) reads get the committed Cur state; before it (camera yaw at frame start) the live
    ///   lerp, which at that moment equals what this frame's camera uses.
    ///
    ///   The bike model is drawn relative to the local rider's (render-time) seat position, which is where the
    ///   camera and the rider model are: bike and rider are rigid regardless of anything else, and the world
    ///   agrees with them because the latch uses the camera's own alpha and pair.
    ///
    /// Bikes simulated elsewhere (remote riders, the local player as back-seat passenger, riderless bikes on the
    /// server) have no sim on this client: their pose comes from entity.Pos (engine-interpolated) and the networked
    /// pitch/lean through <see cref="RemotePoseEstimator"/>, updated once per frame.
    /// </summary>
    public class EntityDirtBike : Entity, ISeatInstSupplier, IMountableListener
    {
        EntityBehaviorSeatable seatable;
        EntityBehaviorDirtBikePhysics physics;
        ICoreClientAPI capi;

        public EntityBehaviorSeatable Seatable => seatable ??= GetBehavior<EntityBehaviorSeatable>();
        public EntityBehaviorDirtBikePhysics Physics => physics ??= GetBehavior<EntityBehaviorDirtBikePhysics>();

        public override bool IsCreature => true;
        public override bool ApplyGravity => true;
        public override bool IsInteractable => true;
        public override bool CanStepPitch => false;
        public override bool CanSwivel => false;
        public override double FrustumSphereRadius => 3;

        /// <summary>Client only: foliage / water sounds and debris for the rider's bike (null on the server).</summary>
        public ObstacleEffects Effects { get; private set; }

        /// <summary>
        /// The bike sits (or sinks) in water deeper than fording depth: it cannot be mounted. From the sim where this
        /// side has one (a riderless bike on the server, the driver's client), otherwise a block probe.
        /// </summary>
        public bool InDeepWater
        {
            get
            {
                var p = Physics;
                if (p != null && p.HasLiveSim) return p.Sim.Cur.InDeepWater;
                return ProbeDeepWater();
            }
        }

        readonly BlockPos probePos = new BlockPos(0, 0, 0, 0);

        /// <summary>Server check for a dismount request: the fluid column at the bike's position is deeper than fording depth (with a little slack for the 15 Hz position updates).</summary>
        public bool ProbeDeepWaterForRequest() => ProbeDeepWater(0.25);

        bool ProbeDeepWater(double slack = 0)
        {
            IBlockAccessor ba = World?.BlockAccessor;
            if (ba == null) return false;
            probePos.SetDimension(Pos.Dimension);
            probePos.Set((int)Math.Floor(Pos.X), (int)Math.Floor(Pos.Y + 0.05), (int)Math.Floor(Pos.Z));
            double top = double.NaN;
            for (int i = 0; i < 8; i++)
            {
                Block f = ba.GetBlock(probePos, BlockLayersAccess.Fluid);
                if (f == null || f.Id == 0 || !f.IsLiquid()) break;
                top = probePos.Y + Math.Max(1, f.LiquidLevel) / 8.0;
                probePos.Up();
            }
            return !double.IsNaN(top) && top - Pos.Y > Arms.ShallowDepth - slack;
        }

        public string Color => Code?.EndVariant() ?? "red";

        /// <summary>This vehicle type's profile (wheel size, exhaust, engine sound; tuning lives in Physics.Tuning).</summary>
        public VehicleProfile Profile => Physics?.Profile ?? VehicleProfile.Default;

        // ---- poses
        readonly BikePose committed = new BikePose(), live = new BikePose(), latch = new BikePose(), remote = new BikePose();
        /// <summary>Server poses are scratch values per calling thread (the physics thread and the main thread both read seats).</summary>
        [ThreadStatic] static BikePose serverScratch;
        int committedTick = int.MinValue, liveTick = int.MinValue;
        float liveAlpha = float.NaN;
        long latchFrame = -10, remoteFrame = -10;

        /// <summary>Last accumulator value the engine's player physics handed to this mount (seconds, &lt; 1/60); &lt; 0 = none yet.</summary>
        float engineAccum = -1f;
        public readonly RemotePoseEstimator Estimator = new RemotePoseEstimator();
        bool wasLocallySimulated;

        public override void Initialize(EntityProperties properties, ICoreAPI api, long InChunkIndex3d)
        {
            base.Initialize(properties, api, InChunkIndex3d);
            seatable = GetBehavior<EntityBehaviorSeatable>();
            physics = GetBehavior<EntityBehaviorDirtBikePhysics>();
            capi = api as ICoreClientAPI;
            // Public delegate field, invoked by EntityBehaviorPlayerPhysics on the local player's mount after its tick
            // loop. Nothing in the engine assigns it for non-player entities (verified); never touch the player's.
            if (capi != null)
            {
                PhysicsUpdateWatcher = OnEnginePhysicsFrame;
                Effects = new ObstacleEffects(capi, this);
            }
        }

        void OnEnginePhysicsFrame(float accum, Vec3d playerPrevPos)
        {
            engineAccum = accum;
        }

        /// <summary>The engine's interpolation fraction for the camera, 0..1 (1 when it never reported one).</summary>
        public float InterpolationAlpha => engineAccum < 0 ? 1f : GameMath.Clamp(engineAccum * 60f, 0f, 1f);

        public override void OnEntityDespawn(EntityDespawnData despawn)
        {
            PhysicsUpdateWatcher = null;
            Effects?.Dispose();
            Effects = null;
            base.OnEntityDespawn(despawn);
        }

        public override void OnGameTick(float dt)
        {
            base.OnGameTick(dt);
            UpdateController();
            if (capi != null)
            {
                CheckClientHandOver();
                // not drawn this frame (culled / out of range): BeforeRender, and with it the engine sound, is skipped
                if (!IsRendered) (Properties.Client.Renderer as DirtBikeRenderer)?.UpdateSoundCulled();
            }
            // Server: the physics manager skips mounts driven by a live player (PhysicsManager: tickable is a
            // PhysicsBehaviorBase whose Controller is an alive EntityPlayer), so foliage breaking runs here.
            else if (Physics != null && Physics.ControlledByLivePlayer) Physics.TickBreaking(dt);
        }

        /// <summary>The rider in the controllable seat drives; physics hooks key off Seatable.Controller.</summary>
        public void UpdateController()
        {
            var s = Seatable;
            if (s?.Seats == null) return;
            Entity ctl = null;
            foreach (var seat in s.Seats)
            {
                if (seat != null && seat.CanControl && seat.Passenger != null)
                {
                    ctl = seat.Passenger;
                    break;
                }
            }
            s.Controller = ctl;
        }

        public Entity Rider
        {
            get
            {
                var s = Seatable;
                if (s?.Seats == null) return null;
                foreach (var seat in s.Seats) if (seat != null && seat.CanControl && seat.Passenger != null) return seat.Passenger;
                return null;
            }
        }

        /// <summary>The local player sits on this bike (any seat).</summary>
        public bool LocalPlayerMounted => capi != null && capi.World.Player?.Entity?.MountedOn?.Entity == this;

        bool SimDriven
        {
            get
            {
                var p = Physics;
                return p != null && p.LocallySimulated && p.HasLiveSim;
            }
        }

        // ------------------------------------------------------------------ poses

        /// <summary>
        /// The pose for whoever asks right now (seat, renderer, camera, sounds). Server: from entity.Pos.
        /// Locally driven: committed tick state inside the physics window, the latched pose after it, live
        /// interpolation before it. Otherwise: the per-frame remote estimate.
        /// </summary>
        public BikePose Pose
        {
            get
            {
                if (capi == null) return ServerPose;
                if (SimDriven)
                {
                    if (BikeRenderClock.InPhysicsWindow) return CommittedPose;
                    if (BikeRenderClock.AfterPhysicsWindow && latchFrame == BikeRenderClock.Frame) return latch;
                    return LivePose;
                }
                return RemotePose;
            }
        }

        /// <summary>The latest committed tick state (what a physics tick must see).</summary>
        public BikePose CommittedPose
        {
            get
            {
                var p = Physics;
                if (p == null || !p.HasLiveSim) return capi == null ? ServerPose : RemotePose;
                if (committedTick != p.TickCount)
                {
                    committed.WheelRadius = p.Profile.WheelRadius;
                    committed.FromState(p.Sim.Cur, p.Tuning);
                    committedTick = p.TickCount;
                }
                return committed;
            }
        }

        /// <summary>lerp(Prev, Cur, engine alpha), cached per (tick, alpha).</summary>
        BikePose LivePose
        {
            get
            {
                var p = Physics;
                float a = InterpolationAlpha;
                if (liveTick != p.TickCount || liveAlpha != a)
                {
                    BikeSim s = p.Sim;
                    live.WheelRadius = p.Profile.WheelRadius;
                    live.FromState(BikeState.Lerp(s.Prev, s.Cur, a), p.Tuning);
                    liveTick = p.TickCount;
                    liveAlpha = a;
                }
                return live;
            }
        }

        BikePose RemotePose
        {
            get
            {
                // not refreshed this frame or the last one (the renderer was culled): keep it at the entity at least
                if (!remote.Valid || BikeRenderClock.Frame - remoteFrame > 1)
                {
                    EntityPos p = Pos;
                    float pitch = Estimator.HasData ? Estimator.Pitch : (float)WrapPi(p.Pitch);
                    float lean = Estimator.HasData ? Estimator.Lean : (float)WrapPi(p.Roll);
                    SimTuning a = Arms;
                    remote.WheelRadius = Profile.WheelRadius;
                    remote.FromEntity(p.X, p.Y, p.Z, p.Yaw, pitch, lean, 0, a.WheelFront, a.WheelRear);
                    remote.Airborne = p.Motion.Y != 0;
                }
                return remote;
            }
        }

        BikePose ServerPose
        {
            get
            {
                // no shared mutable pose: each thread rebuilds its own, so a reader never sees a half-built matrix
                BikePose server = serverScratch ??= new BikePose();
                EntityPos p = Pos;
                SimTuning a = Arms;
                server.WheelRadius = Profile.WheelRadius;
                server.FromEntity(p.X, p.Y, p.Z, p.Yaw, (float)WrapPi(p.Pitch), (float)WrapPi(p.Roll), 0, a.WheelFront, a.WheelRear);
                return server;
            }
        }

        static readonly SimTuning DefaultArms = new SimTuning();
        /// <summary>This vehicle's geometry (wheel arms, fording depth): the physics tuning, profile included.</summary>
        SimTuning Arms => Physics?.Tuning ?? DefaultArms;

        /// <summary>
        /// Freezes the pose for this frame's draw calls. Must run before the frame's physics ticks: the renderer
        /// calls it in BeforeRender (0.4), the 0.999 marker calls it for the mounted bike in case it was culled.
        /// Both see identical inputs, so calling it twice is harmless.
        /// </summary>
        public void LatchRenderPose()
        {
            if (capi == null || !SimDriven) return;
            latch.CopyFrom(LivePose);
            latchFrame = BikeRenderClock.Frame;
        }

        /// <summary>
        /// The pose this frame is drawn with, for the chase camera (Before stage, order -1.0, i.e. before the
        /// vanilla camera at 0.0, the renderer's latch at 0.4 and the physics ticks at 1.0). Locally driven it
        /// latches now and returns the latch: the inputs (Prev, Cur, the engine accum) are the ones the renderer's
        /// latch at 0.4 will see, so both latches are identical and the camera is computed from exactly the pose
        /// the bike is drawn with. Otherwise the per-frame remote estimate (what the renderer draws then too).
        /// </summary>
        public BikePose CameraPose
        {
            get
            {
                if (capi == null) return ServerPose;
                if (SimDriven)
                {
                    LatchRenderPose();
                    return latch;
                }
                return RemotePose;
            }
        }

        /// <summary>Once per frame from the renderer's BeforeRender (0.4): hand-over checks, remote estimate, latch.</summary>
        public void FrameUpdate(float dt)
        {
            CheckClientHandOver();
            if (!SimDriven)
            {
                // frames passed without an update (culled): the estimator's last sample is stale, restart it instead
                // of reading the gap as a huge velocity
                if (BikeRenderClock.Frame - remoteFrame > 1) Estimator.Reset();
                EntityPos p = Pos;
                bool air = p.Motion.Y != 0;
                Estimator.Update(dt, p.X, p.Y, p.Z, p.Yaw, p.Pitch, p.Roll, air);
                SimTuning a = Arms;
                remote.WheelRadius = Profile.WheelRadius;
                remote.FromEntity(p.X, p.Y, p.Z, p.Yaw, Estimator.Pitch, Estimator.Lean, Estimator.Dip, a.WheelFront, a.WheelRear);
                remote.Speed = (float)Estimator.Speed;
                remote.VelY = (float)Estimator.VelY;
                remote.Airborne = air;
                remote.OnWater = FeetInLiquid;
                remote.Throttle = Rider != null && Math.Abs(Estimator.Speed) > 0.5 ? 0.6f : 0f;
                remote.RearSlip = 0;
                remote.Steer = (float)GameMath.Clamp(Estimator.YawRate / 1.2, -1, 1);
                remoteFrame = BikeRenderClock.Frame;
            }
            LatchRenderPose();
        }

        /// <summary>
        /// When this client stops simulating the bike (the local driver got off), the engine's position interpolation
        /// still holds the snapshots from before the ride and would drag the bike back to where it was mounted.
        /// Restart it from where the bike is now, and restart the remote estimate.
        /// </summary>
        void CheckClientHandOver()
        {
            var p = Physics;
            bool ls = p != null && p.LocallySimulated;
            if (wasLocallySimulated && !ls) ResyncInterpolation();
            if (ls != wasLocallySimulated) p?.ResetSimulationState();
            wasLocallySimulated = ls;
        }

        void ResyncInterpolation()
        {
            Estimator.Reset();
            remote.Valid = false;
            var ip = GetBehavior<EntityBehaviorInterpolatePosition>();
            if (ip == null) return;
            ip.positionQueue.Clear();
            ip.queueCount = 0;
            ip.dtAccum = 0;
            ip.wait = 1;
            var snap = new PositionSnapshot(Pos, 1f / 15f, false);
            ip.pL = snap;
            ip.pN = snap;
            ip.currentYaw = ip.targetYaw = Pos.Yaw;
            ip.currentPitch = ip.targetPitch = Pos.Pitch;
            ip.currentRoll = ip.targetRoll = Pos.Roll;
        }

        static double WrapPi(double a)
        {
            a %= 2 * Math.PI;
            if (a > Math.PI) a -= 2 * Math.PI;
            else if (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }

        // ------------------------------------------------------------------ seats

        public IMountableSeat CreateSeat(IMountable mountable, string seatId, SeatConfig config)
        {
            return new DirtBikeSeat(mountable, seatId, config);
        }

        public void DidMount(EntityAgent entityAgent)
        {
            UpdateController();
            if (capi != null) CheckClientHandOver();
        }

        public void DidUnmount(EntityAgent entityAgent)
        {
            UpdateController();
            if (capi != null) CheckClientHandOver();
        }

        // ------------------------------------------------------------------ interaction

        public override void OnInteract(EntityAgent byEntity, ItemSlot itemslot, Vec3d hitPosition, EnumInteractMode mode)
        {
            if (mode == EnumInteractMode.Interact && byEntity.Controls.ShiftKey && !(Seatable?.AnyMounted() ?? false))
            {
                TryPickup(byEntity);
                return;
            }
            Physics?.Wake();
            base.OnInteract(byEntity, itemslot, hitPosition, mode);
        }

        void TryPickup(EntityAgent byEntity)
        {
            if (World.Side != EnumAppSide.Server || !Alive) return;
            if (byEntity is EntityPlayer ep)
            {
                // same rule as placing one: inside somebody else's claim the bike stays
                IPlayer plr = World.PlayerByUid(ep.PlayerUID);
                if (plr == null || !World.Claims.TryAccess(plr, Pos.AsBlockPos, EnumBlockAccessFlags.BuildOrBreak))
                {
                    (plr as IServerPlayer)?.SendIngameError("noaccess", Lang.Get("dirtbike:pickup-claimed"));
                    return;
                }
            }
            // the item has the entity's code (dirtbike-red, enduro-blue, atv-green ...)
            Item item = World.GetItem(new AssetLocation(Code.Domain, Code.Path));
            if (item == null) return;
            var stack = new ItemStack(item);
            if (!byEntity.TryGiveItemStack(stack))
            {
                World.SpawnItemEntity(stack, Pos.XYZ);
            }
            World.Logger.Audit("{0} picked up a {1} at {2}.", byEntity.GetName(), Code, Pos.AsBlockPos);
            Die(EnumDespawnReason.PickedUp);
        }

        public override bool ReceiveDamage(DamageSource damageSource, float damage)
        {
            // Indestructible. Pick it up with shift + right click instead.
            return false;
        }

        public override bool CanCollect(Entity byEntity) => false;

        public override WorldInteraction[] GetInteractionHelp(IClientWorldAccessor world, EntitySelection es, IClientPlayer player)
        {
            return new WorldInteraction[]
            {
                new WorldInteraction { ActionLangCode = "dirtbike:interact-ride", MouseButton = EnumMouseButton.Right },
                new WorldInteraction { ActionLangCode = "dirtbike:interact-pickup", HotKeyCode = "shift", MouseButton = EnumMouseButton.Right },
            };
        }
    }
}
