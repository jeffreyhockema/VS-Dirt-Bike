using System;
using System.Diagnostics;
using DirtBike.Sim;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.Datastructures;
using Vintagestory.API.MathTools;
using Vintagestory.API.Server;
using Vintagestory.GameContent;

namespace DirtBike
{
    /// <summary>
    /// Thin host around the engine-independent ride model (<see cref="BikeSim"/>, sim/DirtBike.Sim).
    ///
    /// Who simulates: while a player rides the bike, that player's client runs the sim at a fixed 60 Hz (Vintage
    /// Story's player physics calls the mount's IPhysicsTickable inside its own tick loop) and sends the result to
    /// the server. While nobody rides it, the server simulates it (coasting, falling, settling, then sleeping).
    /// Every change of who simulates (mount, dismount, teleport, large server correction, an external move) is a
    /// hand-over: the new owner Resets the sim from entity.Pos and SetVelocity from entity.Pos.Motion.
    ///
    /// Deriving from PhysicsBehaviorBase matters: the server's physics manager only recognises "this mount is
    /// driven by a player" for PhysicsBehaviorBase tickables. Otherwise it keeps broadcasting its own (network
    /// delayed) copy of the position back to the rider, which yanks the bike backwards several times a second.
    ///
    /// Published every tick: Pos X/Y/Z (Y = the sim's wheel line), Yaw (heading), Pitch (chassis pitch), Roll
    /// (lean), Motion (blocks per 1/60 s; Motion.Y = 0 while not airborne, which remote clients use as the ground
    /// flag), OnGround, FeetInLiquid, PositionBeforeFalling. Pitch and Roll are networked by the engine and give
    /// remote clients the real chassis attitude (see RemotePoseEstimator).
    /// </summary>
    public class EntityBehaviorDirtBikePhysics : PhysicsBehaviorBase, IPhysicsTickable
    {
        public bool Ticking { get; set; } = true;
        public Entity Entity => entity;

        DirtBikeModSystem modSys;
        static readonly DirtBikeConfig fallbackConfig = new DirtBikeConfig();
        public DirtBikeConfig Config => modSys?.Config ?? fallbackConfig;

        // ---- the ride model (created lazily on the side that simulates)
        BikeSim sim;
        VoxelTerrain terrain;
        readonly SimTuning tuning = new SimTuning();
        int tuningRevision = int.MinValue;
        readonly object tuningLock = new object();
        /// <summary>What this vehicle type changes over the dirt bike (entity attributes "vehicle", 0.302).</summary>
        public VehicleProfile Profile { get; private set; } = VehicleProfile.Default;
        bool simValid;
        Entity lastController;
        bool lastControllerKnown;
        double pubX, pubY, pubZ;
        float sleepAccum;
        BikeEvents pendingEvents;
        int eventsTick;

        // ---- obstacles (2.1): resistance of foliage on whichever side simulates; breaking is server side
        readonly ObstacleField obstacleField = new ObstacleField();
        ObstacleBreaker breaker;
        Entity breakerController;

        // ---- deep water (2.1): the rider is dismounted after the sim reports InDeepWater for a moment
        float deepTime, dismountRetry;

        /// <summary>Incremented after every sim tick and hand-over (cache key for poses).</summary>
        public int TickCount { get; private set; }

        // ---- diagnostics / test hooks (server-side test mod)
        /// <summary>Controls used instead of "nobody" while no player controls the bike (scripted tests).</summary>
        public BikeInput? ScriptedInput;
        /// <summary>Measure the cost of every BikeSim.Tick (LastTickMicros).</summary>
        public static bool ProfileTicks;
        public double LastTickMicros;
        /// <summary>Invoked after every sim tick on this side (after publishing, before the events are cleared on the server).</summary>
        public Action<EntityBehaviorDirtBikePhysics> SimTicked;

        public BikeSim Sim => sim;
        public VoxelTerrain Terrain => terrain;
        /// <summary>The ride model's tuning: the server config with this vehicle's profile on top (always current).</summary>
        public SimTuning Tuning { get { EnsureTuning(); return tuning; } }
        /// <summary>This side currently owns a valid simulation of the bike.</summary>
        public bool HasLiveSim => simValid && sim != null;
        /// <summary>Events latched since the last <see cref="TakeEvents"/> (client) or during the last OnPhysicsTick (server).</summary>
        public BikeEvents PendingEvents => pendingEvents;
        /// <summary>What the bike is pushing through right now (this side's simulation; sounds / particles read it).</summary>
        public ObstacleField Obstacles => obstacleField;
        /// <summary>Server only: the foliage breaker of this bike (created on first use).</summary>
        public ObstacleBreaker Breaker => breaker ??= new ObstacleBreaker();
        /// <summary>Observer of every break batch (diagnostics / test hook, server side).</summary>
        public Action<ObstacleBreakMsg> BreaksObserver;
        /// <summary>Times the deep-water dismount was requested (diagnostics) and an optional observer (test hook).</summary>
        public int DismountRequests;
        public Action<EntityBehaviorDirtBikePhysics> DeepWaterDismount;

        public EntityBehaviorDirtBikePhysics(Entity entity) : base(entity) { }

        public override string PropertyName() => "dirtbikephysics";

        public override void Initialize(EntityProperties properties, JsonObject attributes)
        {
            base.Initialize(properties, attributes);
            Init(); // sets capi / sapi
            modSys = entity.Api.ModLoader.GetModSystem<DirtBikeModSystem>();
            Profile = VehicleProfile.For(entity.Properties, entity.Api.Logger);
            sapi?.Server.AddPhysicsTickable(this);
        }

        public override void OnEntityDespawn(EntityDespawnData despawn)
        {
            sapi?.Server.RemovePhysicsTickable(this);
            SimTicked = null;
            base.OnEntityDespawn(despawn);
        }

        // ================================================================== who simulates

        Entity Controller => mountableSupplier?.Controller;

        public bool ControlledByLivePlayer => Controller is EntityPlayer p && p.Alive;

        /// <summary>True on the client of the player who is driving this bike (that client runs the physics).</summary>
        public bool LocallySimulated => capi != null && Controller != null && Controller == capi.World.Player?.Entity;

        /// <summary>Signed speed along the heading (blocks/s), from the sim when this side simulates.</summary>
        public double Speed => HasLiveSim ? sim.Cur.Speed : 0;
        public bool Boosting => HasLiveSim && sim.Cur.Boosting;

        /// <summary>Forces a hand-over on the next tick (re-read the state from the entity).</summary>
        public void ResetSimulationState() => simValid = false;

        /// <summary>Wakes a sleeping riderless bike (something changed around it).</summary>
        public void Wake() => wakeRequested = true; // consumed by the physics tick (the sim is not touched from other threads)
        volatile bool wakeRequested;

        /// <summary>Returns and clears the events latched since the last call (renderer, client side).</summary>
        public BikeEvents TakeEvents()
        {
            BikeEvents e = pendingEvents;
            pendingEvents = default;
            // nobody looked for a while (renderer culled): a thump half a second late is worse than none
            return TickCount - eventsTick > 30 ? default : e;
        }

        /// <summary>
        /// The rider's client is authoritative for the bike's position. If a position packet from the server still
        /// arrives (e.g. a forced resync), it carries an older position and would jerk the bike backwards, so put
        /// our own state back. Real teleports and large corrections are accepted as a hand-over.
        /// </summary>
        public override void OnReceivedServerPos(bool isTeleport, ref EnumHandling handled)
        {
            if (!HasLiveSim || !LocallySimulated) return;
            EntityPos pos = entity.Pos;
            double dx = pos.X - pubX, dy = pos.Y - pubY, dz = pos.Z - pubZ;
            if (isTeleport || dx * dx + dy * dy + dz * dz > 48 * 48)
            {
                HandOver();
                return;
            }
            Publish();
        }

        // ================================================================== ticking

        public void OnPhysicsTick(float dt)
        {
            if (!Ticking || entity.State != EnumEntityState.Active || !(dt > 0)) return;

            Entity ctl = Controller;
            if (!lastControllerKnown || ctl != lastController)
            {
                // a different (or no) driver: whoever simulates from now on starts from the entity
                lastController = ctl;
                lastControllerKnown = true;
                simValid = false;
            }

            if (capi != null)
            {
                if (LocallySimulated) ClientTick(dt);
                return;
            }
            if (sapi != null)
            {
                if (ControlledByLivePlayer)
                {
                    // The rider's client is authoritative. Note: the server's PhysicsManager does NOT call
                    // OnPhysicsTick for a PhysicsBehaviorBase mount driven by a live EntityPlayer. Foliage breaking
                    // runs from EntityDirtBike.OnGameTick (main thread) only, never from this (physics) thread.
                    simValid = false;
                    return;
                }
                if (breakerController != null) { breakerController = null; breaker?.Reset(); } // the rider got off
                ServerTick(dt);
            }
        }

        public void AfterPhysicsTick(float dt)
        {
            entity.AfterPhysicsTick?.Invoke();
        }

        /// <summary>Server: sweeps the ridden bike's footprint between rider position updates and breaks foliage (design 3).</summary>
        public void TickBreaking(float dt)
        {
            if (sapi == null) return;
            Entity ctl = Controller;
            ObstacleBreaker br = Breaker;
            if (ctl != breakerController) { breakerController = ctl; br.Reset(); }
            IServerPlayer rider = (ctl as EntityPlayer)?.Player as IServerPlayer;
            if (rider == null && br.AccessCheck == null) return;
            breakRider = rider;
            br.Update(sapi, entity, rider, Config, dt, onBreaks ??= SendBreaks);
        }

        IServerPlayer breakRider;
        Action<ObstacleBreakMsg> onBreaks; // one delegate for the bike's lifetime (no closure per tick)

        void SendBreaks(ObstacleBreakMsg msg)
        {
            modSys?.SendBreaks(breakRider, msg);
            BreaksObserver?.Invoke(msg);
        }

        void ClientTick(float dt)
        {
            EnsureSim();
            if (!simValid || ExternallyMoved()) HandOver();

            EntityControls c = mountableSupplier?.ControllingControls;
            var input = new BikeInput();
            if (c != null)
            {
                input.Forward = c.Forward; input.Backward = c.Backward;
                input.Left = c.Left; input.Right = c.Right;
                input.Jump = c.Jump; input.Sprint = c.Sprint;
            }
            StepSim(dt, input);
            PushLocalRider();
        }

        void ServerTick(float dt)
        {
            EnsureSim();
            if (!simValid || ExternallyMoved()) HandOver();
            if (wakeRequested) { wakeRequested = false; sim.Wake(); sleepAccum = 0; }

            // nobody consumes events on the server; keep only what this call produced (test hook reads them)
            pendingEvents = default;
            BikeInput input = ScriptedInput ?? default;

            if (sim.AtRest && !input.Any)
            {
                // Asleep: the sim ignores everything but its ground re-check timer then, so advance it in coarse
                // steps (5 x 0.1 s per check, i.e. about once a second) instead of 60 times a second.
                sleepAccum += dt;
                if (sleepAccum < 0.2f) return;
                float d = Math.Min(sleepAccum, 0.1f);
                sleepAccum = 0;
                StepSim(d, input);
                return;
            }
            sleepAccum = 0;

            // the server ticks at 30 Hz; run the model at the same 60 Hz the riding client uses
            int n = (int)Math.Round(dt * 60f);
            if (n < 1) n = 1; else if (n > 6) n = 6;
            float h = dt / n;
            for (int i = 0; i < n; i++)
            {
                StepSim(h, input);
                if (sim.AtRest && !input.Any) break;
            }
        }

        void EnsureSim()
        {
            if (sim == null)
            {
                terrain = new VoxelTerrain(entity.World.BlockAccessor);
                sim = new BikeSim(terrain, tuning);
            }
            EnsureTuning();
        }

        /// <summary>Re-reads the config into the tuning when the config changed (then the vehicle profile on top).</summary>
        void EnsureTuning()
        {
            int rev = modSys?.ConfigRevision ?? 0;
            if (rev == tuningRevision) return;
            lock (tuningLock)
            {
                if (rev == tuningRevision) return;
                // in place: BikeSim and its Surface keep reading this instance (between ticks, so no cache mixes values)
                Config.ApplyTo(tuning);
                Profile.Apply(tuning);
                tuningRevision = rev;
            }
        }

        void ConfigureTerrain()
        {
            DirtBikeConfig cfg = Config;
            terrain.Dimension = entity.Pos.Dimension;
            terrain.PassThroughLeaves = cfg.RideThroughLeaves;
            // 2.1: the adapter always reports liquid; the sim drives on the bed (AllowWaterRiding is retired)
            terrain.AllowWater = true;
            // TerrainEffect is applied by the sim's Surface (SimTuning.TerrainEffect); the adapter must hand over
            // the raw material table, otherwise the blend towards Hard would be applied twice.
            terrain.TerrainEffect = 1f;
        }

        bool ExternallyMoved()
        {
            EntityPos p = entity.Pos;
            return Math.Abs(p.X - pubX) > 1e-6 || Math.Abs(p.Y - pubY) > 1e-6 || Math.Abs(p.Z - pubZ) > 1e-6;
        }

        /// <summary>Takes the simulation over from whatever moved the entity so far: no jump, velocity kept.</summary>
        void HandOver()
        {
            EnsureSim();
            ConfigureTerrain();
            EntityPos p = entity.Pos;
            // Motion.Y != 0 is the networked "airborne" flag: never snap a bike in the air onto the ground below it
            bool airborne = p.Motion.Y != 0;
            sim.Reset(p.X, p.Y, p.Z, p.Yaw, snapToGround: !airborne);
            sim.SetVelocity(p.Motion.X * 60, p.Motion.Y * 60, p.Motion.Z * 60);
            sim.ClearEvents();
            pendingEvents = default;
            sleepAccum = 0;
            simValid = true;
            Publish();
            TickCount++;
        }

        void StepSim(float dt, in BikeInput input)
        {
            ConfigureTerrain();
            ApplyObstacles(dt);
            if (ProfileTicks)
            {
                long t0 = Stopwatch.GetTimestamp();
                sim.Tick(dt, input);
                LastTickMicros = (Stopwatch.GetTimestamp() - t0) * 1e6 / Stopwatch.Frequency;
            }
            else sim.Tick(dt, input);

            DeepWaterWatch(dt);

            BikeEvents ev = sim.Events;
            if (ev.LandImpact > 0 || ev.WallImpact > 0 || ev.BottomOut > 0 || ev.Jumped || ev.Splash || ev.ObstacleJolt > 0) eventsTick = TickCount;
            Merge(ref pendingEvents, ev);
            sim.ClearEvents();
            Publish();
            TickCount++;
            SimTicked?.Invoke(this);
        }

        static void Merge(ref BikeEvents into, in BikeEvents e)
        {
            if (e.LandImpact > into.LandImpact) into.LandImpact = e.LandImpact;
            if (e.WallImpact > into.WallImpact) into.WallImpact = e.WallImpact;
            if (e.BottomOut > into.BottomOut) into.BottomOut = e.BottomOut;
            into.Jumped |= e.Jumped;
            into.Splash |= e.Splash;
            if (e.SplashStrength > into.SplashStrength) into.SplashStrength = e.SplashStrength;
            if (e.ObstacleJolt > into.ObstacleJolt) into.ObstacleJolt = e.ObstacleJolt;
        }

        void Publish()
        {
            BikeState c = sim.Cur;
            EntityPos p = entity.Pos;
            p.X = c.X; p.Y = c.Y; p.Z = c.Z;
            p.Yaw = c.Yaw;
            p.Pitch = c.Pitch;
            p.Roll = c.Lean;
            double my = 0;
            if (c.Airborne)
            {
                my = c.VelY / 60.0;
                if (Math.Abs(my) < 1e-6) my = -1e-6; // keep the airborne flag meaningful at the apex
            }
            p.Motion.Set(c.VelX / 60.0, my, c.VelZ / 60.0);
            entity.OnGround = !c.Airborne;
            entity.Swimming = false;
            entity.FeetInLiquid = c.OnWater;
            if (!c.Airborne) entity.PositionBeforeFalling.Set(c.X, c.Y, c.Z);
            pubX = p.X; pubY = p.Y; pubZ = p.Z;
        }

        /// <summary>
        /// The local player's physics tick copies SeatPosition into the player's Pos BEFORE calling this bike's
        /// tick, i.e. one tick late. Copy it again after our tick so the player's (prevPos, Pos) pair - which the
        /// camera interpolates - is exactly the seat of our (Prev, Cur) snapshot pair. See EntityDirtBike.
        /// </summary>
        void PushLocalRider()
        {
            EntityPlayer self = capi.World.Player?.Entity;
            if (self?.MountedOn is DirtBikeSeat seat && seat.Entity == entity && entity is EntityDirtBike bike)
            {
                seat.LoadSeatPosition(bike.CommittedPose, seat.ScratchPos);
                self.Pos.SetPos(seat.ScratchPos);
            }
        }

        // ================================================================== obstacles

        /// <summary>
        /// Feeds the sim's obstacle hooks from the blocks the bike is pushing through (resistance, soft cap for
        /// bushes, wobble; a branch strike jolt on the rider's client). Foliage only matters while leaves are
        /// passable (RideThroughLeaves) and FoliageDrag is above zero. A riderless bike on the server only looks
        /// while it moves.
        /// </summary>
        void ApplyObstacles(float dt)
        {
            DirtBikeConfig cfg = Config;
            sim.InFoliage = false;
            BikeState c = sim.Cur;
            float foliage = tuning.FoliageDrag; // the clamped value (ApplyTo), same as the sim sees
            bool active = cfg.RideThroughLeaves && foliage > 1e-3f && (capi != null || Math.Abs(c.Speed) > 0.5f);
            if (!active)
            {
                obstacleField.Clear();
                sim.ObstacleResistance = 0;
                sim.ObstacleSpeedCap = float.PositiveInfinity;
                sim.ObstacleWobble = 0;
                return;
            }
            obstacleField.Update(entity.World.BlockAccessor, entity.Pos.Dimension, c.X, c.Y, c.Z, c.Yaw, c.Speed, foliage, dt);
            sim.ObstacleResistance = obstacleField.Resistance;
            sim.ObstacleSpeedCap = obstacleField.SpeedCap;
            sim.ObstacleWobble = obstacleField.Wobble;
            if (capi != null)
            {
                float strike = obstacleField.TakeStrike();
                if (strike > 0) sim.ObstacleHit(strike);
            }
        }

        // ================================================================== deep water

        /// <summary>
        /// The sim says the chassis is under water beyond fording depth: after a moment (so a splash or a wave
        /// does not throw the rider off) ask for the dismount. The rider's client asks the server (which owns
        /// the mount state; the unmount then reaches the client through the entity's watched attributes).
        /// </summary>
        void DeepWaterWatch(float dt)
        {
            bool driven = capi != null || ScriptedInput.HasValue;
            if (!driven || !sim.Cur.InDeepWater)
            {
                deepTime = 0; dismountRetry = 0;
                return;
            }
            deepTime += dt;
            if (dismountRetry > 0) dismountRetry -= dt;
            if (deepTime >= 0.3f && dismountRetry <= 0)
            {
                dismountRetry = 1.5f;
                RequestDismount();
            }
        }

        void RequestDismount()
        {
            DismountRequests++;
            DeepWaterDismount?.Invoke(this);
            if (capi != null) { if (LocallySimulated) modSys?.SendDismountRequest(entity.EntityId); }
            else UnmountAll();
        }

        /// <summary>Unmounts every passenger (server side; the clients follow through the synced mount state).</summary>
        public void UnmountAll()
        {
            var seats = entity.GetBehavior<EntityBehaviorSeatable>()?.Seats;
            if (seats == null) return;
            foreach (var seat in seats)
                (seat?.Passenger as EntityAgent)?.TryUnmount();
        }
    }
}
