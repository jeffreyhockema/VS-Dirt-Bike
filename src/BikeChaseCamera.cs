using System;
using System.Reflection;
using HarmonyLib;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.MathTools;
using Vintagestory.Client.NoObf;
using VanillaCamera = Vintagestory.Client.NoObf.Camera;

namespace DirtBike
{
    /// <summary>
    /// MX-style riding camera (design 2.1 section 4). Drives the INPUTS of the vanilla third-person camera from a
    /// Before-stage renderer that runs ahead of it, so the vanilla code still builds every matrix (culling,
    /// shadows, picking, terrain collision, audio listener stay consistent) and no Harmony patch is needed. The
    /// dynamics live in <see cref="ChaseCameraCore"/> (pure, checked offline: SimHarness --camera).
    ///
    /// HOW IT HOOKS IN (VS 1.22.7, verified in the decompiled VintagestoryLib / VintagestoryAPI):
    ///   PlayerCamera.OnBeforeRenderFrame3D (Before stage, order 0.0) per frame:
    ///     EntityPlayer.OnSelfBeforeRender -> updateEyeHeight: player.LocalEyePos = MountedOn.LocalEyePos (our seat)
    ///     Yaw = mouseYaw; Pitch = mousePitch
    ///     CameraPos = lerp(prevPos, player.Pos, accum*60)         (the anchor = interpolated seat position)
    ///     Camera.GetCameraMatrix (third person): target = anchor + LocalEyePos; eye = target - view(yaw, pitch) *
    ///       min(Tppcameradistance, hit - 1) (three rays from the target, LimitThirdPersonCameraToWalls); a hit
    ///       closer than 1.35 blocks pops the view to first person at the target (ClientPlayer.OverrideCameraMode).
    ///   So the orbit centre is the seat's LocalEyePos, the direction is mouseYaw / mousePitch and the distance is
    ///   Tppcameradistance (lerped every frame towards the private targetCameraDistance at 5/s: both are written so
    ///   the lerp is a fixed point). This renderer (order -1.0) sets those four inputs, plus Camera.Fov.
    ///
    /// PHASE (the important part). Frame order: UpdateCameraYawPitch (mouse) -> game tick -> Before stage:
    ///   -1.0 this camera | 0.0 PlayerCamera | 0.4 entity BeforeRender (DirtBikeRenderer latches the pose) |
    ///   0.999 marker | 1.0 player physics: ticks (player Pos = seat(Cur) pushed by our tick, bike Prev/Cur advance),
    ///   then PhysicsUpdateWatcher(accum) on player (-> camera) AND mount (-> EntityDirtBike.engineAccum) |
    ///   then Shadow / Opaque draw.
    ///   At -1.0 nothing has changed since the previous frame's ticks: player prevPos / Pos = seat(Prev) / seat(Cur),
    ///   and the camera's alpha and our InterpolationAlpha are the same accum value (both watchers get it in the
    ///   same call). So the pose we read here, lerp(Prev, Cur, alpha) (latched now via EntityDirtBike.CameraPose), is
    ///   bit-identical to what the renderer latches at 0.4 and draws at Opaque time (after the ticks, from the
    ///   latch), and the vanilla camera's anchor this frame is lerp(seat(Prev), seat(Cur), alpha). The bike is
    ///   drawn at (pose - seat(latch)) relative to the camera origin (DirtBikeRenderer.DoRender3DOpaque), so
    ///   LocalEyePos = C - seat(latch) (C = our orbit centre on the bike) puts the vanilla look-at point exactly on
    ///   the drawn bike: camera and bike are in phase by construction, whatever the frame rate. (The anchor itself
    ///   differs from seat(latch) only by the second-order "lerp of a rotated point" term that 2.0 already has; it
    ///   moves bike, rider and camera target together against the world by less than a millimetre.)
    ///   Reading the pose at 0.4 or later instead would be one frame late (after 1.0 it already includes the
    ///   ticks of this frame, which the vanilla camera does not).
    ///
    /// Terrain: the orbit centre is moved forward along the view line by up to 1 block of free space (the view is
    /// unchanged: eye = centre - view * (distance + k)), so vanilla's 1.35-block pop threshold is effectively
    /// 0.35 behind the look-at point; our own three-ray check (same rays and filter as vanilla) pulls the camera in
    /// at once when something is between, and eases it back out. If a pop is still predicted (or vanilla popped
    /// anyway), the orbit centre moves to the rider's eyes for at least 0.6 s, so the worst case is a correct
    /// first-person view from the rider's head instead of a view from inside the tank.
    ///
    /// See-through (2.2): every frame it drives the view, Drive hands the bike centre to OcclusionCutaway, whose
    /// chunk-shader cut removes the blocks between the eye and the bike (CameraSeeThrough).
    ///
    /// Modes: on becoming the driver the current mode is remembered and, with ForceThirdPerson, third person is
    /// set. A mode change by the player while riding is respected (never forced again during that ride); the chase
    /// controller only runs while the mode is third person. On dismount, bike despawn, world leave or mod unload
    /// the remembered mode, the FOV and the player's own zoom distance are restored.
    /// </summary>
    public sealed class BikeChaseCamera : IRenderer
    {
        public double RenderOrder => -1.0;
        public int RenderRange => 9999;

        const double PopThreshold = 1.35;   // vanilla: min(ray hits) < 0.35 + 1 -> first person
        const double PopMargin = 0.15;
        const double MaxCentreShift = 1.0;  // forward shift of the orbit centre along the view line
        const double CentreClearance = 0.35;
        const double HeadModeHold = 0.6;
        /// <summary>"terrain" collision: rays start this far above the seat (the rider's chest, always above ground).</summary>
        const double RayOriginUp = 0.8;
        /// <summary>"terrain" collision never pulls the eye closer to the look-at point than this (it stays behind
        /// the rider instead of ending up on the front fender).</summary>
        const double MinTerrainDistance = 2.5;
        /// <summary>"terrain" collision: the eye is kept this far above the ground under it by raising the view
        /// (soft, eased) and never closer than the hard value (instant).</summary>
        const double FloorSoftClearance = 1.0, FloorHardClearance = 0.35;
        /// <summary>Rates (1/s) at which the soft pitch floor rises / relaxes as the ground under the eye changes.</summary>
        const double FloorRiseRate = 12, FloorFallRate = 3;
        /// <summary>Sideways / backward reach of the ground probes around the eye (keeps the near plane's corners out).</summary>
        const double FloorProbeRadius = 0.35;
        /// <summary>Final safety pass ("terrain" collision): half-size of the box around the eye that must be free of
        /// terrain (covers the near plane and its corners), the number of steps searched between the eye and the
        /// rider's chest, and the rate (1/s) at which the camera glides back out once the way is clear.</summary>
        const double EyeRadius = 0.25;
        const int SafeSteps = 24;
        const double SafeEaseRate = 3.0;
        const double HeadBlendRate = 4.0;   // 1/s: how quickly the orbit centre glides back from the rider's eyes
        // our limit stays this far inside vanilla's (its anchor carries the camera shake, <= 0.035 blocks), so the
        // vanilla limiter does not cut in and the eased distance is what is shown
        const double LimitMargin = 0.05;
        const float PitchLo = 1.5857964f, PitchHi = 4.697389f; // vanilla Pos.Pitch clamp

        readonly ICoreClientAPI capi;
        readonly DirtBikeModSystem mod;
        readonly ChaseCameraCore core = new ChaseCameraCore();
        readonly ChaseCameraParams prm = new ChaseCameraParams();

        static BikeChaseCamera current;

        // PlayerCamera.targetCameraDistance (private): a by-ref accessor, so the per-frame reads/writes don't box
        static readonly AccessTools.FieldRef<PlayerCamera, float> TargetDistance = MakeTargetDistanceRef();
        static AccessTools.FieldRef<PlayerCamera, float> MakeTargetDistanceRef()
        {
            try { return AccessTools.FieldRefAccess<PlayerCamera, float>("targetCameraDistance"); }
            catch { return null; }
        }
        /// <summary>Vanilla caps the third-person distance (and the zoom keys) at 10; the rig plus speed widening
        /// plus zoom can ask for more, so the cap is raised to this while driving and restored afterwards.</summary>
        const int DrivingDistanceMax = 16;
        int distanceMaxBefore = -1;
        static readonly FieldInfo ModeField =
            typeof(VanillaCamera).GetField("CameraMode", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);

        bool broken;

        // ---- ride session
        bool riding;
        EntityDirtBike rideBike;
        DirtBikeSeat rideSeat;
        bool forcedMode;
        EnumCameraMode modeBefore;

        // ---- driving the vanilla camera (third person while riding)
        bool driving;
        float tppBefore, targetBefore;
        bool haveTargetBefore;
        float lastYaw, lastPosPitch, lastTarget;
        double userZoom;
        bool headMode;
        double headHold, headW;
        readonly Vec3f eyeOffset = new Vec3f();
        bool eyeValid;
        readonly EntityPos anchor = new EntityPos();
        double floorSoft = double.NaN;
        /// <summary>How far the eye is currently pulled from its rig position towards the rider's chest (0..1).</summary>
        double safeS;
        readonly BlockPos probe = new BlockPos(0, 0, 0, 0);

        // ---- FOV
        double fovKick, fovKickTargetPrev;
        bool fovTouched;

        // ---- terrain rays
        AABBIntersectionTest tester;
        object testerWorld;
        readonly Line3D line = new Line3D { Start = new double[3], End = new double[3] };
        static readonly BlockFilter CameraBlockFilter = (pos, block) =>
            block.CollisionBoxes != null && block.CollisionBoxes.Length != 0
            && block.RenderPass != EnumChunkRenderPass.Transparent && block.RenderPass != EnumChunkRenderPass.Meta;
        /// <summary>"terrain" collision: like vanilla, but leaves, branches, bushes and plants are seen through.</summary>
        BlockFilter terrainFilter;
        bool TerrainBlock(BlockPos pos, Block block)
        {
            if (!CameraBlockFilter(pos, block)) return false;
            switch (ObstacleClassifier.Class(block, capi.World.BlockAccessor, pos))
            {
                case ObstacleClass.Grass:
                case ObstacleClass.Protected:
                case ObstacleClass.Leaves:
                case ObstacleClass.Branchy:
                case ObstacleClass.Bush:
                    return false;
                default:
                    return true;
            }
        }
        BlockFilter activeFilter;

        public BikeChaseCamera(ICoreClientAPI capi, DirtBikeModSystem mod)
        {
            this.capi = capi;
            this.mod = mod;
            current = this;
        }

        /// <summary>
        /// The orbit centre for this frame, relative to the seat position (world axes), if the chase camera drives
        /// the view of the local player sitting in <paramref name="seat"/>. Read by DirtBikeSeat.LocalEyePos, which
        /// the engine copies into the player's LocalEyePos at the start of the vanilla camera update (order 0.0),
        /// i.e. right after this renderer computed it in the same frame.
        /// </summary>
        public static bool TryGetEyeOffset(DirtBikeSeat seat, Vec3f into)
        {
            BikeChaseCamera c = current;
            if (c == null || !c.eyeValid || c.rideSeat != seat || seat == null) return false;
            into.Set(c.eyeOffset);
            return true;
        }

        PlayerCamera Cam => (capi.World as ClientMain)?.MainCamera;

        // ==================================================================== frame

        public void OnRenderFrame(float deltaTime, EnumRenderStage stage)
        {
            // vanilla's wall limiter is only skipped on frames where Drive asks for it (it runs after us, at 0.0)
            CameraWallPatch.Suppress = false;
            if (broken) return;
            try
            {
                // We run at the very start of the Before stage: nothing of this frame is in or after the physics
                // window yet (normally the Done-stage marker already cleared these).
                BikeRenderClock.InPhysicsWindow = false;
                BikeRenderClock.AfterPhysicsWindow = false;
                Frame(deltaTime);
            }
            catch (Exception e)
            {
                broken = true;
                capi.Logger.Error("[dirtbike] Riding camera disabled after an error (vanilla camera from now on): {0}", e);
                try { EndRide(); } catch { }
                eyeValid = false;
            }
        }

        void Frame(float dt)
        {
            IClientPlayer player = capi.World?.Player;
            EntityPlayer self = player?.Entity;
            DirtBikeConfig cfg = mod?.Config;

            EntityDirtBike bike = null;
            DirtBikeSeat seat = null;
            if (self?.MountedOn is DirtBikeSeat s && s.CanControl && s.Passenger == self
                && s.Entity is EntityDirtBike b && b.State != EnumEntityState.Despawned)
            {
                bike = b; seat = s;
            }

            if (bike == null || cfg == null || !cfg.ChaseCamera || Cam == null)
            {
                if (riding) EndRide();
                return;
            }
            if (!riding || bike != rideBike || seat != rideSeat)
            {
                if (riding) EndRide();
                BeginRide(bike, seat, cfg);
            }

            // Paused (single player menu): the vanilla camera does not update either; keep everything as it is.
            if (capi.IsGamePaused) return;
            double h = dt > 0 && !float.IsNaN(dt) ? dt : 0;

            // The desired mode (not the per-frame wall override). Whatever the player picks with the camera key while
            // riding is respected: the mode is only ever set in BeginRide / EndRide, and the chase controller simply
            // runs while it is third person (first person rides on the seat line as in 2.0, Overhead is vanilla).
            EnumCameraMode mode = capi.Render.CameraType;
            if (mode == EnumCameraMode.ThirdPerson) Drive(player, self, bike, seat, cfg, h);
            else if (driving) StopDriving();

            UpdateFov(cfg, h);
        }

        // ==================================================================== ride begin / end

        void BeginRide(EntityDirtBike bike, DirtBikeSeat seat, DirtBikeConfig cfg)
        {
            riding = true;
            rideBike = bike;
            rideSeat = seat;
            modeBefore = capi.Render.CameraType;
            forcedMode = cfg.ForceThirdPerson && modeBefore != EnumCameraMode.ThirdPerson;
            if (forcedMode) SetMode(EnumCameraMode.ThirdPerson);
            fovKick = 0; fovKickTargetPrev = 0;
        }

        /// <summary>Ends the ride: restores the zoom distance, the FOV and (if we changed it) the camera mode.</summary>
        void EndRide()
        {
            if (!riding) return;
            riding = false;
            if (driving) StopDriving();
            RestoreFov();
            // only undo our own switch: if the player chose another mode during the ride, keep theirs
            if (forcedMode && capi.Render.CameraType == EnumCameraMode.ThirdPerson) SetMode(modeBefore);
            forcedMode = false;
            rideBike = null;
            rideSeat = null;
            eyeValid = false;
        }

        void SetMode(EnumCameraMode m)
        {
            PlayerCamera cam = Cam;
            if (cam == null || capi.Render.CameraType == m) return;
            // Direct write of the internal field = what PlayerCamera.SetMode does; avoids cycling through Overhead
            // (CycleMode's TP -> Overhead step sets the player's WalkYaw). CycleMode is the public fallback.
            if (ModeField != null)
            {
                try { ModeField.SetValue(cam, m); } catch { }
            }
            for (int i = 0; i < 3 && capi.Render.CameraType != m; i++) cam.CycleMode();
        }

        // ==================================================================== driving

        void StartDriving(IClientPlayer player, PlayerCamera cam)
        {
            driving = true;
            tppBefore = cam.Tppcameradistance;
            haveTargetBefore = false;
            if (TargetDistance != null)
            {
                try { targetBefore = TargetDistance(cam); haveTargetBefore = true; } catch { }
            }
            distanceMaxBefore = cam.TppCameraDistanceMax;
            if (cam.TppCameraDistanceMax < DrivingDistanceMax) cam.TppCameraDistanceMax = DrivingDistanceMax;
            headMode = false;
            headHold = 0; headW = 0;
            floorSoft = double.NaN;
            safeS = 0;
            // swing in from wherever the player was looking
            core.Begin(player.CameraYaw, player.CameraPitch);
        }

        void StopDriving()
        {
            driving = false;
            CameraWallPatch.Suppress = false;
            eyeValid = false;
            headMode = false;
            PlayerCamera cam = Cam;
            if (cam == null) return;
            if (distanceMaxBefore > 0) { cam.TppCameraDistanceMax = distanceMaxBefore; distanceMaxBefore = -1; }
            cam.Tppcameradistance = Math.Min(tppBefore, cam.TppCameraDistanceMax);
            if (haveTargetBefore && TargetDistance != null)
            {
                try { TargetDistance(cam) = Math.Min(targetBefore, cam.TppCameraDistanceMax); } catch { }
            }
        }

        void ApplyParams(DirtBikeConfig cfg)
        {
            prm.Distance = Clamp(cfg.CameraDistance, 1.5, 8);
            prm.Height = Clamp(cfg.CameraHeight, 0.3, 5);
            prm.SpeedFovDeg = Clamp(cfg.SpeedFov, 0, 40);
            double lag = cfg.CameraLag;
            // legacy alias: a pre-2.1 file that changed ChaseCameraStrength but has the default CameraLag
            if (lag == 6 && cfg.ChaseCameraStrength != 2.2 && cfg.ChaseCameraStrength > 0) lag = cfg.ChaseCameraStrength * 6 / 2.2;
            prm.YawOmega = Clamp(lag, 0.5, 60);
            prm.FreeLookReturn = Clamp(cfg.CameraFreeLookReturn, 0.1, 60);
            prm.BoostSpeed = Clamp(cfg.BoostMaxSpeed, 5, 300);
        }

        void Drive(IClientPlayer player, EntityPlayer self, EntityDirtBike bike, DirtBikeSeat seat, DirtBikeConfig cfg, double h)
        {
            PlayerCamera cam = Cam;
            if (!driving) StartDriving(player, cam);
            ApplyParams(cfg);

            // The pose of this frame: identical to the renderer's latch at 0.4 (see the class comment).
            BikePose pose = bike.CameraPose;
            if (pose == null || !pose.Valid) return;

            // ---- the player's mouse input since our last write (nothing else writes these in third person with
            // FixateYaw: UpdateCameraYawPitch adds the mouse delta to mouseYaw and to Pos.Pitch, then mousePitch =
            // Pos.Pitch; Pos.Yaw / BodyYaw are pinned to SeatPosition.Yaw by the engine)
            double dYaw = 0, dPitch = 0;
            if (eyeValid)
            {
                dYaw = GameMath.AngleRadDistance(lastYaw, player.CameraYaw);
                dPitch = self.Pos.Pitch - lastPosPitch;
                if (TargetDistance != null)
                {
                    float t = TargetDistance(cam);
                    userZoom = Clamp(userZoom + (t - lastTarget), -3, 3);
                }
            }

            var input = new ChaseCameraInput
            {
                Dt = h,
                X = pose.X, Y = pose.SeatY, Z = pose.Z,
                Yaw = pose.Yaw,
                Slope = pose.SeatPitch,
                Speed = Math.Abs(pose.Speed),
                Airborne = pose.Airborne,
                Load = pose.Load,
                LookYaw = dYaw, LookPitch = dPitch,
                Zoom = userZoom,
            };
            core.Step(input, prm);

            // ---- anchor: the seat position of this very pose (= where the renderer draws the bike from)
            seat.LoadSeatPosition(pose, anchor);
            double dimY = bike.Pos.InternalY - bike.Pos.Y;
            double ax = anchor.X, ay = anchor.Y, az = anchor.Z;
            // see-through: the cut-away aims at the bike centre (world coordinates, dimension-adjusted Y)
            OcclusionCutaway.Request(pose.X, pose.BaseY + CutawayMath.SubjectHeight + dimY, pose.Z);

            double fx = core.FX, fy = core.FY, fz = core.FZ;
            double tx = core.TargetX, ty = core.TargetY, tz = core.TargetZ;
            float yaw = (float)core.ViewYaw;
            double eyeH = seat.DefaultEyeHeight;

            // ---- see-through modes: vanilla's wall limiter is switched off (CameraWallPatch), so there is no pop to
            // first person to dodge: orbit the look-at point on the bike directly.
            string collMode = (cfg.CameraCollision ?? "terrain").Trim().ToLowerInvariant();
            bool seeThrough = CameraWallPatch.Active && collMode != "full";
            CameraWallPatch.Suppress = seeThrough;
            if (seeThrough)
            {
                headMode = false; headHold = 0; headW = 0;
                double lim = double.PositiveInfinity;
                if (collMode == "terrain")
                {
                    // Solid ground / rock / trunks between the rider and the eye pull the camera in; foliage doesn't.
                    // The rays start at the rider's chest, NOT at the look-at point: that point is 1.5 ahead of the
                    // bike and low, so on a climb (or with the wheels sunk into a block edge) it is inside the hill,
                    // the ray hit at once and the camera slammed onto the front fender until the hold ran out.
                    terrainFilter ??= TerrainBlock;
                    activeFilter = terrainFilter;
                    // 1. the eye never sinks into the ground: where the ground under it (or a hillside beside it) is
                    // too high, the view is raised - the camera looks down more steeply - instead of going under.
                    // This is also what stops free-look from being dragged below ground.
                    double floor = PitchFloor(bike.Pos.Dimension, tx, ty, ax, ay, az, dimY, h);
                    if (core.ApplyPitchFloor(floor, prm)) { fx = core.FX; fy = core.FY; fz = core.FZ; }
                    // 2. a crest / wall between the rider and the eye pulls the camera in
                    double want = core.Distance;
                    double ox = ax, oy = ay + RayOriginUp, oz = az;
                    double ex = tx - fx * want, ey = ty - fy * want, ez = tz - fz * want;
                    double ux = ex - ox, uy = ey - oy, uz = ez - oz;
                    double len = Math.Sqrt(ux * ux + uy * uy + uz * uz);
                    if (len > 1e-6)
                    {
                        ux /= len; uy /= len; uz /= len;
                        double hitT = FanHits(ox, oy + dimY, oz, ux, uy, uz, yaw, len + 0.6);
                        if (hitT < len + 0.5)
                        {
                            // the eye goes where the ray is still clear, expressed as a distance from the look-at point
                            double clear = Math.Max(0, hitT - 0.5);   // keep the near plane (and its corners) out of the ground
                            double px = ox + ux * clear - tx, py = oy + uy * clear - ty, pz = oz + uz * clear - tz;
                            lim = Math.Max(MinTerrainDistance, Math.Sqrt(px * px + py * py + pz * pz));
                        }
                    }
                    activeFilter = null;
                }
                double usedST = core.ResolveDistance(lim, h, prm);
                double ocx = tx, ocy = ty, ocz = tz;
                if (collMode == "terrain")
                {
                    // 3. final guarantee, what vanilla's third person does in spirit: the eye itself (with room for the
                    // near plane) must be in the open. If it isn't - a hillside higher than every probe, a ledge, a
                    // corner - it is moved straight towards the rider's chest (always open: the rider sits there)
                    // until it is, at once; it glides back out when the way clears.
                    terrainFilter ??= TerrainBlock;
                    int dim = bike.Pos.Dimension;
                    double ex = tx - fx * usedST, ey = ty - fy * usedST, ez = tz - fz * usedST;
                    double sx = ax, sy = ay + RayOriginUp, sz = az;
                    double sReq = 0;
                    if (!EyeClear(ex, ey, ez, dim))
                    {
                        sReq = 1;
                        for (int i = 1; i < SafeSteps; i++)
                        {
                            double s = i / (double)SafeSteps;
                            if (EyeClear(ex + (sx - ex) * s, ey + (sy - ey) * s, ez + (sz - ez) * s, dim)) { sReq = s; break; }
                        }
                    }
                    double sUse = Math.Max(sReq, safeS * Math.Exp(-SafeEaseRate * h));
                    if (sUse > sReq + 1e-6 && !EyeClear(ex + (sx - ex) * sUse, ey + (sy - ey) * sUse, ez + (sz - ez) * sUse, dim)) sUse = sReq;
                    safeS = sUse < 1e-3 ? 0 : sUse;
                    if (safeS > 0)
                    {
                        // same view direction; vanilla puts the eye at centre - view * distance, so the orbit centre
                        // moves with the eye (the wall limiter is off, so the centre may be anywhere)
                        double px = ex + (sx - ex) * safeS, py = ey + (sy - ey) * safeS, pz = ez + (sz - ez) * safeS;
                        double dd = Math.Max(usedST, cam.TppCameraDistanceMin);
                        ocx = px + fx * dd; ocy = py + fy * dd; ocz = pz + fz * dd;
                    }
                }
                WriteVanilla(player, self, cam, ocx, ocy, ocz, ax, ay, az, usedST, 0, yaw);
                return;
            }

            // ---- orbit centre on the bike, shifted forward along the view line into free space
            double fwd = Cast(tx, ty + dimY, tz, fx, fy, fz, MaxCentreShift + CentreClearance);
            double k = Clamp(fwd - CentreClearance, 0, MaxCentreShift);
            double cx = tx + fx * k, cy = ty + fy * k, cz = tz + fz * k;
            double reach = core.Distance + k + 1.5;
            double hitBike = BackHits(cx, cy + dimY, cz, fx, fy, fz, yaw, reach);

            // ---- pop prevention: predicted (or vanilla popped last frame anyway) -> orbit the rider's eyes
            bool popped = eyeValid && !headMode && player.CameraMode != capi.Render.CameraType;
            if (hitBike < PopThreshold + PopMargin || popped)
            {
                headMode = true;
                headHold = HeadModeHold;
            }
            else if (headMode)
            {
                headHold -= h;
                if (headHold <= 0) headMode = false;
            }

            // Entering head mode is instant (vanilla would otherwise pop to first person); leaving it glides the
            // orbit centre back to the bike, so the view doesn't jump and then rush back out.
            if (headMode) headW = 1;
            else { headW *= Math.Exp(-HeadBlendRate * h); if (headW < 1e-3) headW = 0; }

            double limit, shift, hit;
            if (headW <= 0)
            {
                shift = k;
                hit = hitBike;
            }
            else
            {
                double hx = ax, hy = ay + eyeH, hz = az;
                cx += (hx - cx) * headW; cy += (hy - cy) * headW; cz += (hz - cz) * headW;
                shift = k * (1 - headW);
                hit = BackHits(cx, cy + dimY, cz, fx, fy, fz, yaw, core.Distance + shift + 1.5);
                if (!headMode && hit < PopThreshold + PopMargin)
                {
                    // the glide back would pop: stay at the eyes a little longer
                    headMode = true; headHold = HeadModeHold; headW = 1;
                    cx = hx; cy = hy; cz = hz; shift = 0;
                    hit = BackHits(cx, cy + dimY, cz, fx, fy, fz, yaw, core.Distance + 1.5);
                }
            }
            // vanilla allows min(hits) - 1 from the centre; in distance-from-the-target terms:
            limit = hit - 1 - LimitMargin - shift;
            double used = core.ResolveDistance(limit, h, prm);
            WriteVanilla(player, self, cam, cx, cy, cz, ax, ay, az, used, shift, yaw);
        }

        /// <summary>Writes the vanilla camera inputs: orbit centre (as the seat's LocalEyePos), distance, angles.</summary>
        void WriteVanilla(IClientPlayer player, EntityPlayer self, PlayerCamera cam, double cx, double cy, double cz,
            double ax, double ay, double az, double used, double shift, float yaw)
        {
            float tpp = (float)Clamp(used + shift, cam.TppCameraDistanceMin, Math.Max(cam.TppCameraDistanceMin, cam.TppCameraDistanceMax));
            cam.Tppcameradistance = tpp;
            if (TargetDistance != null) TargetDistance(cam) = tpp;
            lastTarget = tpp;

            eyeOffset.Set((float)(cx - ax), (float)(cy - ay), (float)(cz - az));
            eyeValid = true;

            player.CameraYaw = yaw;
            player.CameraPitch = (float)Clamp(core.ViewPitch, PitchLo, PitchHi);
            lastYaw = player.CameraYaw;
            // Pos.Pitch is the engine's mouse-pitch integrator (mousePitch = Pos.Pitch each grabbed frame) and the
            // rider's head pitch: it carries only the free-look part, so the rider looks ahead, not at the camera aim.
            self.Pos.Pitch = (float)Clamp(Math.PI + core.FreeLook.Pitch, PitchLo, PitchHi);
            lastPosPitch = self.Pos.Pitch;
        }

        // ==================================================================== ground floor

        /// <summary>
        /// The lowest view pitch (vanilla convention, larger = looking down) that keeps the eye above the ground
        /// under it at the wanted distance: soft (eased, FloorSoftClearance) combined with hard (instant,
        /// FloorHardClearance). The ground is probed straight down at the eye and around it; the probes start below
        /// any roof over the rider so a cave ceiling or overhang is never mistaken for the ground.
        /// </summary>
        double PitchFloor(int dim, double tx, double ty, double ax, double ay, double az, double dimY, double h)
        {
            double tz = core.TargetZ;
            double d = core.Distance;
            if (!(d > 0.5)) return double.NaN;
            double yaw = core.ViewYaw;
            double chest = ay + RayOriginUp;
            double roof = Cast(ax, chest + dimY, az, 0, 1, 0, prm.Height + 3);
            double startY = Math.Min(ty + prm.Height + 2, chest + roof - 0.3);
            if (startY < chest) startY = chest;
            double depth = startY - (ty - d) + 1.5;

            double softP = double.NegativeInfinity, hardP = double.NegativeInfinity;
            double pitch = core.ViewPitch;
            for (int it = 0; it < 2; it++)
            {
                CamMath.ViewVector(yaw, pitch, out double vx, out _, out double vz);
                double g = GroundAround(tx - vx * d, tz - vz * d, yaw, startY, depth, dimY, dim);
                if (double.IsNaN(g)) break;
                softP = Math.Max(softP, PitchForDrop(ty - g - FloorSoftClearance, d));
                hardP = Math.Max(hardP, PitchForDrop(ty - g - FloorHardClearance, d));
                // raising the view brings the eye in horizontally: check the ground where it lands
                double next = Math.Max(core.ViewPitch, softP);
                if (next <= pitch + 1e-4) break;
                pitch = next;
            }

            double raw = double.IsNegativeInfinity(softP) ? prm.PitchMin : Math.Max(prm.PitchMin, softP);
            if (double.IsNaN(floorSoft)) floorSoft = raw;
            else if (h > 0) floorSoft += (raw - floorSoft) * (1 - Math.Exp(-(raw > floorSoft ? FloorRiseRate : FloorFallRate) * h));
            return Math.Max(floorSoft, hardP);
        }

        /// <summary>Pitch at which an eye <paramref name="d"/> from the target sits <paramref name="drop"/> below it.</summary>
        static double PitchForDrop(double drop, double d) => Math.PI - Math.Asin(Clamp(drop / d, -1, 1));

        /// <summary>Highest ground top (world Y) at the eye column and around it (behind and to both sides). NaN = none.</summary>
        double GroundAround(double x, double z, double yaw, double startY, double depth, double dimY, int dim)
        {
            double rx = Math.Cos(yaw) * FloorProbeRadius, rz = -Math.Sin(yaw) * FloorProbeRadius;   // camera right
            double bx = Math.Sin(yaw) * FloorProbeRadius, bz = Math.Cos(yaw) * FloorProbeRadius;    // behind the eye
            double g = GroundTop(x, z, startY, depth, dimY, dim);
            g = MaxNaN(g, GroundTop(x + rx, z + rz, startY, depth, dimY, dim));
            g = MaxNaN(g, GroundTop(x - rx, z - rz, startY, depth, dimY, dim));
            g = MaxNaN(g, GroundTop(x + bx, z + bz, startY, depth, dimY, dim));
            return g;
        }

        static double MaxNaN(double a, double b) => double.IsNaN(a) ? b : double.IsNaN(b) ? a : Math.Max(a, b);

        /// <summary>Top of the first terrain block (solid ground / rock / trunk; foliage ignored) straight down from
        /// startY (world Y). A start point inside the ground (a hillside higher than the probe) returns startY.</summary>
        double GroundTop(double x, double z, double startY, double depth, double dimY, int dim)
        {
            IBlockAccessor ba = capi.World.BlockAccessor;
            int bx = (int)Math.Floor(x), by = (int)Math.Floor(startY), bz = (int)Math.Floor(z);
            probe.SetDimension(dim);
            probe.Set(bx, by, bz);
            Block b = ba.GetBlock(probe, BlockLayersAccess.MostSolid);
            if (b != null && b.Id != 0 && TerrainBlock(probe, b))
            {
                Cuboidf[] boxes = null;
                try { boxes = b.GetCollisionBoxes(ba, probe); } catch { }
                if (boxes != null)
                {
                    double lx = x - bx, ly = startY - by, lz = z - bz;
                    foreach (Cuboidf c in boxes)
                    {
                        if (c != null && lx >= c.X1 && lx <= c.X2 && ly >= c.Y1 && ly <= c.Y2 && lz >= c.Z1 && lz <= c.Z2)
                            return startY;
                    }
                }
            }
            double hit = Cast(x, startY + dimY, z, 0, -1, 0, depth);
            return double.IsPositiveInfinity(hit) ? double.NaN : startY - hit;
        }

        /// <summary>True if a box of half-size EyeRadius around the point (world coordinates) touches no terrain
        /// block's collision box (foliage doesn't count, as everywhere in "terrain" mode).</summary>
        bool EyeClear(double x, double y, double z, int dim)
        {
            IBlockAccessor ba = capi.World.BlockAccessor;
            double r = EyeRadius;
            int x0 = (int)Math.Floor(x - r), x1 = (int)Math.Floor(x + r);
            int y0 = (int)Math.Floor(y - r), y1 = (int)Math.Floor(y + r);
            int z0 = (int)Math.Floor(z - r), z1 = (int)Math.Floor(z + r);
            probe.SetDimension(dim);
            for (int bx = x0; bx <= x1; bx++)
            for (int by = y0; by <= y1; by++)
            for (int bz = z0; bz <= z1; bz++)
            {
                probe.Set(bx, by, bz);
                Block b = ba.GetBlock(probe, BlockLayersAccess.MostSolid);
                if (b == null || b.Id == 0 || !TerrainBlock(probe, b)) continue;
                Cuboidf[] boxes = null;
                try { boxes = b.GetCollisionBoxes(ba, probe); } catch { }
                if (boxes == null) continue;
                double lx0 = x - r - bx, lx1 = x + r - bx, ly0 = y - r - by, ly1 = y + r - by, lz0 = z - r - bz, lz1 = z + r - bz;
                foreach (Cuboidf c in boxes)
                {
                    if (c != null && lx1 > c.X1 && lx0 < c.X2 && ly1 > c.Y1 && ly0 < c.Y2 && lz1 > c.Z1 && lz0 < c.Z2)
                        return false;
                }
            }
            return true;
        }

        // ==================================================================== FOV

        void UpdateFov(DirtBikeConfig cfg, double h)
        {
            PlayerCamera cam = Cam;
            if (cam == null) return;
            double target = driving ? core.FovKickDeg : 0;
            fovKick = CamMath.ExpFoh(fovKick, fovKickTargetPrev, target, h, 6);
            fovKickTargetPrev = target;
            if (!fovTouched && fovKick < 0.005) return;
            double baseDeg = BaseFovDeg();
            bool done = fovKick < 0.005;
            float fov = (float)((baseDeg + (done ? 0 : fovKick)) * Math.PI / 180);
            if (cam.Fov != fov)
            {
                cam.Fov = fov;
                capi.Render.Reset3DProjection();
            }
            fovTouched = !done;
        }

        void RestoreFov()
        {
            fovKick = 0; fovKickTargetPrev = 0;
            if (!fovTouched) return;
            fovTouched = false;
            PlayerCamera cam = Cam;
            if (cam == null) return;
            cam.Fov = (float)(BaseFovDeg() * Math.PI / 180);
            capi.Render.Reset3DProjection();
        }

        double BaseFovDeg()
        {
            int deg = 70;
            try { deg = capi.Settings.Int["fieldOfView"]; } catch { }
            return deg > 0 ? deg : 70;
        }

        // ==================================================================== rays

        /// <summary>The three rays of Camera.LimitThirdPersonCameraToWalls: from the centre towards the eye (along
        /// -view), and the same line started 0.15 blocks back / forward along the horizontal view direction
        /// (vanilla's AheadCopy(+-0.15, 0, yaw)). Returns the smallest hit distance (+inf = none).</summary>
        /// <summary>Like <see cref="BackHits"/> but along an arbitrary unit direction u from the origin.</summary>
        double FanHits(double cx, double cy, double cz, double ux, double uy, double uz, double yaw, double reach)
        {
            double ox = -Math.Sin(yaw) * 0.15, oz = -Math.Cos(yaw) * 0.15;
            double a = Cast(cx, cy, cz, ux, uy, uz, reach);
            double b = Cast(cx + ox, cy, cz + oz, ux, uy, uz, reach);
            double c = Cast(cx - ox, cy, cz - oz, ux, uy, uz, reach);
            return Math.Min(a, Math.Min(b, c));
        }

        double BackHits(double cx, double cy, double cz, double fx, double fy, double fz, double yaw, double reach)
        {
            double ox = -Math.Sin(yaw) * 0.15, oz = -Math.Cos(yaw) * 0.15;
            double a = Cast(cx, cy, cz, -fx, -fy, -fz, reach);
            double b = Cast(cx + ox, cy, cz + oz, -fx, -fy, -fz, reach);
            double c = Cast(cx - ox, cy, cz - oz, -fx, -fy, -fz, reach);
            return Math.Min(a, Math.Min(b, c));
        }

        /// <summary>Distance to the first block the vanilla camera would collide with along a unit ray (+inf = none
        /// within <paramref name="len"/>). Uses its own intersection tester: the engine's shared one is left alone.</summary>
        double Cast(double sx, double sy, double sz, double dx, double dy, double dz, double len)
        {
            object world = capi.World;
            if (tester == null || testerWorld != world)
            {
                if (!(world is IWorldIntersectionSupplier sup)) return double.PositiveInfinity;
                tester = new AABBIntersectionTest(sup);
                testerWorld = world;
            }
            line.Start[0] = sx; line.Start[1] = sy; line.Start[2] = sz;
            line.End[0] = sx + dx * len; line.End[1] = sy + dy * len; line.End[2] = sz + dz * len;
            tester.LoadRayAndPos(line);
            BlockSelection sel = tester.GetSelectedBlock((float)len, activeFilter ?? CameraBlockFilter);
            if (sel == null) return double.PositiveInfinity;
            double hx = sel.Position.X + sel.HitPosition.X - sx;
            double hy = sel.Position.InternalY + sel.HitPosition.Y - sy;
            double hz = sel.Position.Z + sel.HitPosition.Z - sz;
            return Math.Sqrt(hx * hx + hy * hy + hz * hz);
        }

        static double Clamp(double v, double lo, double hi) => double.IsNaN(v) ? lo : v < lo ? lo : v > hi ? hi : v;

        // ==================================================================== lifetime

        /// <summary>World leave: give everything back (camera mode, FOV, zoom).</summary>
        public void Shutdown()
        {
            try { EndRide(); } catch { }
            eyeValid = false;
        }

        /// <summary>Mod unload: as Shutdown, and drop every reference to the world.</summary>
        public void Dispose()
        {
            Shutdown();
            tester = null;
            testerWorld = null;
            if (current == this) current = null;
        }
    }
}
