using System;
using DirtBike.Sim;
using ProtoBuf;

namespace DirtBike
{
    /// <summary>
    /// Tunables, stored in ModConfig/dirtbike.json on the server and synced to every client
    /// (the controlling client runs the bike physics, so it must use the server's numbers).
    /// All speeds are in blocks per second, accelerations in blocks per second squared.
    ///
    /// The physics fields map 1:1 (same names, same defaults) onto <see cref="SimTuning"/>, see <see cref="ApplyTo"/>.
    /// </summary>
    [ProtoContract(ImplicitFields = ImplicitFields.AllPublic, SkipConstructor = true)]
    public class DirtBikeConfig
    {
        /// <summary>Bumped when defaults change; older files get their untouched values upgraded.</summary>
        public const int CurrentVersion = 8;
        /// <summary>Format version of this file. Leave it alone.</summary>
        public int ConfigVersion;

        // ---- engine
        public double MaxSpeed = 28;
        public double BoostMaxSpeed = 44;
        public double Acceleration = 17;
        public double BoostAcceleration = 26;
        public double BrakeDeceleration = 34;
        public double ReverseMaxSpeed = 5;
        public double ReverseAcceleration = 8;
        public double CoastDeceleration = 1.5;
        public double CoastDrag = 0.25;

        // ---- steering
        public double TurnRateLowSpeed = 2.6;
        public double TurnRateHighSpeed = 1.2;
        public double SteerResponsiveness = 7;
        public double AirTurnFactor = 0.8;
        public double AirControl = 1.6;

        // ---- terrain handling
        public double StepHeight = 1.25;
        public double Gravity = 22;
        public double MaxFallSpeed = 60;

        // ---- ride physics (new in 2.0.0)
        /// <summary>Share of real gravity felt along slopes: 1 = physical, 0 = hills do not matter.</summary>
        public double SlopeGravityFactor = 0.9;
        /// <summary>0..1: how much surface materials matter (sand, snow, ice, mud...). 0 = everything rides like stone.</summary>
        public double TerrainEffect = 1.0;
        /// <summary>Vertical acceleration (blocks/s²) the terrain may ask of the bike. Lower = glides more, higher = follows bumps more.</summary>
        public double RideSmoothness = 30;
        /// <summary>Cornering grip over straight-line grip. Higher = less sliding in corners.</summary>
        public double LateralGripBoost = 1.5;
        /// <summary>Suspension travel in blocks.</summary>
        public double SuspensionTravel = 0.45;
        /// <summary>Gravity multiplier just above the ground after an unintended takeoff (keeps the wheels on the dirt). 1 = off.
        /// Since 0.302 it only catches small skips and fades out with speed, so crests give air when you are fast.</summary>
        public double GroundAdhesion = 3;

        // ---- MX feel and momentum climbing (new in 0.302)
        /// <summary>Highest step (blocks) a vehicle rolls up at speed: StepHeight when slow, this at MomentumStepFullSpeed.</summary>
        public double MomentumStepHeight = 3.0;
        /// <summary>Speed (blocks/s) at which the full MomentumStepHeight is reached.</summary>
        public double MomentumStepFullSpeed = 24;
        /// <summary>Gravity near the top of a jump, as a share of Gravity: lower hangs longer (1 = plain ballistic arcs).</summary>
        public double HangGravityScale = 0.55;
        /// <summary>Share of a big ramp lip's upward speed the rider soaks up (0 = the ramp throws you fully). Small kicks
        /// (block edges) are always soaked more, so cruising stays planted.</summary>
        public double LipSoak = 0.15;

        // ---- jumping
        public double JumpMinVelocity = 7.5;
        public double JumpMaxVelocity = 14;
        public double JumpChargeTime = 0.6;
        public double RampLaunchThreshold = 4.5;
        public double MaxRampLaunchVelocity = 20;
        public double AirThrottleSpeed = 6;
        public double AirThrottleAcceleration = 7;

        // ---- forgiveness
        public double LandingSpeedRetention = 0.96;
        public double WallSlideFriction = 5;
        public double WallDeflectRate = 9;
        public double WaterSpeedFactor = 0.85;
        public bool RideThroughLeaves = true;
        /// <summary>Overall scale of the resistance of foliage (leaves, branches, bushes, grass) the bike pushes through.</summary>
        public double FoliageDrag = 0.6;
        /// <summary>Server: a fast bike breaks natural (grown) leaves and branchy leaves it rides through (claims are respected).
        /// Needs RideThroughLeaves. Player-built (placed) leaves, crops and saplings never break.</summary>
        public bool ObstacleBreaking = true;
        /// <summary>Wild berry bushes may also break under a fast bike (off: bushes only slow you down).</summary>
        public bool BreakBushes = false;

        // ---- feel / presentation (client side)
        // These keys are the defaults the server syncs; every client may override them in its own
        // ModConfig/dirtbike-client.json (see DirtBikeClientConfig). MaxLeanDegrees is also a physics value.
        /// <summary>Master switch of the riding camera (false = vanilla camera while riding, as before 2.1).</summary>
        public bool ChaseCamera = true;
        /// <summary>Legacy (before 2.1: yaw follow rate, default 2.2). Only used when it was changed and CameraLag
        /// was not: CameraLag = ChaseCameraStrength * 6 / 2.2.</summary>
        public double ChaseCameraStrength = 2.2;
        /// <summary>Switch to third person when you start driving (the previous mode is restored when you get off;
        /// the camera key still works while riding).</summary>
        public bool ForceThirdPerson = true;
        /// <summary>Chase camera: distance behind the bike and eye height above the ground under it, blocks.</summary>
        public double CameraDistance = 5.0;
        public double CameraHeight = 3.0;
        /// <summary>Degrees of field of view added at boost top speed (0 = off).</summary>
        public double SpeedFov = 10;
        /// <summary>How tightly the camera follows the bike's heading (higher = less swing in turns).</summary>
        public double CameraLag = 6;
        /// <summary>Seconds without mouse movement before free-look returns behind the bike.</summary>
        public double CameraFreeLookReturn = 1.5;
        /// <summary>What the riding camera collides with: "none" (default: it sees through blocks and keeps its
        /// place behind the bike), "terrain" (sees through leaves, branches, bushes and plants, but pulls in for
        /// ground, rock and trunks), "full" (vanilla behaviour: pulls in for anything solid).</summary>
        public string CameraCollision = "terrain";
        /// <summary>Riding camera (third person): blocks between the camera and the bike are cut away (dithered
        /// hole in the terrain drawing; shadows, water surfaces and entities are unaffected).</summary>
        public bool CameraSeeThrough = true;
        /// <summary>Radius of that hole around the bike, blocks (0.6 .. 3).</summary>
        public double CameraSeeThroughRadius = 2.0;
        public float EngineVolume = 0.55f;
        /// <summary>Volume of the rustle / branch / splash sounds (1 = default, 0 = silent).</summary>
        public float ObstacleSoundVolume = 1f;
        public float MaxLeanDegrees = 38;
        public bool Particles = true;
        public bool CameraShake = true;
        public bool ShowSpeedometer = true;

        /// <summary>
        /// Upgrades a config written by an older version: every value that still has its old default gets the
        /// new default, values the player changed are kept. Returns true if anything changed.
        /// </summary>
        public bool Migrate()
        {
            if (ConfigVersion >= CurrentVersion) return false;
            var fresh = new DirtBikeConfig();
            if (ConfigVersion < 2)
            {
                // 1.0.0 -> 1.1.0: faster bikes
                if (MaxSpeed == 18) MaxSpeed = fresh.MaxSpeed;
                if (BoostMaxSpeed == 30) BoostMaxSpeed = fresh.BoostMaxSpeed;
                if (Acceleration == 13) Acceleration = fresh.Acceleration;
                if (BoostAcceleration == 20) BoostAcceleration = fresh.BoostAcceleration;
                if (BrakeDeceleration == 28) BrakeDeceleration = fresh.BrakeDeceleration;
                if (TurnRateHighSpeed == 1.25) TurnRateHighSpeed = fresh.TurnRateHighSpeed;
                if (MaxLeanDegrees == 34) MaxLeanDegrees = fresh.MaxLeanDegrees;
            }
            if (ConfigVersion < 3)
            {
                // 1.1.0 -> 2.0.0: new ride model. No existing default changed (the new core was tuned to the 1.1.0
                // numbers); the six new fields are absent from old files and so already hold their defaults.
                // (SnapDownDistance and RampLaunchFactor, removed in 2.2.1, are ignored when an old file still has them.)
            }
            if (ConfigVersion < 4)
            {
                // 2.0.0 round 2 (tuned on recorded real terrain): smoother ride surface
                if (RideSmoothness == 70) RideSmoothness = fresh.RideSmoothness;
            }
            if (ConfigVersion < 5)
            {
                // 2.1.0: hills cost speed (power-limited engine, near-physical slope gravity)
                if (SlopeGravityFactor == 0.6) SlopeGravityFactor = fresh.SlopeGravityFactor;
            }
            if (ConfigVersion < 6)
            {
                // 2.1.1: chase camera sits higher and looks down at the bike instead of over the rider's shoulder
                if (CameraDistance == 4.5) CameraDistance = fresh.CameraDistance;
                if (CameraHeight == 1.6) CameraHeight = fresh.CameraHeight;
            }
            if (ConfigVersion < 7)
            {
                // 2.2.2: see-through only cuts foliage (larger hole); the camera collides with solid ground
                if (CameraSeeThroughRadius == 1.3) CameraSeeThroughRadius = fresh.CameraSeeThroughRadius;
                if (CameraCollision == "none") CameraCollision = fresh.CameraCollision;
            }
            if (ConfigVersion < 8)
            {
                // 0.302: MX feel (longer-travel suspension, lips throw you, a higher launch limit); the new keys are
                // absent from old files and so already hold their defaults
                if (SuspensionTravel == 0.35) SuspensionTravel = fresh.SuspensionTravel;
                if (MaxRampLaunchVelocity == 16) MaxRampLaunchVelocity = fresh.MaxRampLaunchVelocity;
            }
            ConfigVersion = CurrentVersion;
            return true;
        }

        /// <summary>
        /// Copies every physics value into <paramref name="t"/> (in place: the running BikeSim and its Surface
        /// keep their reference). Values are clamped to ranges the model is stable in, so a typo in the file
        /// cannot produce NaN or a frozen bike. Internal model constants of SimTuning are left alone.
        /// </summary>
        public void ApplyTo(SimTuning t)
        {
            t.MaxSpeed = F(MaxSpeed, 1, 80);
            t.BoostMaxSpeed = F(BoostMaxSpeed, 1, 120);
            t.Acceleration = F(Acceleration, 0.1, 500);
            t.BoostAcceleration = F(BoostAcceleration, 0.1, 500);
            t.BrakeDeceleration = F(BrakeDeceleration, 0.1, 500);
            t.ReverseMaxSpeed = F(ReverseMaxSpeed, 0, 100);
            t.ReverseAcceleration = F(ReverseAcceleration, 0, 500);
            t.CoastDeceleration = F(CoastDeceleration, 0, 100);
            t.CoastDrag = F(CoastDrag, 0, 10);

            t.TurnRateLowSpeed = F(TurnRateLowSpeed, 0, 20);
            t.TurnRateHighSpeed = F(TurnRateHighSpeed, 0, 20);
            t.SteerResponsiveness = F(SteerResponsiveness, 0.1, 100);
            t.AirTurnFactor = F(AirTurnFactor, 0, 5);
            t.AirControl = F(AirControl, 0, 20);

            t.StepHeight = F(StepHeight, 0.3, 2.2);
            t.Gravity = F(Gravity, 1, 200);
            t.MaxFallSpeed = F(MaxFallSpeed, 1, 200);

            t.SlopeGravityFactor = F(SlopeGravityFactor, 0, 2);
            t.TerrainEffect = F(TerrainEffect, 0, 1);
            t.RideSmoothness = F(RideSmoothness, 5, 2000);
            t.LateralGripBoost = F(LateralGripBoost, 0.1, 10);
            t.SuspensionTravel = F(SuspensionTravel, 0.12, 1);
            t.GroundAdhesion = F(GroundAdhesion, 1, 10);
            t.MomentumStepHeight = Math.Max(t.StepHeight, F(MomentumStepHeight, 0.3, 3.3));
            t.MomentumStepFullSpeed = F(MomentumStepFullSpeed, 2, 120);
            t.MomentumStepMinSpeed = Math.Min(t.MomentumStepMinSpeed, t.MomentumStepFullSpeed - 1);
            t.HangGravityScale = F(HangGravityScale, 0.2, 1);
            t.LipSoak = F(LipSoak, 0, 1);

            t.JumpMinVelocity = F(JumpMinVelocity, 0, 100);
            t.JumpMaxVelocity = F(Math.Max(JumpMaxVelocity, JumpMinVelocity), 0, 100);
            t.JumpChargeTime = F(JumpChargeTime, 0.05, 10);
            t.RampLaunchThreshold = F(RampLaunchThreshold, 0, 100);
            t.MaxRampLaunchVelocity = F(MaxRampLaunchVelocity, 0, 200);
            t.AirThrottleSpeed = F(AirThrottleSpeed, 0, 100);
            t.AirThrottleAcceleration = F(AirThrottleAcceleration, 0, 100);

            t.LandingSpeedRetention = F(LandingSpeedRetention, 0, 1);
            t.WallSlideFriction = F(WallSlideFriction, 0, 100);
            t.WallDeflectRate = F(WallDeflectRate, 0, 100);
            t.WaterSpeedFactor = F(WaterSpeedFactor, 0.05, 2);
            t.FoliageDrag = F(FoliageDrag, 0, 20);
            t.MaxLeanDegrees = (float)F(MaxLeanDegrees, 0, 70);
        }

        /// <summary>Clamps the audio levels that arrive from the network or a hand-edited file (NaN becomes 0).</summary>
        public void SanitizePresentation()
        {
            EngineVolume = F(EngineVolume, 0, 2);
            ObstacleSoundVolume = F(ObstacleSoundVolume, 0, 2);
        }

        static float F(double v, double lo, double hi)
        {
            if (double.IsNaN(v)) v = lo;
            return (float)(v < lo ? lo : v > hi ? hi : v);
        }
    }
}
