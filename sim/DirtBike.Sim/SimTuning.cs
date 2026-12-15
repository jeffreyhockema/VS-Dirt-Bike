using System;

namespace DirtBike.Sim
{
    /// <summary>
    /// Every tunable of the ride model. Plain class: the mod fills it from DirtBikeConfig (the core cannot see
    /// ProtoBuf). Units: blocks, seconds, blocks/s, blocks/s². Angles in degrees where the name says so.
    /// The first block mirrors DirtBikeConfig 1:1 (same names, same defaults), the second block holds the new
    /// 2.0 options (design section 7), the rest are internal constants of the model that a config file does not
    /// normally expose (but may, they are all safe to change).
    /// </summary>
    public sealed class SimTuning
    {
        // ------------------------------------------------------------ DirtBikeConfig (same names / defaults)
        public float MaxSpeed = 28;
        public float BoostMaxSpeed = 44;
        public float Acceleration = 17;
        public float BoostAcceleration = 26;
        public float BrakeDeceleration = 34;
        public float ReverseMaxSpeed = 5;
        public float ReverseAcceleration = 8;
        public float CoastDeceleration = 1.5f;
        public float CoastDrag = 0.25f;
        /// <summary>Engine pull falls off as 1 - (v/vmax)^EngineCurveExponent (1.x used 2).</summary>
        public float EngineCurveExponent = 3;
        /// <summary>Engine power per unit mass (blocks²/s³): drive force &lt;= power / speed. Sets how much a climb costs
        /// (a long 1:2 slope settles near 62 % of the top speed); the flat top speeds are not affected. 0 = no limit.</summary>
        public float EnginePower = 172;
        public float BoostEnginePower = 275;

        public float TurnRateLowSpeed = 2.6f;
        public float TurnRateHighSpeed = 1.2f;
        public float SteerResponsiveness = 7;
        public float AirTurnFactor = 0.8f;
        /// <summary>rad/s the airborne velocity direction is turned towards the heading.</summary>
        public float AirControl = 1.6f;

        /// <summary>Highest step the bike climbs on the ground. Anything higher is a wall.</summary>
        public float StepHeight = 1.25f;
        public float Gravity = 22;
        public float MaxFallSpeed = 60;

        public float JumpMinVelocity = 7.5f;
        public float JumpMaxVelocity = 14;
        public float JumpChargeTime = 0.6f;
        /// <summary>Vertical speed at takeoff above which the bike gets real air (no ground adhesion).</summary>
        public float RampLaunchThreshold = 4.5f;
        /// <summary>Share of the upward speed at a ramp lip / crest takeoff the rider soaks up (0 = pure ballistics).
        /// Not while Jump is held: preloading pops instead.</summary>
        public float LipSoak = 0.15f;
        /// <summary>(0.302) Soak of small kicks (takeoff vy up to LipSoakBand / 3); big lips (vy >= LipSoakBand) get LipSoak.</summary>
        public float SmallLipSoak = 0.6f;
        public float LipSoakBand = 9;
        public float MaxRampLaunchVelocity = 20;
        public float AirThrottleSpeed = 6;
        public float AirThrottleAcceleration = 7;

        public float LandingSpeedRetention = 0.96f;
        public float WallSlideFriction = 5;
        public float WallDeflectRate = 9;
        public float WaterSpeedFactor = 0.85f;
        /// <summary>Water deeper than this over the bed (at the chassis) is deep water: the engine drowns.</summary>
        public float ShallowDepth = 1.1f;
        /// <summary>Ford drag: FordDrag x depth x speed² (b/s²), depth up to ShallowDepth.</summary>
        public float FordDrag = 0.075f;
        /// <summary>Grip of a wet bed under water (the bed material's own grip if lower).</summary>
        public float FordGrip = 0.75f;
        /// <summary>Above this horizontal speed the bike planes across water instead of dropping in.</summary>
        public float SkimMinSpeed = 35;
        /// <summary>Deceleration while skimming (no engine thrust on the water).</summary>
        public float SkimDeceleration = 25;
        /// <summary>Share of gravity the water carries when the chassis is fully under.</summary>
        public float WaterBuoyancy = 0.6f;
        /// <summary>Drag rates (1/s) on the vertical and (in the air) horizontal motion of a submerged chassis.</summary>
        public float WaterVerticalDrag = 3;
        public float WaterHorizontalDrag = 2.5f;
        /// <summary>Speed decay rate (1/s) while BikeSim.InFoliage is set by the host.</summary>
        public float FoliageDrag = 0.6f;
        /// <summary>Obstacle hooks: smoothing time constant of the host's values (s), soft cap rate (1/s), wobble
        /// strength (yaw rad/s and pitch rad/s² at ObstacleWobble 1).</summary>
        public float ObstacleSmoothing = 0.15f;
        public float ObstacleCapRate = 4;
        public float ObstacleWobbleYaw = 1.5f;
        public float ObstacleWobbleJolt = 6;
        public float MaxLeanDegrees = 38;

        // ------------------------------------------------------------ new in 2.0 (design section 7)
        /// <summary>Share of real gravity felt along slopes (1 = physical, 0 = slopes do not matter).</summary>
        public float SlopeGravityFactor = 0.9f;
        /// <summary>0..1: how far surface materials deviate from hard ground (0 = every block rides like stone).</summary>
        public float TerrainEffect = 1;
        /// <summary>"Ride smoothness": vertical acceleration (blocks/s²) the big-wheel filter lets the terrain demand.</summary>
        public float RideSmoothness = 30;
        /// <summary>Lateral grip multiplier over the longitudinal friction coefficient (arcade cornering).</summary>
        public float LateralGripBoost = 1.5f;
        /// <summary>Suspension travel (blocks) from fully extended to the bottom-out stop.</summary>
        public float SuspensionTravel = 0.45f;
        /// <summary>Gravity multiplier just above the ground after an unintended takeoff (keeps the bike on the dirt).
        /// Fades out with speed between AdhesionFadeStartSpeed and AdhesionFadeEndSpeed (crests give air at speed).</summary>
        public float GroundAdhesion = 3;

        // ------------------------------------------------------------ new in 0.302 (MX feel, momentum climbing)
        /// <summary>Highest step the bike rolls up at speed (blocks): the step height grows from StepHeight at
        /// MomentumStepMinSpeed to this at MomentumStepFullSpeed. Each step costs speed (slope gravity, the shocks).</summary>
        public float MomentumStepHeight = 3.0f;
        public float MomentumStepMinSpeed = 8;
        public float MomentumStepFullSpeed = 24;
        /// <summary>Ground adhesion is full below this speed and gone (1) above AdhesionFadeEndSpeed.</summary>
        public float AdhesionFadeStartSpeed = 18;
        public float AdhesionFadeEndSpeed = 40;
        /// <summary>Upward speed (b/s) above which ground adhesion no longer catches a bike leaving the ground.</summary>
        public float AdhesionMaxRise = 7;
        /// <summary>Above CrestReleaseSpeed crests are rounded less than gravity can follow (up to CrestReleaseFactor x g at
        /// BoostMaxSpeed): at speed the bike gets light over crests and takes short air instead of being held down.</summary>
        public float CrestReleaseSpeed = 26;
        public float CrestReleaseFactor = 1.3f;
        /// <summary>Hang time: in real air, gravity is scaled by HangGravityScale while |vy| is below HangSpeedBand
        /// (smoothly), and by FallGravityScale once falling faster than that. The arc hangs at the top and still lands heavy.</summary>
        public float HangGravityScale = 0.55f;
        public float HangSpeedBand = 6;
        public float FallGravityScale = 1.1f;
        /// <summary>Share of the stored suspension compression released as upward speed when the bike leaves a lip
        /// (the shocks "pop" the bike off a ramp face it loaded them on), b/s per block of compression above sag.</summary>
        public float LipPop = 9;
        /// <summary>Lean drawn in turns as a share of the physical lean (bikes 1; a quad -0.1: the body rolls outwards).</summary>
        public float LeanFactor = 1;
        /// <summary>Share of the side slope the body tilts with (bikes 0: they stay upright; a quad 1: it sits on the slope).</summary>
        public float CrossSlopeTilt = 0;
        /// <summary>Lowest grip of any surface for this vehicle (a quad's four tyres on ice). 0 = the surface table.</summary>
        public float MinGrip = 0;

        // ------------------------------------------------------------ internal: geometry
        /// <summary>Wheel positions along the heading from the bike centre (front positive).</summary>
        public float WheelFront = 0.78f;
        public float WheelRear = -0.72f;
        /// <summary>Collision footprint: nose / tail offsets and half width.</summary>
        public float NoseOffset = 1.0f;
        public float TailOffset = -0.95f;
        public float FootprintHalfWidth = 0.25f;
        /// <summary>Height of the chassis top above the wheel line (ceiling clamp).</summary>
        public float ChassisHeight = 1.3f;
        /// <summary>A column with less free height than this above its floor counts as a wall.</summary>
        public float MinHeadroom = 1.2f;

        // ------------------------------------------------------------ internal: surface model
        /// <summary>Floors more than this below the wheel are treated as "far down" (cliff edges fall away).</summary>
        public float DropCap = 4;
        /// <summary>Columns taller than StepHeight fade out of the smooth surface over this many blocks (then: wall).</summary>
        public float StepFade = 0.5f;
        /// <summary>Radius of the big wheel at standstill (a real tyre).</summary>
        public float BigWheelMinRadius = 0.4f;
        /// <summary>Longest half-span (blocks) the big wheel bridges.</summary>
        public float BigWheelMaxSpan = 6;
        /// <summary>Convex corners (crests) are rounded so that following them needs at most this share of gravity: the
        /// shocks unload over a crest but the wheels stay down; sharper lips (the never-sink guard) launch the bike.</summary>
        public float ConvexFollowFactor = 1.0f;
        /// <summary>Curvature radius (blocks) of ramp feet, G-outs and valley floors: their load grows with v²/radius.</summary>
        public float GeometryRadius = 8;
        /// <summary>Height (blocks) up to which the speed-scaled big wheel smooths terrain away (block steps, washboard,
        /// stair ripple, 1-block rollers); deeper fills (hill-scale geometry) keep GeometryRadius.</summary>
        public float QuantisationHeight = 0.75f;
        /// <summary>Sample spacing (blocks) of the big-wheel profile (accuracy vs cost).</summary>
        public float BigWheelStep = 0.3f;
        /// <summary>In a drift, carry the lateral change of the smooth surface over to the wheels (beside the travel line).</summary>
        public bool DriftCorrection = true;
        /// <summary>Below this speed the smooth "dirt" surface blends to the exact block tops (fully exact at 0).</summary>
        public float ExactBlendSpeed = 4;
        /// <summary>Time constant of the speed that shapes the surface (big-wheel radius, exact blend).</summary>
        public float SurfaceSpeedTime = 0.25f;
        /// <summary>The smooth surface never lies further than this below the true block top under a wheel.</summary>
        public float SurfaceTolerance = 0.5f;
        /// <summary>Planing: sink shrinks by this fraction at MaxSpeed.</summary>
        public float SinkPlaning = 0.7f;
        /// <summary>Time constant for blending material properties under a wheel.</summary>
        public float SurfaceBlendTime = 0.2f;
        /// <summary>Material drag grows with speed: Drag * (1 + gain * v / MaxSpeed).</summary>
        public float MaterialDragSpeedGain = 1.5f;
        public SurfaceProps HardProps = new SurfaceProps { Grip = 1.05f, Drag = 0.2f, Sink = 0, Roughness = 0.2f, Kind = SurfaceKind.Hard };
        public SurfaceProps WaterProps = new SurfaceProps { Grip = 0.55f, Drag = 3.0f, Sink = 0.05f, Roughness = 0.1f, Kind = SurfaceKind.Water };

        // ------------------------------------------------------------ internal: suspension / chassis
        /// <summary>Heave (and pitch) natural frequency, Hz.</summary>
        public float SuspensionFrequency = 2.5f;
        public float DampingBump = 0.6f;
        public float DampingRebound = 0.7f;
        /// <summary>Progressive bump stop: starts at this fraction of the travel, adds Gain * travel of spring deflection at full travel.</summary>
        public float BumpStopStart = 0.6f;
        public float BumpStopGain = 2.0f;
        /// <summary>Centre of mass height above the wheel line: drive/brake pitch reaction (squat, dive, wheelie).</summary>
        public float CgHeight = 0.45f;
        /// <summary>Wheelie assist: nose-up drive torque fades out between 55 % and 100 % of this angle above the ground line.</summary>
        public float WheelieMaxDegrees = 15;
        public float PitchLimitDegrees = 60;
        /// <summary>Clearance (blocks) over which ground adhesion fades out.</summary>
        public float AdhesionHeight = 0.7f;
        /// <summary>Bound on the ground's vertical speed per horizontal speed used by dampers and impacts.</summary>
        public float MaxGroundSlope = 1.5f;
        /// <summary>Rate (blocks/s²) at which launch speeds above MaxRampLaunchVelocity are pulled down.</summary>
        public float LaunchCapRate = 40;
        /// <summary>Downward preload force while charging a jump, in g at full charge.</summary>
        public float JumpPreload = 0.6f;
        public float CoyoteTime = 0.12f;
        /// <summary>Losing wheel contact for less than this (and staying lower than AirGraceHeight) is not "airborne".</summary>
        public float AirGrace = 0.1f;
        public float AirGraceHeight = 0.25f;

        // ------------------------------------------------------------ internal: tyres / steering
        /// <summary>Tyre side force per lateral speed (1/s) before the grip limit.</summary>
        public float SideForceCoefficient = 20;
        public float MaxSlipAngleDegrees = 25;
        /// <summary>Lean follower natural frequency (rad/s).</summary>
        public float LeanResponse = 8;
        /// <summary>Airborne pitch follower natural frequency (rad/s) and W/S authority (rad).</summary>
        public float AirPitchResponse = 5;
        public float AirPitchAuthority = 0.3f;
        /// <summary>Below this speed with no input the bike holds itself (parking brake): no creeping down slopes.</summary>
        public float ParkHoldSpeed = 1.0f;
        public float UnloadedBrake = 30;

        // ------------------------------------------------------------ internal: rider / camera line
        /// <summary>Rider line tracking bandwidth, Hz (closed loop, small errors).</summary>
        public float SeatFrequency = 7.0f;
        /// <summary>Hard bound on the rider line's vertical acceleration (blocks/s²): 105 = 4.8 g, 1.75 b/s per 60 Hz tick.</summary>
        public float SeatMaxAccel = 105;
        /// <summary>Rider line acceleration bound when it is below the ground line or near SeatMaxOffset (5.2 g: 1.92 b/s per 60 Hz tick).</summary>
        public float SeatEmergencyAccel = 115;
        /// <summary>How much faster (b/s) than its own slope predicts the big-wheel ground may rise above the terrain (keeps G continuous in time).</summary>
        public float GroundRiseRate = 25;
        /// <summary>Steepest local ground gradient the slope-gravity force uses (block faces at walking pace are steeper).</summary>
        public float SlopeForceMaxGrade = 1.0f;
        /// <summary>Hard bound on the rider line's jerk (blocks/s³).</summary>
        public float SeatMaxJerk = 5000;
        /// <summary>How far (seconds of travel) ahead the rider line reads the ground.</summary>
        public float SeatLookahead = 0f;
        /// <summary>The rider line may dip this far below the ground line under the bike.</summary>
        public float SeatFloorMargin = 0.4f;
        /// <summary>Seconds of travel ahead over which the rider line makes sure it can clear the ground.</summary>
        public float SeatHorizon = 0.3f;
        /// <summary>The ground-ahead constraint binds once it needs more than this share of the braking budget.</summary>
        public float SeatNeedThreshold = 0.75f;
        /// <summary>Last-resort distance limit between rider line and chassis (teleports, absurd tunings), blocks.</summary>
        public float SeatMaxOffset = 6f;
        /// <summary>Rider pitch follower natural frequency (rad/s).</summary>
        public float SeatPitchResponse = 10;

        // ------------------------------------------------------------ internal: integration / sleeping
        public float MaxSubstepDt = 1f / 120f;
        public float MaxSubstepTravel = 0.25f;
        public int MaxSubsteps = 32;
        /// <summary>All speeds below this for RestTime with no input => AtRest (velocities exactly zero).</summary>
        public float RestSpeed = 0.06f;
        public float RestTime = 0.5f;

        public SimTuning Clone() => (SimTuning)MemberwiseClone();
    }
}
