using System;

namespace DirtBike.Sim
{
    /// <summary>Rider controls for one tick (map EntityControls 1:1). default(BikeInput) = nobody riding.</summary>
    public struct BikeInput
    {
        public bool Forward, Backward, Left, Right, Jump, Sprint;

        public bool Any => Forward || Backward || Left || Right || Jump || Sprint;
    }

    /// <summary>
    /// Everything a renderer, camera, HUD or sound needs from one physics tick. Snapshots of this are kept by
    /// BikeSim (Prev2 / Prev / Cur); hosts render Lerp(Prev, Cur, alpha).
    /// </summary>
    public struct BikeState
    {
        /// <summary>World position of the wheel line under the bike centre (suspension at static sag).</summary>
        public double X, Y, Z;
        /// <summary>Heading, radians, VS convention: forward = (sin Yaw, cos Yaw).</summary>
        public float Yaw;
        /// <summary>Chassis pitch, radians, nose up positive.</summary>
        public float Pitch;
        /// <summary>Cornering lean, radians, positive = leaning left (into a left turn). Relative to gravity.</summary>
        public float Lean;
        /// <summary>Angle from heading to the velocity direction, radians (drift).</summary>
        public float SlipAngle;
        /// <summary>Rider / camera line: Y with the chassis' suspension motion (G-out dips, crest release), minus the
        /// edges of quantisation and hard stops; velocity changes by at most SeatMaxAccel / 60 (< 2 b/s) per 60 Hz tick.</summary>
        public double SeatY;
        /// <summary>Eased pitch for the rider / camera.</summary>
        public float SeatPitch;
        /// <summary>Suspension compression per wheel, blocks: 0 = fully extended .. SuspensionTravel = bottomed.</summary>
        public float CompFront, CompRear;
        /// <summary>World height of the bottom of each wheel (on the ground when in contact).</summary>
        public double WheelFrontY, WheelRearY;
        /// <summary>Signed speed along the surface and the heading, blocks/s (HUD speed).</summary>
        public float Speed;
        /// <summary>World velocity, blocks/s.</summary>
        public float VelX, VelY, VelZ;
        /// <summary>Slope of the ground across the heading (radians, left side up positive).</summary>
        public float CrossSlope;
        public float Steer, Throttle, JumpCharge;
        /// <summary>Rear tyre slip 0..1 (wheelspin, brake lockup or drift, whichever is largest): roost / sound.</summary>
        public float RearSlip;
        /// <summary>Share of the engine's power in use, 0..1 (smoothed): high while pulling up a climb or accelerating
        /// hard (the engine bogs), low cruising at top speed, 0 in the air, off throttle or with the engine drowned.</summary>
        public float EngineLoad;
        public SurfaceProps Surface;
        public bool Boosting, OnGround, OnWater, Airborne, UnloadedAhead, AtRest;
        /// <summary>Planing across water at speed (design 4b): the wheels are on the surface, spray, no engine thrust.</summary>
        public bool Skimming;
        /// <summary>The chassis is submerged deeper than ShallowDepth (and not skimming): the host dismounts the rider;
        /// the engine is drowned, the bike sinks to the bed and rests there.</summary>
        public bool InDeepWater;
        /// <summary>Depth of the water at the bike centre (surface minus bed), blocks; 0 when dry.</summary>
        public float WaterDepth;

        /// <summary>Interpolates two snapshots (angles take the shortest path). Flags and surface come from b.</summary>
        public static BikeState Lerp(in BikeState a, in BikeState b, float t)
        {
            BikeState r = b;
            double td = t;
            r.X = a.X + (b.X - a.X) * td;
            r.Y = a.Y + (b.Y - a.Y) * td;
            r.Z = a.Z + (b.Z - a.Z) * td;
            r.SeatY = a.SeatY + (b.SeatY - a.SeatY) * td;
            r.WheelFrontY = a.WheelFrontY + (b.WheelFrontY - a.WheelFrontY) * td;
            r.WheelRearY = a.WheelRearY + (b.WheelRearY - a.WheelRearY) * td;
            r.Yaw = LerpAngle(a.Yaw, b.Yaw, t);
            r.Pitch = a.Pitch + (b.Pitch - a.Pitch) * t;
            r.Lean = a.Lean + (b.Lean - a.Lean) * t;
            r.SlipAngle = a.SlipAngle + (b.SlipAngle - a.SlipAngle) * t;
            r.SeatPitch = a.SeatPitch + (b.SeatPitch - a.SeatPitch) * t;
            r.CompFront = a.CompFront + (b.CompFront - a.CompFront) * t;
            r.CompRear = a.CompRear + (b.CompRear - a.CompRear) * t;
            r.Speed = a.Speed + (b.Speed - a.Speed) * t;
            r.VelX = a.VelX + (b.VelX - a.VelX) * t;
            r.VelY = a.VelY + (b.VelY - a.VelY) * t;
            r.VelZ = a.VelZ + (b.VelZ - a.VelZ) * t;
            r.CrossSlope = a.CrossSlope + (b.CrossSlope - a.CrossSlope) * t;
            r.Steer = a.Steer + (b.Steer - a.Steer) * t;
            r.Throttle = a.Throttle + (b.Throttle - a.Throttle) * t;
            r.JumpCharge = a.JumpCharge + (b.JumpCharge - a.JumpCharge) * t;
            r.RearSlip = a.RearSlip + (b.RearSlip - a.RearSlip) * t;
            r.EngineLoad = a.EngineLoad + (b.EngineLoad - a.EngineLoad) * t;
            return r;
        }

        /// <summary>Shortest-path angle interpolation; result wrapped to [0, 2π).</summary>
        public static float LerpAngle(float a, float b, float t)
        {
            double d = WrapPi(b - a);
            double r = a + d * t;
            r %= 2 * Math.PI;
            if (r < 0) r += 2 * Math.PI;
            return (float)r;
        }

        /// <summary>Wraps an angle to (-π, π].</summary>
        public static double WrapPi(double a)
        {
            a %= 2 * Math.PI;
            if (a > Math.PI) a -= 2 * Math.PI;
            else if (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }
    }

    /// <summary>One-shot events latched since the host last called BikeSim.ClearEvents (max magnitude wins).</summary>
    public struct BikeEvents
    {
        /// <summary>Vertical speed into the ground at the last landing, blocks/s (0 = none).</summary>
        public float LandImpact;
        /// <summary>Speed lost against a wall, blocks/s (0 = none).</summary>
        public float WallImpact;
        /// <summary>Speed into the bottom-out stop, blocks/s (0 = none).</summary>
        public float BottomOut;
        public bool Jumped;
        /// <summary>Hit the water: entering it (wheel or chassis), landing on it, or dropping in at the end of a skim.</summary>
        public bool Splash;
        /// <summary>Strength of the strongest splash, b/s (vertical speed into the water + 0.3 x horizontal speed).</summary>
        public float SplashStrength;
        /// <summary>Strength of an ObstacleHit applied since the last clear (b/s), for a camera / sound jolt.</summary>
        public float ObstacleJolt;
    }
}
