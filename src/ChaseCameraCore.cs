using System;

namespace DirtBike
{
    // =====================================================================================================
    // The pure part of the MX-style chase camera: no Vintage Story types, so the offline harness
    // (sim/SimHarness, --camera) compiles this very file and checks it at any frame rate.
    //
    // Every dynamic element is an EXACT solution of a linear ODE over the frame time h (a first-order or a
    // critically damped second-order follower), with the input treated as linear across the frame (first-order
    // hold). That makes the result independent of the frame rate up to the O(h^2) error of the hold itself, and
    // unconditionally stable for any h (hitches included). Nothing here is a per-frame "lerp by a constant".
    //
    // Coordinates: world doubles (X, Z can be ~500000; differences are only taken in double). Angles: radians.
    // Vanilla camera conventions (verified in Camera.GetCameraMatrix / EntityPos.GetViewVector, VS 1.22.7):
    //   view vector f(yaw, pitch) = (-cos p * sin yaw, sin p, -cos p * cos yaw); pitch = PI is level, pitch > PI
    //   looks down; yaw = atan2(f.x, f.z), pitch = PI - asin(f.y). Bike heading psi faces (sin psi, 0, cos psi).
    // =====================================================================================================

    /// <summary>Exact integrators used by the camera (stateless).</summary>
    public static class CamMath
    {
        /// <summary>
        /// Exact step over <paramref name="h"/> of the critically damped follower
        ///   x'' = w^2 (y - x) + 2 w (beta * y' - x')
        /// for an input y that moves linearly from <paramref name="y0"/> to <paramref name="y1"/> during the step.
        /// beta = 0: plain spring (a ramp input is followed with a lag of 2 s / w); beta = 1: velocity feed-forward
        /// (ramps are followed without lag; only changes of the input's velocity produce a transient).
        /// </summary>
        public static void CritFoh(ref double x, ref double v, double y0, double y1, double h, double w, double beta)
        {
            if (!(h > 0) || !(w > 0)) return;
            double s = (y1 - y0) / h;
            // particular solution for the ramp: x_p = y + c, x_p' = s
            double c = -2.0 * (1.0 - beta) * s / w;
            double e = x - (y0 + c), ed = v - s;
            double b = ed + w * e;
            double ex = Math.Exp(-w * h);
            double eh = (e + b * h) * ex;
            double edh = (ed - w * b * h) * ex;
            x = y1 + c + eh;
            v = s + edh;
        }

        /// <summary>Exact step of x' = k (y - x) for an input moving linearly from y0 to y1 during the step.</summary>
        public static double ExpFoh(double x, double y0, double y1, double h, double k)
        {
            if (!(h > 0) || !(k > 0)) return x;
            double s = (y1 - y0) / h;
            double lag = s / k;
            return y1 - lag + (x - (y0 - lag)) * Math.Exp(-k * h);
        }

        /// <summary>Wraps an angle to (-PI, PI].</summary>
        public static double WrapPi(double a)
        {
            if (double.IsNaN(a) || double.IsInfinity(a)) return 0;
            a %= 2 * Math.PI;
            if (a > Math.PI) a -= 2 * Math.PI;
            else if (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }

        public static double Clamp(double v, double lo, double hi) => v < lo ? lo : v > hi ? hi : v;

        /// <summary>Vanilla view vector for (yaw, pitch).</summary>
        public static void ViewVector(double yaw, double pitch, out double fx, out double fy, out double fz)
        {
            double cp = Math.Cos(pitch);
            fx = -cp * Math.Sin(yaw);
            fy = Math.Sin(pitch);
            fz = -cp * Math.Cos(yaw);
        }
    }

    /// <summary>Tuning of the chase camera. The first block comes from the mod config, the rest are internal.</summary>
    public sealed class ChaseCameraParams
    {
        // ---- from DirtBikeConfig
        /// <summary>Horizontal distance of the eye behind the bike centre, blocks.</summary>
        public double Distance = 5.0;
        /// <summary>Eye height above the rider line (≈ the ground under the bike), blocks.</summary>
        public double Height = 3.0;
        /// <summary>Extra distance at boost speed, blocks (scales linearly with speed).</summary>
        public double SpeedWiden = 0.9;
        /// <summary>Degrees of field of view added at boost speed.</summary>
        public double SpeedFovDeg = 10;
        /// <summary>Yaw follow strength (rad/s natural frequency of the critically damped yaw spring).</summary>
        public double YawOmega = 6;
        /// <summary>Seconds without mouse input before free-look recentres.</summary>
        public double FreeLookReturn = 1.5;
        /// <summary>Speed (blocks/s) at which SpeedWiden and SpeedFovDeg are reached in full (boost top speed).</summary>
        public double BoostSpeed = 44;

        // ---- internal
        /// <summary>Share of the bike's turn rate the yaw spring anticipates: 0 = full spring lag (2 r / w), 1 = none.
        /// 0.5 gives about 11 degrees of lag in a fast turn and lets the bike swing through the frame on turn-in.</summary>
        public double YawFeedForward = 0.5;
        /// <summary>Most the chase yaw may trail the heading (rad), so tight slow turns never show the bike side-on.</summary>
        public double MaxYawLag = 0.8;
        /// <summary>Share of the rider-line pitch the camera follows, climbing / descending (descents follow more so
        /// the eye stays above the hill behind).</summary>
        public double PitchFollowUp = 0.35, PitchFollowDown = 0.65;
        public double PitchOmega = 4;
        /// <summary>Rate (1/s) of the slope pre-filter (on the ground only; its value is what is held in the air).</summary>
        public double SlopeFilterRate = 8;
        /// <summary>Slope input clamp (rad).</summary>
        public double MaxSlope = 1.0;
        /// <summary>Vertical follower of the rider line (velocity feed-forward: no lag on climbs, a dip on landings).</summary>
        public double HeightOmega = 9;
        public double MaxHeightLag = 1.5;
        /// <summary>Extra dip at full suspension load (bottomed out), blocks, and its spring.</summary>
        public double DipBlocks = 0.25, DipOmega = 10;
        /// <summary>Look-at point on the bike: ahead of the centre along the heading, and above the rider line.</summary>
        public double TargetAhead = 1.5, TargetUp = 0.7;
        /// <summary>First-order rates (1/s) of the speed-dependent distance and FOV.</summary>
        public double DistanceRate = 2.5, FovRate = 2.5;
        /// <summary>The FOV kick starts at this share of BoostSpeed and is full at BoostSpeed.</summary>
        public double FovStartShare = 0.3;
        /// <summary>Free-look recentring spring (rad/s) and the mouse rate (rad/s) below which there is "no input".</summary>
        public double FreeLookOmega = 5, FreeLookMinRate = 0.03;
        /// <summary>Camera pitch limits (vanilla convention: PI = level, larger = looking down).</summary>
        public double PitchMin = Math.PI - 0.2, PitchMax = Math.PI + 1.25;
        /// <summary>After a collision pull-in (which is immediate) the camera waits this long with nothing new in the
        /// way before it moves back out, so flickering obstructions (leaves, block edges) don't pump the distance.</summary>
        public double CollisionHold = 0.45;
        /// <summary>Natural frequency (rad/s) of the critically damped ease-out: it starts from rest and accelerates
        /// gently instead of leaping out at its fastest the moment the view clears.</summary>
        public double CollisionEaseOut = 2.2;
        /// <summary>A frame that moves the bike further than this (blocks) is a teleport: the camera restarts.</summary>
        public double TeleportDistance = 40;
    }

    /// <summary>One frame of input, all read from the same per-frame latched bike pose.</summary>
    public struct ChaseCameraInput
    {
        /// <summary>Frame time, seconds.</summary>
        public double Dt;
        /// <summary>Bike centre on the rider line (world).</summary>
        public double X, Y, Z;
        /// <summary>Heading (rad), VS convention.</summary>
        public double Yaw;
        /// <summary>Rider-line pitch, nose up positive (rad).</summary>
        public double Slope;
        /// <summary>Absolute speed, blocks/s.</summary>
        public double Speed;
        public bool Airborne;
        /// <summary>Suspension load above static sag, 0 (sag or less) .. 1 (bottomed out).</summary>
        public double Load;
        /// <summary>Mouse free-look input during this frame (rad, vanilla yaw / pitch direction).</summary>
        public double LookYaw, LookPitch;
        /// <summary>The player's mouse-wheel zoom offset, blocks (added to the distance).</summary>
        public double Zoom;
    }

    /// <summary>
    /// Free-look: accumulates mouse input as an orbit offset and, after FreeLookReturn seconds without input,
    /// brings it back to 0 with a critically damped spring that starts at rest (no velocity kink). The return
    /// starts exactly FreeLookReturn seconds after the last input, independent of where frame boundaries fall.
    /// </summary>
    public sealed class FreeLookState
    {
        public double Yaw, Pitch;
        double yawV, pitchV;
        /// <summary>Seconds since the last mouse input.</summary>
        public double Idle = 1e9;

        public void Reset() { Yaw = Pitch = yawV = pitchV = 0; Idle = 1e9; }

        public bool Step(double h, double dYaw, double dPitch, ChaseCameraParams p)
        {
            if (double.IsNaN(dYaw) || double.IsInfinity(dYaw)) dYaw = 0;
            if (double.IsNaN(dPitch) || double.IsInfinity(dPitch)) dPitch = 0;
            double mag = Math.Abs(dYaw) + Math.Abs(dPitch);
            // "input" = the mouse moved faster than FreeLookMinRate on average over this frame (rate, not per-frame
            // size, so the threshold does not depend on the frame rate; it ignores the decaying tail of the
            // engine's mouse smoothing)
            bool input = mag > 1e-7 && mag > p.FreeLookMinRate * Math.Max(h, 1e-4);
            if (input)
            {
                Yaw = CamMath.WrapPi(Yaw + dYaw);
                Pitch += dPitch;
                yawV = pitchV = 0;
                Idle = 0;
                return true;
            }
            // sub-threshold residue still moves the view (it is the player's own mouse), it just does not count
            // as "looking around" and does not delay the return
            Yaw = CamMath.WrapPi(Yaw + dYaw);
            Pitch += dPitch;
            if (!(h > 0)) return false;
            double before = Idle;
            Idle += h;
            double springTime = Idle - Math.Max(before, p.FreeLookReturn);
            if (springTime > 0)
            {
                CamMath.CritFoh(ref Yaw, ref yawV, 0, 0, springTime, p.FreeLookOmega, 1);
                CamMath.CritFoh(ref Pitch, ref pitchV, 0, 0, springTime, p.FreeLookOmega, 1);
                if (Math.Abs(Yaw) < 1e-6 && Math.Abs(yawV) < 1e-6) { Yaw = 0; yawV = 0; }
                if (Math.Abs(Pitch) < 1e-6 && Math.Abs(pitchV) < 1e-6) { Pitch = 0; pitchV = 0; }
            }
            return false;
        }

        /// <summary>Keeps the pitch offset inside what the camera can show (no wind-up against the limits).</summary>
        public void ClampPitch(double lo, double hi)
        {
            if (Pitch < lo) { Pitch = lo; if (pitchV < 0) pitchV = 0; }
            else if (Pitch > hi) { Pitch = hi; if (pitchV > 0) pitchV = 0; }
        }
    }

    /// <summary>
    /// The chase camera rig: behind the bike along a lagged heading, at a height that follows the rider line,
    /// pitched with a share of the slope (held in the air), dipping with suspension load, looking at a point on
    /// the bike; plus free-look, speed widening, a FOV kick and a collision distance limit (snap in, ease out).
    /// Outputs the look-at point, the view angles and the eye distance in vanilla terms.
    /// </summary>
    public sealed class ChaseCameraCore
    {
        public readonly FreeLookState FreeLook = new FreeLookState();

        bool init;
        double yawC, yawV, yawTPrev;
        double pitC, pitV, pitTPrev, slopeF, slopeInPrev;
        bool wasAir;
        double yRig, yRigV, yPrev;
        double dip, dipV, dipTPrev;
        double dist, distTPrev, fov, fovTPrev;
        double prevX, prevZ;
        double coll = double.NaN, collV, collHold;

        // ---- outputs (valid after Step)
        /// <summary>Look-at point (world): on the bike, low and slightly ahead of the centre.</summary>
        public double TargetX, TargetY, TargetZ;
        /// <summary>View angles, vanilla convention (mouseYaw / mousePitch), free-look included.</summary>
        public double ViewYaw, ViewPitch;
        /// <summary>Unit view vector for ViewYaw / ViewPitch.</summary>
        public double FX, FY, FZ;
        /// <summary>The rig's own view pitch before free-look and any pitch floor.</summary>
        public double BasePitch;
        /// <summary>Wanted eye distance from the target, blocks, before any collision limit.</summary>
        public double Distance;
        /// <summary>Distance after <see cref="ResolveDistance"/>.</summary>
        public double UsedDistance;
        /// <summary>FOV to add, degrees.</summary>
        public double FovKickDeg;
        /// <summary>Chase yaw (rad, unwrapped) and the current lag behind the heading (rad), for diagnostics.</summary>
        public double ChaseYaw => yawC;
        public double YawLag => yawC - yawTPrev;
        public double RigY => yRig;
        public double DipOffset => dip;
        public bool Initialized => init;

        public void Reset()
        {
            init = false;
            coll = double.NaN; collV = 0; collHold = 0;
            pendingYaw = pendingPitch = double.NaN;
            FreeLook.Reset();
        }

        double pendingYaw = double.NaN, pendingPitch = double.NaN;

        /// <summary>
        /// Restarts the rig. The next Step starts from the given view (vanilla yaw / pitch; NaN = none) and swings
        /// in behind the bike from there: the difference is handed to free-look with its return already due, so
        /// the view is continuous and settles with the free-look spring instead of cutting to the chase view.
        /// </summary>
        public void Begin(double viewYaw, double viewPitch)
        {
            Reset();
            pendingYaw = viewYaw;
            pendingPitch = viewPitch;
        }

        void Init(in ChaseCameraInput i, ChaseCameraParams p)
        {
            yawTPrev = CamMath.WrapPi(i.Yaw);
            yawC = yawTPrev; yawV = 0;
            slopeInPrev = SlopeTarget(i.Slope, p);
            slopeF = slopeInPrev;
            pitTPrev = slopeF; pitC = slopeF; pitV = 0;
            wasAir = i.Airborne;
            yPrev = i.Y; yRig = i.Y; yRigV = 0;
            dipTPrev = p.DipBlocks * CamMath.Clamp(i.Load, 0, 1); dip = dipTPrev; dipV = 0;
            distTPrev = DistanceTarget(i, p); dist = distTPrev;
            fovTPrev = FovTarget(i.Speed, p); fov = fovTPrev;
            prevX = i.X; prevZ = i.Z;
            coll = double.NaN; collV = 0; collHold = 0;
            init = true;
        }

        static double SlopeTarget(double slope, ChaseCameraParams p)
        {
            if (double.IsNaN(slope)) slope = 0;
            slope = CamMath.Clamp(slope, -p.MaxSlope, p.MaxSlope);
            return slope * (slope > 0 ? p.PitchFollowUp : p.PitchFollowDown);
        }

        static double SpeedShare(double speed, ChaseCameraParams p)
        {
            double v = Math.Abs(double.IsNaN(speed) ? 0 : speed);
            return CamMath.Clamp(v / Math.Max(1, p.BoostSpeed), 0, 1);
        }

        static double DistanceTarget(in ChaseCameraInput i, ChaseCameraParams p)
            => Math.Max(0.5, p.Distance + p.SpeedWiden * SpeedShare(i.Speed, p) + (double.IsNaN(i.Zoom) ? 0 : i.Zoom));

        static double FovTarget(double speed, ChaseCameraParams p)
        {
            double s0 = CamMath.Clamp(p.FovStartShare, 0, 0.95);
            double k = (SpeedShare(speed, p) - s0) / (1 - s0);
            return p.SpeedFovDeg * CamMath.Clamp(k, 0, 1);
        }

        public void Step(in ChaseCameraInput i, ChaseCameraParams p)
        {
            double h = i.Dt;
            if (double.IsNaN(h) || h < 0) h = 0;
            if (h > 2) h = 2;
            bool bad = double.IsNaN(i.X) || double.IsNaN(i.Y) || double.IsNaN(i.Z) || double.IsNaN(i.Yaw);
            if (bad) { if (!init) return; h = 0; }
            if (!init) Init(i, p);
            else if (!bad && (Math.Abs(i.X - prevX) + Math.Abs(i.Z - prevZ) > p.TeleportDistance || Math.Abs(i.Y - yPrev) > p.TeleportDistance))
            {
                Init(i, p);
                FreeLook.Reset();
            }

            if (h > 0 && !bad)
            {
                // ---- yaw: lag spring towards the heading (unwrapped next to the previous target)
                double yT = yawTPrev + CamMath.WrapPi(i.Yaw - yawTPrev);
                CamMath.CritFoh(ref yawC, ref yawV, yawTPrev, yT, h, Math.Max(0.1, p.YawOmega), p.YawFeedForward);
                double lag = yawC - yT;
                if (lag > p.MaxYawLag || lag < -p.MaxYawLag)
                {
                    yawC = yT + (lag > 0 ? p.MaxYawLag : -p.MaxYawLag);
                    yawV = (yT - yawTPrev) / h;
                }
                yawTPrev = yT;
                if (Math.Abs(yawTPrev) > 64 * Math.PI)
                {
                    double n = 2 * Math.PI * Math.Round(yawTPrev / (2 * Math.PI));
                    yawTPrev -= n; yawC -= n;
                }

                // ---- pitch: a share of the rider-line slope; held in the air (no following of pitch flips)
                // The target is a pre-filtered copy of the slope share that only moves on the ground: in the air it
                // simply stops (held at its continuous take-off value, so where the last ground frame fell does not
                // matter), and after a landing it restarts from the current slope as a step at the frame start.
                if (!i.Airborne)
                {
                    double sIn = SlopeTarget(i.Slope, p);
                    if (wasAir) slopeInPrev = sIn;
                    slopeF = CamMath.ExpFoh(slopeF, slopeInPrev, sIn, h, p.SlopeFilterRate);
                    slopeInPrev = sIn;
                }
                wasAir = i.Airborne;
                CamMath.CritFoh(ref pitC, ref pitV, pitTPrev, slopeF, h, p.PitchOmega, 0);
                pitTPrev = slopeF;

                // ---- height: follows the rider line with velocity feed-forward (climbs without lag; a change of
                // vertical speed - a landing, a G-out - carries the camera on a little: it dips and comes back)
                CamMath.CritFoh(ref yRig, ref yRigV, yPrev, i.Y, h, p.HeightOmega, 1);
                double yl = yRig - i.Y;
                if (yl > p.MaxHeightLag || yl < -p.MaxHeightLag)
                {
                    yRig = i.Y + (yl > 0 ? p.MaxHeightLag : -p.MaxHeightLag);
                    yRigV = (i.Y - yPrev) / h;
                }
                yPrev = i.Y;

                // ---- suspension dip
                double dT = p.DipBlocks * CamMath.Clamp(double.IsNaN(i.Load) ? 0 : i.Load, 0, 1);
                CamMath.CritFoh(ref dip, ref dipV, dipTPrev, dT, h, p.DipOmega, 0);
                dipTPrev = dT;

                // ---- distance and FOV with speed
                double distT = DistanceTarget(i, p);
                dist = CamMath.ExpFoh(dist, distTPrev, distT, h, p.DistanceRate);
                distTPrev = distT;
                double fovT = FovTarget(i.Speed, p);
                fov = CamMath.ExpFoh(fov, fovTPrev, fovT, h, p.FovRate);
                fovTPrev = fovT;

                prevX = i.X; prevZ = i.Z;
            }

            FreeLook.Step(h, i.LookYaw, i.LookPitch, p);

            // ---- geometry
            double bx = i.X, by = yRig - dip, bz = i.Z;
            if (bad) { bx = prevX; bz = prevZ; }
            double hbx = Math.Sin(yawTPrev), hbz = Math.Cos(yawTPrev);   // bike heading (this frame's target)
            double hcx = Math.Sin(yawC), hcz = Math.Cos(yawC);           // chase heading
            TargetX = bx + hbx * p.TargetAhead;
            TargetY = by + p.TargetUp;
            TargetZ = bz + hbz * p.TargetAhead;

            double cphi = Math.Cos(pitC), sphi = Math.Sin(pitC);
            double back = dist * cphi + p.Height * sphi;
            double up = p.Height * cphi - dist * sphi;
            double ex = bx - hcx * back, ey = by + up, ez = bz - hcz * back;

            double vx = TargetX - ex, vy = TargetY - ey, vz = TargetZ - ez;
            double d = Math.Sqrt(vx * vx + vy * vy + vz * vz);
            if (!(d > 1e-6)) { vx = hcx; vy = 0; vz = hcz; d = 1; }
            double fx = vx / d, fy = vy / d, fz = vz / d;
            double baseYaw = Math.Atan2(fx, fz);
            double basePitch = Math.PI - Math.Asin(CamMath.Clamp(fy, -1, 1));
            if (!double.IsNaN(pendingYaw) || !double.IsNaN(pendingPitch))
            {
                FreeLook.Reset();
                if (!double.IsNaN(pendingYaw)) FreeLook.Yaw = CamMath.WrapPi(pendingYaw - baseYaw);
                if (!double.IsNaN(pendingPitch)) FreeLook.Pitch = pendingPitch - basePitch;
                FreeLook.Idle = p.FreeLookReturn;
                pendingYaw = pendingPitch = double.NaN;
            }

            BasePitch = basePitch;
            FreeLook.ClampPitch(p.PitchMin - basePitch, p.PitchMax - basePitch);
            ViewYaw = CamMath.WrapPi(baseYaw + FreeLook.Yaw);
            if (ViewYaw < 0) ViewYaw += 2 * Math.PI;
            ViewPitch = CamMath.Clamp(basePitch + FreeLook.Pitch, p.PitchMin, p.PitchMax);
            CamMath.ViewVector(ViewYaw, ViewPitch, out FX, out FY, out FZ);
            Distance = d;
            UsedDistance = d;
            FovKickDeg = fov;
        }

        /// <summary>
        /// Raises the view pitch to at least <paramref name="minPitch"/> (looks down more, so the eye rises) - used to
        /// keep the eye above the ground behind / beside the bike. Mouse input that pushes the camera further down
        /// against the floor is dropped instead of winding up, so moving the mouse back responds at once.
        /// Returns true if the view changed (FX/FY/FZ are updated). Call after Step, before ResolveDistance.
        /// </summary>
        public bool ApplyPitchFloor(double minPitch, ChaseCameraParams p)
        {
            if (double.IsNaN(minPitch)) return false;
            if (minPitch > p.PitchMax) minPitch = p.PitchMax;
            // no wind-up: free-look may not hold the view below the floor (the rig's own pitch is left alone)
            double lo = Math.Min(0, minPitch - BasePitch);
            if (FreeLook.Pitch < lo) FreeLook.ClampPitch(lo, double.PositiveInfinity);
            if (ViewPitch >= minPitch) return false;
            ViewPitch = minPitch;
            CamMath.ViewVector(ViewYaw, ViewPitch, out FX, out FY, out FZ);
            return true;
        }

        /// <summary>
        /// Applies a collision limit: <paramref name="limit"/> is the largest eye distance from the target that is
        /// clear this frame (+inf = nothing in the way). A tighter limit applies at once (the camera must not see
        /// through the wall), a looser one is eased into at CollisionEaseOut. Call once per frame after Step.
        /// </summary>
        public double ResolveDistance(double limit, double h, ChaseCameraParams p)
        {
            double want = Distance;
            if (double.IsNaN(limit)) limit = double.PositiveInfinity;
            double cap = want + 1;
            double l = limit < cap ? limit : cap;
            if (double.IsNaN(coll) || l <= coll)
            {
                // something in the way: pull in at once and (re)start the hold
                coll = l; collV = 0; collHold = p.CollisionHold;
            }
            else if (h > 0)
            {
                double rest = h;
                if (collHold > 0)
                {
                    double used = Math.Min(collHold, rest);
                    collHold -= used; rest -= used;
                }
                if (rest > 0)
                {
                    CamMath.CritFoh(ref coll, ref collV, l, l, rest, Math.Max(0.1, p.CollisionEaseOut), 0);
                    if (coll > l) { coll = l; collV = 0; }
                }
            }
            UsedDistance = Math.Min(want, coll);
            return UsedDistance;
        }

        /// <summary>Eye position (world) for a given distance along the current view vector.</summary>
        public void Eye(double distance, out double x, out double y, out double z)
        {
            x = TargetX - FX * distance;
            y = TargetY - FY * distance;
            z = TargetZ - FZ * distance;
        }
    }
}
