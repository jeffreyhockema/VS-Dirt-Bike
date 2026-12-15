using System;

namespace DirtBike
{
    /// <summary>
    /// Pose of a bike that is simulated somewhere else (another player's client, or the server for a riderless
    /// bike), estimated once per frame from what the network delivers: the position stream (already following the
    /// sim's smooth wheel line and interpolated by the engine) plus the sim's pitch and lean, which the host
    /// publishes as Pos.Pitch / Pos.Roll and the engine also networks and chases.
    ///
    /// Every filter here is unconditionally stable for any frame time (exact exponential steps and exact
    /// critically damped steps), so long frames, hitches or 300 fps cannot make it ring. No engine types: the
    /// offline/headless tests drive it with synthetic frame times.
    /// </summary>
    public sealed class RemotePoseEstimator
    {
        // ---- outputs
        public float Pitch, Lean, Dip;
        /// <summary>Signed speed along the heading, horizontal speed, vertical speed (blocks/s), yaw rate (rad/s).</summary>
        public double Speed, HSpeed, VelY, YawRate;
        public bool Airborne;
        /// <summary>Latched downward speed of the last landing (blocks/s); the consumer clears it.</summary>
        public float LandImpact;
        public bool HasData => has;

        // ---- tuning (rad/s or 1/s)
        public double VelocityTime = 0.1;
        // pitch/lean only round off the kinks the engine's 15 Hz rotation chase leaves (it already lags ~0.15 s)
        public double PitchOmega = 25, LeanOmega = 20, DipOmega = 11;
        public double MaxDip = 0.25;

        bool has;
        double px, py, pz;
        float pyaw;
        double vx, vy, vz;
        double pitchRate, leanRate, dipRate;
        double airMinVy;
        float prevPitchTarget, prevLeanTarget;

        public void Reset()
        {
            has = false;
            vx = vy = vz = 0; Speed = HSpeed = VelY = YawRate = 0;
            pitchRate = leanRate = dipRate = 0; Dip = 0;
            LandImpact = 0; airMinVy = 0;
        }

        /// <param name="dt">Frame time, seconds.</param>
        /// <param name="netPitch">Pitch as received (any 2π wrap).</param>
        /// <param name="netLean">Lean (roll) as received (any 2π wrap).</param>
        /// <param name="netAirborne">Sim's ground flag as networked (Motion.Y != 0 means airborne).</param>
        public void Update(double dt, double x, double y, double z, float yaw, float netPitch, float netLean, bool netAirborne)
        {
            if (!(dt > 0)) return;
            float tp = (float)Wrap(netPitch), tl = (float)Wrap(netLean);
            double ddx = x - px, ddy = y - py, ddz = z - pz;
            if (!has || dt > 1.0 || ddx * ddx + ddy * ddy + ddz * ddz > 100)
            {
                // first frame, a long pause or a teleport: start from the inputs, no fake motion
                has = true;
                px = x; py = y; pz = z; pyaw = yaw;
                vx = vy = vz = 0; YawRate = 0;
                Pitch = tp; Lean = tl; pitchRate = leanRate = 0;
                prevPitchTarget = tp; prevLeanTarget = tl;
                Dip = 0; dipRate = 0;
                Airborne = netAirborne; airMinVy = 0;
                Speed = HSpeed = VelY = 0;
                return;
            }

            double k = 1 - Math.Exp(-dt / VelocityTime);
            vx += (ddx / dt - vx) * k;
            vy += (ddy / dt - vy) * k;
            vz += (ddz / dt - vz) * k;
            YawRate += (WrapF(yaw - pyaw) / dt - YawRate) * k;
            px = x; py = y; pz = z; pyaw = yaw;

            double fx = Math.Sin(yaw), fz = Math.Cos(yaw);
            Speed = vx * fx + vz * fz;
            HSpeed = Math.Sqrt(vx * vx + vz * vz);
            VelY = vy;

            double p = Pitch, l = Lean, d = Dip;
            // targets change linearly over the frame (first-order hold): exact for that, so the result hardly
            // depends on where the frames fall
            CritDampRamp(ref p, ref pitchRate, prevPitchTarget, tp, PitchOmega, dt);
            CritDampRamp(ref l, ref leanRate, prevLeanTarget, (float)(prevLeanTarget + Wrap(tl - prevLeanTarget)), LeanOmega, dt);
            prevPitchTarget = tp; prevLeanTarget = tl;

            // landing dip: a velocity kick into an exact critically damped return to 0
            if (netAirborne)
            {
                if (!Airborne) airMinVy = 0;
                if (vy < airMinVy) airMinVy = vy;
            }
            else if (Airborne)
            {
                float impact = (float)Math.Max(0, -airMinVy);
                if (impact > 3)
                {
                    dipRate -= Math.Min(0.24 * impact, 4.0);
                    if (impact > LandImpact) LandImpact = impact;
                }
            }
            Airborne = netAirborne;
            CritDamp(ref d, ref dipRate, 0, DipOmega, dt);
            if (d < -MaxDip) { d = -MaxDip; if (dipRate < 0) dipRate = 0; }
            if (d > MaxDip) { d = MaxDip; if (dipRate > 0) dipRate = 0; }

            Pitch = (float)p; Lean = (float)l; Dip = (float)d;
        }

        /// <summary>Exact step of a critically damped follower towards a constant target (unconditionally stable).</summary>
        public static void CritDamp(ref double x, ref double v, double target, double w, double h)
        {
            double e = x - target;
            double ex = Math.Exp(-w * h);
            double ne = (e + (v + w * e) * h) * ex;
            double nv = (v - w * (v + w * e) * h) * ex;
            x = target + ne; v = nv;
        }

        /// <summary>
        /// Exact step of a critically damped follower whose target moves linearly from u0 to u1 over the step
        /// (unconditionally stable; particular solution x = u - 2s/w for a ramp of slope s).
        /// </summary>
        public static void CritDampRamp(ref double x, ref double v, double u0, double u1, double w, double h)
        {
            double s = (u1 - u0) / h, lag = 2 * s / w;
            double e = x - (u0 - lag), ev = v - s;
            double ex = Math.Exp(-w * h);
            double ne = (e + (ev + w * e) * h) * ex;
            double nv = (ev - w * (ev + w * e) * h) * ex;
            x = (u1 - lag) + ne; v = s + nv;
        }

        static double Wrap(double a)
        {
            a %= 2 * Math.PI;
            if (a > Math.PI) a -= 2 * Math.PI;
            else if (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }

        static double WrapF(double a) => Wrap(a);
    }
}
