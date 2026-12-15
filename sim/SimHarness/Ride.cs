using System;
using System.Collections.Generic;
using DirtBike.Sim;

namespace SimHarness
{
    struct Sample
    {
        public double T, X, Y, Z, SeatY, Pitch, Lean, Speed, HSpeed, Vy, CompF, CompR, Yaw;
        public bool OnGround, Airborne, AtRest, Landed;
        public double RawTop, H, G, GF, GR;
        public double WheelF, WheelR, TopF, TopR;
        public float LandImpact, WallImpact, BottomOut, RearSlip;
        public bool Jumped;
        public bool Finite;
        public bool Skimming, InDeepWater, OnWater;
        public float SplashStrength, EngineLoad, WaterDepth, ObstacleJolt;
    }

    /// <summary>A bike on a test terrain driven by a scripted rider, recording every tick.</summary>
    sealed class Ride
    {
        public readonly TestTerrain Terrain;
        public readonly SimTuning Tuning;
        public readonly BikeSim Sim;
        public readonly List<Sample> S = new List<Sample>();
        public double T;
        public Func<double, BikeState, BikeInput> Rider = (t, s) => default;
        public bool Record = true;
        public double Dt = 1.0 / 60.0;
        bool wasAir;

        /// <summary>The tuning a ride gets when none is passed (--vehicle swaps in a vehicle type's profile).</summary>
        public static Func<SimTuning> NewTuning = () => new SimTuning();

        public Ride(TestTerrain terrain, SimTuning tuning, double x, double z, float yaw, double? y = null)
        {
            Terrain = terrain;
            Tuning = tuning ?? NewTuning();
            Sim = new BikeSim(terrain, Tuning);
            int ix = (int)Math.Floor(x), iz = (int)Math.Floor(z);
            double y0 = y ?? terrain.Floor(ix, iz);
            Sim.Reset(x + terrain.OffX, y0, z + terrain.OffZ, yaw);
            wasAir = Sim.Cur.Airborne;
        }

        /// <summary>Gives the bike a horizontal speed along its heading.</summary>
        public Ride WithSpeed(double v)
        {
            float yaw = Sim.Cur.Yaw;
            Sim.SetVelocity(Math.Sin(yaw) * v, 0, Math.Cos(yaw) * v);
            return this;
        }

        public void Run(double seconds) => Run(seconds, null);

        public void Run(double seconds, Func<double> dtSource)
        {
            double end = T + seconds - 1e-9;
            while (T < end)
            {
                double dt = dtSource != null ? dtSource() : Dt;
                BikeInput inp = Rider(T, Sim.Cur);
                Sim.Tick((float)dt, inp);
                T += dt;
                if (Record) S.Add(Capture());
                Sim.ClearEvents();
            }
        }

        /// <summary>Bike-relative x (terrain coordinates).</summary>
        public double RelX => Sim.Cur.X - Terrain.OffX;
        public double RelZ => Sim.Cur.Z - Terrain.OffZ;

        Sample Capture()
        {
            BikeState c = Sim.Cur;
            var s = new Sample
            {
                T = T, X = c.X - Terrain.OffX, Y = c.Y, Z = c.Z - Terrain.OffZ, SeatY = c.SeatY, Pitch = c.Pitch, Lean = c.Lean,
                Speed = c.Speed, HSpeed = Math.Sqrt(c.VelX * c.VelX + c.VelZ * c.VelZ), Vy = c.VelY, CompF = c.CompFront, CompR = c.CompRear,
                Yaw = c.Yaw, OnGround = c.OnGround, Airborne = c.Airborne, AtRest = c.AtRest,
                LandImpact = Sim.Events.LandImpact, WallImpact = Sim.Events.WallImpact, BottomOut = Sim.Events.BottomOut,
                Jumped = Sim.Events.Jumped, RearSlip = c.RearSlip,
                WheelF = c.WheelFrontY, WheelR = c.WheelRearY,
                Skimming = c.Skimming, InDeepWater = c.InDeepWater, OnWater = c.OnWater, SplashStrength = Sim.Events.SplashStrength,
                EngineLoad = c.EngineLoad, WaterDepth = c.WaterDepth, ObstacleJolt = Sim.Events.ObstacleJolt,
            };
            s.Landed = wasAir && !c.Airborne;
            wasAir = c.Airborne;
            bool water = c.Skimming; // the bed is the floor, except while planing
            s.RawTop = Terrain.TrueTop(c.X, c.Z, water);
            double cp = Math.Cos(c.Pitch), sx = Math.Sin(c.Yaw), sz = Math.Cos(c.Yaw);
            s.TopF = Terrain.TrueTop(c.X + sx * Tuning.WheelFront * cp, c.Z + sz * Tuning.WheelFront * cp, water);
            s.TopR = Terrain.TrueTop(c.X + sx * Tuning.WheelRear * cp, c.Z + sz * Tuning.WheelRear * cp, water);
            long q = Terrain.Queries;
            s.H = Sim.Surface.H(c.X - Sim.Surface.OriginX, c.Z - Sim.Surface.OriginZ);
            Terrain.Queries = q;
            s.G = 0.5 * (Sim.GroundFront + Sim.GroundRear); s.GF = Sim.GroundFront; s.GR = Sim.GroundRear;
            s.Finite = IsFinite(c);
            return s;
        }

        public static bool IsFinite(in BikeState c)
        {
            return Fin(c.X) && Fin(c.Y) && Fin(c.Z) && Fin(c.SeatY) && Fin(c.Yaw) && Fin(c.Pitch) && Fin(c.Lean) && Fin(c.Speed)
                && Fin(c.VelX) && Fin(c.VelY) && Fin(c.VelZ) && Fin(c.CompFront) && Fin(c.CompRear) && Fin(c.WheelFrontY) && Fin(c.WheelRearY)
                && Fin(c.SeatPitch) && Fin(c.RearSlip);
        }
        static bool Fin(double v) => !double.IsNaN(v) && !double.IsInfinity(v);

        // ------------------------------------------------------------ scripted riders

        /// <summary>Holds a speed: full throttle (natural top speed) for 28, boost for 44, bang-bang otherwise.</summary>
        public static Func<double, BikeState, BikeInput> Cruise(double target, Func<double, int> steer = null)
        {
            return (t, s) =>
            {
                var i = new BikeInput();
                if (target >= 43) { i.Forward = true; i.Sprint = true; }
                else if (target >= 27.5) i.Forward = true;
                else i.Forward = s.Speed < target;
                if (steer != null) { int d = steer(t); i.Left = d > 0; i.Right = d < 0; }
                return i;
            };
        }

        /// <summary>Weaving pattern: straight / left / straight / right with varying lengths.</summary>
        public static int Weave(double t)
        {
            double p = t % 23.0;
            if (p < 6) return 0;
            if (p < 7.5) return 1;
            if (p < 13) return 0;
            if (p < 14.2) return -1;
            if (p < 18) return 0;
            if (p < 19.0) return -1;
            return 0;
        }
    }
}
