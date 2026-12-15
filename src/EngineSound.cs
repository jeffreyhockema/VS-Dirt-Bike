using System;
using DirtBike.Sim;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.MathTools;

namespace DirtBike
{
    /// <summary>
    /// Plays one vehicle's engine (0.303): the start / stop one-shots, a stack of fixed-rpm loops mixed by
    /// <see cref="EngineAudio"/> (gearbox, on-load against overrun, rev limiter), gear-change clunks and overrun pops,
    /// and a Doppler shift for vehicles going past the listener. One instance per occupied vehicle, client side.
    ///
    /// A loop that has been silent for a while is stopped (not unloaded) so idle layers cost no voices.
    /// </summary>
    public sealed class EngineSound : IDisposable
    {
        const float SpeedOfSound = 343f;  // blocks are metres
        const float MasterGain = 1.5f;    // the layers are mastered with headroom; EngineVolume 0.55 is the old level

        readonly ICoreClientAPI capi;
        readonly EngineSpec spec;
        readonly EngineAudio model;
        readonly ILoadedSound[] layers;
        readonly bool[] failed;
        readonly float[] silentFor;
        float sinceStart;
        double lastDist = double.NaN;
        float doppler = 1f;
        float lastSpeed = float.NaN, accel, estThrottle;

        public EngineSound(ICoreClientAPI capi, EngineSpec spec, int seed)
        {
            this.capi = capi;
            this.spec = spec;
            model = new EngineAudio(spec, seed);
            layers = new ILoadedSound[spec.LayerCount];
            failed = new bool[spec.LayerCount];
            silentFor = new float[spec.LayerCount];
        }

        AssetLocation Loc(string name) => new AssetLocation(spec.Sounds + name + ".ogg");

        void OneShot(string name, double x, double y, double z, float pitch, float range, float volume)
        {
            if (volume <= 0.001f) return;
            capi.World.PlaySoundAt(Loc(name), x, y, z, null, pitch, range, Math.Min(1f, volume));
        }

        /// <summary>The rider got on: the starter (or kick) and the catch; the loops fade in under its tail.</summary>
        public void Start(double x, double y, double z, float volume)
        {
            model.Reset();
            sinceStart = 0;
            lastDist = double.NaN;
            lastSpeed = float.NaN;
            OneShot("start", x, y, z, 1f, 40, volume * MasterGain);
        }

        /// <summary>The rider got off: the engine dies.</summary>
        public void Stop(double x, double y, double z, float volume)
        {
            OneShot("stop", x, y, z, 1f, 32, volume * MasterGain);
            StopLoops();
        }

        public struct Frame
        {
            public BikePose Pose;
            public float Dt, Volume, PitchScale, TopSpeed;
            /// <summary>Throttle not simulated here (someone else's bike): estimate it from the speed change.</summary>
            public bool EstimateThrottle;
            /// <summary>The listener rides this vehicle (no Doppler).</summary>
            public bool ListenerOnBoard;
            public Vec3d Listener;
        }

        public void Update(in Frame f)
        {
            BikePose pose = f.Pose;
            float dt = f.Dt;
            if (!(dt > 0)) return;
            sinceStart += dt;

            float throttle = pose.Throttle;
            if (f.EstimateThrottle)
            {
                // a remote rider: on the gas while the bike gains speed or holds a good speed, off when it slows
                if (!float.IsNaN(lastSpeed)) accel += ((pose.Speed - lastSpeed) / dt - accel) * (1f - (float)Math.Exp(-dt * 6f));
                lastSpeed = pose.Speed;
                if (!pose.Airborne)
                {
                    float a = Math.Abs(pose.Speed) > 0.5f ? accel * Math.Sign(pose.Speed) : 0f;
                    estThrottle = a > 1.2f || (Math.Abs(pose.Speed) > 3f && a > -2.5f) ? 1f : 0f;
                }
                throttle = estThrottle;
            }
            else if (pose.Speed < -0.3f && !pose.Airborne) throttle = Math.Max(throttle, 0.6f); // reversing under power

            var inp = new EngineInput
            {
                Speed = pose.Speed, Throttle = throttle, RearSlip = f.EstimateThrottle ? 0 : pose.RearSlip,
                EngineLoad = pose.EngineLoad, Airborne = pose.Airborne, Boosting = pose.Boosting && !f.EstimateThrottle,
                Skimming = pose.Skimming, TopSpeed = f.TopSpeed,
            };
            model.Update(dt, inp);

            // Doppler for a vehicle passing the listener (range rate, smoothed against position jitter)
            float dopTarget = 1f;
            if (!f.ListenerOnBoard && f.Listener != null)
            {
                double dx = pose.X - f.Listener.X, dy = pose.BaseY - f.Listener.Y, dz = pose.Z - f.Listener.Z;
                double dist = Math.Sqrt(dx * dx + dy * dy + dz * dz);
                if (!double.IsNaN(lastDist))
                {
                    float vr = (float)((dist - lastDist) / dt);
                    dopTarget = GameMath.Clamp(SpeedOfSound / (SpeedOfSound + GameMath.Clamp(vr, -80f, 80f)), 0.8f, 1.25f);
                }
                lastDist = dist;
            }
            else lastDist = double.NaN;
            doppler += (dopTarget - doppler) * (1f - (float)Math.Exp(-dt * 5f));

            float master = f.Volume * MasterGain * spec.StartFade(sinceStart);
            float sx = (float)pose.X, sy = (float)pose.BaseY + 0.5f, sz = (float)pose.Z;
            for (int i = 0; i < layers.Length; i++)
            {
                float vol = master * model.Weight[i];
                if (vol < 0.002f)
                {
                    silentFor[i] += dt;
                    if (layers[i] != null && layers[i].IsPlaying)
                    {
                        layers[i].SetVolume(0f);
                        if (silentFor[i] > 0.4f) layers[i].Stop();
                    }
                    continue;
                }
                silentFor[i] = 0;
                ILoadedSound s = layers[i] ?? Load(i, sx, sy, sz);
                if (s == null) continue;
                s.SetPosition(sx, sy, sz);
                s.SetPitch(GameMath.Clamp(model.Pitch[i] * doppler * f.PitchScale, 0.3f, 2.5f));
                s.SetVolume(Math.Min(1f, vol));
                if (!s.IsPlaying) s.Start();
            }

            if (model.ShiftedBy != 0)
                OneShot("shift", pose.X, pose.BaseY, pose.Z, 0.95f + 0.1f * (float)capi.World.Rand.NextDouble(), 20,
                        f.Volume * MasterGain * (model.ShiftedBy > 0 ? 0.8f : 0.5f));
            if (model.PopVariant >= 0)
                OneShot("pop" + (model.PopVariant + 1), pose.X, pose.BaseY, pose.Z, model.PopPitch * doppler, 48,
                        f.Volume * MasterGain * model.PopVolume);
        }

        ILoadedSound Load(int i, float x, float y, float z)
        {
            if (failed[i]) return null;
            ILoadedSound s = capi.World.LoadSound(new SoundParams
            {
                Location = Loc(spec.LayerName(i)),
                ShouldLoop = true,
                DisposeOnFinish = false,
                Position = new Vec3f(x, y, z),
                Range = 48,
                ReferenceDistance = 4,
                Volume = 0f,
                SoundType = EnumSoundType.Entity,
            });
            if (s == null)
            {
                failed[i] = true;
                capi.Logger.Warning("[dirtbike] engine sound layer {0} not found", Loc(spec.LayerName(i)));
                return null;
            }
            layers[i] = s;
            return s;
        }

        /// <summary>Keeps the playing loops at the vehicle while it is not rendered.</summary>
        public void SetPosition(double x, double y, double z)
        {
            foreach (ILoadedSound s in layers) s?.SetPosition((float)x, (float)y + 0.5f, (float)z);
        }

        void StopLoops()
        {
            for (int i = 0; i < layers.Length; i++)
            {
                ILoadedSound s = layers[i];
                if (s == null) continue;
                s.Stop();
                s.Dispose();
                layers[i] = null;
            }
        }

        public void Dispose() => StopLoops();
    }
}
