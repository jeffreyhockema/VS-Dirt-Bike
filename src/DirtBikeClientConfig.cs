using System;

namespace DirtBike
{
    /// <summary>
    /// Per-player presentation settings, stored in the client's own ModConfig/dirtbike-client.json. On join, the
    /// values here replace the server-synced ones for these keys on this client only; physics keys stay with the
    /// server. First creation seeds the file from dirtbike.json (single player, so tuned camera keys carry over)
    /// or else from the server's values.
    /// </summary>
    public class DirtBikeClientConfig
    {
        public const string FileName = "dirtbike-client.json";
        public const int CurrentVersion = 1;
        /// <summary>Format version of this file. Leave it alone.</summary>
        public int ConfigVersion;

        public bool ChaseCamera = true;
        public bool ForceThirdPerson = true;
        public double CameraDistance = 5.0;
        public double CameraHeight = 3.0;
        public double SpeedFov = 10;
        public double CameraLag = 6;
        public double CameraFreeLookReturn = 1.5;
        public string CameraCollision = "terrain";
        public bool CameraSeeThrough = true;
        public double CameraSeeThroughRadius = 2.0;
        public float EngineVolume = 0.55f;
        public float ObstacleSoundVolume = 1f;
        public bool Particles = true;
        public bool CameraShake = true;
        public bool ShowSpeedometer = true;
        public float MaxLeanDegrees = 38;

        public static DirtBikeClientConfig From(DirtBikeConfig c) => new DirtBikeClientConfig
        {
            ConfigVersion = CurrentVersion,
            ChaseCamera = c.ChaseCamera, ForceThirdPerson = c.ForceThirdPerson,
            CameraDistance = c.CameraDistance, CameraHeight = c.CameraHeight, SpeedFov = c.SpeedFov,
            CameraLag = c.CameraLag, CameraFreeLookReturn = c.CameraFreeLookReturn,
            CameraCollision = c.CameraCollision, CameraSeeThrough = c.CameraSeeThrough,
            CameraSeeThroughRadius = c.CameraSeeThroughRadius, EngineVolume = c.EngineVolume,
            ObstacleSoundVolume = c.ObstacleSoundVolume, Particles = c.Particles, CameraShake = c.CameraShake,
            ShowSpeedometer = c.ShowSpeedometer, MaxLeanDegrees = c.MaxLeanDegrees,
        };

        /// <summary>Upgrades untouched old defaults (same rule as dirtbike.json). Returns true if anything changed.</summary>
        public bool Migrate()
        {
            if (ConfigVersion >= CurrentVersion) return false;
            if (ConfigVersion < 1)
            {
                // 2.2.2: the see-through hole only cuts foliage and is larger; the camera collides with solid ground
                if (CameraSeeThroughRadius == 1.3) CameraSeeThroughRadius = 2.0;
                if (CameraCollision == "none") CameraCollision = "terrain";
            }
            ConfigVersion = CurrentVersion;
            return true;
        }

        /// <summary>Overrides the presentation keys of <paramref name="c"/> (the server's copy) with this client's values.</summary>
        public void ApplyTo(DirtBikeConfig c)
        {
            c.ChaseCamera = ChaseCamera; c.ForceThirdPerson = ForceThirdPerson;
            c.CameraDistance = CameraDistance; c.CameraHeight = CameraHeight; c.SpeedFov = SpeedFov;
            c.CameraLag = CameraLag; c.CameraFreeLookReturn = CameraFreeLookReturn;
            c.CameraCollision = CameraCollision ?? "terrain"; c.CameraSeeThrough = CameraSeeThrough;
            c.CameraSeeThroughRadius = CameraSeeThroughRadius; c.EngineVolume = EngineVolume;
            c.ObstacleSoundVolume = ObstacleSoundVolume; c.Particles = Particles; c.CameraShake = CameraShake;
            c.ShowSpeedometer = ShowSpeedometer; c.MaxLeanDegrees = MaxLeanDegrees;
        }
    }
}
