using System;
using System.Collections.Generic;
using DirtBike.Sim;

namespace SimHarness
{
    /// <summary>Named scenarios shared by the tests and --trace.</summary>
    static class Scenarios
    {
        public const float East = (float)(Math.PI / 2); // heading +x

        public static Ride Make(string name, SimTuning tuning = null, double startOverride = double.NaN, double startY = double.NaN)
        {
            string[] parts = name.Split('@');
            string terr = parts[0];
            double speed = parts.Length > 1 ? double.Parse(parts[1], System.Globalization.CultureInfo.InvariantCulture) : 28;
            TestTerrain t = TerrainByName(terr);
            double startX = terr switch
            {
                "stairs" => -25, "washboard" => -15, "bump" => 0, "pit" => 0, "wall" => 0, "cliff" => 0, "gap" => 0,
                "strips" => 0.5, "water" => 0, "unloaded" => 0, _ => 0.5,
            };
            if (!double.IsNaN(startOverride)) startX = startOverride - 0.5;
            var r = new Ride(t, tuning, startX + 0.5, 0.5, East, double.IsNaN(startY) ? (double?)null : startY);
            r.WithSpeed(speed);
            r.Rider = Ride.Cruise(speed);
            return r;
        }

        public static TestTerrain TerrainByName(string n) => n switch
        {
            "flat" => Terrains.Flat(),
            "step" => new FnTerrain("step", (x, z) => x >= 0 ? 1 : 0),
            "stepdown" => new FnTerrain("stepdown", (x, z) => x >= 0 ? 0 : 1),
            "rampwall" => new FnTerrain("rampwall", (x, z) => x < 0 ? 0 : x < 12 ? x + 1 : 30),
            "stairs" => Terrains.Stairs(),
            "hills" => Terrains.Hills(false),
            "hillshalf" => Terrains.Hills(true),
            "washboard" => Terrains.Washboard(),
            "bump" => Terrains.Bump(),
            "pit" => Terrains.Pit(),
            "wall" => Terrains.Wall3(),
            "sidewall" => Terrains.SideWall(),
            "cliff" => Terrains.Cliff10(),
            "gap" => Terrains.Gap3(),
            "strips" => Terrains.Strips(),
            "water" => Terrains.Water(),
            "ford" => Terrains.Ford(),
            "lake" => Terrains.Lake(),
            "pond" => Terrains.Pond(),
            "unloaded" => Terrains.Unloaded(),
            "soil45" => Terrains.Slope("soil45", 1, Mat.Soil, Mat.Hard),
            "snow45" => Terrains.Slope("snow45", 1, Mat.Snow, Mat.Snow),
            "ice30" => Terrains.Slope("ice30", Math.Tan(Math.PI / 6), Mat.Ice, Mat.Ice),
            // round 3 feel terrains (soil throughout)
            "flatsoil" => Terrains.Flat(Mat.Soil),
            "ramp6" => new FnTerrain("ramp6", (x, z) => x < 0 ? 0 : x < 6 ? x + 1 : 6),
            "kicker6" => new FnTerrain("kicker6", (x, z) => x < 0 ? 0 : x < 6 ? x + 1 : 0),
            "climb10" => new FnTerrain("climb10", (x, z) => x < 0 ? 0 : x < 10 ? x + 1 : 10),
            "slope12" => Terrains.Slope("slope12", 0.5, Mat.Soil, Mat.Soil),
            // rollers, wavelength 6: 1 block peak to peak (0 0 1 1 1 0) and 2 blocks (round(sin))
            "rollers" => new FnTerrain("rollers", (x, z) => x < 0 ? 0 : (((x % 6) + 6) % 6) is >= 2 and <= 4 ? 1 : 0),
            "rollers2" => new FnTerrain("rollers2", (x, z) => x < 0 ? 0 : Math.Round(Math.Sin(2 * Math.PI * x / 6.0))),
            _ => throw new ArgumentException("unknown terrain " + n),
        };

        public static readonly string[] Suite = { "flat", "stairs", "hills", "hillshalf", "washboard", "bump", "pit", "wall", "cliff", "gap", "strips", "water", "unloaded" };
        public static readonly double[] Speeds = { 10, 28, 44 };

        public static double Duration(string terr, double speed) => terr switch
        {
            "hills" or "hillshalf" => 30,
            "stairs" => Math.Max(6, 110 / Math.Max(8, speed)),
            "washboard" => 8,
            _ => 6,
        };
    }
}
