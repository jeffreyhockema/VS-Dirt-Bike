using System;
using System.Collections.Generic;
using System.Reflection;
using DirtBike.Sim;
using Newtonsoft.Json.Linq;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.Datastructures;

namespace DirtBike
{
    /// <summary>
    /// What makes one vehicle type different from the dirt bike (0.302: enduro, ATV). Read once per entity type from
    /// the type's attributes:
    /// <code>
    /// vehicle: {
    ///     scale: { MaxSpeed: 1.25, ... },      // multipliers on the server's dirtbike.json values (SimTuning field names)
    ///     set:   { WheelFront: 0.92, ... },    // absolute SimTuning values (geometry, suspension, model constants)
    ///     wheelRadius: 0.4,                    // drawn tyre radius, blocks (wheel spin, lean pivot)
    ///     exhaust: { x: 22.8, y: 14.3, z: 4.4 },  // muffler tip in model pixels (exhaust puffs)
    ///     engineLoop: "dirtbike:sounds/engine-loop.ogg", engineRev: "dirtbike:sounds/engine-rev", enginePitch: 1
    /// }
    /// </code>
    /// Scaling (not replacing) the config values means a server that makes the dirt bike faster makes every vehicle
    /// faster in proportion. Unknown field names are logged once and ignored; values are applied after
    /// DirtBikeConfig.ApplyTo, so they are not clamped by it (the entity assets are trusted content, like the shape).
    /// </summary>
    public sealed class VehicleProfile
    {
        public static readonly VehicleProfile Default = new VehicleProfile();

        readonly List<(FieldInfo f, float v)> scale = new List<(FieldInfo, float)>();
        readonly List<(FieldInfo f, float v)> set = new List<(FieldInfo, float)>();

        public float WheelRadius = 0.35f;
        /// <summary>Muffler tip, model pixels (x towards the rear, y up, z towards the left; the model centre is 8, 0, 8).</summary>
        public float ExhaustX = 22.8f, ExhaustY = 14.3f, ExhaustZ = 4.4f;
        public string EngineLoop = "dirtbike:sounds/engine-loop.ogg";
        public string EngineRev = "dirtbike:sounds/engine-rev";
        public float EnginePitch = 1f;

        static readonly Dictionary<string, VehicleProfile> cache = new Dictionary<string, VehicleProfile>();
        static readonly object cacheLock = new object();

        /// <summary>The profile of an entity type (cached by its code; the default for a type without "vehicle").</summary>
        public static VehicleProfile For(EntityProperties props, ILogger log = null)
        {
            if (props == null) return Default;
            string key = props.Code?.ToString() ?? "";
            lock (cacheLock)
            {
                if (cache.TryGetValue(key, out VehicleProfile p)) return p;
                p = Parse(props.Attributes?["vehicle"], key, log);
                cache[key] = p;
                return p;
            }
        }

        static VehicleProfile Parse(JsonObject v, string code, ILogger log)
        {
            if (v == null || !v.Exists) return Default;
            var p = new VehicleProfile();
            ReadFields(v["scale"], p.scale, code, log);
            ReadFields(v["set"], p.set, code, log);
            p.WheelRadius = v["wheelRadius"].AsFloat(p.WheelRadius);
            JsonObject ex = v["exhaust"];
            if (ex.Exists)
            {
                p.ExhaustX = ex["x"].AsFloat(p.ExhaustX);
                p.ExhaustY = ex["y"].AsFloat(p.ExhaustY);
                p.ExhaustZ = ex["z"].AsFloat(p.ExhaustZ);
            }
            p.EngineLoop = v["engineLoop"].AsString(p.EngineLoop);
            p.EngineRev = v["engineRev"].AsString(p.EngineRev);
            p.EnginePitch = v["enginePitch"].AsFloat(p.EnginePitch);
            return p;
        }

        static void ReadFields(JsonObject o, List<(FieldInfo, float)> into, string code, ILogger log)
        {
            if (o == null || !o.Exists || !(o.Token is JObject jo)) return;
            foreach (KeyValuePair<string, JToken> kv in jo)
            {
                FieldInfo f = typeof(SimTuning).GetField(kv.Key, BindingFlags.Public | BindingFlags.Instance);
                if (f == null || f.FieldType != typeof(float) || (kv.Value.Type != JTokenType.Float && kv.Value.Type != JTokenType.Integer))
                {
                    log?.Warning("[dirtbike] {0}: vehicle tuning key '{1}' is not a number field of the ride model; ignored.", code, kv.Key);
                    continue;
                }
                into.Add((f, kv.Value.Value<float>()));
            }
        }

        /// <summary>Applies the profile on top of the config values already in <paramref name="t"/>.</summary>
        public void Apply(SimTuning t)
        {
            foreach (var (f, v) in scale) f.SetValue(t, (float)f.GetValue(t) * v);
            foreach (var (f, v) in set) f.SetValue(t, v);
            // keep the invariants the config clamps guarantee
            if (t.JumpMaxVelocity < t.JumpMinVelocity) t.JumpMaxVelocity = t.JumpMinVelocity;
            if (t.MomentumStepHeight < t.StepHeight) t.MomentumStepHeight = t.StepHeight;
        }

        /// <summary>For tests: drops the cache (assets reloaded).</summary>
        public static void ClearCache() { lock (cacheLock) cache.Clear(); }
    }
}
