using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using HarmonyLib;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.Datastructures;
using Vintagestory.API.MathTools;
using Vintagestory.API.Server;

namespace ShotBot;

/// <summary>
/// Server half of the VS Cycle ShotBot fork: staging commands for screenshots, as the chat command /shot.
///   /shot place code dx dy|g dz yaw     spawns an entity at the player's block + (dx, dy, dz); dy "g" = on the ground there.
///                                       yaw in degrees, the game's convention (0 faces +Z south, 90 faces +X east)
///   /shot rider radius [skin] [hair] [haircolor] [outfit]   puts a seraph bot on every vehicle within radius whose
///                                       driver seat is empty (outfit: rider, red, blue, green, hunter, merchant, none)
///   /shot drive radius ms keys          drives the vehicles within radius server-side for ms (0 = until /shot stop);
///                                       keys: any of f b l r j s (forward back left right jump sprint)
///   /shot stop radius                   lets go of the controls
///   /shot yaw radius degrees            turns the vehicles within radius to a heading
///   /shot clear radius                  removes vehicles and bots within radius
///   /shot mow radius height             clears grass, flowers and loose stones around the player (not leaves, not crops)
///   /shot info radius                   lists the vehicles within radius
///   /shot fill code|air dx1 dy1 dz1 dx2 dy2 dz2   fills a box relative to the player's block (ramps, clearing)
///   /shot wear radius DressType code|none   dresses every bot within radius (e.g. Face game:clothes-face-snow-goggles)
/// Bots may ride the vehicles because a Harmony patch lets DirtBikeSeat.CanMount accept a bot (screenshot rig only).
/// </summary>
public class ShotBotServerSystem : ModSystem
{
    ICoreServerAPI sapi;
    Harmony harmony;

    public override bool ShouldLoad(EnumAppSide side) => side == EnumAppSide.Server;

    public override void StartServerSide(ICoreServerAPI api)
    {
        sapi = api;
        harmony = new Harmony("shotbot.vscycle");
        Type seat = AppDomain.CurrentDomain.GetAssemblies()
            .Select(a => { try { return a.GetType("DirtBike.DirtBikeSeat"); } catch { return null; } })
            .FirstOrDefault(t => t != null);
        MethodInfo canMount = seat?.GetMethod("CanMount", BindingFlags.Public | BindingFlags.Instance);
        if (canMount != null)
        {
            harmony.Patch(canMount, prefix: new HarmonyMethod(typeof(ShotBotServerSystem).GetMethod(nameof(CanMountPrefix), BindingFlags.Static | BindingFlags.NonPublic)));
            api.Logger.Notification("[shotbot] bots may ride DirtBikeSeat");
        }
        else api.Logger.Warning("[shotbot] DirtBike.DirtBikeSeat not found: bots cannot ride");

        api.ChatCommands.Create("shot")
            .WithDescription("ShotBot staging commands (VS Cycle screenshots)")
            .RequiresPrivilege(Privilege.controlserver)
            .WithArgs(api.ChatCommands.Parsers.OptionalAll("args"))
            .HandleWith(Handle);
    }

    public override void Dispose() => harmony?.UnpatchAll("shotbot.vscycle");

    static bool CanMountPrefix(EntityAgent entityAgent, ref bool __result)
    {
        if (entityAgent is EntityPlayer) return true;
        __result = true;
        return false;
    }

    TextCommandResult Handle(TextCommandCallingArgs args)
    {
        string[] w = ((args[0] as string) ?? "").Split(' ', StringSplitOptions.RemoveEmptyEntries);
        Entity me = args.Caller.Entity;
        if (w.Length == 0 || me == null) return TextCommandResult.Error("usage: /shot place|rider|drive|stop|yaw|clear|mow|info ...");
        try
        {
            switch (w[0])
            {
                case "place": return Place(me, w);
                case "rider": return Rider(me, w);
                case "drive": return Drive(me, w);
                case "stop": return Drive(me, new[] { "drive", Arg(w, 1, "30"), "0", "-" });
                case "yaw": return Yaw(me, w);
                case "clear": return Clear(me, w);
                case "mow": return Mow(me, w);
                case "info": return Info(me, w);
                case "wear": return Wear(me, w);
                case "fill": return Fill(me, w);
            }
        }
        catch (Exception e)
        {
            sapi.Logger.Error("[shotbot] /shot {0}: {1}", string.Join(" ", w), e);
            return TextCommandResult.Error("shot error: " + e.Message);
        }
        return TextCommandResult.Error("unknown /shot " + w[0]);
    }

    static string Arg(string[] w, int i, string def) => i < w.Length ? w[i] : def;
    static double D(string s) => double.Parse(s, CultureInfo.InvariantCulture);

    // ------------------------------------------------------------------ helpers

    static bool IsVehicle(Entity e) => Physics(e) != null;

    static object Physics(Entity e) => e.SidedProperties?.Behaviors?.FirstOrDefault(b => b.GetType().Name == "EntityBehaviorDirtBikePhysics");

    List<Entity> Around(Entity me, string[] w, int idx, System.Func<Entity, bool> pred)
    {
        float r = (float)D(Arg(w, idx, "30"));
        return sapi.World.GetEntitiesAround(me.Pos.XYZ, r, r, e => e != me && pred(e)).ToList();
    }

    double GroundY(double x, double startY, double z)
    {
        IBlockAccessor ba = sapi.World.BlockAccessor;
        var pos = new BlockPos((int)Math.Floor(x), (int)startY + 24, (int)Math.Floor(z), 0);
        for (int i = 0; i < 80; i++, pos.Y--)
        {
            Block b = ba.GetBlock(pos);
            Cuboidf[] boxes = b.GetCollisionBoxes(ba, pos);
            if (b.Id != 0 && boxes != null && boxes.Length > 0 && !b.IsLiquid())
            {
                return pos.Y + boxes.Max(c => c.Y2);
            }
        }
        return startY;
    }

    // ------------------------------------------------------------------ commands

    TextCommandResult Place(Entity me, string[] w)
    {
        if (w.Length < 6) return TextCommandResult.Error("usage: /shot place code dx dy|g dz yaw");
        EntityProperties type = sapi.World.GetEntityType(new AssetLocation(w[1]));
        if (type == null) return TextCommandResult.Error("unknown entity " + w[1]);
        double x = Math.Floor(me.Pos.X) + 0.5 + D(w[2]);
        double z = Math.Floor(me.Pos.Z) + 0.5 + D(w[4]);
        double y = w[3] == "g" ? GroundY(x, me.Pos.Y, z) : Math.Floor(me.Pos.Y) + D(w[3]);
        Entity e = sapi.World.ClassRegistry.CreateEntity(type);
        e.Pos.SetPos(x, y, z);
        e.Pos.Yaw = (float)(D(w[5]) * GameMath.DEG2RAD);
        e.PositionBeforeFalling.Set(x, y, z);
        sapi.World.SpawnEntity(e);
        return TextCommandResult.Success($"placed {w[1]} id {e.EntityId} at {x:0.0} {y:0.0} {z:0.0}");
    }

    static readonly Dictionary<string, string[]> Outfits = new()
    {
        ["rider"] = new[] { "UpperBody game:clothes-upperbody-woolen-shirt", "LowerBody game:clothes-lowerbody-commoner-trousers", "Foot game:clothes-foot-soldier-boots", "Hand game:clothes-hand-heavy-leather-gloves" },
        ["merchant"] = new[] { "UpperBodyOver game:clothes-upperbodyover-spice-merchants-coat", "UpperBody game:clothes-upperbody-woolen-shirt", "LowerBody game:clothes-lowerbody-commoner-trousers", "Foot game:clothes-foot-soldier-boots", "Hand game:clothes-hand-heavy-leather-gloves" },
        ["herder"] = new[] { "UpperBodyOver game:clothes-upperbodyover-emeraldreindeerherder", "LowerBody game:clothes-lowerbody-commoner-trousers", "Foot game:clothes-foot-soldier-boots", "Hand game:clothes-hand-heavy-leather-gloves" },
        ["hunter"] = new[] { "UpperBodyOver game:clothes-upperbodyover-hunter-coat", "UpperBody game:clothes-upperbody-woolen-shirt", "LowerBody game:clothes-lowerbody-commoner-trousers", "Foot game:clothes-foot-soldier-boots", "Hand game:clothes-hand-heavy-leather-gloves" },
        ["arctic"] = new[] { "UpperBodyOver game:clothes-upperbodyover-arctichunter", "LowerBody game:clothes-lowerbody-commoner-trousers", "Foot game:clothes-foot-soldier-boots", "Hand game:clothes-hand-heavy-leather-gloves" },
        ["none"] = new string[0],
    };

    TextCommandResult Rider(Entity me, string[] w)
    {
        string skin = Arg(w, 2, "skin11"), hair = Arg(w, 3, "short"), hairColor = Arg(w, 4, "liver"), outfit = Arg(w, 5, "rider");
        EntityProperties type = sapi.World.GetEntityType(new AssetLocation("game:playerbot"));
        if (type == null) return TextCommandResult.Error("no game:playerbot");
        int n = 0;
        var notes = new List<string>();
        foreach (Entity bike in Around(me, w, 1, IsVehicle))
        {
            IMountable m = bike.GetInterface<IMountable>();
            IMountableSeat seat = m?.Seats?.FirstOrDefault(s => s != null && s.CanControl);
            if (seat == null || seat.Passenger != null) continue;
            var bot = (EntityAgent)sapi.World.ClassRegistry.CreateEntity(type);
            bot.Pos.SetFrom(bike.Pos);
            bot.Pos.Y += 0.2;
            bot.PositionBeforeFalling.Set(bot.Pos.X, bot.Pos.Y, bot.Pos.Z);
            SetSkin(bot, skin, hair, hairColor);
            sapi.World.SpawnEntity(bot);
            Dress(bot, outfit, notes);
            SetSkin(bot, skin, hair, hairColor);
            bool ok = bot.TryMount(seat);
            if (!ok) notes.Add($"bot {bot.EntityId} could not mount {bike.Code}");
            else n++;
        }
        return TextCommandResult.Success($"riders {n}" + (notes.Count > 0 ? "; " + string.Join("; ", notes) : ""));
    }

    static void SetSkin(Entity bot, string skin, string hair, string hairColor)
    {
        ITreeAttribute cfg = bot.WatchedAttributes.GetOrAddTreeAttribute("skinConfig");
        ITreeAttribute parts = cfg.GetOrAddTreeAttribute("appliedParts");
        parts.SetString("baseskin", skin);
        if (hair != "-") parts.SetString("hairbase", hair);
        if (hairColor != "-") parts.SetString("haircolor", hairColor);
        parts.SetString("hairextra", "none");
        parts.SetString("mustache", "none");
        parts.SetString("beard", "none");
        parts.SetString("eyecolor", "midnight");
        bot.WatchedAttributes.MarkPathDirty("skinConfig");
    }

    void Dress(EntityAgent bot, string outfit, List<string> notes)
    {
        if (bot.RightHandItemSlot != null) { bot.RightHandItemSlot.Itemstack = null; bot.RightHandItemSlot.MarkDirty(); }
        if (bot.LeftHandItemSlot != null) { bot.LeftHandItemSlot.Itemstack = null; bot.LeftHandItemSlot.MarkDirty(); }
        // the seraph inventory behaviour (EntityBehaviorSeraphInventory, an EntityBehaviorContainer) holds the clothes
        IInventory gear = GearOf(bot);
        if (gear == null) { notes.Add("no gear inventory"); return; }
        for (int i = 0; i < gear.Count; i++) { if (gear[i].Itemstack != null) { gear[i].Itemstack = null; gear[i].MarkDirty(); } }
        // outfit: a named outfit, then any extra DressType=code pieces, joined by '+' (rider+Face=game:clothes-face-snow-goggles)
        string[] parts = outfit.Split('+');
        if (!Outfits.TryGetValue(parts[0], out string[] named)) { notes.Add("unknown outfit " + parts[0]); named = new string[0]; }
        foreach (string it in named.Concat(parts.Skip(1).Select(x => x.Replace('=', ' '))))
        {
            string[] kv = it.Split(' ');
            if (!Enum.TryParse(kv[0], true, out EnumCharacterDressType dt) || (int)dt >= gear.Count) continue;
            Item item = sapi.World.GetItem(new AssetLocation(kv[1]));
            if (item == null) { notes.Add("no item " + kv[1]); continue; }
            gear[(int)dt].Itemstack = new ItemStack(item);
            gear.MarkSlotDirty((int)dt);
        }
    }

    readonly Dictionary<long, long> stopTimers = new();

    TextCommandResult Drive(Entity me, string[] w)
    {
        if (w.Length < 4) return TextCommandResult.Error("usage: /shot drive radius ms keys");
        int ms = (int)D(w[2]);
        string keys = w[3];
        int n = 0;
        foreach (Entity bike in Around(me, w, 1, IsVehicle))
        {
            object phys = Physics(bike);
            FieldInfo fi = phys?.GetType().GetField("ScriptedInput");
            if (fi == null) continue;
            SetInput(phys, fi, keys);
            if (stopTimers.TryGetValue(bike.EntityId, out long old)) { sapi.Event.UnregisterCallback(old); stopTimers.Remove(bike.EntityId); }
            if (ms > 0 && keys != "-")
            {
                long id = bike.EntityId;
                stopTimers[id] = sapi.Event.RegisterCallback(_ => { SetInput(phys, fi, "-"); stopTimers.Remove(id); }, ms);
            }
            n++;
        }
        return TextCommandResult.Success($"driving {n} ({keys}, {ms} ms)");
    }

    static void SetInput(object phys, FieldInfo fi, string keys)
    {
        if (keys == "-") { fi.SetValue(phys, null); return; }
        Type t = Nullable.GetUnderlyingType(fi.FieldType) ?? fi.FieldType;
        object input = Activator.CreateInstance(t);
        void Set(string name, bool v) => t.GetField(name)?.SetValue(input, v);
        Set("Forward", keys.Contains('f'));
        Set("Backward", keys.Contains('b'));
        Set("Left", keys.Contains('l'));
        Set("Right", keys.Contains('r'));
        Set("Jump", keys.Contains('j'));
        Set("Sprint", keys.Contains('s'));
        fi.SetValue(phys, input);
    }

    TextCommandResult Yaw(Entity me, string[] w)
    {
        if (w.Length < 3) return TextCommandResult.Error("usage: /shot yaw radius degrees");
        float yaw = (float)(D(w[2]) * GameMath.DEG2RAD);
        int n = 0;
        foreach (Entity bike in Around(me, w, 1, IsVehicle))
        {
            bike.Pos.Yaw = yaw;
            bike.Pos.X += 1e-4;  // seen as an outside move: the sim hands over from Pos, heading included
            n++;
        }
        return TextCommandResult.Success($"turned {n}");
    }

    TextCommandResult Clear(Entity me, string[] w)
    {
        var list = Around(me, w, 1, e => IsVehicle(e) || e.Code?.Path == "playerbot");
        foreach (Entity e in list)
        {
            if (e is EntityAgent ea && ea.MountedOn != null) ea.TryUnmount();
        }
        foreach (Entity e in list) e.Die(EnumDespawnReason.Removed);
        return TextCommandResult.Success($"removed {list.Count}");
    }

    TextCommandResult Mow(Entity me, string[] w)
    {
        int r = (int)D(Arg(w, 1, "12")), h = (int)D(Arg(w, 2, "8"));
        IBlockAccessor ba = sapi.World.BlockAccessor;
        BlockPos c = me.Pos.AsBlockPos;
        var pos = new BlockPos(0, 0, 0, c.dimension);
        int n = 0;
        for (int dx = -r; dx <= r; dx++)
        for (int dz = -r; dz <= r; dz++)
        {
            if (dx * dx + dz * dz > r * r) continue;
            for (int dy = -h; dy <= h; dy++)
            {
                pos.Set(c.X + dx, c.Y + dy, c.Z + dz);
                Block b = ba.GetBlock(pos);
                if (b.Id == 0) continue;
                string p = b.Code?.Path ?? "";
                bool loose = p.StartsWith("loosestones") || p.StartsWith("looseboulders") || p.StartsWith("looseflints") || p.StartsWith("stick");
                if (!loose && (b.BlockMaterial != EnumBlockMaterial.Plant || b.Replaceable < 5000)) continue;
                if (p.StartsWith("crop") || p.StartsWith("sapling") || p.Contains("leaves")) continue;
                ba.SetBlock(0, pos);
                n++;
            }
        }
        return TextCommandResult.Success($"mowed {n}");
    }

    TextCommandResult Wear(Entity me, string[] w)
    {
        if (w.Length < 4) return TextCommandResult.Error("usage: /shot wear radius DressType code|none");
        var notes = new List<string>();
        int n = 0;
        foreach (Entity e in Around(me, w, 1, e => e.Code?.Path == "playerbot"))
        {
            IInventory gear = GearOf(e);
            if (gear == null || !Enum.TryParse(w[2], true, out EnumCharacterDressType dt) || (int)dt >= gear.Count) { notes.Add("no slot " + w[2]); continue; }
            Item item = w[3] == "none" ? null : sapi.World.GetItem(new AssetLocation(w[3]));
            if (w[3] != "none" && item == null) return TextCommandResult.Error("unknown item " + w[3]);
            gear[(int)dt].Itemstack = item == null ? null : new ItemStack(item);
            gear.MarkSlotDirty((int)dt);
            e.MarkShapeModified();
            n++;
        }
        return TextCommandResult.Success($"dressed {n}" + (notes.Count > 0 ? "; " + string.Join("; ", notes.Distinct()) : ""));
    }

    TextCommandResult Fill(Entity me, string[] w)
    {
        if (w.Length < 8) return TextCommandResult.Error("usage: /shot fill code|air dx1 dy1 dz1 dx2 dy2 dz2");
        int id = 0;
        if (w[1] != "air")
        {
            Block b = sapi.World.GetBlock(new AssetLocation(w[1]));
            if (b == null || b.Id == 0) return TextCommandResult.Error("unknown block " + w[1]);
            id = b.Id;
        }
        int[] v = w.Skip(2).Take(6).Select(x => (int)D(x)).ToArray();
        BlockPos c = me.Pos.AsBlockPos;
        IBlockAccessor ba = sapi.World.BlockAccessor;
        var pos = new BlockPos(0, 0, 0, c.dimension);
        int n = 0;
        for (int x = Math.Min(v[0], v[3]); x <= Math.Max(v[0], v[3]); x++)
        for (int y = Math.Min(v[1], v[4]); y <= Math.Max(v[1], v[4]); y++)
        for (int z = Math.Min(v[2], v[5]); z <= Math.Max(v[2], v[5]); z++)
        {
            pos.Set(c.X + x, c.Y + y, c.Z + z);
            ba.SetBlock(id, pos);
            n++;
        }
        return TextCommandResult.Success($"filled {n}");
    }

    static IInventory GearOf(Entity e) => e.SidedProperties?.Behaviors?
        .Select(b => b.GetType().GetProperty("Inventory", BindingFlags.Public | BindingFlags.Instance)?.GetValue(b) as IInventory)
        .FirstOrDefault(i => i != null);

    TextCommandResult Info(Entity me, string[] w)
    {
        var lines = Around(me, w, 1, IsVehicle).Select(e =>
        {
            IMountableSeat seat = e.GetInterface<IMountable>()?.Seats?.FirstOrDefault(s => s != null && s.CanControl);
            return $"{e.Code} id {e.EntityId} at {e.Pos.X:0.0} {e.Pos.Y:0.0} {e.Pos.Z:0.0} yaw {e.Pos.Yaw * GameMath.RAD2DEG:0} rider {seat?.Passenger?.Code?.Path ?? "-"}";
        });
        return TextCommandResult.Success(string.Join("\n", lines.DefaultIfEmpty("no vehicles")));
    }
}
