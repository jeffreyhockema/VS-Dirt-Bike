using System;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Runtime.InteropServices;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.Config;
using Vintagestory.API.MathTools;

namespace ShotBot;

/// <summary>
/// Drives the client from a text file so screenshots can be taken without anyone at the keyboard.
/// Reads SHOTBOT_DIR/commands.txt one line at a time (new lines may be appended while it runs):
///   cmd /tp =x =y =z        send any chat line
///   tp x y z                teleport (absolute block coordinates) and wait until arrived
///   tpr x yrel z            teleport, y relative to sea level (= the Level 0 floor)
///   look heading pitch      heading in compass degrees (0 N, 90 E), pitch in degrees (negative = down)
///   ready [radius]          wait until the chunks within radius blocks (default 64) are loaded, then 2.5 s
///   fov degrees
///   camyaw heading pitch [body]  turns only the camera (the overhead camera comes round the player); body: hold the body facing that heading until the next look
///   setbool name true|false a client setting, e.g. immersiveFpMode false
///   vd blocks               view distance
///   hud off|on
///   closeguis               closes every open dialog (confirms the character creation dialog)
///   handbook [page]         opens the handbook, and a page of it (e.g. backrooms-entities)
///   hbscroll fraction       scrolls the open handbook page (0 top, 1 bottom)
///   hbfilter text|-         filters the open handbook list by a search text and logs the backrooms- pages it shows (client log too)
///   hbtest vanilla|tiled [n] opens a handbook test page: What Lives Here n times (default 3), with the vanilla rich text or the mod's tiled one
///   respawn                 presses the Respawn button of the death dialog
///   cheats tab [dropdown]   opens the Backrooms cheat menu (F7) on a tab (0 Travel ... 5 Dev), and opens one of its dropdowns by key
///   cheats close            closes it
///   pause off|on
///   focus                   brings the game window to the front
///   slot n                  selects hotbar slot n (0-9), e.g. to hold a lit torch
///   daylight [off]          a clear day over the level's own air (Level 9's night, Level 10's overcast), this client only
///   hold ms key...          holds hotkeys (e.g. walkforward sprint) down for ms, as if pressed, then lets go (immersive mouse mode on meanwhile, so sprint counts unfocused)
///   wait ms
///   waitchat [ms]           wait until a chat line has arrived since the last cmd (its reply), at most ms (default 30000), then 0.5 s
///   approach text [dist]    teleports to dist blocks (default 3) from the nearest entity whose code contains text, on the near side
///   lookat text             turns to the nearest entity (not a player) within 64 blocks whose code contains text
///   movewait                waits until something (a goto, a threshold) has moved the player more than 50 blocks, at most 60 s
///   fps seconds [label] [bg]  samples the frame times for that long and logs and chats one "#fps" line (frames, fps, mean/p50/p95/p99/max ms, entities loaded on this client); used to compare levels
///   mark name               append "name x y z heading pitch" (where the player stands now) to marks.txt and chat.txt
///   shot name               screenshot, moved to SHOTBOT_DIR/name.png
///   mega name               2x screenshot
/// Every tick it also closes the escape menu, unpauses, and re-hides the HUD if it was asked to.
/// After every command it writes status.txt. Chat output goes to chat.txt.
/// </summary>
public class ShotBotSystem : ModSystem, IRenderer
{
    [DllImport("user32.dll")] static extern bool SetForegroundWindow(IntPtr hWnd);
    [DllImport("user32.dll")] static extern IntPtr GetForegroundWindow();

    ICoreClientAPI capi;
    string dir;
    int done;
    DateTime waitUntil = DateTime.MinValue, lastTick = DateTime.MinValue;
    string pendingShot;
    int chatLines, chatAtCmd;
    DateTime shotAt;
    bool hudHidden;
    float? pinBodyYaw;  // camyaw <heading> <pitch> <body heading>: the body held facing this yaw (cleared by look)
    // Someone at the keyboard pressing Escape must win: stop auto-closing after a burst of repeats
    bool keepMap;  // keepmap on: the world map dialog is left open (for a map screenshot)
    DateTime recoverBurstStart = DateTime.MinValue; int recoverBurst; DateTime recoverMutedUntil = DateTime.MinValue;
    // pending conditions
    Func<bool> condition; DateTime conditionTimeout; string conditionName; Action onConditionMet;

    public double RenderOrder => 1;
    public int RenderRange => 1;

    public override bool ShouldLoad(EnumAppSide side) => side == EnumAppSide.Client;

    public override void StartClientSide(ICoreClientAPI api)
    {
        capi = api;
        dir = Environment.GetEnvironmentVariable("SHOTBOT_DIR") ?? Path.Combine(GamePaths.DataPath, "shotbot");
        Directory.CreateDirectory(dir);
        File.WriteAllText(Path.Combine(dir, "chat.txt"), "");
        Log("shotbot started, dir " + dir);
        api.Event.LevelFinalize += () =>
        {
            var spawn = api.World.DefaultSpawnPosition;
            File.WriteAllText(Path.Combine(dir, "ready.txt"), $"seed {api.World.Seed}\nsealevel {api.World.SeaLevel}\n"
                + (spawn == null ? "" : string.Format(CultureInfo.InvariantCulture, "spawn {0:0.##} {1:0.##} {2:0.##}\n", spawn.X, spawn.Y, spawn.Z)));
            Log("level finalized");
        };
        api.Event.ChatMessage += (int groupId, string message, EnumChatType type, string data) =>
        {
            chatLines++;
            try { File.AppendAllText(Path.Combine(dir, "chat.txt"), message + "\n"); } catch { }
        };
        api.Event.RegisterRenderer(this, EnumRenderStage.Done, "shotbot");
    }

    public void Dispose() { }

    void Log(string s)
    {
        try { File.AppendAllText(Path.Combine(dir, "log.txt"), $"{DateTime.Now:HH:mm:ss} {s}\n"); } catch { }
    }

    bool IsPaused()
    {
        var p = capi.World.GetType().GetField("IsPaused", BindingFlags.Instance | BindingFlags.Public);
        return p != null && (bool)p.GetValue(capi.World);
    }

    bool HudVisible()
    {
        var p = capi.GetType().GetProperty("HideGuis", BindingFlags.Instance | BindingFlags.Public);
        if (p == null) return true;
        return !(bool)p.GetValue(capi);
    }

    void Status()
    {
        var e = capi.World?.Player?.Entity;
        if (e == null) return;
        double heading = Heading(e);
        heading = ((heading % 360) + 360) % 360;
        string guis = string.Join(",", capi.Gui.OpenedGuis.Select(g => g.GetType().Name).Where(n => !n.StartsWith("Hud")));
        File.WriteAllText(Path.Combine(dir, "status.txt"),
            string.Format(CultureInfo.InvariantCulture, "pos {0:0.00} {1:0.00} {2:0.00}\nheading {3:0.0}\npitch {4:0.0}\nsealevel {5}\nhour {6:0.00}\ndone {7}\npaused {8}\nhud {9}\nguis {10}\n",
                e.Pos.X, e.Pos.Y, e.Pos.Z, heading, 180 - e.Pos.Pitch * 180 / Math.PI, capi.World.SeaLevel, capi.World.Calendar.HourOfDay, done, IsPaused(), HudVisible(), guis));
    }

    DateTime holdUntil = DateTime.MinValue;
    int[] holdKeys = Array.Empty<int>();
    bool? holdImmersive;
    DateTime useUntil = DateTime.MinValue;   // `use`: the right mouse button is held until then
    string useSeen = "None";                 // `use`: the hand interaction the player was in while it was held (None: the click did nothing)

    // cmdseq: the chat lines still to send and when the next one is due (PumpBurst sends them every frame)
    System.Collections.Generic.Queue<string> burst = new System.Collections.Generic.Queue<string>();
    DateTime burstNext;
    bool burstActive; double burstGap; DateTime burstStart;

    /// <summary>Sends the next cmdseq line when its gap is up (called every frame, so a 40 ms gap is really 40 ms: Tick runs every 200 ms).</summary>
    void PumpBurst(DateTime now)
    {
        if (!burstActive || burst.Count == 0 || now < burstNext) return;
        capi.SendChatMessage(burst.Dequeue());
        burstNext = now.AddMilliseconds(burstGap);
    }

    /// <summary>The client's own key state (ClientMain.KeyboardState), which the player's controls read every tick.</summary>
    bool[] KeyState() => capi.World.GetType().GetField("KeyboardState", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)?.GetValue(capi.World) as bool[];

    void Hold(DateTime now)
    {
        if (useUntil != DateTime.MinValue)
        {
            // the real input path: the game's own in-world mouse state, which its interaction code reads every frame
            capi.Input.InWorldMouseButton.Right = now < useUntil;
            var handUse = capi.World.Player?.Entity?.Controls.HandUse ?? EnumHandInteract.None;
            if (handUse != EnumHandInteract.None) useSeen = handUse.ToString();
            if (now >= useUntil) useUntil = DateTime.MinValue;
        }
        if (holdKeys.Length == 0) return;
        bool[] keys = KeyState();
        bool on = now < holdUntil;
        if (keys != null) foreach (int k in holdKeys) if (k >= 0 && k < keys.Length) keys[k] = on;
        if (on) return;
        holdKeys = Array.Empty<int>();
        if (holdImmersive is bool was) capi.Settings.Bool["immersiveMouseMode"] = was;
        holdImmersive = null;
        Log("hold released");
    }

    // fps: the frame times (ms) of the sampling window, while one is open
    System.Collections.Generic.List<double> fpsFrames; DateTime fpsUntil; string fpsLabel; DateTime fpsStart;

    void FpsReport()
    {
        var f = fpsFrames; fpsFrames = null;
        if (f == null || f.Count == 0) { Log("fps: no frames"); return; }
        double secs = (DateTime.UtcNow - fpsStart).TotalSeconds;
        double sum = 0; foreach (double d in f) sum += d;
        var sorted = f.OrderBy(d => d).ToList();
        double Pct(double q) => sorted[Math.Min(sorted.Count - 1, (int)(q * sorted.Count))];
        var ents = capi.World.LoadedEntities?.Count ?? 0;
        string m = string.Format(CultureInfo.InvariantCulture, "#fps {0} frames {1} fps {2:0.0} mean {3:0.0} p50 {4:0.0} p95 {5:0.0} p99 {6:0.0} max {7:0.0} entities {8}",
            fpsLabel, f.Count, f.Count / secs, sum / f.Count, Pct(0.5), Pct(0.95), Pct(0.99), sorted[sorted.Count - 1], ents);
        Log(m);
        try { File.AppendAllText(Path.Combine(dir, "chat.txt"), m + "\n"); } catch { }
    }

    public void OnRenderFrame(float deltaTime, EnumRenderStage stage)
    {
        DateTime now = DateTime.UtcNow;
        if (fpsFrames != null)
        {
            fpsFrames.Add(deltaTime * 1000.0);
            if (now >= fpsUntil) FpsReport();
        }
        try { Hold(now); } catch (Exception ex) { Log("hold error: " + ex.Message); }
        try { PumpBurst(now); } catch (Exception ex) { Log("burst error: " + ex.Message); }
        if (pinBodyYaw is float pin)
        {
            // camyaw's pin: the overhead camera eases the body round toward its walk yaw every frame, and something resets
            // that walk yaw to the camera's, so the body is held where it was told to face until the next look
            var pe = capi.World.Player?.Entity;
            if (pe != null) { pe.WalkYaw = pin; pe.Pos.Yaw = pin; pe.BodyYaw = pin; }
        }
        if ((now - lastTick).TotalMilliseconds < 200) return;
        lastTick = now;
        try { Tick(now); }
        catch (Exception ex) { Log("tick error: " + ex); }
    }

    void Recover()
    {
        if (DateTime.UtcNow < recoverMutedUntil) return;
        bool had = false;
        foreach (var g in capi.Gui.OpenedGuis.ToArray())
        {
            string name = g.GetType().Name;
            if (name == "GuiDialogEscapeMenu" || name == "GuiDialogCreateCharacter" || (name == "GuiDialogWorldMap" && !keepMap))
            {
                if (name == "GuiDialogCreateCharacter")
                {
                    var f = g.GetType().GetField("didSelect", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
                    f?.SetValue(g, true);
                }
                if (g is GuiDialog d) { d.TryClose(); had = true; Log("auto-closed " + name); }
            }
        }
        if (IsPaused()) { SetPause(false); had = true; }
        if (hudHidden && HudVisible())
        {
            capi.Input.GetHotKeyByCode("togglehud")?.Handler?.Invoke(new KeyCombination());
            Log("re-hid HUD");
        }
        if (had)
        {
            Wait(500);
            if ((DateTime.UtcNow - recoverBurstStart).TotalSeconds > 20) { recoverBurstStart = DateTime.UtcNow; recoverBurst = 0; }
            if (++recoverBurst >= 3) { recoverMutedUntil = DateTime.UtcNow.AddMinutes(2); Log("escape menu keeps reopening: leaving it alone for 2 minutes"); }
        }
    }

    void Tick(DateTime now)
    {
        var e = capi.World?.Player?.Entity;
        if (e == null) return;

        Recover();

        if (pendingShot != null && (now - shotAt).TotalMilliseconds > 2500)
        {
            try
            {
                var newest = new DirectoryInfo(GamePaths.Screenshots).GetFiles("*.png").OrderByDescending(f => f.LastWriteTimeUtc).FirstOrDefault();
                if (newest != null && (DateTime.UtcNow - newest.LastWriteTimeUtc).TotalSeconds < 30)
                {
                    string dest = Path.Combine(dir, pendingShot + ".png");
                    if (File.Exists(dest)) File.Delete(dest);
                    newest.MoveTo(dest);
                    Log($"shot {pendingShot} <- {newest.Name}");
                }
                else Log($"shot {pendingShot}: no fresh screenshot file found");
            }
            catch (Exception ex) { Log("shot move failed: " + ex.Message); }
            pendingShot = null;
        }

        if (now < waitUntil || pendingShot != null) return;

        if (condition != null)
        {
            if (condition())
            {
                Log($"  {conditionName}: met");
                var act = onConditionMet; condition = null; onConditionMet = null;
                act?.Invoke();
            }
            else if (now > conditionTimeout)
            {
                Log($"  {conditionName}: TIMEOUT");
                condition = null; onConditionMet = null;
            }
            else return;
            if (now < waitUntil) return;
        }

        string cmdFile = Path.Combine(dir, "commands.txt");
        if (!File.Exists(cmdFile)) return;
        string[] lines;
        try { lines = File.ReadAllLines(cmdFile); } catch { return; }
        if (done >= lines.Length) return;
        string line = lines[done++].Trim();
        if (line.Length == 0 || line.StartsWith("#")) { Status(); return; }
        Log("> " + line);
        try { Run(line, e); }
        catch (Exception ex) { Log("error: " + ex); }
        Status();
    }

    static double D(string s) => double.Parse(s, CultureInfo.InvariantCulture);
    /// <summary>The compass heading the player looks along (0 north, 90 east), from its yaw (the inverse of the look command).</summary>
    static double Heading(EntityPlayer e) => ((180 - e.Pos.Yaw * 180 / Math.PI) % 360 + 360) % 360;
    void Wait(int ms) => waitUntil = DateTime.UtcNow.AddMilliseconds(ms);

    void WaitFor(string name, Func<bool> cond, int timeoutMs, Action then = null)
    {
        conditionName = name; condition = cond; conditionTimeout = DateTime.UtcNow.AddMilliseconds(timeoutMs); onConditionMet = then;
    }

    bool ChunksLoaded(int radius)
    {
        var e = capi.World.Player.Entity;
        var ba = capi.World.BlockAccessor;
        int y = (int)e.Pos.Y;
        for (int dz = -radius; dz <= radius; dz += 32)
            for (int dx = -radius; dx <= radius; dx += 32)
                if (ba.GetChunkAtBlockPos((int)e.Pos.X + dx, y, (int)e.Pos.Z + dz) == null) return false;
        return true;
    }

    void CloseGuis()
    {
        foreach (var g in capi.Gui.OpenedGuis.ToArray())
        {
            string name = g.GetType().Name;
            if (name == "GuiDialogCreateCharacter")
            {
                var f = g.GetType().GetField("didSelect", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
                if (f != null) f.SetValue(g, true);
            }
            if (g is GuiDialog d && !(name.StartsWith("Hud")))
            {
                d.TryClose();
                Log("closed " + name);
            }
        }
    }

    void SetPause(bool paused)
    {
        var m = capi.World.GetType().GetMethod("PauseGame", BindingFlags.Instance | BindingFlags.Public);
        if (m == null) { Log("PauseGame not found on " + capi.World.GetType().Name); return; }
        m.Invoke(capi.World, new object[] { paused });
        Log("pause " + paused);
    }

    void Teleport(double x, double y, double z)
    {
        capi.SendChatMessage(string.Format(CultureInfo.InvariantCulture, "/tp ={0} ={1} ={2}", x, y, z));
        var e = capi.World.Player.Entity;
        WaitFor("arrive", () => Math.Abs(e.Pos.X - x) < 2 && Math.Abs(e.Pos.Z - z) < 2 && Math.Abs(e.Pos.Y - y) < 3, 20000, () => Wait(300));
    }

    void Run(string line, EntityPlayer e)
    {
        string[] p = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        switch (p[0])
        {
            case "cmd":
                chatAtCmd = chatLines;
                capi.SendChatMessage(line.Substring(4));
                Wait(600);
                break;
            case "qcmd":
                // like cmd, but a short wait: for a string of lines where the reply does not matter
                chatAtCmd = chatLines;
                capi.SendChatMessage(line.Substring(5));
                Wait(100);
                break;
            case "cmdseq":
            {
                // cmdseq <gap ms> /a || /b || /c : chat lines sent one gap apart (from PumpBurst, every frame)
                double gap = D(p[1]);
                string rest = line.Substring(line.IndexOf(p[1], 6, StringComparison.Ordinal) + p[1].Length);
                burst.Clear();
                foreach (var c in rest.Split(new[] { "||" }, StringSplitOptions.RemoveEmptyEntries)) burst.Enqueue(c.Trim());
                int n = burst.Count;
                chatAtCmd = chatLines;
                burstNext = DateTime.MinValue; burstGap = gap; burstStart = DateTime.UtcNow; burstActive = true;
                WaitFor("cmdseq (" + n + " lines)", () =>
                {
                    if (burst.Count > 0) return false;
                    if (burstActive)
                    {
                        burstActive = false;
                        Log(string.Format(CultureInfo.InvariantCulture, "cmdseq: {0} lines in {1:0} ms (requested gap {2} ms)", n,
                            (DateTime.UtcNow - burstStart).TotalMilliseconds, gap));
                    }
                    return true;
                }, 10000, () => Wait(100));
                break;
            }
            case "tp":
                Teleport(D(p[1]), D(p[2]), D(p[3]));
                break;
            case "tpr":
                Teleport(D(p[1]), D(p[2]) + capi.World.SeaLevel, D(p[3]));
                break;
            case "look":
            {
                // The client keeps its own mouse yaw/pitch and writes them into the entity every frame.
                // Pitch runs from ~91 deg (straight up) through 180 (level) to ~269 (straight down). Compass heading h
                // is yaw pi - h (checked against the layout harness on 2026-10-13; the -h used before looked the opposite way).
                float yaw = GameMath.Mod((float)(Math.PI - D(p[1]) * Math.PI / 180), (float)(Math.PI * 2));
                float pitch = (float)(Math.PI - D(p[2]) * Math.PI / 180);
                capi.Input.MouseYaw = yaw; capi.Input.MousePitch = pitch;
                e.Pos.Yaw = yaw; e.Pos.Pitch = pitch;
                e.BodyYaw = yaw; e.BodyYawServer = yaw;
                e.Pos.HeadYaw = 0; e.Pos.HeadPitch = 0;
                pinBodyYaw = null;
                Wait(150);
                break;
            }
            case "camyaw":
            {
                // Turns only the camera (heading, pitch as for look), leaving the body as it faces: in the overhead camera
                // (hotkey cyclecamera twice from first person) the body turns toward its walk yaw, so that is pinned to
                // where it faces now, and the camera can come round to its front (worn clothing seen from the front)
                float yaw = GameMath.Mod((float)(Math.PI - D(p[1]) * Math.PI / 180), (float)(Math.PI * 2));
                float pitch = (float)(Math.PI - D(p[2]) * Math.PI / 180);
                e.WalkYaw = e.Pos.Yaw;
                if (p.Length > 3) pinBodyYaw = GameMath.Mod((float)(Math.PI - D(p[3]) * Math.PI / 180), (float)(Math.PI * 2));
                capi.Input.MouseYaw = yaw; capi.Input.MousePitch = pitch;
                Wait(150);
                break;
            }
            case "approach":
            {
                // Teleports to dist blocks (default 3) from the nearest entity (not a player) whose code contains the text, on the near side, on its floor
                Vintagestory.API.Common.Entities.Entity target = capi.World.GetEntitiesAround(e.Pos.XYZ, 64, 64, x => x is not EntityPlayer && x.Code != null && x.Code.Path.Contains(p[1]))
                    .OrderBy(x => x.Pos.XYZ.DistanceTo(e.Pos.XYZ)).FirstOrDefault();
                if (target == null) { Log("approach " + p[1] + ": none within 64"); break; }
                double dist = p.Length > 2 ? D(p[2]) : 3;
                double ax = e.Pos.X - target.Pos.X, az = e.Pos.Z - target.Pos.Z, len = Math.Max(0.01, Math.Sqrt(ax * ax + az * az));
                Teleport(target.Pos.X + ax / len * dist, target.Pos.Y, target.Pos.Z + az / len * dist);
                Log(string.Format(CultureInfo.InvariantCulture, "approach {0}: {1} from {2:0.0} to {3:0.0} blocks", p[1], target.Code, len, dist));
                break;
            }
            case "lookat":
            {
                // Turns to the nearest loaded entity (not a player) whose code contains the text, within 64 blocks
                Vec3d eye = e.Pos.XYZ.Add(0, e.LocalEyePos.Y, 0);
                Vintagestory.API.Common.Entities.Entity target = capi.World.GetEntitiesAround(eye, 64, 64, x => x is not EntityPlayer && x.Code != null && x.Code.Path.Contains(p[1]))
                    .OrderBy(x => x.Pos.XYZ.DistanceTo(eye)).FirstOrDefault();
                if (target == null) { Log("lookat " + p[1] + ": none within 64"); break; }
                Vec3d at = target.Pos.XYZ.Add(0, target.SelectionBox.Y2 / 2, 0);
                double dx = at.X - eye.X, dy = at.Y - eye.Y, dz = at.Z - eye.Z;
                float yaw = GameMath.Mod((float)(Math.PI - Math.Atan2(dx, -dz)), (float)(Math.PI * 2));
                float pitch = (float)(Math.PI - Math.Atan2(dy, Math.Sqrt(dx * dx + dz * dz)));
                capi.Input.MouseYaw = yaw; capi.Input.MousePitch = pitch;
                e.Pos.Yaw = yaw; e.Pos.Pitch = pitch;
                e.BodyYaw = yaw; e.BodyYawServer = yaw;
                e.Pos.HeadYaw = 0; e.Pos.HeadPitch = 0;
                Log(string.Format(CultureInfo.InvariantCulture, "lookat {0}: {1} at {2:0.0} blocks", p[1], target.Code, Math.Sqrt(dx * dx + dy * dy + dz * dz)));
                Wait(150);
                break;
            }
            case "movewait":
            {
                // waits until something (a goto, a threshold) has moved the player more than 50 blocks
                double sx = e.Pos.X, sz = e.Pos.Z;
                WaitFor("moved", () => Math.Abs(e.Pos.X - sx) + Math.Abs(e.Pos.Z - sz) > 50, 60000, () => Wait(500));
                break;
            }
            case "ready":
            {
                int radius = p.Length > 1 ? (int)D(p[1]) : 64;
                WaitFor($"chunks within {radius}", () => ChunksLoaded(radius), 60000, () => Wait(2500));
                break;
            }
            case "fov":
                capi.Settings.Int["fieldOfView"] = (int)D(p[1]);
                break;
            case "setbool":
                // setbool <client setting> true|false, e.g. immersiveFpMode false (the classic first-person hand)
                capi.Settings.Bool[p[1]] = p[2] == "true";
                Log("setbool " + p[1] + " = " + capi.Settings.Bool[p[1]]);
                break;
            case "vd":
                capi.Settings.Int["viewDistance"] = (int)D(p[1]);
                break;
            case "hud":
            {
                bool want = p[1] == "off";
                hudHidden = want;
                if (want == HudVisible())
                    capi.Input.GetHotKeyByCode("togglehud")?.Handler?.Invoke(new KeyCombination());
                break;
            }
            case "keepmap":
                keepMap = p[1] == "on";
                break;
            case "hotkey":
                // hotkey <code>: runs a game hotkey's handler (e.g. worldmaphud, the minimap)
                Log("hotkey " + p[1] + ": " + (capi.Input.GetHotKeyByCode(p[1])?.Handler?.Invoke(new KeyCombination()) ?? false));
                Wait(500);
                break;
            case "closeguis":
                CloseGuis();
                Wait(300);
                break;
            case "pause":
                SetPause(p[1] == "on");
                Wait(300);
                break;
            case "respawn":
            {
                // Presses the Respawn button of the death dialog (the player stays dead until someone does)
                foreach (var g in capi.Gui.OpenedGuis.ToArray())
                {
                    if (g.GetType().Name != "GuiDialogDead") continue;
                    var m = g.GetType().GetMethod("OnRespawn", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);
                    Log("respawn: " + (m == null ? "no OnRespawn" : "pressed"));
                    m?.Invoke(g, null);
                }
                Wait(500);
                break;
            }
            case "handbook":
            {
                // handbook            opens the handbook
                // handbook <code>     opens a page of it (e.g. backrooms-entities; the handbook has to have been opened once)
                var hb = capi.ModLoader.Systems.FirstOrDefault(m => m.GetType().Name == "ModSystemSurvivalHandbook");
                var dlg = hb?.GetType().GetField("dialog", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.GetValue(hb) as GuiDialog;
                if (dlg == null) { Log("handbook: dialog not found"); break; }
                if (!dlg.IsOpened()) { dlg.TryOpen(); Wait(2500); }
                if (p.Length > 1)
                {
                    var open = dlg.GetType().GetMethod("OpenDetailPageFor", BindingFlags.Instance | BindingFlags.Public);
                    Log("handbook page " + p[1] + ": " + (open == null ? "no OpenDetailPageFor" : open.Invoke(dlg, new object[] { p[1] })));
                    Wait(1500);
                }
                break;
            }
            case "hbscroll":
            {
                var hb = capi.ModLoader.Systems.FirstOrDefault(m => m.GetType().Name == "ModSystemSurvivalHandbook");
                var dlg = hb?.GetType().GetField("dialog", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.GetValue(hb);
                const BindingFlags any = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
                var t = dlg?.GetType();
                while (t != null && t.GetField("detailViewGui", any) == null) t = t.BaseType;
                if (dlg == null || t == null || p.Length < 2) { Log("hbscroll: no dialog or no fraction"); break; }
                double frac = double.Parse(p[1], CultureInfo.InvariantCulture);
                var gui = (GuiComposer)t.GetField("detailViewGui", any).GetValue(dlg);
                var bar = gui.GetScrollbar("scrollbar");
                var list = Convert.ToSingle(t.GetField("listHeight", any)?.GetValue(dlg) ?? 500);
                var h = Convert.ToSingle(gui.GetRichtext("richtext").Bounds.fixedHeight);
                float y = (float)(frac * Math.Max(0, h - list));
                bar.CurrentYPosition = y;
                t.GetMethod("OnNewScrollbarvalueDetailPage", any).Invoke(dlg, new object[] { y });
                Log("hbscroll " + frac + ": y=" + y + " of " + h);
                Wait(1500);
                break;
            }
            case "hbfilter":
            {
                // Filters the open handbook's list by a search text (or none: "hbfilter -") and logs the backrooms- pages it shows
                var hb = capi.ModLoader.Systems.FirstOrDefault(m => m.GetType().Name == "ModSystemSurvivalHandbook");
                var dlg = hb?.GetType().GetField("dialog", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.GetValue(hb) as GuiDialog;
                if (dlg == null) { Log("hbfilter: no dialog"); break; }
                if (!dlg.IsOpened()) { dlg.TryOpen(); Wait(2500); }
                const BindingFlags any = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
                var t = dlg.GetType();
                while (t != null && t.GetField("shownHandbookPages", any) == null) t = t.BaseType;
                string text = p.Length > 1 && p[1] != "-" ? string.Join(" ", p.Skip(1)) : "";
                t.GetField("currentSearchText", any).SetValue(dlg, null);
                t.GetField("currentCatgoryCode", any)?.SetValue(dlg, null);  // (the Everything tab)
                t.GetMethod("FilterItemsBySearchText", any).Invoke(dlg, new object[] { text });
                var shown = (System.Collections.IEnumerable)t.GetField("shownHandbookPages", any).GetValue(dlg);
                var pages = shown.Cast<Vintagestory.GameContent.GuiHandbookPage>().Select(x => x.PageCode).ToList();
                var codes = pages.Where(c => c.StartsWith("backrooms-")).ToList();
                // (and the mod's blocks and items it shows, each a page of its own: the creative inventory's forms)
                var stacks = pages.Where(c => c.Contains("backrooms:")).ToList();
                string found = $"hbfilter '{text}': {codes.Count} backrooms pages: {string.Join(" ", codes)}; {stacks.Count} backrooms block and item pages: {string.Join(" ", stacks.Take(16))}";
                Log(found);
                capi.Logger.Notification("[shotbot] " + found);
                Wait(500);
                break;
            }
            case "hbtest":
            {
                var hb = capi.ModLoader.Systems.FirstOrDefault(m => m.GetType().Name == "ModSystemSurvivalHandbook");
                var dlg = hb?.GetType().GetField("dialog", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)?.GetValue(hb) as GuiDialog;
                if (dlg == null || p.Length < 2) { Log("hbtest: no dialog or no kind"); break; }
                if (!dlg.IsOpened()) { dlg.TryOpen(); Wait(2500); }
                int n = p.Length > 2 ? int.Parse(p[2]) : 3;
                string one = Lang.Get("backrooms:guide-entities-text");
                var text = string.Concat(Enumerable.Repeat(one + "<br><br>", n));
                const BindingFlags any = BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public;
                Type pageType = p[1] == "tiled"
                    ? AppDomain.CurrentDomain.GetAssemblies().Select(a => a.GetType("Backrooms.TiledHandbookTextPage")).FirstOrDefault(x => x != null)
                    : typeof(Vintagestory.GameContent.GuiHandbookTextPage);
                if (pageType == null) { Log("hbtest: no page type"); break; }
                var page = (Vintagestory.GameContent.GuiHandbookTextPage)Activator.CreateInstance(pageType);
                string code = "hbtest-" + p[1];
                page.pageCode = code; page.Title = "Test " + p[1]; page.Text = text;
                pageType.GetMethod("Init", BindingFlags.Instance | BindingFlags.Public | BindingFlags.DeclaredOnly)?.Invoke(page, new object[] { capi });
                if (pageType == typeof(Vintagestory.GameContent.GuiHandbookTextPage)) page.Init(capi);
                var t = dlg.GetType();
                while (t != null && t.GetField("allHandbookPages", any) == null) t = t.BaseType;
                var all = (System.Collections.Generic.List<Vintagestory.GameContent.GuiHandbookPage>)t.GetField("allHandbookPages", any).GetValue(dlg);
                var byCode = (System.Collections.Generic.Dictionary<string, int>)t.GetField("pageNumberByPageCode", any).GetValue(dlg);
                page.PageNumber = all.Count; all.Add(page); byCode[code] = page.PageNumber;
                var open = dlg.GetType().GetMethod("OpenDetailPageFor", BindingFlags.Instance | BindingFlags.Public);
                Log("hbtest " + p[1] + " x" + n + " (" + text.Length + " chars): " + open.Invoke(dlg, new object[] { code }));
                Wait(2500);
                break;
            }
            case "cheats":
            {
                // The Backrooms cheat menu (CheatSystem's dialog), on a tab, with a dropdown opened for the shot (dev only)
                var cheats = capi.ModLoader.Systems.FirstOrDefault(m => m.GetType().FullName == "Backrooms.Cheats.CheatSystem");
                var dlg = cheats?.GetType().GetField("dialog", BindingFlags.Instance | BindingFlags.NonPublic)?.GetValue(cheats) as GuiDialog;
                if (dlg == null) { Log("cheats: dialog not found"); break; }
                if (p.Length > 1 && p[1] == "close") { dlg.TryClose(); Wait(300); break; }
                if (!dlg.IsOpened()) { dlg.TryOpen(); Wait(800); }
                if (p.Length > 1 && int.TryParse(p[1], out int tab))
                    dlg.GetType().GetMethod("OnTabClicked", BindingFlags.Instance | BindingFlags.NonPublic)?.Invoke(dlg, new object[] { tab });
                if (p.Length > 2)
                {
                    var dropDown = dlg.SingleComposer?.GetDropDown(p[2]);
                    Log("cheats dropdown " + p[2] + ": " + (dropDown == null ? "not found" : "opened"));
                    dropDown?.listMenu.Open();
                }
                Wait(1000);
                break;
            }
            case "focus":
            {
                IntPtr h = System.Diagnostics.Process.GetCurrentProcess().MainWindowHandle;
                Log("focus: " + (h == IntPtr.Zero ? "no handle" : SetForegroundWindow(h).ToString()));
                Wait(500);
                break;
            }
            case "daylight":
            {
                // A clear day over whatever the level's own air says (Level 9's endless night, Level 10's overcast), for
                // an alternative shot: added last at weight 1, it wins over the Backrooms' ambient modifiers. Since 0.513.3
                // the mod moves its level's air to the end every tick and keeps only its own clear-air cheat after it, so
                // the daylight goes in under that cheat's key (CheatSystem.ClearAirKey) to stay last
                const string key = "backrooms-cheat-clearair";
                capi.Ambient.CurrentModifiers.Remove(key);
                if (p.Length < 2 || p[1] != "off")
                {
                    var day = new AmbientModifier().EnsurePopulated();
                    day.FogColor = WeightedFloatArray.New(new[] { 0.80f, 0.86f, 0.95f }, 1);
                    day.FogDensity = WeightedFloat.New(0.0012f, 1);
                    day.FogMin = WeightedFloat.New(0, 1);
                    day.FlatFogDensity = WeightedFloat.New(0, 1);
                    day.FogBrightness = WeightedFloat.New(1, 1);
                    day.SceneBrightness = WeightedFloat.New(1, 1);
                    day.CloudBrightness = WeightedFloat.New(1, 1);
                    day.CloudDensity = WeightedFloat.New(0.1f, 1);
                    capi.Ambient.CurrentModifiers[key] = day;
                }
                Wait(500);
                break;
            }
            case "slot":
            {
                // Selects a hotbar slot, e.g. one holding a lit torch (a held light lights the scene)
                var inv = capi.World.Player.InventoryManager;
                inv.ActiveHotbarSlotNumber = (int)D(p[1]);
                Log("holding " + (inv.ActiveHotbarSlot?.Itemstack?.Collectible?.Code?.ToString() ?? "nothing"));
                Wait(300);
                break;
            }
            case "hold":
            {
                int ms = (int)D(p[1]);
                holdKeys = p.Skip(2).Select(code => capi.Input.GetHotKeyByCode(code)?.CurrentMapping?.KeyCode ?? -1).ToArray();
                holdImmersive = capi.Settings.Bool["immersiveMouseMode"];
                capi.Settings.Bool["immersiveMouseMode"] = true;
                holdUntil = DateTime.UtcNow.AddMilliseconds(ms);
                Log("hold " + string.Join(",", p.Skip(2)) + " = keys " + string.Join(",", holdKeys) + " for " + ms + " ms");
                Wait(ms + 500);
                break;
            }
            case "holdbg":
            {
                // VS Cycle: as hold, but the next command runs at once (a shot while the throttle is still held)
                int ms = (int)D(p[1]);
                holdKeys = p.Skip(2).Select(code => capi.Input.GetHotKeyByCode(code)?.CurrentMapping?.KeyCode ?? -1).ToArray();
                holdImmersive ??= capi.Settings.Bool["immersiveMouseMode"];
                capi.Settings.Bool["immersiveMouseMode"] = true;
                holdUntil = DateTime.UtcNow.AddMilliseconds(ms);
                Log("holdbg " + string.Join(",", p.Skip(2)) + " for " + ms + " ms");
                Wait(50);
                break;
            }
            case "mount":
            {
                // VS Cycle: right-clicks the nearest entity whose code contains the text, without the crosshair (an unfocused
                // client in immersive mouse mode picks with the parked mouse cursor): the interaction runs locally and the
                // same Packet_Client the game sends for a right click goes to the server.
                Vec3d eye = e.Pos.XYZ.Add(0, e.LocalEyePos.Y, 0);
                var target = capi.World.GetEntitiesAround(eye, 16, 16, x => x is not EntityPlayer && x.Code != null && x.Code.Path.Contains(p[1]))
                    .OrderBy(x => x.Pos.XYZ.DistanceTo(eye)).FirstOrDefault();
                if (target == null) { Log("mount " + p[1] + ": none within 16"); break; }
                int box = p.Length > 2 ? (int)D(p[2]) : 0;
                var hit = new Vec3d(0, target.SelectionBox.Y2 / 2, 0);
                try
                {
                    var lib = capi.World.GetType().Assembly;
                    var cp = lib.GetTypes().First(t => t.Name == "ClientPackets");
                    var mi = cp.GetMethods(BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic).First(m => m.Name == "EntityInteraction");
                    Log("EntityInteraction(" + string.Join(", ", mi.GetParameters().Select(q => q.ParameterType.Name + " " + q.Name)) + ")");
                    var args = mi.GetParameters().Select(q =>
                    {
                        string n = q.Name.ToLowerInvariant();
                        if (q.ParameterType == typeof(long)) return (object)target.EntityId;
                        if (q.ParameterType == typeof(BlockFacing)) return BlockFacing.UP;
                        if (q.ParameterType == typeof(Vec3d)) return hit;
                        if (q.ParameterType == typeof(int)) return n.Contains("box") || n.Contains("sel") ? box : 1;   // mode / button: 1 = interact
                        if (q.ParameterType.IsEnum) return Enum.ToObject(q.ParameterType, 1);
                        return q.ParameterType.IsValueType ? Activator.CreateInstance(q.ParameterType) : null;
                    }).ToArray();
                    var packet = mi.Invoke(null, args);
                    target.OnInteract(e, capi.World.Player.InventoryManager.ActiveHotbarSlot, hit, EnumInteractMode.Interact);
                    var send = capi.World.GetType().GetMethods(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
                        .First(m => m.Name == "SendPacketClient" && m.GetParameters().Length == 1);
                    send.Invoke(capi.World, new[] { packet });
                    Log("mount " + target.Code + " id " + target.EntityId + " box " + box + " sent");
                }
                catch (Exception ex) { Log("mount failed: " + ex); }
                Wait(1500);
                break;
            }
            case "fly":
            {
                // VS Cycle: creative free flight on/off (as a double jump does)
                var wd = capi.World.Player.WorldData;
                wd.FreeMove = p.Length < 2 || p[1] != "off";
                try { wd.GetType().GetMethod("RequestModeChange", BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)?.Invoke(wd, null); } catch { }
                var rm = capi.World.GetType().GetMethods(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic).FirstOrDefault(m => m.Name.Contains("ModeChange"));
                Log("fly " + wd.FreeMove + (rm != null ? " (" + rm.Name + ")" : ""));
                Wait(300);
                break;
            }
            case "orbit":
            {
                // VS Cycle: turns the view by dyaw / dpitch degrees relative to now (the riding chase camera reads the
                // change as mouse free-look and orbits the bike)
                capi.Input.MouseYaw += (float)(D(p[1]) * Math.PI / 180);
                if (p.Length > 2) e.Pos.Pitch += (float)(D(p[2]) * Math.PI / 180);
                Log("orbit " + p[1] + (p.Length > 2 ? " " + p[2] : ""));
                Wait(150);
                break;
            }
            case "use":
            {
                // use [ms] [hotkey...]: holds the RIGHT mouse button (use / place / interact) for ms (default 200) on whatever the
                // crosshair targets, with the hotkeys held too (`use 300 sprint` = Ctrl + right click). `hold` holds keys only.
                // Logs the held stack and the crosshair target before and after, so a scenario can read what the click did.
                int ms = p.Length > 1 ? (int)D(p[1]) : 200;
                var keys = p.Skip(2).Select(code => capi.Input.GetHotKeyByCode(code)?.CurrentMapping?.KeyCode ?? -1).ToArray();
                var player = capi.World.Player;
                string Stack() { var s = player.InventoryManager.ActiveHotbarSlot; return s?.Itemstack == null ? "nothing" : s.Itemstack.Collectible.Code + " x" + s.Itemstack.StackSize; }
                string Cross() => (player.CurrentEntitySelection?.Entity?.Code?.ToString() ?? player.CurrentBlockSelection?.Position?.ToString() ?? "nothing")
                    + " box " + (player.CurrentEntitySelection?.SelectionBoxIndex.ToString() ?? "-");
                // immersive mouse mode on: without it the unfocused rig window has no grabbed mouse and the game ignores in-world clicks
                holdImmersive ??= capi.Settings.Bool["immersiveMouseMode"];
                capi.Settings.Bool["immersiveMouseMode"] = true;
                holdUntil = DateTime.UtcNow.AddMilliseconds(ms);
                holdKeys = keys.Length > 0 ? keys : new[] { -1 };   // (-1: so Hold runs and restores the setting when the time is up)
                useUntil = holdUntil;
                useSeen = "None";
                Log("use " + ms + " ms, keys " + string.Join(",", p.Skip(2)) + ", holding " + Stack() + ", crosshair " + Cross());
                Wait(ms + 400);
                // (the button is already up by now; the stack is read late so a use that takes a tick to land shows)
                WaitFor("use done", () => DateTime.UtcNow > useUntil.AddMilliseconds(300), ms + 5000, () => Log("use done, holding " + Stack() + ", crosshair " + Cross() + ", hand interaction while held: " + useSeen));
                break;
            }
            case "drop":
            {
                // drop [n]: the player's own drop of n single items from the active hotbar slot (the inventory manager's DropItem,
                // as the dropitem key does; calling the hotkey handler with an empty key combination did nothing)
                int n = p.Length > 1 ? (int)D(p[1]) : 1;
                var inv = capi.World.Player.InventoryManager; var slot = inv.ActiveHotbarSlot;
                int before = slot?.Itemstack?.StackSize ?? 0; string code = slot?.Itemstack?.Collectible?.Code?.ToString() ?? "nothing";
                int dropped = 0;
                for (int i = 0; i < n && slot?.Itemstack != null; i++) if (inv.DropItem(slot, false)) dropped++;
                Log("drop " + n + ": " + code + " " + before + " -> " + (slot?.Itemstack?.StackSize ?? 0) + " (" + dropped + " drops sent)");
                Wait(500);
                break;
            }
            case "wait":
                Wait((int)D(p[1]));
                break;
            case "waitchat":
            {
                int seen = chatAtCmd;
                WaitFor("chat", () => chatLines > seen, p.Length > 1 ? (int)D(p[1]) : 30000, () => Wait(500));
                break;
            }
            case "fps":
            {
                fpsFrames = new System.Collections.Generic.List<double>();
                fpsStart = DateTime.UtcNow;
                fpsLabel = p.Length > 2 ? p[2] : "-";
                int secs = (int)D(p[1]);
                fpsUntil = fpsStart.AddSeconds(secs);
                // ("bg": the commands after it run during the sampling, e.g. a walk or a string of teleports)
                if (!(p.Length > 3 && p[3] == "bg")) WaitFor("fps", () => fpsFrames == null, secs * 1000 + 10000);
                break;
            }
            case "mark":
            {
                double heading = Heading(e);
                // (the clock time and the unix ms at the end: to line a mark up with the server log and other logs)
                string m = string.Format(CultureInfo.InvariantCulture, "{0} {1:0.00} {2:0.00} {3:0.00} {4:0.0} {5:0.0} {6:HH:mm:ss.fff} {7}", p.Length > 1 ? p[1] : "-",
                    e.Pos.X, e.Pos.Y, e.Pos.Z, heading, 180 - e.Pos.Pitch * 180 / Math.PI, DateTime.Now, DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
                try { File.AppendAllText(Path.Combine(dir, "marks.txt"), m + "\n"); File.AppendAllText(Path.Combine(dir, "chat.txt"), "#mark " + m + "\n"); } catch { }
                Log("mark " + m);
                break;
            }
            case "shot":
            case "mega":
                capi.Input.GetHotKeyByCode(p[0] == "mega" ? "megascreenshot" : "screenshot")?.Handler?.Invoke(new KeyCombination());
                pendingShot = p[1];
                shotAt = DateTime.UtcNow;
                Log(string.Format(CultureInfo.InvariantCulture, "  at {0:0.0} {1:0.0} {2:0.0} heading {3:0} pitch {4:0}", e.Pos.X, e.Pos.Y, e.Pos.Z,
                    Heading(e), 180 - e.Pos.Pitch * 180 / Math.PI));
                break;
            default:
                Log("unknown command " + p[0]);
                break;
        }
    }
}
