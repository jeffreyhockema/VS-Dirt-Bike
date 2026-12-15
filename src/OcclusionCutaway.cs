using System;
using HarmonyLib;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.MathTools;
using Vintagestory.Client.NoObf;

namespace DirtBike
{
    /// <summary>
    /// See-through riding camera (2.2): while the chase camera drives the third-person view, the fragments of world
    /// blocks between the eye and the bike are discarded by the chunk shaders (a dithered cone, see
    /// <see cref="CutawayMath"/>), so leaves, branches and terrain no longer hide the bike. Nothing runs per block
    /// on the CPU: one vec4 comparison per fragment when off, a few multiply-adds inside the cone when on.
    ///
    /// HOW IT HOOKS IN (VS 1.22.7, verified in the decompiled VintagestoryLib):
    ///   * Source: ShaderRegistry.LoadShaderProgram(ShaderProgram, bool) (private static) fills
    ///     program.FragmentShader.Code from the asset (includes already expanded by HandleIncludes; the #define
    ///     prefix is kept separately in PrefixCode and inserted after #version at compile time), then the caller
    ///     runs program.Compile(). It runs for the first load, for the reload at world join ("Reloaded shaders now
    ///     with mod assets", right after StartClientSide) and for every reload (shader hotkey, graphics settings),
    ///     each time on NEW ShaderProgram instances. A postfix there edits chunkopaque / chunktopsoil /
    ///     chunktransparent (the pattern Sea, Earth and AstraTerra use). chunkshadowmap is not touched, so the
    ///     shadow passes (ShadowNear / ShadowFar, drawn with that program) keep every block: shadows stay right.
    ///   * Safety net: a postfix on ShaderProgram.Compile. If one of our edited programs fails to compile, the
    ///     vanilla source is put back and it is compiled again, so a driver that dislikes the edit costs the
    ///     feature, never the terrain.
    ///   * Uniforms: a postfix on ShaderProgramBase.Use (ChunkRenderer.RenderOpaque / RenderOIT /
    ///     RenderAfterOIT call chunkopaque.Use() etc. right before drawing the chunk pools) uploads the four vec4
    ///     to those programs only, reference-compared, so every other Use() costs three comparisons.
    ///   * Frame: a Before-stage renderer at order 0.1 (after the vanilla camera at 0.0 has built
    ///     Camera.CameraMatrixOrigin, the matrix the chunks are drawn with) takes the eye from that matrix and the
    ///     bike centre the chase camera published this frame, both relative to EntityPlayer.CameraPos, which is the
    ///     origin the chunk meshes are drawn relative to (pool.Render(cameraPos, "origin")).
    /// Not riding / not third person / setting off: strength 0 is uploaded once, after which the shaders are the
    /// vanilla ones plus one uniform test.
    /// </summary>
    public sealed class OcclusionCutaway : IRenderer
    {
        const string HarmonyId = "dirtbike.cutaway";
        /// <summary>Seconds over which the cut fades in when it starts (it switches off at once).</summary>
        const double FadeInTime = 0.25;

        public double RenderOrder => 0.1;
        public int RenderRange => 9999;

        // ------------------------------------------------------------------ shader side (static: Harmony)

        static Harmony harmony;
        static ILogger log;
        static readonly ShaderProgram[] programs = new ShaderProgram[3];
        static readonly string[] vanillaCode = new string[3];
        static readonly bool[] injected = new bool[3];
        static readonly bool[] sentOn = new bool[3];
        static readonly int[] hasUniforms = new int[3];   // 0 unknown, 1 yes, -1 no
        static bool anyProgram;
        static bool recompiling;
        static bool uploadBroken;
        static CutawayShape shape;

        /// <summary>True once the shader hooks are in place.</summary>
        public static bool Patched { get; private set; }

        /// <summary>True when at least one chunk shader currently carries the cut.</summary>
        public static bool ShaderReady
        {
            get
            {
                for (int i = 0; i < programs.Length; i++)
                    if (injected[i] && programs[i] != null && !programs[i].Disposed && hasUniforms[i] >= 0) return true;
                return false;
            }
        }

        public static void Apply(ICoreClientAPI capi)
        {
            if (Patched) return;
            log = capi.Logger;
            uploadBroken = false; recompiling = false; requested = false; shape = default;
            try
            {
                var load = AccessTools.Method(typeof(ShaderRegistry), "LoadShaderProgram");
                var compile = AccessTools.Method(typeof(ShaderProgram), "Compile");
                var use = AccessTools.Method(typeof(ShaderProgramBase), "Use");
                if (load == null || compile == null || use == null)
                {
                    capi.Logger.Warning("[dirtbike] Shader hooks not found (game update?); the riding camera does not see through blocks.");
                    return;
                }
                harmony = new Harmony(HarmonyId);
                harmony.Patch(compile, postfix: new HarmonyMethod(typeof(OcclusionCutaway), nameof(CompilePostfix)));
                harmony.Patch(use, postfix: new HarmonyMethod(typeof(OcclusionCutaway), nameof(UsePostfix)));
                harmony.Patch(load, postfix: new HarmonyMethod(typeof(OcclusionCutaway), nameof(LoadPostfix)));
                Patched = true;
            }
            catch (Exception e)
            {
                capi.Logger.Warning("[dirtbike] Could not hook the chunk shaders ({0}); the riding camera does not see through blocks.", e.Message);
                try { harmony?.UnpatchAll(HarmonyId); } catch { }
                harmony = null;
                Patched = false;
            }
        }

        /// <summary>Strength 0 on the programs that still have the cut on, then unhook. The edited source stays
        /// in the current programs (inert at strength 0) until the next shader reload.</summary>
        public static void Remove()
        {
            shape = default;
            ForceOff();
            if (harmony != null)
            {
                try { harmony.UnpatchAll(HarmonyId); } catch { }
                harmony = null;
            }
            Patched = false;
            for (int i = 0; i < programs.Length; i++)
            {
                programs[i] = null; vanillaCode[i] = null; injected[i] = false; sentOn[i] = false; hasUniforms[i] = 0;
            }
            anyProgram = false;
            uploadBroken = false; recompiling = false; requested = false;
            log = null;
        }

        /// <summary>Uploads strength 0 to every program that last got a non-zero one (only when no program is bound,
        /// i.e. between renderers; otherwise the next Use does it).</summary>
        static void ForceOff()
        {
            if (ShaderProgramBase.CurrentShaderProgram != null) return;
            for (int i = 0; i < programs.Length; i++)
            {
                ShaderProgram p = programs[i];
                if (!sentOn[i] || p == null || p.Disposed) continue;
                try { p.Use(); }  // UsePostfix uploads the zero
                catch { }
                finally
                {
                    // never leave a program bound: every later Use() would throw "Already a different shader in use"
                    try { if (ShaderProgramBase.CurrentShaderProgram == p) p.Stop(); } catch { }
                }
            }
        }

        // ShaderRegistry.LoadShaderProgram(ShaderProgram program, bool useSSBOs): the source is loaded, not compiled yet
        static void LoadPostfix(ShaderProgram program)
        {
            try
            {
                int slot = CutawayShader.PassIndex(program?.PassName);
                if (slot < 0) return;
                programs[slot] = program;
                anyProgram = true;
                injected[slot] = false; sentOn[slot] = false; hasUniforms[slot] = 0;
                vanillaCode[slot] = null;
                Shader fs = program.FragmentShader;
                if (fs?.Code == null) return;
                if (CutawayShader.IsInjected(fs.Code)) { injected[slot] = true; return; }
                string code = CutawayShader.Inject(fs.Code, out string why);
                if (code == null)
                {
                    log?.Warning("[dirtbike] Shader {0}: {1}; the riding camera cannot see through these blocks.", program.PassName, why);
                    return;
                }
                vanillaCode[slot] = fs.Code;
                fs.Code = code;
                injected[slot] = true;
            }
            catch (Exception e)
            {
                log?.Warning("[dirtbike] Could not edit a chunk shader ({0}); it stays vanilla.", e.Message);
            }
        }

        // ShaderProgram.Compile(): if our edit broke it, put the vanilla source back and compile once more
        static void CompilePostfix(ShaderProgram __instance, ref bool __result)
        {
            if (__result || recompiling) return;
            int slot = SlotOf(__instance);
            if (slot < 0 || !injected[slot] || vanillaCode[slot] == null || __instance.FragmentShader == null) return;
            try
            {
                log?.Warning("[dirtbike] Shader {0} did not compile with the see-through code; using the vanilla shader (the riding camera does not see through these blocks).", __instance.PassName);
                __instance.FragmentShader.Code = vanillaCode[slot];
                injected[slot] = false;
                vanillaCode[slot] = null;
                recompiling = true;
                // Compile() collects uniform and sampler names even when it fails, and assigns sampler units as
                // textureLocations.Count: compiling again on top of that would give every sampler the same unit
                __instance.uniformLocations.Clear();
                __instance.textureLocations.Clear();
                __result = __instance.Compile();
            }
            catch (Exception e)
            {
                log?.Warning("[dirtbike] Recompiling {0} failed: {1}", __instance.PassName, e.Message);
            }
            finally { recompiling = false; }
        }

        static int SlotOf(ShaderProgramBase p)
        {
            if (p == null) return -1;
            if (ReferenceEquals(p, programs[0])) return 0;
            if (ReferenceEquals(p, programs[1])) return 1;
            if (ReferenceEquals(p, programs[2])) return 2;
            return -1;
        }

        // ShaderProgramBase.Use(): the program is bound now; refresh our uniforms
        static void UsePostfix(ShaderProgramBase __instance)
        {
            if (!anyProgram || uploadBroken) return;
            int slot = SlotOf(__instance);
            if (slot < 0 || !injected[slot]) return;
            try
            {
                if (hasUniforms[slot] == 0)
                {
                    hasUniforms[slot] = __instance.HasUniform(CutawayShader.UniformA) && __instance.HasUniform(CutawayShader.UniformB)
                        && __instance.HasUniform(CutawayShader.UniformC) && __instance.HasUniform(CutawayShader.UniformD) ? 1 : -1;
                }
                if (hasUniforms[slot] < 0) return;
                CutawayShape s = shape;
                if (!s.Valid)
                {
                    if (!sentOn[slot]) return;
                    __instance.Uniform(CutawayShader.UniformA, 0f, 0f, 0f, 0f);
                    sentOn[slot] = false;
                    return;
                }
                __instance.Uniform(CutawayShader.UniformA, s.Ax, s.Ay, s.Az, s.Aw);
                __instance.Uniform(CutawayShader.UniformB, s.Bx, s.By, s.Bz, s.Bw);
                __instance.Uniform(CutawayShader.UniformC, s.Cx, s.Cy, s.Cz, s.Cw);
                __instance.Uniform(CutawayShader.UniformD, s.Dx, s.Dy, s.Dz, s.Dw);
                sentOn[slot] = true;
            }
            catch (Exception e)
            {
                uploadBroken = true;
                log?.Error("[dirtbike] See-through camera disabled after an error setting shader uniforms: {0}", e.Message);
            }
        }

        // ------------------------------------------------------------------ per frame

        static bool requested;
        static double reqX, reqY, reqZ;

        /// <summary>
        /// Called by the chase camera each frame it drives the third-person view: the bike centre in WORLD
        /// coordinates, Y including the dimension adjustment (the space of EntityPlayer.CameraPos). Frame() makes it
        /// relative to CameraPos, the origin the chunk meshes are drawn from (camera shake and offset included).
        /// </summary>
        public static void Request(double x, double y, double z)
        {
            requested = true;
            reqX = x; reqY = y; reqZ = z;
        }

        readonly ICoreClientAPI capi;
        readonly DirtBikeModSystem mod;
        double strength;

        public OcclusionCutaway(ICoreClientAPI capi, DirtBikeModSystem mod)
        {
            this.capi = capi;
            this.mod = mod;
        }

        public void OnRenderFrame(float deltaTime, EnumRenderStage stage)
        {
            // paused (single player menu): the camera does not move either; keep the cut as it is
            if (capi.IsGamePaused) return;
            bool req = requested;
            requested = false;
            try
            {
                Frame(req, deltaTime);
            }
            catch (Exception e)
            {
                shape = default;
                strength = 0;
                uploadBroken = true;
                capi.Logger.Error("[dirtbike] See-through camera disabled after an error: {0}", e);
            }
        }

        void Frame(bool req, float dt)
        {
            DirtBikeConfig cfg = mod?.Config;
            IClientPlayer player = capi.World?.Player;
            Camera cam = (capi.World as ClientMain)?.MainCamera;
            bool want = req && cfg != null && cfg.CameraSeeThrough && Patched && !uploadBroken && ShaderReady
                && cam != null && player != null
                // the ACTUAL mode: vanilla's wall limiter may have dropped this frame to first person
                && player.CameraMode == EnumCameraMode.ThirdPerson;

            double ex = 0, ey = 0, ez = 0, bx = 0, by = 0, bz = 0;
            if (want)
            {
                // Camera.Update copies the eye (world, dimension-adjusted) into CameraEyePos before building the
                // origin matrix; the chunk shaders' worldPos is relative to EntityPlayer.CameraPos. Exact with roll.
                Vec3d o = player.Entity?.CameraPos;
                Vec3d e = cam.CameraEyePos;
                want = o != null && e != null;
                if (want)
                {
                    ex = e.X - o.X; ey = e.Y - o.Y; ez = e.Z - o.Z;
                    bx = reqX - o.X; by = reqY - o.Y; bz = reqZ - o.Z;
                    want = !double.IsNaN(ex + ey + ez + bx + by + bz) && ex * ex + ey * ey + ez * ez < 1e4;
                }
            }
            if (!want)
            {
                strength = 0;
                shape = default;
                return;
            }

            double h = dt > 0 && !float.IsNaN(dt) ? dt : 0;
            strength = Math.Min(1, strength + h / FadeInTime);
            if (strength <= 0) strength = 1e-3;
            shape = CutawayMath.Build(ex, ey, ez, bx, by, bz, cfg.CameraSeeThroughRadius, strength);
        }

        /// <summary>World leave: the cut off.</summary>
        public void Shutdown()
        {
            requested = false;
            strength = 0;
            shape = default;
        }

        public void Dispose()
        {
            Shutdown();
        }
    }
}
