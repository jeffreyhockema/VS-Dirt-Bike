using System;
using HarmonyLib;
using Vintagestory.API.Client;
using VanillaCamera = Vintagestory.Client.NoObf.Camera;

namespace DirtBike
{
    /// <summary>
    /// Lets the riding camera see through blocks. Vanilla's third-person camera runs
    /// Camera.LimitThirdPersonCameraToWalls every frame (three rays from the orbit centre to the eye): it pulls the
    /// eye in front of the first block it hits and pops the view to first person when that block is closer than
    /// 0.35. While <see cref="Suppress"/> is set (only while the chase camera drives the view and the
    /// CameraCollision setting asks for it), the prefix reports "nothing in the way" and leaves the eye where the
    /// chase camera put it. That skips vanilla's three raycasts, so it is cheaper than the normal camera, not dearer.
    /// </summary>
    public static class CameraWallPatch
    {
        const string HarmonyId = "dirtbike.camerawalls";
        static Harmony harmony;

        /// <summary>True once the patch is applied. If it could not be (game update), the camera falls back to
        /// its 2.1.2 behaviour of working around vanilla's wall limiter.</summary>
        public static bool Active { get; private set; }

        /// <summary>Set per frame by BikeChaseCamera; vanilla's wall limiter is skipped while true.</summary>
        public static bool Suppress;

        public static void Apply(ICoreClientAPI capi)
        {
            if (Active) return;
            try
            {
                var target = AccessTools.Method(typeof(VanillaCamera), "LimitThirdPersonCameraToWalls");
                if (target == null) { capi.Logger.Warning("[dirtbike] Camera.LimitThirdPersonCameraToWalls not found; the riding camera keeps vanilla wall collision."); return; }
                harmony = new Harmony(HarmonyId);
                harmony.Patch(target, prefix: new HarmonyMethod(typeof(CameraWallPatch), nameof(Prefix)));
                Active = true;
            }
            catch (Exception e)
            {
                capi.Logger.Warning("[dirtbike] Could not patch the camera wall limiter ({0}); the riding camera keeps vanilla wall collision.", e.Message);
                Active = false;
            }
        }

        public static void Remove()
        {
            Suppress = false;
            if (harmony == null) return;
            try { harmony.UnpatchAll(HarmonyId); } catch { }
            harmony = null;
            Active = false;
        }

        // bool LimitThirdPersonCameraToWalls(AABBIntersectionTest, double yaw, Vec3d eye, Vec3d target, FloatRef dist)
        static bool Prefix(ref bool __result)
        {
            if (!Suppress) return true;
            __result = true;   // "the camera fits": no pop to first person, eye and distance unchanged
            return false;
        }
    }
}
