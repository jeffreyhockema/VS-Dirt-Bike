using System;
using Vintagestory.API.Client;

namespace DirtBike
{
    /// <summary>
    /// Tells client code WHEN in the frame it is running, so that every read of the locally simulated bike
    /// (seat, renderer, camera yaw) uses the snapshot that is in phase with the engine's camera. Client only.
    ///
    /// Frame order in VS 1.22.7 (ClientMain.MainRenderLoop, verified in the decompiled code):
    ///   1. UpdateCameraYawPitch        reads SeatPosition.Yaw (first/third person yaw follows the seat)
    ///   2. TriggerGameTick             entity OnGameTick, game tick listeners (HUD)
    ///   3. Before stage, by RenderOrder:
    ///       -1.0  BikeChaseCamera      latches the pose (same inputs as at 0.4) and sets the vanilla camera's
    ///                                  inputs (seat LocalEyePos, mouse yaw/pitch, distance, FOV) for this frame
    ///        0.0  PlayerCamera        CameraPos = lerp(prevPos, player.Pos, accum*60)  (accum/prevPos from the
    ///                                  previous frame's PhysicsUpdateWatcher call)
    ///        0.0  InterpolatePosition  remote passengers: Pos = SeatPosition
    ///        0.4  entity BeforeRender  DirtBikeRenderer latches the pose here
    ///        0.999 <see cref="EnterMarker"/>   -> InPhysicsWindow = true (also latches, in case the bike was culled)
    ///        1.0  EntityBehaviorPlayerPhysics: while (accum >= 1/60) { player tick (Pos = SeatPosition),
    ///             bike tick, packets }, then PhysicsUpdateWatcher(accum, prevPos) on player AND mount
    ///        1.001 <see cref="ExitMarker"/>    -> InPhysicsWindow = false, AfterPhysicsWindow = true
    ///   4. Shadow, Opaque, OIT, ..., Ortho: draw (entity.Pos and the sim are already one frame AHEAD of the
    ///      camera here, so everything is drawn from the latched pose)
    ///   5. Done stage <see cref="FrameEndMarker"/> -> AfterPhysicsWindow = false
    ///
    /// Reads:  InPhysicsWindow -> committed tick state (what the player tick must copy);
    ///         AfterPhysicsWindow -> the pose latched before the ticks of this frame;
    ///         otherwise (frame start, game tick, Before stage up to 0.4) -> computed live, which at that time
    ///         is exactly what the camera of this frame uses.
    /// </summary>
    public static class BikeRenderClock
    {
        public static bool InPhysicsWindow;
        public static bool AfterPhysicsWindow;
        /// <summary>Frame counter, advanced at the end of every frame (Done stage). Latches are only valid within their frame.</summary>
        public static long Frame;

        public static void ResetState()
        {
            InPhysicsWindow = false;
            AfterPhysicsWindow = false;
        }

        public sealed class EnterMarker : IRenderer
        {
            readonly ICoreClientAPI capi;
            public EnterMarker(ICoreClientAPI capi) { this.capi = capi; }
            public double RenderOrder => 0.999;
            public int RenderRange => 9999;
            public void OnRenderFrame(float deltaTime, EnumRenderStage stage)
            {
                // Latch first (it must see the state before this frame's ticks), then open the window. The
                // renderer's BeforeRender (0.4) normally latched already with identical inputs; this covers a
                // frustum-culled bike (BeforeRender is skipped then, but the seat is still read at Opaque time).
                (capi.World?.Player?.Entity?.MountedOn?.Entity as EntityDirtBike)?.LatchRenderPose();
                InPhysicsWindow = true;
                AfterPhysicsWindow = false;
            }
            public void Dispose() { }
        }

        public sealed class ExitMarker : IRenderer
        {
            public double RenderOrder => 1.001;
            public int RenderRange => 9999;
            public void OnRenderFrame(float deltaTime, EnumRenderStage stage)
            {
                InPhysicsWindow = false;
                AfterPhysicsWindow = true;
            }
            public void Dispose() { }
        }

        public sealed class FrameEndMarker : IRenderer
        {
            public double RenderOrder => 10;
            public int RenderRange => 9999;
            public void OnRenderFrame(float deltaTime, EnumRenderStage stage)
            {
                InPhysicsWindow = false;
                AfterPhysicsWindow = false;
                Frame++;
            }
            public void Dispose() { }
        }
    }
}
