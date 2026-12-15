using System;
using System.Collections.Generic;
using System.IO;
using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.Config;
using Vintagestory.API.Server;

namespace DirtBike
{
    public class DirtBikeModSystem : ModSystem
    {
        public const string ConfigFile = "dirtbike.json";
        public const string ChannelName = "dirtbike";

        DirtBikeConfig config = new DirtBikeConfig();

        /// <summary>Active config for this side. On clients it is replaced by the server's copy on join.</summary>
        public DirtBikeConfig Config
        {
            get => config;
            private set { config = value ?? new DirtBikeConfig(); config.SanitizePresentation(); ConfigRevision++; }
        }

        /// <summary>Changes whenever <see cref="Config"/> is replaced (physics hosts re-read their SimTuning then).</summary>
        public int ConfigRevision { get; private set; }

        /// <summary>Diagnostics (test hook): dismount requests honoured / refused by the server checks.</summary>
        public int DismountsAccepted, DismountsRejected;
        readonly Dictionary<string, long> dismountLast = new Dictionary<string, long>();
        IServerNetworkChannel serverChannel;
        ICoreServerAPI sapiRef;

        public override void Start(ICoreAPI api)
        {
            api.RegisterEntity("EntityDirtBike", typeof(EntityDirtBike));
            api.RegisterEntityBehaviorClass("dirtbikephysics", typeof(EntityBehaviorDirtBikePhysics));
            api.RegisterItemClass("ItemDirtBike", typeof(ItemDirtBike));
            api.RegisterMountable(DirtBikeSeat.MountableClassName, DirtBikeSeat.ResolveMountable);

            // same types in the same order on both sides
            api.Network.RegisterChannel(ChannelName)
                .RegisterMessageType<DirtBikeConfig>()
                .RegisterMessageType<ObstacleBreakMsg>()
                .RegisterMessageType<DismountRequestMsg>();
        }

        /// <summary>Server: tells the rider's client about the blocks its bike just broke (it plays the sound / debris itself).</summary>
        public void SendBreaks(IServerPlayer rider, ObstacleBreakMsg msg)
        {
            if (rider == null || serverChannel == null || rider.ConnectionState != EnumClientState.Playing) return;
            serverChannel.SendPacket(msg, rider);
        }

        /// <summary>Rider client: the bike is under water, ask the server to unmount everyone.</summary>
        public void SendDismountRequest(long bikeId)
        {
            var ch = capi?.Network.GetChannel(ChannelName);
            if (ch != null && ch.Connected) ch.SendPacket(new DismountRequestMsg { BikeId = bikeId });
        }

        void OnDismountRequest(IServerPlayer from, DismountRequestMsg msg)
        {
            // only the DRIVER of that bike can ask for it, only while the bike really is in deep water (checked on the
            // server from the fluid column, not taken from the client), and not more than about once a second
            if (TryAcceptDismount(from?.Entity, from?.PlayerUID, from?.PlayerName, msg.BikeId)) { DismountsAccepted++; sapiRef.World.GetEntityById(msg.BikeId).GetBehavior<EntityBehaviorDirtBikePhysics>().UnmountAll(); }
            else DismountsRejected++;
        }

        bool TryAcceptDismount(EntityAgent sender, string uid, string name, long bikeId)
        {
            var bike = sapiRef?.World.GetEntityById(bikeId) as EntityDirtBike;
            var phys = bike?.GetBehavior<EntityBehaviorDirtBikePhysics>();
            var seat = sender?.MountedOn;
            if (phys == null || seat == null || seat.Entity != bike || !seat.CanControl) return false;
            long now = Environment.TickCount64;
            if (dismountLast.TryGetValue(uid ?? "", out long last) && now - last < 1000) return false;
            dismountLast[uid ?? ""] = now;
            if (!bike.ProbeDeepWaterForRequest())
            {
                sapiRef.Logger.Debug("[dirtbike] Ignored a dismount request from {0}: the bike is not in deep water.", name);
                return false;
            }
            return true;
        }

        public override void StartServerSide(ICoreServerAPI api)
        {
            DirtBikeConfig cfg;
            bool writable = true;
            try
            {
                cfg = api.LoadModConfig<DirtBikeConfig>(ConfigFile);
                if (cfg == null) cfg = new DirtBikeConfig { ConfigVersion = DirtBikeConfig.CurrentVersion };
                else if (cfg.Migrate()) api.Logger.Notification("[dirtbike] Upgraded ModConfig/{0} to config version {1} (changed values were kept).", ConfigFile, DirtBikeConfig.CurrentVersion);
            }
            catch (Exception e)
            {
                // a typo must not cost the admin the tuned file: keep it (and a copy), run on defaults, never write over it
                writable = false;
                string path = Path.Combine(GamePaths.ModConfig, ConfigFile);
                string note;
                try { File.Copy(path, path + ".bak", true); note = "a copy was saved as " + ConfigFile + ".bak"; }
                catch (Exception e2) { note = "the backup copy failed (" + e2.Message + ")"; }
                api.Logger.Error("[dirtbike] ModConfig/{0} is malformed ({1}). Running on DEFAULT values; the file is left untouched ({2}). Fix the file and restart.", ConfigFile, e.Message, note);
                cfg = new DirtBikeConfig { ConfigVersion = DirtBikeConfig.CurrentVersion };
            }
            Config = cfg;
            // Writes the file on first run and adds any new fields after an update
            if (writable)
            {
                try { api.StoreModConfig(Config, ConfigFile); }
                catch (Exception e) { api.Logger.Warning("[dirtbike] Could not write ModConfig/{0}: {1}", ConfigFile, e.Message); }
            }

            sapiRef = api;
            serverChannel = api.Network.GetChannel(ChannelName);
            serverChannel.SetMessageHandler<DismountRequestMsg>(OnDismountRequest);
            api.Event.PlayerJoin += player => serverChannel.SendPacket(Config, player);
        }

        ICoreClientAPI capi;
        HudBikeSpeed speedometer;
        BikeRenderClock.EnterMarker enterMarker;
        BikeRenderClock.ExitMarker exitMarker;
        BikeRenderClock.FrameEndMarker frameEndMarker;
        BikeChaseCamera chaseCamera;
        OcclusionCutaway cutaway;

        public override void StartClientSide(ICoreClientAPI api)
        {
            capi = api;
            api.RegisterEntityRendererClass("DirtBikeRenderer", typeof(DirtBikeRenderer));
            LoadClientConfig(api);
            api.Network.GetChannel(ChannelName).SetMessageHandler<DirtBikeConfig>(OnServerConfig);
            api.Network.GetChannel(ChannelName).SetMessageHandler<ObstacleBreakMsg>(OnObstacleBreaks);

            // Markers around the engine's player physics tick loop (Before stage, RenderOrder 1.0), see BikeRenderClock
            BikeRenderClock.ResetState();
            enterMarker = new BikeRenderClock.EnterMarker(api);
            exitMarker = new BikeRenderClock.ExitMarker();
            frameEndMarker = new BikeRenderClock.FrameEndMarker();
            api.Event.RegisterRenderer(enterMarker, EnumRenderStage.Before, "dirtbike-physwindow-enter");
            api.Event.RegisterRenderer(exitMarker, EnumRenderStage.Before, "dirtbike-physwindow-exit");
            api.Event.RegisterRenderer(frameEndMarker, EnumRenderStage.Done, "dirtbike-frameend");

            // Riding camera: Before stage, order -1.0 (ahead of the vanilla camera at 0.0), see BikeChaseCamera
            CameraWallPatch.Apply(api);
            chaseCamera = new BikeChaseCamera(api, this);
            api.Event.RegisterRenderer(chaseCamera, EnumRenderStage.Before, "dirtbike-chasecam");
            // See-through riding camera: chunk-shader cut-away (hooks the shader load; the world-join shader reload
            // runs right after StartClientSide), uniforms from a Before-stage renderer at 0.1, see OcclusionCutaway
            OcclusionCutaway.Apply(api);
            cutaway = new OcclusionCutaway(api, this);
            api.Event.RegisterRenderer(cutaway, EnumRenderStage.Before, "dirtbike-cutaway");
            api.Event.LeaveWorld += OnLeaveWorld;

            api.Event.RegisterGameTickListener(UpdateSpeedometer, 50);
        }

        // ---- client-local presentation settings (ModConfig/dirtbike-client.json)
        DirtBikeClientConfig clientCfg;

        void LoadClientConfig(ICoreClientAPI api)
        {
            try
            {
                clientCfg = api.LoadModConfig<DirtBikeClientConfig>(DirtBikeClientConfig.FileName);
            }
            catch (Exception e)
            {
                // leave a malformed file alone; this session just uses the server's values
                api.Logger.Error("[dirtbike] ModConfig/{0} is malformed ({1}); using the server's presentation values this session. The file was not changed.", DirtBikeClientConfig.FileName, e.Message);
                clientCfg = null;
                clientCfgBroken = true;
                return;
            }
            if (clientCfg != null)
            {
                if (clientCfg.Migrate()) StoreClientConfig(api);
                return;
            }
            // First run. Single player: carry over the keys tuned in dirtbike.json. Otherwise the server's values
            // seed the file when they arrive (OnServerConfig).
            try
            {
                var legacy = api.LoadModConfig<DirtBikeConfig>(ConfigFile);
                if (legacy != null)
                {
                    legacy.Migrate();
                    clientCfg = DirtBikeClientConfig.From(legacy);
                    StoreClientConfig(api);
                }
            }
            catch (Exception e) { api.Logger.Debug("[dirtbike] No usable {0} to seed {1} from: {2}", ConfigFile, DirtBikeClientConfig.FileName, e.Message); }
        }

        bool clientCfgBroken;

        void StoreClientConfig(ICoreClientAPI api)
        {
            try { api.StoreModConfig(clientCfg, DirtBikeClientConfig.FileName); }
            catch (Exception e) { api.Logger.Warning("[dirtbike] Could not write ModConfig/{0}: {1}", DirtBikeClientConfig.FileName, e.Message); }
        }

        void OnServerConfig(DirtBikeConfig server)
        {
            if (server == null) return;
            if (clientCfg == null && !clientCfgBroken)
            {
                clientCfg = DirtBikeClientConfig.From(server); // first run: start from what the server hands out
                StoreClientConfig(capi);
            }
            clientCfg?.ApplyTo(server);
            Config = server;
        }

        void OnObstacleBreaks(ObstacleBreakMsg msg)
        {
            // only the rider's client receives these; the bike may have despawned meanwhile
            (capi?.World.GetEntityById(msg.BikeId) as EntityDirtBike)?.Effects?.OnBreaks(msg);
        }

        void UpdateSpeedometer(float dt)
        {
            IMountableSeat seat = capi.World?.Player?.Entity?.MountedOn;
            bool riding = Config.ShowSpeedometer && seat != null && seat.CanControl && seat.Entity is EntityDirtBike;
            if (riding)
            {
                var phys = ((EntityDirtBike)seat.Entity).Physics;
                if (phys == null) return;
                speedometer ??= new HudBikeSpeed(capi);
                if (!speedometer.IsOpened()) speedometer.TryOpen();
                speedometer.SetSpeed(phys.Speed, phys.Boosting);
            }
            else if (speedometer != null && speedometer.IsOpened())
            {
                speedometer.TryClose();
            }
        }

        void OnLeaveWorld()
        {
            // gives back the camera mode, FOV and zoom before the world goes away
            chaseCamera?.Shutdown();
            cutaway?.Shutdown();
        }

        public override void Dispose()
        {
            if (capi != null)
            {
                if (chaseCamera != null)
                {
                    capi.Event.UnregisterRenderer(chaseCamera, EnumRenderStage.Before);
                    chaseCamera.Dispose();
                    chaseCamera = null;
                }
                CameraWallPatch.Remove();
                if (cutaway != null)
                {
                    capi.Event.UnregisterRenderer(cutaway, EnumRenderStage.Before);
                    cutaway.Dispose();
                    cutaway = null;
                }
                OcclusionCutaway.Remove();
                capi.Event.LeaveWorld -= OnLeaveWorld;
                if (enterMarker != null) capi.Event.UnregisterRenderer(enterMarker, EnumRenderStage.Before);
                if (exitMarker != null) capi.Event.UnregisterRenderer(exitMarker, EnumRenderStage.Before);
                if (frameEndMarker != null) capi.Event.UnregisterRenderer(frameEndMarker, EnumRenderStage.Done);
                enterMarker = null; exitMarker = null; frameEndMarker = null;
                BikeRenderClock.ResetState();
            }
            speedometer?.Dispose();
            speedometer = null;
            SurfaceMaterials.Reset();
            ObstacleClassifier.Reset();
            sapiRef = null;
            base.Dispose();
        }
    }
}
