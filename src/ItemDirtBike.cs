using Vintagestory.API.Client;
using Vintagestory.API.Common;
using Vintagestory.API.Common.Entities;
using Vintagestory.API.Config;
using Vintagestory.API.MathTools;
using Vintagestory.API.Server;
using Vintagestory.API.Util;

namespace DirtBike
{
    /// <summary>A vehicle (dirt bike, enduro, ATV) in item form. Right click a block to roll it out, facing the way you look.</summary>
    public class ItemDirtBike : Item
    {
        public override void OnHeldInteractStart(ItemSlot slot, EntityAgent byEntity, BlockSelection blockSel, EntitySelection entitySel, bool firstEvent, ref EnumHandHandling handHandling)
        {
            if (blockSel == null || !(byEntity is EntityPlayer eplr))
            {
                base.OnHeldInteractStart(slot, byEntity, blockSel, entitySel, firstEvent, ref handHandling);
                return;
            }

            IPlayer player = byEntity.World.PlayerByUid(eplr.PlayerUID);
            if (!byEntity.World.Claims.TryAccess(player, blockSel.Position, EnumBlockAccessFlags.BuildOrBreak))
            {
                if (api.Side == EnumAppSide.Server) (player as IServerPlayer)?.SendIngameError("noaccess", Lang.Get("dirtbike:place-claimed"));
                return;
            }

            handHandling = EnumHandHandling.PreventDefaultAction;
            if (api.Side != EnumAppSide.Server) return;

            // the entity has the item's code (dirtbike-red, enduro-blue, atv-green ...)
            AssetLocation entityCode = new AssetLocation(Code.Domain, Code.Path);
            EntityProperties type = byEntity.World.GetEntityType(entityCode);
            if (type == null)
            {
                byEntity.World.Logger.Error("[dirtbike] No such entity: {0}", entityCode);
                return;
            }

            Entity bike = byEntity.World.ClassRegistry.CreateEntity(type);
            if (bike == null) return;

            int ox = blockSel.DidOffset ? 0 : blockSel.Face.Normali.X;
            int oy = blockSel.DidOffset ? 0 : blockSel.Face.Normali.Y;
            int oz = blockSel.DidOffset ? 0 : blockSel.Face.Normali.Z;
            var at = new Vec3d(blockSel.Position.X + ox + 0.5, blockSel.Position.Y + oy, blockSel.Position.Z + oz + 0.5);
            // free space: the spot itself, else one block up (a wall face, foliage), else refuse and keep the item
            IBlockAccessor ba = byEntity.World.BlockAccessor;
            Cuboidf box = bike.CollisionBox;
            if (box != null && byEntity.World.CollisionTester.IsColliding(ba, box, at, false))
            {
                at.Y += 1;
                if (byEntity.World.CollisionTester.IsColliding(ba, box, at, false))
                {
                    (player as IServerPlayer)?.SendIngameError("nospace", Lang.Get("dirtbike:place-nospace"));
                    return;
                }
            }
            bike.Pos.SetPos(at.X, at.Y, at.Z);
            bike.Pos.Yaw = byEntity.Pos.Yaw;
            bike.PositionBeforeFalling.Set(bike.Pos.X, bike.Pos.Y, bike.Pos.Z);
            byEntity.World.SpawnEntity(bike);

            if (player?.WorldData.CurrentGameMode != EnumGameMode.Creative)
            {
                slot.TakeOut(1);
                slot.MarkDirty();
            }
        }

        public override WorldInteraction[] GetHeldInteractionHelp(ItemSlot inSlot)
        {
            return new WorldInteraction[]
            {
                new WorldInteraction { ActionLangCode = "heldhelp-place", MouseButton = EnumMouseButton.Right }
            }.Append(base.GetHeldInteractionHelp(inSlot));
        }
    }
}
