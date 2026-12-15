using System;
using Vintagestory.API.Client;
using Vintagestory.API.Config;

namespace DirtBike
{
    /// <summary>Small speedometer shown at the bottom of the screen while you ride.</summary>
    public class HudBikeSpeed : HudElement
    {
        int shownSpeed = -1;
        bool shownBoost;

        public HudBikeSpeed(ICoreClientAPI capi) : base(capi)
        {
            ElementBounds dialogBounds = ElementBounds.Fixed(EnumDialogArea.CenterBottom, 0, -95, 220, 34);
            ElementBounds textBounds = ElementBounds.Fixed(0, 4, 220, 30);
            CairoFont font = CairoFont.WhiteMediumText().WithOrientation(EnumTextOrientation.Center);

            SingleComposer = capi.Gui.CreateCompo("dirtbike-speedometer", dialogBounds)
                .AddDynamicText("", font, textBounds, "speed")
                .Compose();
        }

        public void SetSpeed(double blocksPerSecond, bool boosting)
        {
            int kmh = (int)Math.Round(Math.Abs(blocksPerSecond) * 3.6);
            if (kmh == shownSpeed && boosting == shownBoost) return;
            shownSpeed = kmh;
            shownBoost = boosting;
            SingleComposer.GetDynamicText("speed").SetNewText(Lang.Get("dirtbike:hud-speed", kmh) + (boosting ? "  »" : ""));
        }

        public override bool Focusable => false;
        public override bool ShouldReceiveKeyboardEvents() => false;
        public override bool ShouldReceiveMouseEvents() => false;
        public override EnumDialogType DialogType => EnumDialogType.HUD;
    }
}
