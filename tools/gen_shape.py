"""
Generates the vehicle entity shapes (Vintage Story shape JSON): the dirt bike, the enduro and the ATV.

Coordinates are in model pixels (16 px = 1 block). The shape is centered on
x=8, z=8 (the entity origin). The vehicle FRONT points toward -X, up is +Y,
the vehicle's LEFT side is +Z (that is how Vintage Story maps entity yaw onto
model space). Wheel bottoms sit at y = 0.

The wheel positions must match the physics (SimTuning.WheelFront / WheelRear in blocks, set per vehicle in
assets/dirtbike/entities/*.json): an axle at model x = 8 - 16 * WheelFront is WheelFront blocks ahead of the centre.

Run:  python tools/gen_shape.py
"""
import json
import math
import os

SHAPES = os.path.join(os.path.dirname(__file__), "..", "assets", "dirtbike", "shapes", "entity")

# ---------------------------------------------------------------- helpers

FACES = ["north", "east", "south", "west", "up", "down"]

# Model transform applied to everything built with tf=True: x' = XS * x + XO, y' = y + YO.
# The enduro is the dirt bike stretched to its longer wheelbase and lifted onto bigger wheels.
XF = [1.0, 0.0, 0.0]


def TX(x):
    return XF[0] * x + XF[1]


def TY(y):
    return y + XF[2]


def face_dims(face, size):
    dx, dy, dz = size
    if face in ("north", "south"):
        return dx, dy
    if face in ("east", "west"):
        return dz, dy
    return dx, dz


class El:
    def __init__(self, name, frm, to, tex=None, origin=None, rot=(0, 0, 0), faces=None,
                 face_tex=None, full_uv=None, glow=0, tf=True):
        frm, to = list(frm), list(to)
        origin = list(origin) if origin else [(a + b) / 2 for a, b in zip(frm, to)]
        if tf and XF != [1.0, 0.0, 0.0]:
            # axis-aligned extent: scale x, shift y (rotated boxes keep their size along x, only their place moves)
            cx = (frm[0] + to[0]) / 2
            half = (to[0] - frm[0]) / 2
            if rot == (0, 0, 0):
                half *= XF[0]
            frm[0], to[0] = TX(cx) - half, TX(cx) + half
            frm[1], to[1] = TY(frm[1]), TY(to[1])
            origin = [TX(origin[0]), TY(origin[1]), origin[2]]
        self.name = name
        self.frm = frm
        self.to = to
        self.tex = tex
        self.origin = origin
        self.rot = rot
        self.faces = faces if faces is not None else FACES
        self.face_tex = face_tex or {}
        self.full_uv = set(full_uv or [])
        self.glow = glow
        self.children = []

    def add(self, *els):
        self.children.extend(els)
        return self

    def to_json(self, parent_from=(0, 0, 0)):
        pf = parent_from
        size = [b - a for a, b in zip(self.frm, self.to)]
        j = {
            "name": self.name,
            "from": [round(self.frm[i] - pf[i], 4) for i in range(3)],
            "to": [round(self.to[i] - pf[i], 4) for i in range(3)],
            "rotationOrigin": [round(self.origin[i] - pf[i], 4) for i in range(3)],
        }
        if self.rot[0]:
            j["rotationX"] = round(self.rot[0], 3)
        if self.rot[1]:
            j["rotationY"] = round(self.rot[1], 3)
        if self.rot[2]:
            j["rotationZ"] = round(self.rot[2], 3)
        faces = {}
        if self.tex is not None or self.face_tex:
            for f in self.faces:
                t = self.face_tex.get(f, self.tex)
                if t is None:
                    continue
                if f in self.full_uv:
                    uv = [0, 0, 16, 16]
                else:
                    w, h = face_dims(f, size)
                    uv = [0, 0, round(max(0.5, min(abs(w), 16)), 3), round(max(0.5, min(abs(h), 16)), 3)]
                fd = {"texture": "#" + t, "uv": uv}
                if self.glow:
                    fd["glow"] = self.glow
                faces[f] = fd
        j["faces"] = faces
        if self.children:
            j["children"] = [c.to_json(self.frm) for c in self.children]
        return j


def bar(name, p1, p2, thick, z1, z2, tex, faces=None, tf=True):
    """A box running from p1 to p2 in the XY (side view) plane."""
    (x1, y1), (x2, y2) = p1, p2
    if tf:
        x1, y1, x2, y2 = TX(x1), TY(y1), TX(x2), TY(y2)
    length = math.hypot(x2 - x1, y2 - y1)
    ang = math.degrees(math.atan2(y2 - y1, x2 - x1))
    return El(name, (x1, y1 - thick / 2, z1), (x1 + length, y1 + thick / 2, z2), tex,
              origin=(x1, y1, (z1 + z2) / 2), rot=(0, 0, ang), faces=faces, tf=False)


def disc(prefix, cx, cy, r, z1, z2, tex, n=6, faces=("north", "south", "east", "west"), zstep=0.012):
    """Polygonal disc made from n rectangles rotated around the axle (gives a 2n-gon). Never transformed."""
    half_h = r * math.tan(math.pi / (2 * n))
    els = []
    for k in range(n):
        dz = zstep * k
        els.append(El(f"{prefix}{k}", (cx - r, cy - half_h, z1 + dz), (cx + r, cy + half_h, z2 - dz), tex,
                      origin=(cx, cy, (z1 + z2) / 2), rot=(0, 0, 180.0 * k / n), faces=list(faces), tf=False))
    return els


def wheel_parts(name, cx, cy, tire_r, tire_z1, tire_z2, zc=8.0):
    """Tyre, rim, spokes and hub of one wheel (no group element)."""
    parts = []
    parts += disc(name + "Tire", cx, cy, tire_r, tire_z1, tire_z2, "tread", faces=("east", "west"), zstep=0.0)
    parts += disc(name + "TireSide", cx, cy, tire_r - 0.05, tire_z1 + 0.02, tire_z2 - 0.02, "tireside",
                  faces=("north", "south"))
    rim_r = tire_r * 0.74
    parts += disc(name + "Rim", cx, cy, rim_r, tire_z1 - 0.08, tire_z2 + 0.08, "metal", n=6, faces=("north", "south"))
    # spokes, three bars that make the spin visible
    for k in range(3):
        parts.append(El(f"{name}Spoke{k}", (cx - rim_r * 0.96, cy - 0.3, tire_z1 - 0.18 - 0.01 * k),
                        (cx + rim_r * 0.96, cy + 0.3, tire_z2 + 0.18 + 0.01 * k), "darkmetal",
                        origin=(cx, cy, zc), rot=(0, 0, 60 * k + 15), faces=["north", "south"], tf=False))
    hub = min(1.1, tire_r * 0.25)
    parts.append(El(name + "Hub", (cx - hub, cy - hub, tire_z1 - 0.6), (cx + hub, cy + hub, tire_z2 + 0.6), "metal",
                    origin=(cx, cy, zc), rot=(0, 0, 45), tf=False))
    return parts


def wheel(name, cx, cy, tire_r, tire_z1, tire_z2, extra=None, zc=8.0):
    """A wheel group spinning about its axle (cx, cy), along z. Center and radius are final (not transformed)."""
    w = El(name, (cx, cy, zc), (cx, cy, zc), None, origin=(cx, cy, zc), tf=False)
    w.add(*wheel_parts(name, cx, cy, tire_r, tire_z1, tire_z2, zc))
    if extra:
        w.add(*extra)
    return w


def anim(name, code, frames, keyframes):
    return {
        "name": name,
        "code": code,
        "quantityframes": frames,
        "onActivityStopped": "Stop",
        "onAnimationEnd": "Repeat",
        "keyframes": keyframes,
    }


def spin(code, name, elements):
    """36 frames: frame f <-> f * (360/35) degrees. Driven manually from code (animationSpeed 0)."""
    return anim(name, code, 36, [
        {"frame": 0, "elements": {e: {"rotationX": 0, "rotationY": 0, "rotationZ": 0} for e in elements}},
        {"frame": 35, "elements": {e: {"rotationX": 0, "rotationY": 0, "rotationZ": 360} for e in elements}},
    ])


def steer(elements, lock=28):
    """21 frames: frame 0 = full right lock (-lock deg), frame 20 = full left lock (+lock deg)."""
    return anim("Steer", "steer", 21, [
        {"frame": 0, "elements": {e: {"rotationX": 0, "rotationY": -lock, "rotationZ": 0} for e in elements}},
        {"frame": 20, "elements": {e: {"rotationX": 0, "rotationY": lock, "rotationZ": 0} for e in elements}},
    ])


TEXTURES = {
    "plastic": "dirtbike:entity/dirtbike/plastic-red",
    "plate": "dirtbike:entity/dirtbike/plate",
    "frame": "dirtbike:entity/dirtbike/frame",
    "metal": "dirtbike:entity/dirtbike/metal",
    "darkmetal": "dirtbike:entity/dirtbike/darkmetal",
    "engine": "dirtbike:entity/dirtbike/engine",
    "tread": "dirtbike:entity/dirtbike/tread",
    "tireside": "dirtbike:entity/dirtbike/tireside",
    "seat": "dirtbike:entity/dirtbike/seat",
    "spring": "dirtbike:entity/dirtbike/spring",
    "chain": "dirtbike:entity/dirtbike/chain",
    "fork": "dirtbike:entity/dirtbike/fork",
    "headlight": "dirtbike:entity/dirtbike/headlight",
    "taillight": "dirtbike:entity/dirtbike/taillight",
}


def write(fname, roots, animations, textures=TEXTURES):
    shape = {
        "editor": {"allAngles": True, "entityTextureMode": False},
        "textureWidth": 16,
        "textureHeight": 16,
        "textures": textures,
        "elements": [r.to_json() for r in roots],
        "animations": animations,
    }
    os.makedirs(SHAPES, exist_ok=True)
    out = os.path.join(SHAPES, fname)
    with open(out, "w", encoding="utf-8") as f:
        json.dump(shape, f, indent="\t")

    def count(els):
        return sum(1 + count(e.children) for e in els)

    print("wrote", os.path.abspath(out), "elements:", count(roots))


# ------------------------------------------------------------------ two-wheelers

def bike(front_axle, rear_axle, tire_r, enduro=False):
    """The dirt bike model. For the enduro, XF stretches it onto its wheelbase; the enduro adds its touring parts."""
    roots = []

    # ---- rear wheel (with sprocket)
    ra = (TX(rear_axle[0]), TY(rear_axle[1]))
    fa = (TX(front_axle[0]), TY(front_axle[1]))
    rear_wheel = wheel("WheelRear", ra[0], tire_r, tire_r, 6.6, 9.4,
                       extra=disc("Sprocket", ra[0], tire_r, 2.9, 9.5, 9.8, "darkmetal", n=4,
                                  faces=("north", "south", "east", "west")))
    roots.append(rear_wheel)

    # ---- frame
    frame = El("Frame", (8, 0, 8), (8, 0, 8), None, origin=(8, 0, 8), tf=False)
    frame.add(
        bar("FrameSpine", (1.0, 15.4), (11.5, 13.0), 1.5, 7.2, 8.8, "frame"),
        bar("FrameDown", (1.0, 14.6), (4.6, 4.2), 1.5, 7.2, 8.8, "frame"),
        bar("FrameRear", (11.5, 4.0), (11.5, 13.2), 1.5, 7.0, 9.0, "frame"),
        bar("SubframeL", (11.5, 12.6), (21.0, 14.2), 0.9, 6.3, 7.1, "frame"),
        bar("SubframeR", (11.5, 12.6), (21.0, 14.2), 0.9, 8.9, 9.7, "frame"),
        El("SkidPlate", (3.4, 3.0, 5.4), (11.6, 3.9, 10.6), "metal"),
        El("Engine", (4.0, 3.8, 5.6), (11.5, 10.0, 10.4), "engine"),
        El("EngineCoverL", (6.0, 4.6, 10.4), (10.0, 8.6, 10.9), "metal", rot=(0, 0, 0)),
        El("Cylinder", (4.6, 9.4, 6.0), (8.6, 13.0, 10.0), "engine", origin=(6.6, 9.4, 8), rot=(0, 0, 12)),
        El("CylinderHead", (4.9, 12.6, 6.3), (8.3, 13.6, 9.7), "darkmetal", origin=(6.6, 9.4, 8), rot=(0, 0, 12)),
        bar("SwingarmL", (11.5, 7.2), rear_axle, 1.4, 5.0, 6.2, "metal"),
        bar("SwingarmR", (11.5, 7.2), rear_axle, 1.4, 9.8, 11.0, "metal"),
        bar("Shock", (12.6, 7.4), (14.2, 13.0), 1.7, 7.15, 8.85, "spring"),
        bar("Chain", (11.6, 6.9), (rear_axle[0], 6.0), 1.6, 9.5, 9.85, "chain"),
        El("Footpegs", (10.4, 5.0, 2.8), (12.2, 5.7, 13.2), "darkmetal"),
        # exhaust on the right side (-Z)
        bar("ExhaustHeader", (5.0, 10.6), (9.6, 12.7), 1.0, 4.3, 5.3, "metal"),
        bar("Muffler", (9.4, 12.6), (21.4, 14.1), 2.2, 3.3, 5.5, "metal"),
        bar("MufflerTip", (21.2, 14.1), (22.8, 14.3), 1.2, 3.8, 5.0, "darkmetal"),
        # bodywork
        El("Tank", (2.2, 12.0, 5.3), (10.6, 15.6, 10.7), "plastic"),
        El("ShroudL", (1.6, 9.4, 10.6), (6.8, 15.2, 11.5), "plastic", origin=(4, 12, 11), rot=(0, 0, 10)),
        El("ShroudR", (1.6, 9.4, 4.5), (6.8, 15.2, 5.4), "plastic", origin=(4, 12, 5), rot=(0, 0, 10)),
        El("Seat", (7.0, 14.6, 6.0), (21.6, 16.2, 10.0), "seat"),
        El("SidePanel", (12.6, 10.6, 5.2), (18.6, 14.8, 10.8), "plastic",
           face_tex={"north": "plate", "south": "plate"}, full_uv=["north", "south"]),
        bar("RearFender", (17.6, 14.6), (29.0, 16.4), 1.0, 6.2, 9.8, "plastic"),
        El("TailLight", (27.9, 15.4, 7.3), (28.9, 16.2, 8.7), "taillight", origin=(28.4, 15.8, 8), rot=(0, 0, 9), glow=80),
    )
    if enduro:
        # touring parts, in final (enduro) coordinates
        frame.add(
            # big tank over the stock one, with knee pads
            El("TankBig", (0.6, 13.0, 4.4), (11.2, 18.0, 11.6), "plastic", tf=False),
            El("TankCap", (4.6, 18.0, 7.2), (6.2, 18.4, 8.8), "darkmetal", tf=False),
            # crash bars around the engine
            bar("CrashBarL", (2.6, 15.6), (1.2, 6.6), 0.8, 11.6, 12.4, "darkmetal", tf=False),
            bar("CrashBarR", (2.6, 15.6), (1.2, 6.6), 0.8, 3.6, 4.4, "darkmetal", tf=False),
            bar("CrashBarLowL", (1.2, 6.6), (8.0, 5.2), 0.8, 11.6, 12.4, "darkmetal", tf=False),
            bar("CrashBarLowR", (1.2, 6.6), (8.0, 5.2), 0.8, 3.6, 4.4, "darkmetal", tf=False),
            # bash plate
            El("BashPlate", (1.6, 3.4, 5.0), (13.0, 4.4, 11.0), "metal", tf=False),
            # rear rack and panniers (the seat bags of an adventure bike)
            El("Rack", (20.0, 17.6, 5.6), (28.0, 18.2, 10.4), "darkmetal", tf=False),
            El("TopBox", (21.2, 18.2, 5.4), (27.6, 22.4, 10.6), "seat", tf=False),
            El("PannierL", (18.4, 10.4, 11.0), (27.2, 17.2, 14.2), "seat", tf=False),
            El("PannierR", (18.4, 10.4, 1.8), (27.2, 17.2, 5.0), "seat", tf=False),
            El("PannierLidL", (18.2, 16.8, 10.8), (27.4, 17.6, 14.4), "plastic", tf=False),
            El("PannierLidR", (18.2, 16.8, 1.6), (27.4, 17.6, 5.2), "plastic", tf=False),
        )
    roots.append(frame)

    # ---- steering assembly (rotates around the steering head)
    head = (TX(1.0), TY(10.0))
    fork = El("Fork", (head[0], head[1], 8), (head[0], head[1], 8), None, origin=(head[0], head[1], 8), tf=False)
    front_wheel = wheel("WheelFront", fa[0], tire_r, tire_r, 6.9, 9.1,
                        extra=disc("BrakeDisc", fa[0], tire_r, 2.7, 9.15, 9.35, "metal", n=4,
                                   faces=("north", "south", "east", "west")))
    fork.add(
        bar("ForkUpperR", (1.0, 17.0), (-2.0, 10.8), 1.8, 5.2, 6.6, "darkmetal"),
        bar("ForkUpperL", (1.0, 17.0), (-2.0, 10.8), 1.8, 9.4, 10.8, "darkmetal"),
        bar("ForkLowerR", (-2.0, 10.8), front_axle, 1.3, 5.4, 6.4, "fork"),
        bar("ForkLowerL", (-2.0, 10.8), front_axle, 1.3, 9.6, 10.6, "fork"),
        El("TopClamp", (-0.4, 16.4, 5.0), (2.4, 17.4, 11.0), "darkmetal"),
        El("BarRiser", (0.6, 17.2, 7.0), (2.0, 18.8, 9.0), "darkmetal"),
        El("Handlebar", (1.0, 18.5, 1.0), (1.8, 19.3, 15.0), "metal"),
        El("GripR", (0.8, 18.3, 0.4), (2.0, 19.5, 2.8), "seat"),
        El("GripL", (0.8, 18.3, 13.2), (2.0, 19.5, 15.6), "seat"),
        El("LeverR", (-1.2, 18.6, 2.0), (0.9, 19.0, 3.0), "darkmetal", origin=(0.9, 18.8, 2.5), rot=(0, 15, 0)),
        El("LeverL", (-1.2, 18.6, 13.0), (0.9, 19.0, 14.0), "darkmetal", origin=(0.9, 18.8, 13.5), rot=(0, -15, 0)),
        El("FrontPlate", (-1.7, 11.6, 5.0), (-0.9, 16.4, 11.0), "plastic",
           face_tex={"west": "plate"}, full_uv=["west"], origin=(-1.3, 14.0, 8), rot=(0, 0, -22)).add(
            El("Headlight", (-2.1, 13.0, 7.0), (-1.7, 14.6, 9.0), "headlight", origin=(-1.3, 14.0, 8), rot=(0, 0, -22), glow=160),
        ),
        bar("FrontFender", (-11.0, 13.2), (0.8, 12.0), 0.8, 6.1, 9.9, "plastic"),
        front_wheel,
    )
    if enduro:
        fork.add(
            # rally fairing with twin lights and a tall screen
            El("Fairing", (-3.6, 13.4, 4.4), (-1.4, 19.0, 11.6), "plastic", origin=(-2.5, 16.2, 8), rot=(0, 0, -18), tf=False),
            El("HeadlightL", (-4.2, 14.4, 8.4), (-3.4, 16.2, 10.6), "headlight", origin=(-2.5, 16.2, 8), rot=(0, 0, -18), glow=160, tf=False),
            El("HeadlightR", (-4.2, 14.4, 5.4), (-3.4, 16.2, 7.6), "headlight", origin=(-2.5, 16.2, 8), rot=(0, 0, -18), glow=160, tf=False),
            El("Windscreen", (-2.2, 19.0, 5.0), (-1.6, 24.6, 11.0), "darkmetal", origin=(-1.9, 19.0, 8), rot=(0, 0, -24), tf=False),
            El("HandGuardL", (-1.2, 19.4, 13.6), (1.6, 20.8, 16.4), "plastic", tf=False),
            El("HandGuardR", (-1.2, 19.4, -0.4), (1.6, 20.8, 2.4), "plastic", tf=False),
        )
    roots.append(fork)
    return roots


def build_dirtbike():
    XF[:] = [1.0, 0.0, 0.0]
    roots = bike((-4.5, 5.6), (19.5, 5.6), 5.6)
    write("dirtbike.json", roots, [
        spin("wheelspinfront", "WheelSpinFront", ["WheelFront"]),
        spin("wheelspinrear", "WheelSpinRear", ["WheelRear"]),
        steer(["Fork"]),
    ])


# Enduro: axles 0.92 ahead / 0.86 behind the centre (SimTuning WheelFront / WheelRear in enduro.json), tyre radius
# 0.4 blocks = 6.4 px. The dirt bike's axles (-4.5 / 19.5 px) map onto -6.72 / 21.76 px.
ENDURO_FRONT, ENDURO_REAR, ENDURO_TIRE = 8 - 16 * 0.92, 8 + 16 * 0.86, 6.4


def build_enduro():
    xs = (ENDURO_REAR - ENDURO_FRONT) / (19.5 - (-4.5))
    XF[:] = [xs, ENDURO_FRONT - (-4.5) * xs, ENDURO_TIRE - 5.6]
    roots = bike((-4.5, 5.6), (19.5, 5.6), ENDURO_TIRE, enduro=True)
    XF[:] = [1.0, 0.0, 0.0]
    write("enduro.json", roots, [
        spin("wheelspinfront", "WheelSpinFront", ["WheelFront"]),
        spin("wheelspinrear", "WheelSpinRear", ["WheelRear"]),
        steer(["Fork"]),
    ])


# ------------------------------------------------------------------ ATV

# axles 0.62 ahead / 0.60 behind the centre, tyre radius 0.3 blocks = 4.8 px, wheel centres 7.4 px left / right
ATV_FRONT, ATV_REAR, ATV_TIRE, ATV_TRACK = 8 - 16 * 0.62, 8 + 16 * 0.60, 4.8, 7.4
ATV_TW = 4.2  # tyre width, px


def build_atv():
    XF[:] = [1.0, 0.0, 0.0]
    r = ATV_TIRE
    zl, zr = 8 + ATV_TRACK, 8 - ATV_TRACK
    roots = []

    # ---- rear: solid axle, both wheels spin together
    rear = El("WheelRear", (ATV_REAR, r, 8), (ATV_REAR, r, 8), None, origin=(ATV_REAR, r, 8), tf=False)
    rear.add(*wheel_parts("WheelRL", ATV_REAR, r, r, zl - ATV_TW / 2, zl + ATV_TW / 2))
    rear.add(*wheel_parts("WheelRR", ATV_REAR, r, r, zr - ATV_TW / 2, zr + ATV_TW / 2))
    rear.add(El("RearAxle", (ATV_REAR - 0.6, r - 0.6, zr), (ATV_REAR + 0.6, r + 0.6, zl), "darkmetal", tf=False))
    rear.add(*disc("RearSprocket", ATV_REAR, r, 2.4, 9.6, 10.0, "darkmetal", n=4))
    roots.append(rear)

    # ---- chassis
    body = El("Body", (8, 0, 8), (8, 0, 8), None, origin=(8, 0, 8), tf=False)
    body.add(
        # frame rails and skid plate
        El("FrameRailL", (-5.0, 5.4, 9.6), (21.0, 6.6, 10.6), "frame", tf=False),
        El("FrameRailR", (-5.0, 5.4, 5.4), (21.0, 6.6, 6.4), "frame", tf=False),
        El("SkidPlate", (-3.0, 3.0, 5.0), (13.0, 3.8, 11.0), "metal", tf=False),
        bar("FrameRiserF", (-3.0, 6.0), (0.0, 12.0), 1.2, 7.2, 8.8, "frame", tf=False),
        bar("FrameRiserR", (19.0, 6.0), (16.0, 12.0), 1.2, 7.2, 8.8, "frame", tf=False),
        # engine and exhaust (right side)
        El("Engine", (3.0, 3.8, 5.2), (12.0, 10.4, 10.8), "engine", tf=False),
        El("Cylinder", (3.6, 9.6, 5.8), (7.6, 12.4, 10.2), "engine", origin=(5.6, 9.6, 8), rot=(0, 0, 14), tf=False),
        bar("ExhaustPipe", (6.0, 9.4), (14.0, 9.0), 1.0, 3.4, 4.4, "metal", tf=False),
        bar("Muffler", (13.6, 9.2), (22.6, 9.8), 2.2, 2.6, 4.8, "metal", tf=False),
        El("MufflerTip", (22.4, 8.9, 3.0), (23.6, 10.1, 4.4), "darkmetal", tf=False),
        bar("Chain", (10.6, 6.4), (ATV_REAR, r), 1.2, 9.6, 10.0, "chain", tf=False),
        # front A-arms and shocks to the knuckles
        bar("AArmFLow", (1.0, 5.0), (ATV_FRONT, r), 0.9, 9.0, zl - 2.4, "darkmetal", tf=False),
        bar("AArmFRLow", (1.0, 5.0), (ATV_FRONT, r), 0.9, zr + 2.4, 7.0, "darkmetal", tf=False),
        bar("ShockFL", (ATV_FRONT + 0.6, r + 0.6), (0.6, 11.6), 1.4, zl - 3.4, zl - 2.2, "spring", tf=False),
        bar("ShockFR", (ATV_FRONT + 0.6, r + 0.6), (0.6, 11.6), 1.4, zr + 2.2, zr + 3.4, "spring", tf=False),
        # rear swingarm and mono shock
        bar("SwingarmL", (10.0, 6.4), (ATV_REAR, r), 1.4, 10.4, 11.6, "metal", tf=False),
        bar("SwingarmR", (10.0, 6.4), (ATV_REAR, r), 1.4, 4.4, 5.6, "metal", tf=False),
        bar("RearShock", (13.0, 6.6), (14.6, 12.4), 1.6, 7.2, 8.8, "spring", tf=False),
        # footwells / nerf bars
        El("FootwellL", (2.0, 5.2, 11.0), (12.6, 6.0, 15.4), "darkmetal", tf=False),
        El("FootwellR", (2.0, 5.2, 0.6), (12.6, 6.0, 5.0), "darkmetal", tf=False),
        El("NerfBarL", (2.4, 6.0, 15.0), (12.2, 6.8, 15.8), "metal", tf=False),
        El("NerfBarR", (2.4, 6.0, 0.2), (12.2, 6.8, 1.0), "metal", tf=False),
        # bodywork: front fenders over both front wheels, nose, tank, seat, rear fenders
        El("FrontFenderL", (-6.6, 10.2, zl - 2.8), (3.0, 11.2, zl + 2.8), "plastic", origin=(-1.8, 10.7, zl), rot=(0, 0, -6), tf=False),
        El("FrontFenderR", (-6.6, 10.2, zr - 2.8), (3.0, 11.2, zr + 2.8), "plastic", origin=(-1.8, 10.7, zr), rot=(0, 0, -6), tf=False),
        El("Nose", (-7.4, 7.6, 4.0), (0.6, 11.6, 12.0), "plastic",
           face_tex={"west": "plate"}, full_uv=["west"], tf=False),
        El("HeadlightL", (-7.8, 9.2, 9.4), (-7.2, 10.8, 11.4), "headlight", glow=160, tf=False),
        El("HeadlightR", (-7.8, 9.2, 4.6), (-7.2, 10.8, 6.6), "headlight", glow=160, tf=False),
        El("Bumper", (-9.4, 5.6, 3.6), (-8.2, 8.6, 12.4), "darkmetal", tf=False),
        bar("BumperArmL", (-8.6, 7.0), (-4.6, 6.2), 0.8, 10.8, 11.6, "darkmetal", tf=False),
        bar("BumperArmR", (-8.6, 7.0), (-4.6, 6.2), 0.8, 4.4, 5.2, "darkmetal", tf=False),
        El("FrontRack", (-6.4, 11.6, 3.2), (0.4, 12.2, 12.8), "darkmetal", tf=False),
        El("Tank", (1.0, 10.2, 4.6), (9.4, 14.2, 11.4), "plastic", tf=False),
        El("Seat", (7.4, 12.6, 4.8), (18.6, 15.0, 11.2), "seat", tf=False),
        El("SidePanelL", (9.0, 9.0, 11.2), (16.0, 12.8, 11.8), "plastic",
           face_tex={"north": "plate", "south": "plate"}, full_uv=["north", "south"], tf=False),
        El("SidePanelR", (9.0, 9.0, 4.2), (16.0, 12.8, 4.8), "plastic",
           face_tex={"north": "plate", "south": "plate"}, full_uv=["north", "south"], tf=False),
        El("RearFenderL", (12.4, 10.6, zl - 2.8), (23.4, 11.6, zl + 2.8), "plastic", origin=(17.9, 11.1, zl), rot=(0, 0, 5), tf=False),
        El("RearFenderR", (12.4, 10.6, zr - 2.8), (23.4, 11.6, zr + 2.8), "plastic", origin=(17.9, 11.1, zr), rot=(0, 0, 5), tf=False),
        El("RearDeck", (16.0, 10.8, 4.0), (23.6, 11.8, 12.0), "plastic", tf=False),
        El("RearRack", (17.4, 12.0, 3.4), (23.8, 12.6, 12.6), "darkmetal", tf=False),
        El("TailLight", (23.6, 10.4, 7.0), (24.2, 11.4, 9.0), "taillight", glow=80, tf=False),
    )
    roots.append(body)

    # ---- handlebars (turn with the steering, around the steering column)
    bars = El("Bars", (0.6, 12.0, 8), (0.6, 12.0, 8), None, origin=(0.6, 12.0, 8), tf=False)
    bars.add(
        bar("Column", (1.4, 11.6), (0.2, 16.0), 1.2, 7.4, 8.6, "darkmetal", tf=False),
        El("BarPad", (-0.6, 15.6, 6.4), (1.4, 16.6, 9.6), "seat", tf=False),
        El("Handlebar", (-0.2, 16.2, 1.6), (0.6, 17.0, 14.4), "metal", tf=False),
        El("GripR", (-0.4, 16.0, 1.0), (0.8, 17.2, 3.4), "seat", tf=False),
        El("GripL", (-0.4, 16.0, 12.6), (0.8, 17.2, 15.0), "seat", tf=False),
        El("ThumbThrottle", (-1.0, 16.4, 3.4), (-0.2, 16.8, 4.4), "darkmetal", tf=False),
    )
    roots.append(bars)

    # ---- front wheels on their knuckles (steer about a vertical axis through each wheel)
    for side, zc in (("L", zl), ("R", zr)):
        knuckle = El("Steer" + side, (ATV_FRONT, r, zc), (ATV_FRONT, r, zc), None, origin=(ATV_FRONT, r, zc), tf=False)
        w = wheel("WheelF" + side, ATV_FRONT, r, r, zc - ATV_TW / 2, zc + ATV_TW / 2, zc=zc)
        inner = zc - ATV_TW / 2 - 1.2 if zc > 8 else zc + ATV_TW / 2 + 0.2
        knuckle.add(El("Knuckle" + side, (ATV_FRONT - 0.8, r - 1.4, inner), (ATV_FRONT + 0.8, r + 1.4, inner + 1.0), "darkmetal", tf=False))
        knuckle.add(w)
        roots.append(knuckle)

    write("atv.json", roots, [
        spin("wheelspinfront", "WheelSpinFront", ["WheelFL", "WheelFR"]),
        spin("wheelspinrear", "WheelSpinRear", ["WheelRear"]),
        steer(["SteerL", "SteerR", "Bars"], lock=30),
    ])


if __name__ == "__main__":
    build_dirtbike()
    build_enduro()
    build_atv()
