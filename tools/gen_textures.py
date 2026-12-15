"""
Generates the 16x16 pixel-art textures for the dirt bike.

Run:  python tools/gen_textures.py
"""
import os
import random

from PIL import Image

OUT = os.path.join(os.path.dirname(__file__), "..", "assets", "dirtbike", "textures", "entity", "dirtbike")
os.makedirs(OUT, exist_ok=True)

rng = random.Random(1337)


def clamp(v):
    return max(0, min(255, int(v)))


def noisy(base, amount=10, size=16, vgrad=0.0):
    img = Image.new("RGBA", (size, size))
    px = img.load()
    for y in range(size):
        g = 1.0 + vgrad * (0.5 - y / (size - 1))
        for x in range(size):
            n = rng.uniform(-amount, amount)
            px[x, y] = tuple(clamp(c * g + n) for c in base) + (255,)
    return img


def save(img, name):
    img.save(os.path.join(OUT, name + ".png"))


# ---- plastics, one per color variant
PLASTICS = {
    "red": (196, 32, 30),
    "blue": (30, 78, 190),
    "green": (60, 170, 50),
    "orange": (236, 110, 20),
    "yellow": (236, 200, 30),
    "black": (38, 38, 42),
}
for name, col in PLASTICS.items():
    img = noisy(col, 7, vgrad=0.25)
    px = img.load()
    # a couple of lighter "graphics" stripes
    for x in range(16):
        for y in (3, 4):
            r, g, b, a = px[x, y]
            px[x, y] = (clamp(r + 45), clamp(g + 45), clamp(b + 45), 255)
        r, g, b, a = px[x, 12]
        px[x, 12] = (clamp(r * 0.7), clamp(g * 0.7), clamp(b * 0.7), 255)
    save(img, "plastic-" + name)

# ---- number plate: white with a black "42"
plate = noisy((236, 236, 230), 4)
px = plate.load()
digits = {
    "4": ["1.1", "1.1", "111", "..1", "..1"],
    "2": ["111", "..1", "111", "1..", "111"],
}
DIG_SCALE = 2


def draw_digit(d, ox, oy):
    for row, line in enumerate(digits[d]):
        for col, ch in enumerate(line):
            if ch == "1":
                for sy in range(DIG_SCALE):
                    for sx in range(DIG_SCALE):
                        px[ox + col * DIG_SCALE + sx, oy + row * DIG_SCALE + sy] = (20, 20, 22, 255)


draw_digit("4", 1, 3)
draw_digit("2", 9, 3)
# thin border
for i in range(16):
    for (x, y) in ((i, 0), (i, 15), (0, i), (15, i)):
        px[x, y] = (60, 60, 60, 255)
save(plate, "plate")

# ---- metals
save(noisy((178, 182, 190), 10, vgrad=0.35), "metal")
save(noisy((150, 152, 160), 8, vgrad=0.25), "fork")
save(noisy((70, 72, 78), 6), "darkmetal")
save(noisy((88, 90, 98), 8, vgrad=0.2), "frame")

# engine: dark with cooling fin lines
eng = noisy((62, 62, 66), 6)
px = eng.load()
for y in range(0, 16, 2):
    for x in range(16):
        r, g, b, a = px[x, y]
        px[x, y] = (clamp(r + 40), clamp(g + 40), clamp(b + 44), 255)
save(eng, "engine")

# tire tread: knobby pattern
tread = noisy((30, 30, 32), 4)
px = tread.load()
for y in range(16):
    for x in range(16):
        if (x // 2 + (y // 3) % 2) % 2 == 0 and y % 3 != 2:
            px[x, y] = (52, 52, 55, 255)
save(tread, "tread")
save(noisy((34, 34, 37), 3), "tireside")

# seat / grips
seat = noisy((32, 32, 34), 4)
px = seat.load()
for y in range(1, 16, 4):
    for x in range(16):
        px[x, y] = (46, 46, 50, 255)
save(seat, "seat")

# shock spring: gold coil stripes
spring = Image.new("RGBA", (16, 16))
px = spring.load()
for y in range(16):
    for x in range(16):
        if (x + y) % 4 < 2:
            px[x, y] = (232, 190, 40, 255)
        else:
            px[x, y] = (120, 92, 20, 255)
save(spring, "spring")

# chain
chain = Image.new("RGBA", (16, 16))
px = chain.load()
for y in range(16):
    for x in range(16):
        px[x, y] = (95, 90, 85, 255) if (x % 3 == 0 or y % 2 == 0) else (40, 38, 36, 255)
save(chain, "chain")

save(noisy((255, 244, 200), 6), "headlight")
save(noisy((220, 30, 25), 8), "taillight")

print("textures written to", os.path.abspath(OUT))
