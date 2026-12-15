"""Builds the ModDB logos from an in-game screenshot.

    python tools/make_logo.py <screenshot.png> [--focus X Y] [--zoom Z] [--focus-square X Y] [--zoom-square Z] [--focus-icon X Y] [--zoom-icon Z]

X, Y: the point to centre on, as fractions of the screenshot (0..1). Z: how much of the screenshot's height the
crop spans (1 = full height). Writes docs/moddb/logo-480x320.png, docs/moddb/logo-480x480.png and modicon.png."""
import argparse, os
from PIL import Image, ImageDraw, ImageFont, ImageEnhance, ImageFilter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'docs', 'moddb')
FONT = r'C:\Windows\Fonts\impact.ttf'

def crop(img, w, h, fx, fy, zoom):
    W, H = img.size
    ch = H * zoom
    cw = ch * w / h
    if cw > W:
        cw = W; ch = cw * h / w
    x0 = min(max(fx * W - cw / 2, 0), W - cw)
    y0 = min(max(fy * H - ch / 2, 0), H - ch)
    return img.crop((int(x0), int(y0), int(x0 + cw), int(y0 + ch))).resize((w * 2, h * 2), Image.LANCZOS)

def title(img, size, pos):
    """'DIRT BIKE' in a heavy face with a dark outline and soft shadow, so it reads on any scene."""
    s = 2
    W, H = img.size
    f = ImageFont.truetype(FONT, size * s)
    text = 'DIRT BIKE'
    bb = ImageDraw.Draw(img).textbbox((0, 0), text, font=f, stroke_width=4 * s)
    tw = bb[2] - bb[0]
    x, y = (18 * s, 12 * s) if pos == 'top-left' else ((W - tw) // 2, 14 * s)
    x -= bb[0]; y -= bb[1]
    shadow = Image.new('RGBA', img.size, (0, 0, 0, 0))
    ImageDraw.Draw(shadow).text((x + 3 * s, y + 4 * s), text, font=f, fill=(0, 0, 0, 170), stroke_width=4 * s, stroke_fill=(0, 0, 0, 170))
    img.alpha_composite(shadow.filter(ImageFilter.GaussianBlur(4 * s)))
    ImageDraw.Draw(img).text((x, y), text, font=f, fill=(255, 244, 222), stroke_width=4 * s, stroke_fill=(48, 26, 22))
    return img

def grade(img):
    img = ImageEnhance.Contrast(img).enhance(1.06)
    return ImageEnhance.Color(img).enhance(1.1)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('shot')
    ap.add_argument('--focus', nargs=2, type=float, default=(0.5, 0.55))
    ap.add_argument('--zoom', type=float, default=0.8)
    ap.add_argument('--focus-square', nargs=2, type=float, default=None)
    ap.add_argument('--zoom-square', type=float, default=None)
    ap.add_argument('--title-size', type=int, default=78)
    ap.add_argument('--focus-icon', nargs=2, type=float, default=None)
    ap.add_argument('--zoom-icon', type=float, default=None, help='tighter crop for the 256x256 mod icon')
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    src = grade(Image.open(a.shot).convert('RGB'))

    wide = crop(src, 480, 320, *a.focus, a.zoom).convert('RGBA')
    title(wide, a.title_size, 'top-left').convert('RGB').resize((480, 320), Image.LANCZOS).save(os.path.join(OUT, 'logo-480x320.png'))

    fs = a.focus_square or a.focus
    zs = a.zoom_square or a.zoom
    sq = crop(src, 480, 480, *fs, zs).convert('RGBA')
    plain = crop(src, 480, 480, *(a.focus_icon or fs), a.zoom_icon).convert('RGB') if a.zoom_icon else sq.convert('RGB')
    title(sq, a.title_size, 'top-centre').convert('RGB').resize((480, 480), Image.LANCZOS).save(os.path.join(OUT, 'logo-480x480.png'))
    plain.resize((256, 256), Image.LANCZOS).save(os.path.join(ROOT, 'modicon.png'))
    print('ok')

if __name__ == '__main__':
    main()
