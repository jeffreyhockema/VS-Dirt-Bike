"""Builds docs/moddb-description.html: the ModDB description, one inline-styled block for the ModDB HTML editor.

    python tools/moddb/build_description.py [--img-base https://.../docs/moddb/img/] [--links https://github.com/<user>/<repo>]

By default the images and buttons point at the GitHub repository (jeffreyhockema/VS-Dirt-Bike, branch main).

The layout follows the Modern Arsenal page (hero, tagline, stat tiles, pre-release box, section cards with image cards,
the vehicle table, getting started, servers, notes and credits). ModDB only shows images from public URLs, so the
images point at the repository's raw files; the preview page uses the local copies.
It also writes docs/moddb/index.html, a preview of the page with the summary, a copy button and the gallery list.
The images are docs/moddb/img/*.jpg (1280x720, hero 1280x540), made from in-game shots (tools/shots).
"""
import argparse
import html
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))

INK, PAPER, LINE, DARK, GOLD, CREAM = "#23251f", "#fbfaf5", "#dcd8c8", "#22261f", "#d9a84a", "#e9e4d2"
BOX = f"margin: 20px 32px; background: #ffffff; border: 1px solid {LINE}; border-radius: 12px; overflow: hidden;"
HEAD = (f"padding: 12px 20px; background: {DARK}; color: {GOLD}; font-weight: 800; font-size: 1.05em; "
        f"letter-spacing: 0.02em; border-left: 6px solid {GOLD};")
GRID = "padding: 16px 20px; display: flex; flex-wrap: wrap; gap: 14px;"
CARD = "background: #f4f2e9; border: 1px solid #e3dfcf; border-radius: 10px; overflow: hidden;"
IMG = "display: block; width: 100%; height: auto;"
CAP = "padding: 10px 12px 12px; font-size: 0.92em;"
TD_HEAD = "padding: 7px 10px; border-top: 1px solid #e3dfcf; font-weight: bold; white-space: nowrap; vertical-align: top;"
TD = "padding: 7px 10px; border-top: 1px solid #e3dfcf; vertical-align: top;"
LI = "margin: 0 0 6px;"


def e(s):
    return html.escape(s, quote=False)


def build(img_base, links):
    ver = json.load(open(os.path.join(REPO, "modinfo.json"), encoding="utf-8"))["version"]
    img = lambda f: img_base + f  # noqa: E731

    def card(f, alt, title, text, cols=3):
        basis = {3: "calc(33.3% - 14px)", 2: "calc(50% - 14px)", 1: "100%"}[cols]
        mn = {3: 240, 2: 280, 1: 280}[cols]
        return (f'<div style="flex: 1 1 {basis}; min-width: {mn}px; {CARD}"><img style="{IMG}" src="{img(f)}" alt="{e(alt)}" width="1280" />\n'
                f'<div style="{CAP}"><strong style="font-size: 1.08em;">{e(title)}</strong><br />{text}</div>\n</div>')

    def section(title, inner):
        return f'<div style="{BOX}">\n<div style="{HEAD}">{e(title)}</div>\n{inner}\n</div>'

    def tile(n, label):
        return (f'<div style="flex: 1 1 calc(33.3% - 40px); min-width: 150px; background: {DARK}; color: {GOLD}; border-radius: 12px; padding: 14px 16px; text-align: center;">\n'
                f'<div style="font-size: 1.9em; font-weight: 800; line-height: 1.1;">{n}</div>\n'
                f'<div style="font-size: 0.9em; color: {CREAM}; margin-top: 4px;">{e(label)}</div>\n</div>')

    def button(href, text, primary=False):
        bg, weight = (GOLD, "bold") if primary else ("#fbf1da", "600")
        return (f'<a style="flex: 1 1 calc(33.3% - 40px); min-width: 150px; display: block; text-align: center; padding: 11px 14px; '
                f'background: {bg}; color: {DARK}; border-radius: 10px; font-weight: {weight}; text-decoration: none; border: 1px solid #e2c27c;" '
                f'href="{href}" target="_blank" rel="noopener">{e(text)}</a>')

    def ul(items):
        return '<ul style="margin: 0; padding-left: 20px;">\n' + "\n".join(f'<li style="{LI}">{i}</li>' for i in items) + "\n</ul>"

    out = []
    out.append(f'<div style="max-width: 1080px; margin: 0 auto; font-family: Inter, \'Segoe UI\', Roboto, Helvetica, Arial, sans-serif; '
               f'font-size: 16.5px; line-height: 1.65; color: {INK}; background: {PAPER}; border: 1px solid {LINE}; border-radius: 16px; '
               f'overflow: hidden; box-shadow: 0 10px 30px rgba(0,0,0,0.07);"><img style="{IMG}" src="{img("hero.jpg")}" alt="Dirt Bike" width="1280" />')
    out.append('<div style="padding: 28px 32px 8px;">')
    out.append('<p style="margin: 0 0 8px; font-size: 1.65em; font-weight: bold; line-height: 1.2; letter-spacing: -0.01em;">Blocky hills ride like dirt.</p>')
    out.append('<p style="margin: 0 0 18px; font-size: 1.1em; color: #4b4e44;">A light motocross dirt bike, a big enduro and a sport ATV '
               'for covering big distances fast. They ride Vintage Story\'s blocky landscape on long-travel suspension: steps become '
               'mounds, crests launch you, sand, snow, ice and mud each feel different, and the handling is forgiving enough that a '
               'mistake never costs you the ride.</p>')
    out.append('<div style="display: flex; flex-wrap: wrap; gap: 12px; margin: 0 0 16px;">')
    out.append(tile("3", "vehicles"))
    out.append(tile("6", "colours of each"))
    out.append(tile("53", "blocks/s, the enduro on boost"))
    out.append("</div>")
    if links:
        out.append('<div style="display: flex; flex-wrap: wrap; gap: 10px; margin: 0 0 8px;">'
                   + " ".join([button(links + "#readme", "Player guide", True),
                               button(links + "#changelog", "Changelog"),
                               button(links + "/issues", "Report a bug")]) + "</div>")
    out.append('<p style="margin: 10px 0 0; font-size: 0.92em; color: #6b6e62;"><strong>Requires Vintage Story 1.22.</strong> '
               'Install on the server and on every client, with the same version for everyone. No other mods required.</p>')
    out.append("</div>")

    out.append('<div style="margin: 20px 32px; background: #fff1d6; border: 1px solid #e0a93a; border-radius: 12px; overflow: hidden;">\n'
               f'<div style="padding: 12px 20px; background: #e7a537; color: {DARK}; font-weight: 800; font-size: 1.05em; letter-spacing: 0.02em;">'
               f'Pre-release {e(ver)}, for testers</div>\n<div style="padding: 14px 20px 6px;">\n'
               '<p style="margin: 0 0 10px;"><strong>Back up your world</strong> and expect the handling and the engine sounds to keep '
               'changing until 1.0. Most wanted feedback: how the three vehicles feel on your terrain, the engine sounds, and '
               'multiplayer. Tell us in the comments.</p>\n</div>\n</div>')

    out.append(section("Three ways to ride", f'<div style="{GRID}">\n' + "\n".join([
        card("01-dirtbike.jpg", "Dirt bike", "Dirt bike",
             "A 250 cc four-stroke motocross single. Light and the best jumper: 28 blocks/s, 44 on boost."),
        card("02-enduro.jpg", "Enduro", "Enduro",
             "An 890 cc 270&deg; parallel twin with panniers. Heavy and planted at speed, it levels out quickly in the air: 35 blocks/s, 53 on boost."),
        card("03-atv.jpg", "Sport ATV", "Sport ATV",
             "A 450 cc single on four wheels. No lean: the body rolls with side slopes, the rear steps out in hard turns, and it keeps some grip on ice."),
    ]) + "\n</div>"))

    out.append(section("Ride together", f'<div style="{GRID}">\n' + card(
        "04-ride-together.jpg", "Three riders on dirt bikes", "Bring your friends",
        "Works in multiplayer: you hear other players' engines, with Doppler as they pass. "
        "The dirt bike and the enduro carry a passenger on the back.", cols=1) + "\n</div>"))

    out.append(section("Big air", '<div style="padding: 16px 20px 0;">\n<p style="margin: 0;">Tap Jump to hop, or hold it to compress '
                       'the suspension and release for a big jump. Release right at a ramp\'s lip for a preload pop. Rollers give short '
                       'air at speed, ramps always launch, and you hang near the top of the arc; in the air, W and S pitch the nose and '
                       'you keep some steering. You always land on your wheels.</p>\n</div>\n'
                       f'<div style="{GRID}">\n' + "\n".join([
                           card("05-air-dirtbike.jpg", "Dirt bike in the air", "Dirt bike", "The lightest of the three flies furthest."),
                           card("06-air-enduro.jpg", "Enduro in the air", "Enduro", "Heavier, lower jumps, and it settles level in the air."),
                           card("07-air-atv.jpg", "Sport ATV in the air", "Sport ATV", "No lean on four wheels, and it still leaves the ground."),
                       ]) + "\n</div>"))

    feats = [
        "<strong>Rides blocks like dirt.</strong> Block stairs ride like a slope, a single block is a mound and slabs are gentle ramps. "
        "The suspension soaks up what is left, loads up at the bottom of a ramp and pops at the lip.",
        "<strong>Momentum climbing.</strong> At a crawl you climb steps up to 1.25 blocks. With speed you roll up taller ones: about 2 blocks "
        "at 15 blocks/s and 3 blocks from 24 blocks/s. Each step costs speed.",
        "<strong>Hills that matter.</strong> The engine is power-limited: climbs bleed off speed and bog the engine, and descents add speed.",
        "<strong>Surfaces feel different.</strong> Soil grips best, gravel is loose, sand spins the wheel, snow drags and needs a run-up, ice "
        "slides and can't be climbed, and mud is heavy and slow. Too much throttle on loose ground throws up a roost of dirt.",
        "<strong>Water.</strong> Ford water up to about a block deep with a big spray. At boost speed you can skim a short stretch of deep "
        "water. Ride into a lake and you get dumped: the bike sinks and you swim.",
        "<strong>Forests.</strong> Push through grass, leaves and branches. At speed some grown leaves break and branchy leaves drop sticks; "
        "crops, saplings and player-placed leaves are never harmed. Breaking is decided by the server and respects land claims.",
        "<strong>Engine sound.</strong> Each vehicle has its own engine, rendered with Engine Simulator: idle, on- and off-throttle sound "
        "at several revs, a sequential gearbox, the rev limiter bouncing in the air, an electric start and afterfire pops.",
        "<strong>Forgiving.</strong> No damage, you're never thrown off, and glancing wall hits scrape you along instead of stopping you dead.",
    ]
    out.append(section("Built for the terrain", '<div style="padding: 16px 20px 0;">\n' + ul(feats) + "\n</div>\n"
                       f'<div style="{GRID}">\n' + "\n".join([
                           card("08-six-colours.jpg", "Six dirt bikes", "Six colours",
                                "Red, orange, yellow, green, blue and black, for every vehicle. In survival the leather picks the paint.", cols=2),
                           card("09-chase-camera.jpg", "Chase camera", "Motocross camera",
                                "Getting on as the driver switches to a chase camera that swings through turns, widens with speed, dips on "
                                "landings and cuts away the leaves between you and the bike.", cols=2),
                       ]) + "\n</div>"))

    rows = [
        ("Top speed / boost", "28 / 44 blocks/s", "35 / 53 blocks/s", "27 / 42 blocks/s"),
        ("Character", "Light, the best jumper", "Heavy and planted at speed, lower jumps", "No lean, slides in hard turns, grips on ice"),
        ("Engine", "250 cc four-stroke single", "890 cc 270&deg; parallel twin", "450 cc four-stroke single"),
        ("Seats", "Rider and passenger", "Rider and passenger", "Rider only"),
        ("Size", "Slips through 1-block gaps", "Slips through 1-block gaps", "Too wide for 1-block gaps"),
    ]
    th = f"padding: 7px 10px; text-align: left; color: {DARK};"
    table = ('<table style="width: 100%; border-collapse: collapse; font-size: 0.95em;">\n<tbody>\n'
             f'<tr><td style="{th}"></td><th style="{th}">Dirt bike</th><th style="{th}">Enduro</th><th style="{th}">Sport ATV</th></tr>\n'
             + "\n".join(f'<tr><td style="{TD_HEAD}">{r[0]}</td>' + "".join(f'<td style="{TD}">{c}</td>' for c in r[1:]) + "</tr>" for r in rows)
             + "\n</tbody>\n</table>")
    out.append(section("The vehicles", '<div style="padding: 16px 20px 10px;">\n' + table + "\n</div>"))

    pre = "margin: 0; padding: 10px 12px; background: #f4f2e9; border: 1px solid #e3dfcf; border-radius: 8px; font-family: Consolas, monospace; font-size: 0.95em; line-height: 1.35;"
    recipes = ('<div style="display: flex; flex-wrap: wrap; gap: 12px; margin: 8px 0 6px;">'
               + "".join(f'<div style="flex: 1 1 120px;"><strong>{n}</strong><pre style="{pre}">{g}</pre></div>'
                         for n, g in [("Dirt bike", ". L .\nP G P\nP . P"), ("Enduro", ". L .\nS G S\nC G C"), ("Sport ATV", ". L .\nS G S\nS G S")])
               + "</div>")
    controls = [
        ("Place", "Right-click a block with the vehicle (it faces where you look)"),
        ("Ride", "Right-click the vehicle; the front seat drives"),
        ("Throttle / brake, reverse", "W / S"),
        ("Steer", "A / D"),
        ("Boost", "Sprint + W"),
        ("Jump", "Tap Space, or hold and release"),
        ("In the air", "W tilts the nose down, S tilts it up"),
        ("Get off / pick up", "Sneak / Shift + right-click an empty vehicle"),
    ]
    ctable = ('<table style="width: 100%; border-collapse: collapse; font-size: 0.95em;">\n<tbody>\n'
              + "\n".join(f'<tr><td style="{TD_HEAD}">{a}</td><td style="{TD}">{b}</td></tr>' for a, b in controls) + "\n</tbody>\n</table>")
    out.append(section("Getting started", '<div style="padding: 16px 20px 10px;">\n'
                       '<div style="display: flex; flex-wrap: wrap; gap: 18px;">\n'
                       '<div style="flex: 1 1 calc(50% - 18px); min-width: 280px;">\n'
                       '<p style="margin: 0 0 6px;"><strong>Creative:</strong> search for "Dirt Bike", "Enduro" or "Sport ATV".</p>\n'
                       '<p style="margin: 0 0 6px;"><strong>Survival:</strong> craft one in a 3&times;3 grid. The leather\'s colour picks the paint; plain leather gives red.</p>\n'
                       + recipes +
                       '\n<p style="margin: 0; font-size: 0.9em; color: #6b6e62;">L leather, G temporal gear, P iron plate, S steel plate, C steel chain</p>\n</div>\n'
                       '<div style="flex: 1 1 calc(50% - 18px); min-width: 280px;">\n' + ctable + "\n</div>\n</div>\n</div>"))

    out.append(section("Servers and other mods", '<div style="padding: 16px 20px 10px;">\n'
                       '<p style="margin: 0 0 10px;">Physics settings are in <code>ModConfig/dirtbike.json</code>, which the server sends to every '
                       'player. The enduro and the ATV scale with it, so a server that makes the dirt bike faster makes them faster too. '
                       'Camera, sound and effects settings are in each player\'s own <code>ModConfig/dirtbike-client.json</code>. If you just '
                       'want a fast way to travel, set <code>TerrainEffect</code> to 0 and every block rides like stone.</p>\n'
                       '<p style="margin: 0 0 6px;">No other mods needed. Slab blocks, including those from terrain slab mods, ride as gentle slopes.</p>\n'
                       '<p style="margin: 0 0 6px;"><strong>Known limitations:</strong> at speed the wheels can sit up to about half a block inside '
                       'a block edge; faces taller than 3 blocks are walls; skimming deep water needs boost speed; other players\' vehicles can look '
                       'slightly different from what their driver sees.</p>\n</div>'))

    notes = [
        f"Built for Vintage Story 1.22. Version {e(ver)} is a pre-release for testers.",
        "Engine sounds are rendered with Engine Simulator by AngeTheGreat (MIT licence), including its exhaust impulse responses, and "
        "tone-matched to \"Quad - Accelerations\" by Joseph Sardin, BigSoundBank.com (CC0).",
        "The screenshots are in-game, at golden hour, with stand-in riders.",
    ] + ([f'Open source (<a style="color: #9a6f14; font-weight: 600;" href="{links}" target="_blank" rel="noopener">GitHub</a>): the code is GPL-3.0, and the models, textures, sounds and text are CC BY-SA 4.0. Third-party credits are in <code>CREDITS.md</code> inside the download.'] if links else []) + [
        "Yes, this was \"Built by AI\", but it didn't do it alone.",
    ]
    out.append(f'<div style="{BOX}">\n<div style="{HEAD}">Notes and credits</div>\n<div style="padding: 16px 20px 10px;">\n' + ul(notes)
               + '\n</div>\n<p style="margin: 0 20px 16px; font-size: 0.95em;">Bug reports, videos of your best jumps and opinions on the handling are very welcome.</p>\n</div>')
    out.append("</div>")
    return "\n".join(out) + "\n"


GITHUB = "https://github.com/jeffreyhockema/VS-Dirt-Bike"
GITHUB_RAW = "https://raw.githubusercontent.com/jeffreyhockema/VS-Dirt-Bike/main/"
SUMMARY = "Ride a dirt bike, an enduro or a sport ATV over Vintage Story's blocky hills like smooth dirt."
GALLERY = [  # the images for ModDB's own image gallery, in upload order, with their captions
    ("hero.jpg", "Big air in front of the mesa"),
    ("04-ride-together.jpg", "Three riders, three dirt bikes"),
    ("01-dirtbike.jpg", "The dirt bike"),
    ("02-enduro.jpg", "The enduro"),
    ("03-atv.jpg", "The sport ATV"),
    ("05-air-dirtbike.jpg", "Dirt bike in the air"),
    ("06-air-enduro.jpg", "Enduro in the air"),
    ("07-air-atv.jpg", "Sport ATV in the air"),
    ("08-six-colours.jpg", "Six colours"),
    ("09-chase-camera.jpg", "The motocross chase camera"),
]


def preview_page(desc):
    """docs/moddb/index.html: the description as ModDB shows it, with the summary, a copy button and the gallery list."""
    gal = "\n".join(f'<li><a href="img/{f}" target="_blank"><img src="img/{f}" alt="" loading="lazy"></a><span>{e(c)}</span></li>' for f, c in GALLERY)
    return f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Dirt Bike ModDB Page</title>
<link rel="artifact-thumbnail" href="img/hero.jpg">
<style>
  :root {{ color-scheme: light; }}
  body {{ margin: 0; background: #ecebe4; color: #23251f; font-family: Inter, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif; }}
  .kit {{ max-width: 1080px; margin: 0 auto; padding: 22px 16px 10px; }}
  .kit h1 {{ font-size: 1.15rem; margin: 0 0 4px; }}
  .kit p {{ margin: 0 0 12px; font-size: 0.92rem; color: #4b4e44; line-height: 1.5; }}
  .row {{ display: flex; flex-wrap: wrap; gap: 10px; align-items: center; margin: 0 0 12px; }}
  .summary {{ flex: 1 1 420px; background: #fbfaf5; border: 1px solid #dcd8c8; border-radius: 10px; padding: 9px 12px; font-size: 0.95rem; }}
  input {{ flex: 1 1 420px; font: inherit; font-size: 0.9rem; padding: 9px 12px; border: 1px solid #dcd8c8; border-radius: 10px; background: #fff; }}
  button {{ font: inherit; font-weight: 700; font-size: 0.9rem; padding: 9px 16px; border-radius: 10px; border: 1px solid #c99a3c; background: #d9a84a; color: #22261f; cursor: pointer; }}
  button:focus-visible, input:focus-visible {{ outline: 3px solid #22261f; outline-offset: 2px; }}
  .note {{ font-size: 0.85rem; color: #6b6e62; min-height: 1.2em; }}
  .page {{ padding: 6px 16px 30px; }}
  details {{ max-width: 1080px; margin: 0 auto 40px; padding: 0 16px; }}
  summary {{ cursor: pointer; font-weight: 700; margin: 0 0 10px; }}
  ol {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(200px, 1fr)); gap: 12px; padding: 0; list-style: none; counter-reset: g; }}
  ol li {{ counter-increment: g; font-size: 0.85rem; }}
  ol li img {{ display: block; width: 100%; border-radius: 8px; }}
  ol li span::before {{ content: counter(g) ". "; font-weight: 700; }}
</style>
</head>
<body>
<div class="kit">
  <h1>Dirt Bike: the ModDB page</h1>
  <p>Below is the description exactly as it goes into ModDB's HTML editor, laid out like the Modern Arsenal page. The copied
  HTML loads its images from the address below (the GitHub repository); the same text is in docs/moddb-description.html.</p>
  <div class="row"><div class="summary" id="sum">{e(SUMMARY)}</div><button type="button" id="copySum">Copy summary</button></div>
  <div class="row"><input id="base" type="url" value="{GITHUB_RAW}docs/moddb/img/" placeholder="Public address of the img folder, e.g. https://example.org/dirtbike/img/" aria-label="Public address of the image folder"><button type="button" id="copyDesc">Copy description HTML</button></div>
  <div class="note" id="note" role="status"></div>
</div>
<div class="page" id="desc">
{desc}</div>
<details>
<summary>Gallery uploads, in order ({len(GALLERY)} images, 1280&times;720; the hero is 1280&times;540)</summary>
<ol>
{gal}
</ol>
</details>
<script>
const note = document.getElementById('note');
async function put(text, what) {{
  try {{ await navigator.clipboard.writeText(text); note.textContent = what + ' copied.'; }}
  catch (err) {{ note.textContent = 'The browser blocked the clipboard: select the text and copy it by hand.'; }}
}}
document.getElementById('copySum').addEventListener('click', () => put(document.getElementById('sum').textContent, 'Summary'));
document.getElementById('copyDesc').addEventListener('click', () => {{
  let base = document.getElementById('base').value.trim();
  if (!base) {{ note.textContent = 'Paste the public address of the img folder first; without it ModDB shows no images.'; return; }}
  if (!base.endsWith('/')) base += '/';
  put(document.getElementById('desc').innerHTML.trim().split('src="img/').join('src="' + base), 'Description HTML');
}});
</script>
</body>
</html>
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--img-base", default=GITHUB_RAW + "docs/moddb/img/", help="the public folder of docs/moddb/img (trailing slash)")
    ap.add_argument("--links", default=GITHUB, help="the public repository, for the guide / changelog / bug buttons ('' for none)")
    ap.add_argument("--out", default=os.path.join(REPO, "docs", "moddb-description.html"))
    a = ap.parse_args()
    links = a.links.rstrip("/") if a.links else None
    s = build(a.img_base, links)
    with open(a.out, "w", encoding="utf-8", newline="\n") as f:
        f.write(s)
    print(a.out, len(s), "chars")
    page = os.path.join(REPO, "docs", "moddb", "index.html")
    with open(page, "w", encoding="utf-8", newline="\n") as f:
        f.write(preview_page(build("img/", links)))
    print(page)


if __name__ == "__main__":
    main()
