"""Build the public website for the HomeKit ceiling fan remote.

    python site/build_site.py            -> site/public/HomeKitCeilingFan/  (deploy site/public, e.g. Cloudflare Pages)
                                            site/artifact_page.html (same page, for a claude.ai preview)

Photos: drop them into site/src/photos/ named after the slots in template.html
(old-pi, old-broadlink, case-hero, home-fan, home-light, case-1, case-2, case-3, mounted,
esptool, haa-setup, home-pair), as .jpg, .jpeg, .png or .webp. A slot with no photo shows a
dashed placeholder in the preview page and is left out of the public page.
"""
import datetime
import getpass
import html
import json
import re
import shutil
import sys
import zipfile
from pathlib import Path

SITE = Path(__file__).resolve().parent
sys.path.insert(0, str(SITE))
import devices  # noqa: E402
ROOT = SITE.parent
SRC = SITE / "src"
BASE_URL = "https://www.0x0abits.com/HomeKitCeilingFan/"
REPO = "https://github.com/0x0a-bits/M5Stack-ATOM-Lite-Homekit"
OUT = SITE / "public" / "HomeKitCeilingFan"
PHOTOS = SRC / "photos"
EXTS = (".jpg", ".jpeg", ".png", ".webp")

SHOW_DESIGNS = ("a", "d", "f", "h", "i")      # fixed-40 designs shown on the site: Ridge, Pebble, Puck, Pillow, Side Saddle
# the local account name is read at run time, so it never has to be written into this file
PRIVATE = re.compile(r"([0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}|192\.168\.(?!4\.1\b)\d+\.\d+|@gmail|\d{3}-\d{2}-\d{3}|"
                     + re.escape(getpass.getuser()), re.IGNORECASE)


def check_public(name, text):
    m = PRIVATE.search(text)
    if m and "000-00-000" not in m.group(0) and "XX:XX" not in m.group(0).upper():
        sys.exit(f"refusing to publish {name}: looks private near {text[max(0, m.start() - 30):m.end() + 10]!r}")


# ---------------- IR frame drawings (real data from ir_codes.json) ----------------
ir = json.loads((ROOT / "ir_codes.json").read_text(encoding="utf-8"))
T = ir["haa_protocol_decoded_us"]
BITS = ir["codes"]["fan.on"]["bitstring"]
assert len(BITS) == 120


def pulses(bits):
    seq = [(T["header_mark"], T["header_space"])]
    seq += [(T["bit1_mark"], T["bit1_space"]) if b == "1" else (T["bit0_mark"], T["bit0_space"]) for b in bits]
    seq.append((T["footer_mark"], 0))
    return seq


SEQ = pulses(BITS)
FRAME_US = sum(m + s for m, s in SEQ)
FRAME_MS = round(FRAME_US / 1000)
BYTES = [int(BITS[i:i + 8][::-1], 2) for i in range(0, 120, 8)]       # LSB first
x = 0
for b in BYTES[:14]:
    x ^= b
assert x ^ 0x22 == BYTES[14], "checksum rule does not hold"


def pulse_svg():
    W, H = 1200, 64
    k = W / FRAME_US
    out, t = [], 0.0
    for m, s in SEQ:
        out.append(f'<rect x="{t * k:.2f}" y="10" width="{max(m * k, 1.2):.2f}" height="38" fill="var(--ir)"/>')
        t += m + s
    ticks = []
    for ms in range(0, FRAME_MS + 1, 20):
        xx = ms * 1000 * k
        ticks.append(f'<line x1="{xx:.1f}" y1="52" x2="{xx:.1f}" y2="56" stroke="var(--muted)"/>'
                     f'<text x="{xx + 2:.1f}" y="63" font-size="9" fill="var(--muted)" font-family="IBM Plex Mono,monospace">{ms} ms</text>')
    return (f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="Infrared pulse train of the fan on code, {FRAME_MS} milliseconds">'
            f'<line x1="0" y1="48" x2="{W}" y2="48" stroke="var(--line)"/>{"".join(out)}{"".join(ticks)}</svg>')


def frame_svg():
    W, H = 1200, 190
    k = W / FRAME_US
    out, t = [], 0.0
    starts = []
    for i, (m, s) in enumerate(SEQ):
        byte = (i - 1) // 8 if 1 <= i <= 120 else None
        col = "var(--ink)" if i == 0 else "var(--wire)" if byte == 6 else "var(--ir)" if byte == 14 else "var(--muted)"
        out.append(f'<rect x="{t * k:.2f}" y="22" width="{max(m * k, 1.4):.2f}" height="44" fill="{col}"/>')
        starts.append(t)
        t += m + s
    lab = []
    hx = (T["header_mark"] + T["header_space"]) * k
    lab.append(f'<text x="2" y="14" font-size="11" fill="var(--ink)" font-family="IBM Plex Mono,monospace">header</text>')
    for bi in range(15):
        a = starts[1 + bi * 8] * k
        b = (starts[1 + bi * 8 + 8] if 1 + bi * 8 + 8 < len(starts) else t) * k - 2
        col = "var(--wire)" if bi == 6 else "var(--ir)" if bi == 14 else "var(--muted)"
        ink = "var(--ink)" if bi in (6, 14) else "var(--muted)"
        lab.append(f'<path d="M{a:.1f} 76v6h{b - a:.1f}v-6" fill="none" stroke="{col}" stroke-width="1.2"/>'
                   f'<text x="{(a + b) / 2:.1f}" y="98" text-anchor="middle" font-size="12" fill="{ink}" font-family="IBM Plex Mono,monospace">{BYTES[bi]:02X}</text>'
                   f'<text x="{(a + b) / 2:.1f}" y="113" text-anchor="middle" font-size="9" fill="var(--muted)" font-family="IBM Plex Mono,monospace">{bi}</text>')
    s6 = (starts[1 + 48] + starts[1 + 56]) / 2 * k
    s14 = (starts[1 + 112] + t) / 2 * k
    lab.append(f'<path d="M{s6:.1f} 120v18" stroke="var(--wire)"/><text x="{s6:.1f}" y="152" text-anchor="middle" font-size="11" fill="var(--ink)" font-family="IBM Plex Sans,sans-serif">speed byte (0x21–0x29)</text>')
    lab.append(f'<path d="M{s14:.1f} 120v18" stroke="var(--ir)"/><text x="{min(s14, W - 70):.1f}" y="152" text-anchor="middle" font-size="11" fill="var(--ink)" font-family="IBM Plex Sans,sans-serif">checksum</text>')
    lab.append(f'<text x="{hx / 2:.1f}" y="128" text-anchor="middle" font-size="9" fill="var(--muted)" font-family="IBM Plex Mono,monospace">5.2 ms</text>')
    lab.append(f'<text x="0" y="182" font-size="11" fill="var(--muted)" font-family="IBM Plex Mono,monospace">fan “on” · 120 bits, least significant bit first · {FRAME_MS} ms · sent twice, 30 ms apart</text>')
    return f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="One IR frame split into its 15 bytes">{"".join(out)}{"".join(lab)}</svg>'


# ---------------- photos ----------------
def find_photo(name):
    for e in EXTS:
        p = PHOTOS / f"{name}{e}"
        if p.exists():
            return p
    return None


def photo_html(attrs, public):
    name, alt, cap = attrs["name"], attrs.get("alt", ""), attrs.get("cap", "")
    ar = attrs.get("ar", "4/3")
    width = f' style="max-width:{attrs["w"]};width:100%;margin-inline:auto"' if "w" in attrs else ""   # centred in the column
    p = find_photo(name)
    if p:
        inner = f'<div class="ph" style="--ar:{ar}"><img src="img/{p.name}" alt="{html.escape(alt)}" loading="lazy"></div>'
    elif public:
        return ""
    else:
        inner = (f'<div class="ph slot" style="--ar:{ar}"><span><b>Photo: {html.escape(alt)}</b>'
                 f'site/src/photos/{name}.jpg</span></div>')
    capt = f"<figcaption>{cap}</figcaption>" if cap else ""
    return f"<figure{width}>{inner}{capt}</figure>"


def fill_photos(page, public):
    def rep(m):
        attrs = dict(re.findall(r'(\w+)="([^"]*)"', m.group(1)))
        return photo_html(attrs, public)
    page = re.sub(r"\{\{PHOTO (.*?)\}\}", rep, page)
    if public:   # drop photo containers left empty
        page = re.sub(r'<div class="swap-l">\s*</div>', "", page)
        page = re.sub(r'<div class="swap">\s*<span class="arrow"[^>]*>→</span>\s*</div>', "", page)
        page = re.sub(r'<div class="flow">\s*</div>', "", page)
        page = re.sub(r'<div class="(?:wide|col)[^"]*"[^>]*>\s*<div class="(?:pair|phones)">\s*</div>\s*</div>', "", page)
    return page


# ---------------- page assembly ----------------
def split_head(fragment, marker="<!--BODY-->"):
    if marker in fragment:
        h, b = fragment.split(marker, 1)
        return h, b
    m = re.search(r"\n<(div|header|main|section)\b", fragment)
    return fragment[:m.start()], fragment[m.start():]


def full_doc(fragment, extra_head="", extra_body=""):
    head, body = split_head(fragment)
    return ("<!doctype html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\">\n"
            "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1, viewport-fit=cover\">\n"
            "<style>:root{padding-top:env(safe-area-inset-top,0px);padding-bottom:env(safe-area-inset-bottom,0px)}</style>\n"
            f"{head}{extra_head}\n</head>\n<body>\n{body}{extra_body}\n</body>\n</html>\n")


EMBED_JS = """<script>(function(){var last=0;function s(){var b=document.body,cs=getComputedStyle(b),h=Math.ceil(b.getBoundingClientRect().height+parseFloat(cs.marginTop)+parseFloat(cs.marginBottom))+4;
if(Math.abs(h-last)>2){last=h;parent.postMessage({type:'embed-height',h:h},'*');}}
if('ResizeObserver' in window)new ResizeObserver(s).observe(document.documentElement);addEventListener('load',s);setTimeout(s,400);})();</script>"""
EMBED_FONTS = ('<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=VT323'
               '&family=IBM+Plex+Mono:wght@400;500&family=IBM+Plex+Sans:wght@400;500;600&display=swap">')
# the 3D pages wear the site's 0x0a bits look: black, grey, blue, red, the VT323 pixel face, square corners
EMBED_THEME = EMBED_FONTS + """<style>
:root,:root[data-theme]{--bg:#24282e!important;--panel:#1d2025!important;--stage:#181b1f!important;--ink:#e4e8ed!important;
  --muted:#a0a9b5!important;--line:#3b424c!important;--pla:#5aa6ff!important;--pla-soft:#1d2d44!important;--accent:#ff4d63!important;
  --ok:#5aa6ff!important;--ok-soft:#1d2d44!important;--f-display:"VT323","Courier New",monospace!important;color-scheme:dark}
body{font-synthesis:none}
h1,h2,h3,.nm,.letter,.same b{font-weight:400!important;letter-spacing:.01em}
h1{font-size:clamp(34px,5.5vw,56px)!important}h2{font-size:26px}.detail h2{font-size:38px!important}.nm{font-size:20px!important}.same b{font-size:20px!important}
.letter{font-size:18px!important}
.viewer,.detail,.card,.tbl,.kpi,.chip,.letter,.thumb,.legend i{border-radius:0!important}
.card[aria-pressed="true"]{box-shadow:0 0 0 1px var(--pla)!important}
::selection{background:#5aa6ff;color:#000}
</style>"""
# model colours: teal PLA becomes blue, the second part a pale blue-grey, the bezel red
MODEL_COLOURS = (("0x2f8f86", "0x3d7fe0"), ("#2f8f86", "#3d7fe0"), ("0x7cc9bf", "0x9fb4cc"), ("#7cc9bf", "#9fb4cc"),
                 ("0x9fd6cf", "0x9fb4cc"), ("#9fd6cf", "#9fb4cc"), ("0xd2492f", "0xe8364a"), ("#d2492f", "#e8364a"))
EMBED_COMMON = "<style>html,body{height:auto!important;min-height:0!important}</style>"
CONCEPT_EMBED_CSS = ("<style>.wrap>header,section.box,section.specs,p.next,#d-facts,.pc,.picker-head p{display:none!important}"
                     "body{padding-block:16px!important}</style>")
CONCEPT_PATCH = ("<style>@media (min-width:961px){.stage{align-items:stretch}.viewer{aspect-ratio:auto;min-height:360px}}"
                 ".grid.other{grid-template-columns:repeat(5,minmax(0,1fr))}"
                 "@media (max-width:960px){.grid.other{grid-template-columns:repeat(3,minmax(0,1fr))}}"
                 "@media (max-width:620px){.grid.other{grid-template-columns:repeat(2,minmax(0,1fr))}}</style>")
CONCEPT_PATCH_JS = """<script>(function(){var o=document.getElementById('grid-other'),s=document.getElementById('grid-short');if(!o||!s)return;
[].slice.call(document.querySelectorAll('#grid-short .card,#grid-other .card')).sort(function(a,b){return a.id<b.id?-1:1}).forEach(function(c){o.appendChild(c)});
s.closest('section').style.display='none';var sec=o.closest('section'),h=sec.querySelector('.picker-head h3'),p=sec.querySelector('.picker-head p');
if(h)h.textContent='The 10 concepts';if(p)p.textContent='Pick any concept to load it in the 3D view above.';})();</script>"""
VIEWER_EMBED_CSS = ("<style>.wrap>header{display:none!important}body{padding-block:16px!important}"
                    ".stage{height:560px!important}@media (max-width:900px){.stage{height:420px!important}}</style>")


def zip_files(dest, items):
    with zipfile.ZipFile(dest, "w", zipfile.ZIP_DEFLATED) as z:
        for src, arc in items:
            if src.suffix in (".py", ".json", ".md", ".txt", ".html"):
                check_public(arc, src.read_text(encoding="utf-8"))
            z.write(src, arc)


def og_image():
    p = find_photo("case-hero")
    return f'<meta property="og:image" content="{BASE_URL}img/{p.name}">' if p else ""


def build():
    public_photos = sorted(p.name for p in PHOTOS.glob("*") if p.suffix.lower() in EXTS) if PHOTOS.exists() else []
    OUT.mkdir(parents=True, exist_ok=True)
    for child in OUT.iterdir():          # empty it but keep the folder (a local server may be serving it)
        shutil.rmtree(child) if child.is_dir() else child.unlink()
    for d in ("img", "downloads"):
        (OUT / d).mkdir(parents=True)

    config = json.loads((ROOT / "haa_config.json").read_text(encoding="utf-8"))
    compact = json.dumps(config, separators=(",", ":"))
    check_public("haa_config.json", compact)
    haa_version = "12.19.1"
    t_speed = 70 + 3 * FRAME_MS + 2 * 30          # one code, three frames 30 ms apart
    tpl = (SRC / "template.html").read_text(encoding="utf-8")
    subs = {"HAA_SCRIPT": html.escape(compact), "SCRIPT_BYTES": str(len(compact)), "PULSE_SVG": pulse_svg(),
            "FRAME_SVG": frame_svg(), "FRAME_MS": str(FRAME_MS), "T_SPEED": str(round(t_speed, -1)),
            "HAA_VERSION": haa_version, "ATOM_SVG": devices.atom_svg(), "UNITIR_SVG": devices.unitir_svg(), "BASE_URL": BASE_URL, "REPO": REPO, "OG_IMAGE": og_image(), "BUILD_DATE": datetime.date.today().strftime("%d %b %Y")}
    for k, v in subs.items():
        tpl = tpl.replace("{{" + k + "}}", v)

    # every link into the repo must name a file or folder that is in this project
    for m in re.finditer(re.escape(REPO) + r"/(?:blob|tree)/main/([^\"#?]+)", tpl):
        assert (ROOT / m.group(1)).exists(), f"GitHub link to a missing path: {m.group(1)}"

    public_page = fill_photos(tpl, public=True)
    preview_page = fill_photos(tpl, public=False)
    check_public("index.html", public_page)
    (OUT / "index.html").write_text(full_doc(public_page), encoding="utf-8")
    (SITE / "artifact_page.html").write_text(preview_page.replace("<!--BODY-->", ""), encoding="utf-8")
    for n in public_photos:
        shutil.copyfile(PHOTOS / n, OUT / "img" / n)

    # 3D pages: the ten fixed-40 designs and the final Ridge case
    F40 = ROOT / "housing" / "fixed40"
    for sub, page, data, hide in (
            ("fixed40", "fixed-40-cases.html", "concepts.json",
             '.wrap>header,section[aria-label="Comparison"],section[aria-label="Common to all ten"]'),
            ("ridge", "ridge-40-print.html", "ridge40.json", ".wrap>header,.wrap>section:not(.stage)")):
        (OUT / sub).mkdir()
        html_ = (F40 / page).read_text(encoding="utf-8")
        if sub == "fixed40":
            for old, new in (("Ten designs that hold", "Five designs that hold"), (">The 10 designs<", ">Five designs<"),
                             ("The same in all ten", "The same in all five")):
                assert old in html_, old
                html_ = html_.replace(old, new)
        for a, b in MODEL_COLOURS:
            html_ = html_.replace(a, b)
        check_public(page, html_)
        css = f"<style>{hide}{{display:none!important}}body{{padding-block:16px!important}}</style>"
        (OUT / sub / "index.html").write_text(full_doc(html_, EMBED_THEME), encoding="utf-8")
        (OUT / sub / "embed.html").write_text(full_doc(html_, EMBED_THEME + EMBED_COMMON + css, EMBED_JS), encoding="utf-8")
        if sub == "fixed40":   # the site shows five of the ten designs
            d = json.loads((F40 / data).read_text(encoding="utf-8"))
            d["concepts"] = [c for c in d["concepts"] if c["id"] in SHOW_DESIGNS]
            (OUT / sub / data).write_text(json.dumps(d, separators=(",", ":")), encoding="utf-8")
        else:
            shutil.copyfile(F40 / data, OUT / sub / data)

    # downloads: only the STL zip lives on the site (GitHub can't zip a folder); everything else links to the repo
    dl = OUT / "downloads"
    guide = (F40 / "R40_print_guide.md").read_text(encoding="utf-8")
    check_public("R40_print_guide.md", guide)
    zip_files(dl / "ridge-40-stl.zip", [(p, f"stl/{p.name}") for p in sorted((F40 / "stl").glob("*.stl"))]
              + [(F40 / "R40_print_guide.md", "R40_print_guide.md")])

    files = sorted(str(p.relative_to(OUT)).replace("\\", "/") for p in OUT.rglob("*") if p.is_file())
    size = sum((OUT / f).stat().st_size for f in files)
    print(f"built {len(files)} files, {size / 1e6:.1f} MB; photos: {public_photos or 'none yet'}")
    print("frame", FRAME_MS, "ms; bytes", " ".join(f"{b:02X}" for b in BYTES))
    return files


if __name__ == "__main__":
    build()
