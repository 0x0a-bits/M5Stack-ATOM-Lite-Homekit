"""Flat 2D drawings of the ATOM Lite and the Unit IR, both at 7 px per mm.

Unit IR dimensions follow M5Stack's drawing (24 x 32 x 8, R4 corners, IR LED and receiver 10 mm
apart 8 mm from the top, LEGO holes 16 mm apart 12 mm from the bottom, Grove socket 10 x 5.2 on
the short edge). The ATOM Lite is 24 x 24 x 10 with the USB-C port above the Grove socket on one side.
"""
S = 7.0  # px per mm

FONT = 'font-family="IBM Plex Mono,monospace" font-size="15" fill="var(--muted)"'


def rect(x, y, w, h, r, fill, stroke=None, sw=1.0, extra=""):
    st = f' stroke="{stroke}" stroke-width="{sw}"' if stroke else ""
    return f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{r:.1f}" fill="{fill}"{st}{extra}/>'


def circ(cx, cy, r, fill, stroke=None, sw=1.0, extra=""):
    st = f' stroke="{stroke}" stroke-width="{sw}"' if stroke else ""
    return f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r:.1f}" fill="{fill}"{st}{extra}/>'


def lead(x, y, tx, ty, text):
    return (f'<path d="M{x:.1f} {y:.1f} L{tx - 8:.1f} {ty:.1f} H{tx - 2:.1f}" stroke="var(--muted)" stroke-width=".8" fill="none"/>'
            f'{circ(x, y, 2.2, "var(--ir)")}<text x="{tx:.1f}" y="{ty + 5:.1f}">{text}</text>')


def caption(x, y, text):
    return f'<text x="{x:.1f}" y="{y:.1f}" font-size="12" letter-spacing="1.5">{text}</text>'


def grove_socket(x, y, w, h):
    """White HY2.0-4P socket seen end-on, with its dark opening and four pins."""
    out = [rect(x, y, w, h, 2, "#f2f0ea", "#b9b6ad", .8),
           rect(x + .8 * S, y + .7 * S, w - 1.6 * S, h - 1.5 * S, 1.5, "#3a3c3e")]
    for i in range(4):
        out.append(circ(x + w / 2 + (i - 1.5) * 2.0 * S, y + h / 2 + .1 * S, 2.6, "#d9c27a"))
    return "".join(out)


def atom_svg():
    out = []
    # top view, 24 x 24
    x0, y0, W = 36.0, 46.0, 24 * S
    out.append(rect(x0, y0, W, W, 2.4 * S, "#b9bec1"))
    out.append(rect(x0 + 1.2 * S, y0 + 1.2 * S, W - 2.4 * S, W - 2.4 * S, 1.8 * S, "#e6e8e8", "#c3c8ca", 1.2))
    cx, cy = x0 + 12 * S, y0 + 12 * S
    out.append(circ(cx, cy, 3.4 * S, "#bfe9d9", extra=' opacity=".55"'))
    out.append(circ(cx, cy, 1.4 * S, "#f4fffa", "#9fd8c3", .8))
    irx, iry = x0 + 12 * S, y0 + .6 * S
    out.append(circ(irx, iry, .55 * S, "#3b3f42"))
    out.append(caption(x0, y0 + W + 22, "TOP"))
    # side view with the ports, 24 x 10
    sx, sy, H = 260.0, 135.0, 10 * S
    out.append(rect(sx, sy, W, H, 1.2 * S, "#c4c8ca"))
    out.append(rect(sx, sy, W, 1.6 * S, 1.2 * S, "#dfe2e2"))
    out.append(f'<line x1="{sx:.1f}" y1="{sy + 1.6 * S:.1f}" x2="{sx + W:.1f}" y2="{sy + 1.6 * S:.1f}" stroke="#8f9599" stroke-width="1"/>')
    ux, uy = sx + 7.6 * S, sy + (10 - 8.6) * S
    out.append(rect(ux, uy, 8.8 * S, 3.2 * S, 1.6 * S, "#2a2d2f"))
    out.append(rect(ux + 1.6 * S, uy + 1.3 * S, 5.6 * S, .6 * S, 1, "#8b9195"))
    gx, gy = sx + 7.0 * S, sy + (10 - 4.5) * S
    out.append(grove_socket(gx, gy, 10 * S, 3.8 * S))
    out.append(caption(sx, sy + H + 22, "SIDE"))
    out.append(lead(irx, iry, 452, 44, "IR LED · G12"))
    out.append(lead(x0 + 20 * S, y0 + 4 * S, 452, 72, "Button · G39"))
    out.append(lead(cx, cy, 452, 100, "RGB LED · G27"))
    out.append(lead(ux + 8.8 * S, uy + 1.6 * S, 452, 156, "USB-C · 5 V"))
    out.append(lead(gx + 10 * S, gy + 1.9 * S, 452, 192, "Grove port"))
    out.append(f'<text x="452" y="286" fill="var(--ink)">24 × 24 × 10 mm</text>')
    return ('<svg viewBox="0 0 680 300" role="img" aria-label="ATOM Lite from the top and from the side: the button with the RGB LED under it, the IR LED at the edge, and the USB-C port above the Grove socket">'
            f'<g {FONT}>' + "".join(out) + '</g></svg>')


def unitir_svg():
    out = []
    # front view, 24 x 32
    x0, y0, W, D = 36.0, 30.0, 24 * S, 32 * S
    out.append(rect(x0, y0, W, D, 4 * S, "#cdd1d3"))
    out.append(rect(x0 + 1.0 * S, y0 + 1.0 * S, W - 2 * S, D - 2 * S, 3.2 * S, "#e8eaea"))
    for hx in (4.0, 20.0):
        cx, cy = x0 + hx * S, y0 + 20 * S
        out.append(circ(cx, cy, 3.5 * S, "#eef0f0", "#c3c7c9", 1))
        out.append(circ(cx, cy, 2.5 * S, "#5d6366"))
        out.append(circ(cx + .4 * S, cy + .4 * S, 1.9 * S, "#4c5154"))
    domes = []
    for dx, base, hi in ((7.0, "#c9d6df", "#f7fbff"), (17.0, "#2b2f32", "#6d7378")):
        cx, cy = x0 + dx * S, y0 + 8 * S
        out.append(circ(cx, cy, 2.9 * S, "#d4d8da"))
        out.append(circ(cx, cy, 2.5 * S, base, "#8a9196", .8))
        out.append(f'<ellipse cx="{cx - .7 * S:.1f}" cy="{cy - .8 * S:.1f}" rx="{.9 * S:.1f}" ry="{.55 * S:.1f}" fill="{hi}" opacity=".85"/>')
        domes.append((cx, cy))
    out.append(grove_socket(x0 + 7 * S, y0 + D - 3.4 * S, 10 * S, 3.4 * S))
    out.append(caption(x0, y0 + D + 22, "FRONT"))
    # bottom edge, 24 x 8, with the Grove socket
    ex, ey, H = 260.0, 196.0, 8 * S
    out.append(rect(ex, ey, W, H, 1 * S, "#cdd1d3"))
    out.append(f'<line x1="{ex + 5.2 * S:.1f}" y1="{ey:.1f}" x2="{ex + 5.2 * S:.1f}" y2="{ey + H:.1f}" stroke="#b8bdc0"/>'
               f'<line x1="{ex + W - 5.2 * S:.1f}" y1="{ey:.1f}" x2="{ex + W - 5.2 * S:.1f}" y2="{ey + H:.1f}" stroke="#b8bdc0"/>')
    gx, gy = ex + 7 * S, ey + 1.4 * S
    out.append(grove_socket(gx, gy, 10 * S, 5.2 * S))
    out.append(caption(ex, ey + H + 22, "EDGE"))
    (ax, ay), (bx, by) = domes
    out.append(f'<path d="M{ax:.1f} {ay - 2.9 * S:.1f} V{ay - 3.8 * S:.1f} H{bx:.1f} V{by - 2.9 * S:.1f}" stroke="var(--muted)" stroke-width=".8" fill="none"/>')
    out.append(lead(bx, ay - 3.8 * S, 452, 44, "IR LED + receiver"))
    out.append(f'<text x="452" y="67">G26 sends · G32 learns</text>')
    out.append(lead(x0 + 20 * S + 2.5 * S, y0 + 20 * S, 452, 150, "LEGO holes ×2"))
    out.append(lead(gx + 10 * S, gy + 2.6 * S, 452, 224, "Grove port"))
    out.append(f'<text x="452" y="286" fill="var(--ink)">24 × 32 × 8 mm</text>')
    return ('<svg viewBox="0 0 680 300" role="img" aria-label="Unit IR from the front and from its short edge: the IR LED and IR receiver at the top, two LEGO holes lower down, and the Grove socket on the edge">'
            f'<g {FONT}>' + "".join(out) + '</g></svg>')


if __name__ == "__main__":
    import pathlib
    pathlib.Path(__file__).with_name("devices_test.html").write_text(
        "<meta charset=utf-8><style>:root{--muted:#56636b;--ink:#142028;--ir:#c72a4f}body{background:#fff;display:grid;gap:20px;padding:20px}svg{width:640px;border:1px solid #ddd}</style>"
        + atom_svg() + unitir_svg(), encoding="utf-8")
