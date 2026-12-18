"""Zamienia liste polecen z preview_ratster.cpp na obrazek PNG (podglad
ekranu sticka, powiekszony 3x). Wymaga Pillow: pip3 install pillow."""
import sys
from PIL import Image, ImageDraw, ImageFont

S = 3  # powiekszenie

def rgb(c):
    c = int(c)
    return (((c >> 11) & 31) * 255 // 31, ((c >> 5) & 63) * 255 // 63, (c & 31) * 255 // 31)

def font(size):
    px = 13 if size == 2 else 22
    for name in ("DejaVuSans.ttf", "/System/Library/Fonts/Helvetica.ttc"):
        try:
            return ImageFont.truetype(name, px * S)
        except OSError:
            pass
    return ImageFont.load_default()

frames, cur = [], None
for line in open(sys.argv[1]):
    p = line.rstrip("\n").split(" ")
    if p[0] == "frame":
        cur = Image.new("RGB", (240 * S, 135 * S)); frames.append(cur); d = ImageDraw.Draw(cur); continue
    k = p[0]
    if k == "text":
        x, y, size, datum, col = map(int, p[1:6]); s = " ".join(p[6:])
        anchor = ["lt", "rt", "mm", "mb"][datum]
        d.text((x * S, y * S), s, fill=rgb(col), font=font(size), anchor=anchor); continue
    v = list(map(int, p[1:]))
    if k == "rect":
        x, y, w, h, c = v; d.rectangle([x * S, y * S, (x + w) * S - 1, (y + h) * S - 1], fill=rgb(c))
    elif k in ("rrect", "rrline"):
        x, y, w, h, r, c = v; box = [x * S, y * S, (x + w) * S - 1, (y + h) * S - 1]
        if k == "rrect": d.rounded_rectangle(box, r * S, fill=rgb(c))
        else: d.rounded_rectangle(box, r * S, outline=rgb(c), width=S)
    elif k == "ell":
        x, y, rx, ry, c = v; d.ellipse([(x - rx) * S, (y - ry) * S, (x + rx) * S, (y + ry) * S], fill=rgb(c))
    elif k == "tri":
        d.polygon([(v[0] * S, v[1] * S), (v[2] * S, v[3] * S), (v[4] * S, v[5] * S)], fill=rgb(v[6]))
    elif k == "line":
        x0, y0, x1, y1, r, c = v; w = max(1, 2 * r) * S
        d.line([(x0 * S, y0 * S), (x1 * S, y1 * S)], fill=rgb(c), width=w)
        if r: [d.ellipse([(px - r) * S, (py - r) * S, (px + r) * S, (py + r) * S], fill=rgb(c)) for px, py in ((x0, y0), (x1, y1))]
    elif k == "arc":
        x, y, r0, r1, a0, a1, c = v
        d.arc([(x - r1) * S, (y - r1) * S, (x + r1) * S, (y + r1) * S], a0, a1, fill=rgb(c), width=(r1 - r0) * S)

W = 240 * S; gap = 12
out = Image.new("RGB", (W * 2 + gap, len(frames[:2]) and (135 * S * 2 + gap)), (40, 40, 40))
for i, f in enumerate(frames[:4]):
    out.paste(f, ((i % 2) * (W + gap), (i // 2) * (135 * S + gap)))
out.save(sys.argv[2])
print("zapisano", sys.argv[2])
