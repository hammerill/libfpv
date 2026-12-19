# /// script
# requires-python = ">=3.10"
# dependencies = ["skia-python", "fonttools", "zstandard", "numpy"]
# ///
# libfpv HD OSD font: draws libfpv's own OSD font for HD canvases, the
# 256 slots of Betaflight's font map, as vector shapes, and writes
# assets/fonts/libfpv-hd.osdfont (what libfpv embeds) and preview.png.
#
#   uv run tools/osdfont-hd/build.py            # rebuild
#   uv run tools/osdfont-hd/build.py --check    # fail if the committed font is stale
#
# Letters, digits and punctuation are Barlow Semi Condensed SemiBold's
# outlines (SIL OFL 1.1, a DIN-like grotesk, as HD goggles' lettering is),
# set in their cells as big as the goggles set theirs; the boot logo is
# Inter (SIL OFL 1.1, the libfpv website's typeface). Both come from their
# own releases, pinned by hash. Every symbol is drawn here as vectors,
# after HD goggles' recordings: what each one shows and how big it is and
# where it sits in its cell were measured off them, the outlines are
# libfpv's own. Only the slot numbers follow Betaflight's osd_symbols.h: no
# shape comes from Betaflight's (or anyone's) OSD font, and
# verify_no_bf_match() checks that no symbol, scaled down to 12 x 18,
# equals one of Betaflight's MCM glyphs.
#
# SPDX-License-Identifier: MIT (this script); the font it draws: OFL-1.1
import argparse
import hashlib
import io
import math
import os
import struct
import sys
import urllib.request
import zipfile
from pathlib import Path

import numpy as np
import skia
import zstandard
from fontTools.pens.basePen import BasePen
from fontTools.ttLib import TTFont
from fontTools.varLib import instancer

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "assets" / "fonts" / "libfpv-hd.osdfont"
PREVIEW = Path(__file__).resolve().parent / "preview.png"

INTER_URL = "https://github.com/rsms/inter/releases/download/v4.1/Inter-4.1.zip"
INTER_SHA256 = "9883fdd4a49d4fb66bd8177ba6625ef9a64aa45899767dde3d36aa425756b11e"
# Barlow (SIL OFL 1.1, no reserved name): a DIN-like grotesk, as HD goggles'
# OSD lettering is; its own repository's 1.422 tag
BARLOW_URL = "https://raw.githubusercontent.com/jpt/barlow/1.422/fonts/ttf/BarlowSemiCondensed-SemiBold.ttf"
BARLOW_SHA256 = "5358c566b2039988c68b4ea2af05270da055110a5d23fbd686d5a11fbecf4e03"

# Glyphs are designed in a 24 x 36 unit cell and drawn at these pixel sizes.
CW, CH = 24.0, 36.0
SIZES = [(24, 36), (36, 54), (72, 108)]  # 72 x 108: a 4K screen's cells (about 100 px)
OUTLINE = 1.1      # the faint dark edge around every shape, units (about 1 px at 24 x 36)
HALO_ALPHA = 22    # how dark that edge is
SHADOW_OFFSET = (0.75, 0.9)  # the shadow, cast down and to the right, units
SHADOW_GROW = 0.3  # how much wider than the shape it is
SHADOW_BLUR = 0.5  # its softness (a blur's sigma), units
SHADOW_ALPHA = 100  # how dark it is
DARK_ALPHA = 120   # a symbol's own dark parts (the pin's gap)
CAP = 19.0         # capital height, units: about half the cell, as goggles set it
BASE = 27.5        # baseline, units from the top: capitals centred in the cell
OPSZ = 32          # Inter's optical size (the logo)

# --- Inter --------------------------------------------------------------------


def barlow_path(cache: Path) -> Path:
    ttf = cache / "BarlowSemiCondensed-SemiBold-1.422.ttf"
    if ttf.exists():
        return ttf
    cache.mkdir(parents=True, exist_ok=True)
    print("downloading", BARLOW_URL)
    data = urllib.request.urlopen(BARLOW_URL).read()
    if hashlib.sha256(data).hexdigest() != BARLOW_SHA256:
        sys.exit("Barlow download: checksum mismatch")
    ttf.write_bytes(data)
    return ttf


def inter_path(cache: Path) -> Path:
    ttf = cache / "InterVariable.ttf"
    if ttf.exists():
        return ttf
    cache.mkdir(parents=True, exist_ok=True)
    print("downloading", INTER_URL)
    data = urllib.request.urlopen(INTER_URL).read()
    if hashlib.sha256(data).hexdigest() != INTER_SHA256:
        sys.exit("Inter download: checksum mismatch")
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        ttf.write_bytes(z.read("InterVariable.ttf"))
    return ttf


class SkPen(BasePen):
    def __init__(self, gs):
        super().__init__(gs)
        self.p = skia.Path()

    def _moveTo(self, p):
        self.p.moveTo(*p)

    def _lineTo(self, p):
        self.p.lineTo(*p)

    def _curveToOne(self, a, b, c):
        self.p.cubicTo(*a, *b, *c)

    def _qCurveToOne(self, a, b):
        self.p.quadTo(*a, *b)

    def _closePath(self):
        self.p.close()


class Typeface:
    def __init__(self, ttf: Path, wght: float = 0):
        font = TTFont(str(ttf))
        if "fvar" in font:  # a variable font: the instance at that weight
            font = instancer.instantiateVariableFont(font, {"wght": wght, "opsz": OPSZ})
        self.gs = font.getGlyphSet()
        self.cmap = font.getBestCmap()
        self.cap = font["OS/2"].sCapHeight

    def glyph(self, ch: str) -> skia.Path:
        """The character's outline, font units, y down, origin on the baseline."""
        name = self.cmap[ord(ch)]
        if name + ".tf" in self.gs:  # tabular figures
            name += ".tf"
        pen = SkPen(self.gs)
        self.gs[name].draw(pen)
        m = skia.Matrix()
        m.setScale(1, -1)
        pen.p.transform(m)
        return pen.p


# --- drawing helpers (units, y down) ------------------------------------------------


def union(paths):
    out = skia.Path()
    for p in paths:
        r = skia.Op(out, p, skia.PathOp.kUnion_PathOp)
        out = r if r is not None else out
    return out


def stroke(path: skia.Path, w: float, cap="round", join="round") -> skia.Path:
    paint = skia.Paint(Style=skia.Paint.kStroke_Style, StrokeWidth=w)
    paint.setStrokeCap({"round": skia.Paint.kRound_Cap, "butt": skia.Paint.kButt_Cap,
                        "square": skia.Paint.kSquare_Cap}[cap])
    paint.setStrokeJoin({"round": skia.Paint.kRound_Join, "miter": skia.Paint.kMiter_Join}[join])
    out = skia.Path()
    paint.getFillPath(path, out)
    return out


def line(x0, y0, x1, y1, w=2.6, cap="round"):
    p = skia.Path()
    p.moveTo(x0, y0)
    p.lineTo(x1, y1)
    return stroke(p, w, cap)


def polyline(pts, w=2.6, closed=False, cap="round", join="round"):
    p = skia.Path()
    p.moveTo(*pts[0])
    for q in pts[1:]:
        p.lineTo(*q)
    if closed:
        p.close()
    return stroke(p, w, cap, join)


def poly(pts):
    p = skia.Path()
    p.moveTo(*pts[0])
    for q in pts[1:]:
        p.lineTo(*q)
    p.close()
    return p


def rect(x0, y0, x1, y1, r=0.0):
    p = skia.Path()
    if r > 0:
        p.addRRect(skia.RRect.MakeRectXY(skia.Rect.MakeLTRB(x0, y0, x1, y1), r, r))
    else:
        p.addRect(skia.Rect.MakeLTRB(x0, y0, x1, y1))
    return p


def rect_outline(x0, y0, x1, y1, w=2.4, r=0.0):
    p = skia.Path()
    if r > 0:
        p.addRRect(skia.RRect.MakeRectXY(skia.Rect.MakeLTRB(x0, y0, x1, y1), r, r))
    else:
        p.addRect(skia.Rect.MakeLTRB(x0, y0, x1, y1))
    return stroke(p, w, "butt", "miter" if r == 0 else "round")


def circle(cx, cy, r):
    p = skia.Path()
    p.addCircle(cx, cy, r)
    return p


def ring(cx, cy, r, w=2.4):
    return stroke(circle(cx, cy, r), w)


def arc(cx, cy, r, start_deg, sweep_deg, w=2.4, cap="round"):
    p = skia.Path()
    p.addArc(skia.Rect.MakeLTRB(cx - r, cy - r, cx + r, cy + r), start_deg, sweep_deg)
    return stroke(p, w, cap)


def transformed(path, sx=1.0, sy=1.0, tx=0.0, ty=0.0, rot_deg=0.0, cx=0.0, cy=0.0):
    m = skia.Matrix()
    m.setRotate(rot_deg, cx, cy)
    m.postScale(sx, sy)
    m.postTranslate(tx, ty)
    p = skia.Path(path)
    p.transform(m)
    return p


class Text:
    """A face set into cells."""

    def __init__(self, face: Typeface):
        self.face = face

    def run(self, s: str, cap: float, tracking: float = 0.08):
        """The string's outline at `cap` units of capital height, its left edge
        at 0 and baseline at 0, and its width."""
        k = cap / self.face.cap
        x = 0.0
        parts = []
        for ch in s:
            if ch == " ":
                x += cap * 0.35
                continue
            g = self.face.glyph(ch)
            b = g.computeTightBounds()
            parts.append(transformed(g, k, k, x - b.left() * k, 0))
            x += b.width() * k + cap * tracking
        return union(parts), max(0.0, x - cap * tracking)

    def fit(self, s, cap, cx, base, max_w=CW - 2 * OUTLINE - 0.5, tracking=0.08):
        """`s` centred on cx, squeezed to max_w if it is wider."""
        p, w = self.run(s, cap, tracking)
        sx = min(1.0, max_w / w) if w > 0 else 1.0
        return transformed(p, sx, 1, cx - w * sx / 2, base)

    def char(self, ch):
        """A letter, digit or punctuation mark in its cell."""
        g = self.face.glyph(ch)
        k = CAP / self.face.cap
        b = g.computeTightBounds()
        w = b.width() * k
        max_w = CW - 2 * OUTLINE - 0.6
        sx = min(1.0, max_w / w) if w > 0 else 1.0
        return transformed(g, k * sx, k, CW / 2 - (b.left() + b.width() / 2) * k * sx, BASE)


# --- the symbols ------------------------------------------------------------------
# Every symbol is a white shape; its shadow is added when it is drawn.


def arrow(index):
    """Betaflight's 16 direction arrows: 0x60 points down (south), each next
    one 22.5 degrees further toward east (right), 0x68 up: a head on a shaft."""
    a = math.radians(index * 22.5)
    d = (math.sin(a), math.cos(a))           # where it points, y down
    n = (-d[1], d[0])
    cx, cy = 12, 18
    L, head, half, shaft = 19.5, 9.0, 7.4, 2.9
    tip = (cx + d[0] * L / 2, cy + d[1] * L / 2)
    base = (tip[0] - d[0] * head, tip[1] - d[1] * head)
    tail = (cx - d[0] * (L / 2 - shaft / 2), cy - d[1] * (L / 2 - shaft / 2))
    return union([poly([tip, (base[0] + n[0] * half, base[1] + n[1] * half),
                        (base[0] - n[0] * half, base[1] - n[1] * half)]),
                  line(base[0] + d[0], base[1] + d[1], tail[0], tail[1], shaft, "round")])


def battery(level):
    """Upright battery nearly the cell's height: a thin outline, a hollow cap,
    filled from the bottom, level 0..6 sixths full."""
    x0, x1, y0, y1, w = 4.4, 19.6, 5.7, 35.6, 1.0
    parts = [rect_outline(x0 + w / 2, y0 + w / 2, x1 - w / 2, y1 - w / 2, w, 1.2),
             rect_outline(7.3, 2.9, 16.7, y0 + w / 2, w, 1.0)]
    if level > 0:
        top = y0 + w + (y1 - y0 - 2 * w) * (6 - level) / 6
        parts.append(rect(x0 + w, top, x1 - w, y1 - w))
    return union(parts)


def stacked(T, top, bottom, cap=9.3):
    """A unit as a fraction: `top` on its baseline over a bar, `bottom` centred
    under it."""
    low = T.fit(bottom, cap, 12, 0)
    b = low.computeTightBounds()
    low = transformed(low, ty=24.7 - (b.top() + b.bottom()) / 2)
    return union([T.fit(top, cap, 12, 15.3), rect(6.8, 17.4, 17.2, 18.6), low])


def label(T, s, max_w=19.0):
    """A small bold-looking caption (ALT, LAT, LQ...), centred in the cell."""
    return T.fit(s, 8.4, 12, 21.8, max_w, 0.1)


def italic(path, base, slant=0.2):
    m = skia.Matrix()
    m.setSkew(-slant, 0, 12, base)
    p = skia.Path(path)
    p.transform(m)
    return p


def bars(x0, base, heights, w=3.2, gap=1.6):
    return union([rect(x0 + i * (w + gap), base - h, x0 + i * (w + gap) + w, base, 0.5)
                  for i, h in enumerate(heights)])


def pin_shape(cx, cy, r, tip_y):
    """A map pin's silhouette: a circle tapering to a point below it."""
    D = tip_y - cy
    phi = math.acos(r / D)
    p1 = (cx - r * math.sin(phi), cy + r * math.cos(phi))
    p2 = (cx + r * math.sin(phi), cy + r * math.cos(phi))
    return union([circle(cx, cy, r), poly([(cx, tip_y), p1, p2])])


def symbols(T: Text):
    # Sizes are measured off HD goggles' recordings, in cell units (a cell is
    # 24 x 36; their digits stand 19 tall from y 8.5 to the baseline at 27.5,
    # as ours do): each symbol here is as big as theirs and sits where theirs does.
    s = {}
    s[0x01] = bars(1.7, 27.3, [6, 9.8, 13.6, 17.4], 3.2, 2.6)                         # RSSI
    s[0x02] = polyline([(17.3, 7.9), (5.8, 18.1), (17.3, 28.3)], 3.2, cap="butt", join="miter")  # AH right (<)
    s[0x03] = polyline([(5.8, 7.9), (17.3, 18.1), (5.8, 28.3)], 3.2, cap="butt", join="miter")   # AH left (>), CMS cursor
    # throttle: a bar and a bend, a dash, then the same turned half round
    c = (12, 18)
    th = [[(-7.3, -5.3), (-1.8, -10.6), (7.1, -10.6)], [(7.3, 5.3), (1.8, 10.6), (-7.1, 10.6)]]
    s[0x04] = union([polyline([(c[0] + x, c[1] + y) for x, y in q], 3.1, cap="butt", join="miter") for q in th]
                    + [rect(c[0] - 3.1, c[1] - 1.55, c[0] + 3.1, c[1] + 1.55, 1.0)])
    house = union([poly([(3, 19), (12, 10.6), (21, 19)]), rect(6, 16, 18, 28.4)])       # over home: a house
    house = skia.Op(house, union([rect(7.6, 19, 11.8, 23.2), rect(14.3, 21, 16, 28.6)]), skia.PathOp.kDifference_PathOp)
    s[0x05] = transformed(union([house, rect(8.9, 20.3, 10.5, 21.9)]), 0.85, 0.85, 1.8, 3.2)
    s[0x06] = italic(T.fit("v", 13.7, 12, 29.3), 29.3)                                  # volts
    s[0x07] = union([T.fit("MA", 8.5, 12, 15.3), T.fit("h", 10, 12, 28.6)])             # mAh
    s[0x08] = ring(12, 9.5, 2.2, 1.4)                                                   # stick sprite high, degree
    s[0x09] = circle(12, 18, 2.6)                                                       # stick sprite mid
    s[0x0A] = circle(12, 27, 2.6)                                                       # stick sprite low
    s[0x0B] = union([line(12, 0, 12, 36, 1.5, "butt"), line(0, 18, 24, 18, 1.5, "butt")])  # stick centre
    s[0x0C] = T.fit("M", 12, 12, 28.3)                                                  # metres
    s[0x0D] = union([ring(5.8, 11.3, 1.6, 1.0), T.fit("F", 12.4, 13.5, 27)])
    s[0x0E] = union([ring(5.8, 11.3, 1.6, 1.0), T.fit("C", 12.4, 13.5, 27)])
    s[0x0F] = T.fit("ft", 13.2, 12, 24.6)
    s[0x10] = union([rect_outline(6, 8, 18, 29, 1.6, 1.2),                              # blackbox log
                     line(8.8, 13.5, 15.2, 13.5, 1.5), line(8.8, 18.5, 15.2, 18.5, 1.5), line(8.8, 23.5, 12.5, 23.5, 1.5)])
    # home: a solid pin round an open disc, a bold narrow H in it
    pin = skia.Op(pin_shape(12, 14, 9.4, 29.7), circle(12, 14, 7.45), skia.PathOp.kDifference_PathOp)
    s[0x11] = union([pin, rect(8.85, 9.6, 10.45, 18.4, 0.2), rect(13.55, 9.6, 15.15, 18.4, 0.2),
                     rect(10, 13.3, 14, 14.7)])
    s[0x12] = union([arc(12, 15.5, 6, 120, 280, 1.8),                                    # RPM: a turning arrow
                     poly([(18.6, 11.2), (19.6, 17.8), (13.9, 14.6)]), T.fit("RPM", 6, 12, 30.5)])
    s[0x13] = union([rect(7.05, 16.75, 16.95, 19.25, 0.5), circle(12, 0, 1.3), circle(12, 36, 1.3)])  # sidebar
    s[0x14] = label(T, "ROL")
    s[0x15] = label(T, "PIT")
    s[0x16] = line(12, 0, 12, 36, 1.5, "butt")                                          # stick vertical
    s[0x17] = line(0, 18, 24, 18, 1.5, "butt")                                          # stick horizontal
    for code, ch in ((0x18, "N"), (0x19, "S"), (0x1A, "E"), (0x1B, "W")):               # compass bar
        s[code] = union([T.fit(ch, 14, 12, 31), line(12, 3, 12, 8.5, 1.6)])
    s[0x1C] = line(12, 3, 12, 13, 1.6)                                                  # compass, long tick
    s[0x1D] = line(12, 3, 12, 8.5, 1.6)                                                 # compass, short tick
    # 0x1E 0x1F: a satellite across two cells (made in satellite())
    flag = [line(6, 8, 6, 29, 1.6)]                                                     # 0x24 checkered flag
    for r in range(3):
        for c2 in range(3):
            if (r + c2) % 2 == 0:
                flag.append(rect(7 + c2 * 4, 8 + r * 4, 7 + (c2 + 1) * 4, 8 + (r + 1) * 4))
    flag.append(rect_outline(7, 8, 19, 20, 1.0))
    s[0x24] = union(flag)
    for i in range(16):
        s[0x60 + i] = arrow(i)
    a45 = math.radians(-48)                                                             # speed: a gauge
    s[0x70] = union([arc(12, 20.5, 6.9, 172, 196, 2.6, "butt"),
                     line(12 + 1.0 * math.cos(a45), 20.5 + 1.0 * math.sin(a45),
                          12 + 6.0 * math.cos(a45), 20.5 + 6.0 * math.sin(a45), 2.4, "butt")])
    # total distance: a loop round to an arrow pointing back
    loop = skia.Path()
    loop.moveTo(6.1, 18.2)
    loop.lineTo(6.1, 15.5)
    loop.arcTo(skia.Rect.MakeLTRB(6.1, 9.6, 17.9, 21.4), 180, 180, False)
    loop.lineTo(17.9, 20.4)
    loop.lineTo(11.4, 20.4)
    s[0x71] = union([stroke(loop, 2.8, "butt", "round"), poly([(7.2, 20.4), (11.9, 16.6), (11.9, 24.2)])])
    # 0x72..0x74: the crosshair, across three cells (made in crosshair())
    s[0x75] = poly([(5.1, 9.3), (12, 7.3), (18.9, 9.3), (12, 1.8)])                    # small arrow up
    s[0x76] = poly([(5.1, 26.7), (12, 28.7), (18.9, 26.7), (12, 34.2)])                 # small arrow down
    s[0x77] = polyline([(9, 14), (14, 18), (9, 22)], 1.8)
    s[0x78] = polyline([(15, 14), (10, 18), (15, 22)], 1.8)
    s[0x79] = union([ring(12, 19.5, 7, 1.8), line(12, 19.5, 12, 15, 1.6),               # previous lap: stopwatch
                     line(10, 9.5, 14, 9.5, 1.8), line(16, 22.5, 12, 19.5, 1.6)])
    # temperature: a thermometer, a bulb under a stem with ticks
    s[0x7A] = union([rect(9.35, 5.5, 12.65, 26, 1.65), circle(11, 27.45, 4.45)]
                    + [rect(12.4, y - 0.45, 14.4, y + 0.45) for y in (9, 11.3, 13.6, 15.9, 18.2)])
    s[0x7B] = union([T.fit("LQ", 7.8, 12, 15.8), bars(6.3, 28, [4, 6, 8, 10], 1.9, 1.25)])
    s[0x7C] = line(12, 10, 12, 31, 2.2)
    s[0x7D] = T.fit("km", 13.2, 12, 24.6)
    s[0x7E] = T.fit("mi", 13.2, 12, 24.6)
    s[0x7F] = label(T, "ALT")
    for i in range(9):                                                                  # artificial horizon
        y = 3 + i * (30 / 8)
        s[0x80 + i] = rect(8.7, y - 1.25, 15.3, y + 1.25, 0.6)                              # a short dash
    s[0x89] = label(T, "LAT")
    top, bottom = 11, 25                                                                # progress bar
    s[0x8A] = union([line(6, top, 6, bottom, 1.7, "square"), line(6, top, 24, top, 1.7, "butt"),
                     line(6, bottom, 24, bottom, 1.7, "butt")])
    frame = [line(0, top, 24, top, 1.7, "butt"), line(0, bottom, 24, bottom, 1.7, "butt")]
    s[0x8B] = union(frame + [rect(0, top + 3, 24, bottom - 3)])
    s[0x8C] = union(frame + [rect(0, top + 3, 12, bottom - 3)])
    s[0x8D] = union(frame)
    s[0x8E] = union([line(18, top, 18, bottom, 1.7, "square"), line(0, top, 18, top, 1.7, "butt"),
                     line(0, bottom, 18, bottom, 1.7, "butt")])
    s[0x8F] = union([line(14, top, 14, bottom, 1.7, "square"), line(0, top, 14, top, 1.7, "butt"),
                     line(0, bottom, 14, bottom, 1.7, "butt")])
    for i in range(7):                                                                  # battery levels
        s[0x90 + i] = battery(6 - i)
    s[0x97] = battery(6)                                                                # main battery: a full one
    s[0x98] = label(T, "LON")
    s[0x99] = stacked(T, "ft", "s")
    s[0x9A] = T.fit("A", 8.4, 12, 21.8)
    s[0x9B] = union([T.fit("on", 9, 12, 16.9), T.fit("min", 9, 12, 25.9)])
    s[0x9C] = union([T.fit("fly", 9, 12, 16.9), T.fit("min", 9, 12, 25.9)])
    s[0x9D] = stacked(T, "mi", "h")
    s[0x9E] = stacked(T, "km", "h")
    s[0x9F] = stacked(T, "m", "s")
    return s


def satellite():
    """0x1E and 0x1F: a satellite with its signal, 48 units wide: about 20
    units square, centred on the line between the two cells."""
    body = union([rect(-9.2, -2.5, 9.2, 2.5, 0.6), rect(-3.5, -5, 3.5, 2, 1), circle(0, 1.5, 3.6)])
    waves = union([arc(0, 3.5, 4.6, 45, 90, 2.2), arc(0, 3.5, 9, 45, 90, 2.2)])
    sat = transformed(union([body, waves]), rot_deg=45)
    b = sat.computeTightBounds()
    return transformed(sat, tx=24 - (b.left() + b.right()) / 2, ty=16.5 - (b.top() + b.bottom()) / 2)


def crosshair():
    """0x72..0x74: four thin arms round a dot, 72 units wide: about 30 units
    across, so the arms reach a little into the side cells. Drawn whole and
    cut into cells, so no edge runs across an arm where two cells meet."""
    cx, cy, r0, r1, w = 36, 18, 6.5, 14.5, 1.7
    return union([line(cx - r1, cy, cx - r0, cy, w), line(cx + r0, cy, cx + r1, cy, w),
                  line(cx, cy - r1, cx, cy - r0, w), line(cx, cy + r0, cx, cy + r1, w),
                  circle(cx, cy, 1.5)])


def logo(T: Text, face_heavy: Typeface):
    """0xA0..0xFF: Betaflight's boot logo slots, 24 x 4 cells: libfpv's name."""
    W, H = 24 * CW, 4 * CH
    k = 78 / face_heavy.cap
    parts, x = [], 0.0
    for ch in "libfpv":
        g = face_heavy.glyph(ch)
        b = g.computeTightBounds()
        parts.append(transformed(g, k, k, x - b.left() * k, 0))
        x += b.width() * k + 7
    word = union(parts)
    w = x - 7
    word = transformed(word, 1, 1, (W - w) / 2, 98)
    # a thin rule under it, with a gap for a small crosshair
    cx = W / 2
    rule = union([line(cx - 150, 124, cx - 16, 124, 2.4), line(cx + 16, 124, cx + 150, 124, 2.4),
                  ring(cx, 124, 6.5, 2.4), circle(cx, 124, 1.8)])
    return union([word, rule]), W, H


# --- rendering -----------------------------------------------------------------


# symbols' own dark parts (code -> outline), drawn under their white
DARK = {}


def render(path: skia.Path, px_w: int, px_h: int, scale: float, ox=0.0, oy=0.0, dark=None):
    """The shape white over its shadow, as (luma, alpha) arrays. Goggles light
    their OSD from the top left: a soft shadow falls down and to the right,
    with a faint edge all round so white reads over a bright sky. `dark`:
    more of the shape's own, drawn dark (the pin's inner gap)."""
    surf = skia.Surface(px_w, px_h)
    c = surf.getCanvas()
    c.clear(skia.ColorTRANSPARENT)
    c.translate(-ox * scale, -oy * scale)
    c.scale(scale, scale)
    ink = skia.Color(8, 10, 12, 255)
    halo = skia.Paint(AntiAlias=True, Color=skia.ColorSetA(ink, HALO_ALPHA), Style=skia.Paint.kStroke_Style,
                      StrokeWidth=OUTLINE * 2, StrokeJoin=skia.Paint.kRound_Join)
    c.drawPath(path, halo)
    shadow = skia.Paint(AntiAlias=True, Color=skia.ColorSetA(ink, SHADOW_ALPHA),
                        MaskFilter=skia.MaskFilter.MakeBlur(skia.kNormal_BlurStyle, SHADOW_BLUR))
    grown = skia.Op(path, stroke(path, SHADOW_GROW * 2), skia.PathOp.kUnion_PathOp) or path
    c.save()
    c.translate(*SHADOW_OFFSET)
    c.drawPath(grown, shadow)
    c.restore()
    if dark is not None:
        c.drawPath(dark, skia.Paint(AntiAlias=True, Color=skia.ColorSetA(ink, DARK_ALPHA)))
    c.drawPath(path, skia.Paint(AntiAlias=True, Color=skia.ColorWHITE))
    img = surf.makeImageSnapshot().toarray(colorType=skia.kRGBA_8888_ColorType,
                                            alphaType=skia.kUnpremul_AlphaType)
    return img[:, :, 0].copy(), img[:, :, 3].copy()


def build_font(inter: Path, barlow: Path):
    face = Typeface(barlow)
    heavy = Typeface(inter, 800)
    T = Text(face)
    shapes = {}
    for code in range(0x21, 0x60):
        ch = chr(code)
        if code in face.cmap and code != 0x24:
            shapes[code] = T.char(ch)
    shapes.update(symbols(T))
    sat = satellite()
    cross = crosshair()
    logo_path, LW, LH = logo(T, heavy)
    atlases = []
    for gw, gh in SIZES:
        sc = gw / CW
        L = np.zeros((gh * 16, gw * 16), np.uint8)
        A = np.zeros_like(L)

        def put(code, lum, alp):
            x, y = (code % 16) * gw, (code // 16) * gh
            L[y:y + gh, x:x + gw] = lum
            A[y:y + gh, x:x + gw] = alp

        for code, p in shapes.items():
            put(code, *render(p, gw, gh, sc, dark=DARK.get(code)))
        for i, code in enumerate((0x1E, 0x1F)):
            put(code, *render(sat, gw, gh, sc, ox=i * CW))
        for i, code in enumerate((0x72, 0x73, 0x74)):
            put(code, *render(cross, gw, gh, sc, ox=i * CW))
        lum, alp = render(logo_path, int(LW * sc), int(LH * sc), sc)
        for i in range(96):
            r, c = divmod(i, 24)
            put(0xA0 + i, lum[r * gh:(r + 1) * gh, c * gw:(c + 1) * gw], alp[r * gh:(r + 1) * gh, c * gw:(c + 1) * gw])
        atlases.append((gw, gh, L, A))
    return atlases, sorted(set(symbols(T)) | {0x1E, 0x1F, 0x72, 0x73, 0x74} | set(range(0xA0, 0x100)))


def encode(atlases) -> bytes:
    """libfpv's .osdfont: "LFPVOSD1", u32 size count, per size u32 glyph width
    and height, then one zstd frame: per size a 16 x 16 glyph atlas, row
    major, two bytes a pixel (luma, straight alpha)."""
    head = b"LFPVOSD1" + struct.pack("<I", len(atlases))
    payload = bytearray()
    for gw, gh, L, A in atlases:
        head += struct.pack("<II", gw, gh)
        payload += np.stack([L, A], axis=-1).tobytes()
    return head + zstandard.ZstdCompressor(level=19).compress(bytes(payload))


def preview(atlases, path: Path):
    """The 36 x 54 atlas, and below it a sample HD screen (53 x 20 cells) on
    a grey-blue sky."""
    gw, gh, L, A = atlases[-1]
    cols, rows = 53, 20
    screen = [" " * cols for _ in range(rows)]

    def at(x, y, text):
        row = screen[y]
        screen[y] = row[:x] + text + row[x + len(text):]

    at(2, 0, "LIBFPV"), at(22, 0, "\x1b\x1d\x1c\x1d\x18\x1d\x1c\x1d\x1a")
    at(1, 1, "\x01-67"), at(1, 2, "\x7b2:100"), at(1, 3, "\x1e\x1f15"), at(1, 4, "\x7a 31\x0e")
    at(1, 10, "\x71 1.2\x7d"), at(1, 11, "\x9b01:46"), at(1, 12, "\x7f 12.4\x0c"), at(1, 13, "\x7652\x9f")
    at(1, 15, "\x9716.4\x06"), at(3, 16, "742\x07")
    at(46, 1, "\x904.12\x06"), at(46, 2, "\x9313.2\x9a"), at(46, 3, "\x70 47\x9e")
    at(20, 9, "\x03"), at(32, 9, "\x02"), at(19, 8, "\x13"), at(19, 9, "\x13"), at(19, 10, "\x13")
    at(33, 8, "\x13"), at(33, 9, "\x13"), at(33, 10, "\x13"), at(22, 8, "\x84\x84\x84\x84\x84\x84\x84\x84\x84")
    at(25, 9, "\x72\x73\x74"), at(21, 11, "LOW BATTERY")
    at(26, 17, "\x05"), at(24, 18, "\x11152\x0c\x6b")
    at(46, 16, "\x04 42"), at(46, 17, "AIR"), at(46, 19, "\x9c3:41")
    at(22, 19, "PILOT")
    for i in range(4):
        at(14, 3 + i, "".join(chr(0xA0 + i * 24 + c) for c in range(24)))
    sw, sh = cols * gw // 2, rows * gh // 2          # at the 24 x 36 size
    g24, h24, L24, A24 = atlases[0]
    canvas_l = np.zeros((rows * h24, cols * g24), np.float32)
    canvas_a = np.zeros_like(canvas_l)
    for y, row in enumerate(screen):
        for x, ch in enumerate(row):
            c = ord(ch)
            if c in (0, 0x20):
                continue
            ax, ay = (c % 16) * g24, (c // 16) * h24
            canvas_l[y * h24:(y + 1) * h24, x * g24:(x + 1) * g24] = L24[ay:ay + h24, ax:ax + g24]
            canvas_a[y * h24:(y + 1) * h24, x * g24:(x + 1) * g24] = A24[ay:ay + h24, ax:ax + g24]
    W = max(gw * 16, cols * g24 + 48)
    H = gh * 16 + rows * h24 + 72
    rgb = np.empty((H, W, 3), np.float32)
    rgb[:] = (96, 122, 150)

    def blend(lum, alp, x, y):
        a = alp.astype(np.float32)[..., None] / 255
        h, w = lum.shape
        rgb[y:y + h, x:x + w] = rgb[y:y + h, x:x + w] * (1 - a) + lum.astype(np.float32)[..., None] * a

    blend(L, A, 0, 0)
    rgb[gh * 16 + 24:, :] = (70, 92, 70)
    blend(canvas_l, canvas_a, 24, gh * 16 + 48)
    img = np.concatenate([rgb.clip(0, 255).astype(np.uint8), np.full((H, W, 1), 255, np.uint8)], -1)
    skia.Image.fromarray(np.ascontiguousarray(img)).save(str(path), skia.kPNG)


def verify_no_bf_match(atlases, codes):
    """No symbol of ours (`codes`: the slots drawn here, not Inter's letters,
    whose plain shapes such as I can equal anyone's), scaled to 12 x 18 and
    thresholded, equals one of Betaflight's MCM glyphs."""
    mcm = []
    for name in ("betaflight-default.mcm",):
        lines = (ROOT / "assets" / "fonts" / name).read_text().split()[1:]
        for g in range(256):
            px = np.zeros((18, 12), bool)
            for p in range(12 * 18):
                v = (int(lines[g * 64 + p // 4], 2) >> (6 - 2 * (p % 4))) & 3
                px[p // 12, p % 12] = v == 2
            if px.any():
                mcm.append(px)
    gw, gh, L, A = atlases[0]
    bad = []
    for code in codes:
        x, y = (code % 16) * gw, (code // 16) * gh
        cell = (A[y:y + gh, x:x + gw].astype(np.float32) * L[y:y + gh, x:x + gw] / 255.0)
        small = cell.reshape(18, gh // 18, 12, gw // 12).mean(axis=(1, 3)) > 127
        if small.any() and any((small == m).all() for m in mcm):
            bad.append(code)
    return bad


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="fail if the committed font differs from a fresh build")
    ap.add_argument("--inter", type=Path, help="InterVariable.ttf, the logo's (default: download Inter 4.1)")
    ap.add_argument("--barlow", type=Path, help="BarlowSemiCondensed-SemiBold.ttf, the letters' (default: download Barlow 1.422)")
    args = ap.parse_args()
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / "libfpv-osdfont"
    atlases, drawn = build_font(args.inter or inter_path(cache), args.barlow or barlow_path(cache))
    bad = verify_no_bf_match(atlases, drawn)
    if bad:
        sys.exit("glyphs equal to Betaflight's: " + ", ".join("0x%02X" % c for c in bad))
    data = encode(atlases)
    if args.check:
        if not OUT.exists() or OUT.read_bytes() != data:
            sys.exit(f"{OUT} is stale: run tools/osdfont-hd/build.py")
        print("up to date")
        return
    OUT.write_bytes(data)
    preview(atlases, PREVIEW)
    print(f"wrote {OUT} ({len(data)} bytes) and {PREVIEW}")


if __name__ == "__main__":
    main()
