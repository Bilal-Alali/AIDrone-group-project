#!/usr/bin/env python3
"""Erzeugt aus einer gespeicherten Karte (PGM+YAML) ein sauberes PNG fuer Doku und Praesentation.

Bereinigung (nur Darstellung, die PGM bleibt unveraendert):
  - belegte Flecken < --min-blob Zellen werden entfernt (Rauschen, Ausreisser)
  - kleine unbekannte Loecher < --fill-holes Zellen innerhalb freier Flaeche werden frei
  - Zuschnitt auf den bekannten Bereich plus Rand
Beschriftung: Massstabsbalken, Aufloesung, 1-m-Raster, Achsen (x, y) und Startpunkt (0,0).

  python3 tools/map/map_to_png.py maps/raum1.yaml                 -> maps/raum1.png
  python3 tools/map/map_to_png.py maps/raum1.yaml -o doku.png --scale 6 --no-grid
"""
import argparse
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from maplib import FREE, OCC, UNK, GridMap, components  # noqa: E402

COL_OCC, COL_FREE, COL_UNK = (25, 25, 25), (255, 255, 255), (215, 218, 222)
COL_GRID, COL_AXIS_X, COL_AXIS_Y = (200, 210, 230), (200, 40, 40), (40, 150, 40)


def clean(grid, min_blob, fill_holes):
    g = grid.copy()
    removed = filled = 0
    if min_blob > 1:
        for r, c in components(g == OCC):
            if len(r) < min_blob:
                g[r, c] = FREE if np.mean(_ring(grid, r, c) == FREE) > 0.5 else UNK
                removed += len(r)
    if fill_holes > 0:
        h, w = g.shape
        for r, c in components(g == UNK, connectivity=4):
            touches_border = r.min() == 0 or c.min() == 0 or r.max() == h - 1 or c.max() == w - 1
            if len(r) < fill_holes and not touches_border and np.all(_ring(g, r, c) != UNK):
                g[r, c] = FREE
                filled += len(r)
    return g, removed, filled


def _ring(g, r, c):
    """Werte der direkten Nachbarzellen einer Komponente (ohne die Komponente selbst)."""
    h, w = g.shape
    mask = np.zeros_like(g, bool)
    mask[r, c] = True
    ring = np.zeros_like(mask)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            ring[max(0, dr):h + min(0, dr), max(0, dc):w + min(0, dc)] |= \
                mask[max(0, -dr):h - max(0, dr), max(0, -dc):w - max(0, dc)]
    return g[ring & ~mask]


def font(size):
    try:
        return ImageFont.load_default(size=size)
    except TypeError:                      # Pillow < 10.1
        return ImageFont.load_default()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('yaml')
    p.add_argument('-o', '--out', help='PNG-Datei (Standard: neben der YAML)')
    p.add_argument('--scale', type=int, default=4, help='Pixel pro Kartenzelle im PNG')
    p.add_argument('--min-blob', type=int, default=4, help='belegte Flecken kleiner als N Zellen entfernen')
    p.add_argument('--fill-holes', type=int, default=20, help='unbekannte Loecher kleiner als N Zellen fuellen')
    p.add_argument('--margin', type=float, default=0.5, help='Rand um den bekannten Bereich [m]')
    p.add_argument('--no-grid', action='store_true')
    p.add_argument('--raw', action='store_true', help='keine Bereinigung')
    p.add_argument('--title', default=None)
    a = p.parse_args()

    m = GridMap(a.yaml)
    g, removed, filled = (m.grid, 0, 0) if a.raw else clean(m.grid, a.min_blob, a.fill_holes)

    known = np.argwhere(g != UNK)
    if len(known) == 0:
        sys.exit('Karte enthaelt keine bekannten Zellen')
    mc = int(round(a.margin / m.res))
    r0, c0 = np.maximum(known.min(0) - mc, 0)
    r1, c1 = np.minimum(known.max(0) + mc + 1, g.shape)
    sub = g[r0:r1, c0:c1]

    rgb = np.empty(sub.shape + (3,), np.uint8)
    rgb[sub == UNK], rgb[sub == FREE], rgb[sub == OCC] = COL_UNK, COL_FREE, COL_OCC
    s = a.scale
    img = Image.fromarray(np.kron(rgb, np.ones((s, s, 1), np.uint8)))

    def to_px(x, y):                       # Weltkoordinate -> PNG-Pixel
        u, v = (x - m.origin[0]) / m.res - c0, (m.h - (y - m.origin[1]) / m.res) - r0
        return u * s, v * s

    d = ImageDraw.Draw(img)
    W, H = img.size
    x_min, y_top = m.pix_to_world(c0, r0)
    x_max, y_bot = m.pix_to_world(c1 - 1, r1 - 1)
    if not a.no_grid:                      # 1-m-Raster hinter die Waende legen
        grid_layer = Image.new('RGBA', img.size, (0, 0, 0, 0))
        gd = ImageDraw.Draw(grid_layer)
        for gx in np.arange(np.ceil(x_min), x_max + 1e-9):
            u, _ = to_px(gx, 0)
            gd.line([(u, 0), (u, H)], fill=COL_GRID + (255,), width=1)
        for gy in np.arange(np.ceil(y_bot), y_top + 1e-9):
            _, v = to_px(0, gy)
            gd.line([(0, v), (W, v)], fill=COL_GRID + (255,), width=1)
        walls = Image.fromarray(np.kron((sub == OCC).astype(np.uint8) * 255, np.ones((s, s), np.uint8)))
        base = img.convert('RGBA')
        base.alpha_composite(grid_layer)
        base.paste(Image.new('RGBA', img.size, COL_OCC + (255,)), mask=walls)
        img = base.convert('RGB')
        d = ImageDraw.Draw(img)

    # Startpunkt (0,0) und Achsen x (rot), y (gruen), je 0.5 m
    ox, oy = to_px(0.0, 0.0)
    if 0 <= ox < W and 0 <= oy < H:
        L = 0.5 / m.res * s
        d.line([(ox, oy), (ox + L, oy)], fill=COL_AXIS_X, width=max(2, s // 2))
        d.line([(ox, oy), (ox, oy - L)], fill=COL_AXIS_Y, width=max(2, s // 2))
        d.ellipse([ox - s, oy - s, ox + s, oy + s], outline=(0, 0, 0), width=2)

    # Legende unten: Massstabsbalken, darunter Info-Text (bricht bei schmalen Karten um)
    fs = max(12, 4 * s)
    pad = fs
    f = font(fs)
    w_m, h_m = sub.shape[1] * m.res, sub.shape[0] * m.res
    title = a.title or os.path.splitext(os.path.basename(a.yaml))[0]
    parts = [title, f'Aufloesung {m.res:g} m/Zelle', f'Ausschnitt {w_m:.1f} x {h_m:.1f} m']
    if not a.no_grid:
        parts.append('Raster 1 m')
    measure = ImageDraw.Draw(Image.new('RGB', (1, 1)))
    lines, cur = [], ''
    for part in parts:
        cand = part if not cur else cur + '   |   ' + part
        if cur and measure.textlength(cand, font=f) > W - 2 * pad:
            lines.append(cur)
            cur = part
        else:
            cur = cand
    lines.append(cur)
    footer = Image.new('RGB', (W, pad + 2 * fs + pad // 2 + len(lines) * (fs + 4) + pad), (255, 255, 255))
    fd = ImageDraw.Draw(footer)
    bar_m = 1.0 if W / s * m.res > 3 else 0.5
    bar = bar_m / m.res * s
    y = pad
    fd.rectangle([pad, y, pad + bar / 2, y + fs // 2], fill=(0, 0, 0))
    fd.rectangle([pad + bar / 2, y, pad + bar, y + fs // 2], outline=(0, 0, 0), width=2)
    fd.text((pad, y + fs // 2 + 4), '0', fill=(0, 0, 0), font=f)
    fd.text((pad + bar - measure.textlength(f'{bar_m:g} m', font=f) / 2, y + fs // 2 + 4),
            f'{bar_m:g} m', fill=(0, 0, 0), font=f)
    y += 2 * fs + pad // 2
    for line in lines:
        fd.text((pad, y), line, fill=(0, 0, 0), font=f)
        y += fs + 4
    out_img = Image.new('RGB', (W, H + footer.size[1]), (255, 255, 255))
    out_img.paste(img, (0, 0))
    out_img.paste(footer, (0, H))

    out = a.out or os.path.splitext(a.yaml)[0] + '.png'
    out_img.save(out)
    print(f'{out}: {out_img.size[0]}x{out_img.size[1]} px, {s} px/Zelle, '
          f'{removed} Rauschzellen entfernt, {filled} Lochzellen gefuellt')


if __name__ == '__main__':
    main()
