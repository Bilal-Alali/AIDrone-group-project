#!/usr/bin/env python3
"""Kennzahlen fuer eine oder mehrere Karten (PGM+YAML), um Parameter objektiv zu vergleichen.

Ohne Referenz (echte Aufnahmen):
  belegt/frei     Zellen, bekannte Flaeche in m^2
  vereinzelt      belegte Zellen ohne belegten Nachbarn (Rauschen) in % der belegten Zellen
  Flecken         belegte Komponenten mit weniger als 5 Zellen (Rauschen, Ausreisser)
  Wanddicke       belegte Zellen pro Grenzkante belegt->frei. Ca. 1 = scharfe Wand,
                  deutlich > 1.5 = verschmierte oder doppelte Waende (Neigung, Drift).
Mit --truth <bag>_truth.json (synthetische Bags aus make_synthetic_bag.py):
  Abw. mittel/p95 Abstand belegter Zellen zur echten Wand [m]
  fehlbelegt      Anteil belegter Zellen > 0.15 m von jeder Wand
  Abdeckung       Anteil der Wandlaenge mit belegter Zelle innerhalb 0.10 m
  Leck            freie Zellen ausserhalb des Raums oder in Hindernissen (m^2)

  python3 tools/map/map_stats.py maps/replay/*.yaml
  python3 tools/map/map_stats.py maps/replay/sim_*.yaml --truth bags/sim_handheld_truth.json
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from maplib import FREE, OCC, GridMap, components, neighbor_count  # noqa: E402


def basic_stats(m):
    occ, free = m.grid == OCC, m.grid == FREE
    n_occ = int(occ.sum())
    nb = neighbor_count(occ)
    isolated = int((occ & (nb == 0)).sum())
    specks = sum(1 for r, _ in components(occ) if len(r) < 5)
    # Grenzkanten belegt<->frei (4er-Nachbarschaft)
    edges = int((occ[:, :-1] & free[:, 1:]).sum() + (free[:, :-1] & occ[:, 1:]).sum()
                + (occ[:-1, :] & free[1:, :]).sum() + (free[:-1, :] & occ[1:, :]).sum())
    return {
        'belegt': n_occ,
        'frei_m2': free.sum() * m.res ** 2,
        'vereinzelt_%': 100.0 * isolated / max(n_occ, 1),
        'flecken': specks,
        'wanddicke': n_occ / max(edges, 1),
    }


def _seg_dist(px, py, segs):
    """Minimaler Abstand von Punkten (N) zu Segmenten (M,2,2)."""
    a, b = segs[:, 0], segs[:, 1]
    ab = b - a
    best = np.full(len(px), np.inf)
    for i in range(len(segs)):
        t = ((px - a[i, 0]) * ab[i, 0] + (py - a[i, 1]) * ab[i, 1]) / max(ab[i] @ ab[i], 1e-12)
        t = np.clip(t, 0, 1)
        d = np.hypot(px - (a[i, 0] + t * ab[i, 0]), py - (a[i, 1] + t * ab[i, 1]))
        best = np.minimum(best, d)
    return best


def _closest_on_segs(px, py, segs):
    a, b = segs[:, 0], segs[:, 1]
    ab = b - a
    best = np.full(len(px), np.inf)
    cx, cy = np.zeros(len(px)), np.zeros(len(px))
    for i in range(len(segs)):
        t = np.clip(((px - a[i, 0]) * ab[i, 0] + (py - a[i, 1]) * ab[i, 1]) / max(ab[i] @ ab[i], 1e-12), 0, 1)
        qx, qy = a[i, 0] + t * ab[i, 0], a[i, 1] + t * ab[i, 1]
        d = np.hypot(px - qx, py - qy)
        better = d < best
        best[better], cx[better], cy[better] = d[better], qx[better], qy[better]
    return cx, cy, best


def _align(ox, oy, segs, room, boxes, iters=40):
    """Starre 2D-Ausrichtung der Wahrheit auf die belegten Zellen (getrimmtes Punkt-zu-Segment-ICP)."""
    if len(ox) < 10:
        return segs, room, boxes, (0.0, 0.0)
    R, t = np.eye(2), np.zeros(2)
    pts = np.c_[ox, oy]
    for _ in range(iters):
        # Kartenpunkte in den Wahrheits-Frame zurueck: p_w = R^T (p - t)
        pw = (pts - t) @ R
        cx, cy, d = _closest_on_segs(pw[:, 0], pw[:, 1], segs)
        keep = d <= np.percentile(d, 80)
        src, dst = np.c_[cx, cy][keep], pts[keep]       # Wahrheit -> Karte
        ms, md = src.mean(0), dst.mean(0)
        U, _, Vt = np.linalg.svd((src - ms).T @ (dst - md))
        Rn = (U @ Vt).T
        if np.linalg.det(Rn) < 0:
            Vt[-1] *= -1
            Rn = (U @ Vt).T
        R, t = Rn, md - Rn @ ms
    tf = lambda p: np.asarray(p) @ R.T + t  # noqa: E731
    segs = tf(segs.reshape(-1, 2)).reshape(-1, 2, 2)
    shift = (float(np.linalg.norm(t)), float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))))
    return segs, tf(room), [tf(b) for b in boxes], shift


def _inside(px, py, poly):
    poly = np.asarray(poly, float)
    inside = np.zeros(len(px), bool)
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        cross = ((yi > py) != (yj > py)) & (px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi)
        inside ^= cross
        j = i
    return inside


def truth_stats(m, truth):
    x0, y0, th = truth['start_pose']
    c, s = math.cos(-th), math.sin(-th)

    def to_map(pts):
        p = np.asarray(pts, float) - [x0, y0]
        return np.c_[c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]]

    segs = to_map(np.asarray(truth['segments']).reshape(-1, 2)).reshape(-1, 2, 2)
    room = to_map(truth['room'])
    boxes = [to_map([(a[0], a[1]), (b[0], a[1]), (b[0], b[1]), (a[0], b[1])])
             for a, b in truth['boxes']]

    v, u = np.nonzero(m.grid == OCC)
    ox, oy = m.pix_to_world(u, v)
    # Der Ursprung der Karte ist willkuerlich (Pose beim ersten Scan). Damit ein globaler
    # Versatz nicht als Kartenfehler zaehlt, wird die Wahrheit per ICP auf die Karte gelegt.
    segs, room, boxes, shift = _align(ox, oy, segs, room, boxes)
    d = _seg_dist(ox, oy, segs)

    # Wandabdeckung: Stuetzpunkte entlang der Waende, belegte Zelle innerhalb 0.10 m?
    occ_xy = np.c_[ox, oy]
    covered = total = 0
    for a, b in segs:
        n = max(2, int(np.linalg.norm(b - a) / m.res))
        pts = a + np.linspace(0, 1, n)[:, None] * (b - a)
        for p in pts:
            total += 1
            if len(occ_xy) and np.min(np.hypot(*(occ_xy - p).T)) < 0.10:
                covered += 1

    # Freie Zellen ausserhalb des Raums / in Hindernissen (mit 0.15 m Toleranz)
    fv, fu = np.nonzero(m.grid == FREE)
    fx, fy = m.pix_to_world(fu, fv)
    bad = ~_inside(fx, fy, room)
    for bx in boxes:
        bad |= _inside(fx, fy, bx)
    bad &= _seg_dist(fx, fy, segs) > 0.15
    return {
        'icp_versatz_m': shift[0], 'icp_drehung_grad': shift[1],
        'abw_mittel_m': float(d.mean()) if len(d) else float('nan'),
        'abw_p95_m': float(np.percentile(d, 95)) if len(d) else float('nan'),
        'fehlbelegt_%': 100.0 * float((d > 0.15).mean()) if len(d) else float('nan'),
        'abdeckung_%': 100.0 * covered / max(total, 1),
        'leck_m2': float(bad.sum() * m.res ** 2),
    }


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('maps', nargs='+', help='YAML-Dateien der Karten')
    p.add_argument('--truth', help='<bag>_truth.json eines synthetischen Bags')
    p.add_argument('--csv', help='Ergebnisse zusaetzlich als CSV schreiben')
    a = p.parse_args()
    truth = json.load(open(a.truth)) if a.truth else None

    rows = []
    for y in a.maps:
        try:
            m = GridMap(y)
        except (KeyError, TypeError):
            print(f'uebersprungen (keine Karten-YAML): {y}', file=sys.stderr)
            continue
        r = {'karte': os.path.splitext(os.path.basename(y))[0], **basic_stats(m)}
        if truth:
            r.update(truth_stats(m, truth))
        rows.append(r)

    if not rows:
        sys.exit('keine Karten gefunden')
    keys = list(rows[0].keys())
    fmt = lambda v: f'{v:.3f}' if isinstance(v, float) else str(v)  # noqa: E731
    width = {k: max(len(k), *(len(fmt(r[k])) for r in rows)) for k in keys}
    print('  '.join(k.ljust(width[k]) for k in keys))
    for r in rows:
        print('  '.join(fmt(r[k]).ljust(width[k]) for k in keys))
    if a.csv:
        with open(a.csv, 'w') as f:
            f.write(','.join(keys) + '\n')
            for r in rows:
                f.write(','.join(fmt(r[k]) for k in keys) + '\n')


if __name__ == '__main__':
    main()
