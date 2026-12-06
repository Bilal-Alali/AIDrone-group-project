"""Gemeinsame Funktionen der Karten-Tools (nur numpy + Pillow + PyYAML, keine Installation noetig).

Karte = PGM + YAML aus map_saver_cli. Pixelwerte (trinary): 0 belegt, 254 frei, 205 unbekannt.
Koordinaten: Zeile 0 = oberer Bildrand = groesstes y. origin = Weltposition der linken UNTEREN Ecke.
"""
import os
from collections import deque

import numpy as np
import yaml
from PIL import Image

OCC, FREE, UNK = 0, 254, 205


class GridMap:
    def __init__(self, yaml_path):
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
        self.yaml_path, self.image_path, self.meta = yaml_path, img_path, meta
        self.res = float(meta['resolution'])
        self.origin = [float(v) for v in meta['origin']]
        raw = np.array(Image.open(img_path).convert('L'))
        if int(meta.get('negate', 0)):
            raw = 255 - raw
        p = (255 - raw.astype(np.float32)) / 255.0         # Belegungswahrscheinlichkeit wie map_server
        occ_t, free_t = float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.25))
        self.grid = np.full(raw.shape, UNK, np.uint8)
        self.grid[p > occ_t] = OCC
        self.grid[p < free_t] = FREE
        self.h, self.w = self.grid.shape

    # Pixel (Spalte u, Zeile v) <-> Welt (x, y), jeweils Zellmitte
    def pix_to_world(self, u, v):
        x = self.origin[0] + (np.asarray(u) + 0.5) * self.res
        y = self.origin[1] + (self.h - 1 - np.asarray(v) + 0.5) * self.res
        return x, y

    def world_to_pix(self, x, y):
        u = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int)
        v = self.h - 1 - np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int)
        return u, v


def components(mask, connectivity=8):
    """Zusammenhangskomponenten einer bool-Maske. Rueckgabe: Liste von (rows, cols)-Arrays."""
    h, w = mask.shape
    seen = np.zeros_like(mask, bool)
    nbrs = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    if connectivity == 8:
        nbrs += [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    comps = []
    for r0, c0 in zip(*np.nonzero(mask)):
        if seen[r0, c0]:
            continue
        q = deque([(r0, c0)])
        seen[r0, c0] = True
        rows, cols = [], []
        while q:
            r, c = q.popleft()
            rows.append(r)
            cols.append(c)
            for dr, dc in nbrs:
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not seen[rr, cc]:
                    seen[rr, cc] = True
                    q.append((rr, cc))
        comps.append((np.array(rows), np.array(cols)))
    return comps


def neighbor_count(mask):
    """Anzahl der 8-Nachbarn je Zelle, die in mask gesetzt sind."""
    m = np.pad(mask.astype(np.int16), 1)
    h, w = mask.shape
    return sum(m[1 + dr:1 + dr + h, 1 + dc:1 + dc + w]
               for dr in (-1, 0, 1) for dc in (-1, 0, 1) if (dr, dc) != (0, 0))
