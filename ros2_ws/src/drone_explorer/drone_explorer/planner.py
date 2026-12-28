"""Wegplanung auf der Belegungskarte (Dijkstra, das ist A* ohne Schaetzung).

Von der Drohne aus wird einmal der kuerzeste Weg zu ALLEN erreichbaren Zellen berechnet.
So kennt der Explorer mit einer einzigen Suche den Weg zu jedem moeglichen Ziel.
Erlaubt sind nur bekannte freie Zellen mit genug Abstand zur Wand.
Kein ROS noetig: arbeitet nur mit numpy, damit man es leicht testen kann.
"""
import heapq
import math

import numpy as np

from .frontiers import near_wall

# 8 Nachbarn: (Zeile, Spalte, Weglaenge in Zellen)
STEPS = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if (dr, dc) != (0, 0)]


def passable_cells(grid, start, free_thresh=50, wall_dist_cells=0):
    """bool-Array: True = hier darf die Drohne fliegen (frei und weit genug von Waenden).
    Steht die Drohne selbst zu nah an einer Wand, sind freie Zellen direkt um sie herum
    trotzdem erlaubt, sonst kaeme sie dort nie weg."""
    free = (grid >= 0) & (grid < free_thresh)
    ok = free & ~near_wall(grid, wall_dist_cells, free_thresh) if wall_dist_cells > 0 else free.copy()
    r0, c0 = start
    if 0 <= r0 < grid.shape[0] and 0 <= c0 < grid.shape[1] and not ok[r0, c0]:
        rr, cc = np.ogrid[:grid.shape[0], :grid.shape[1]]
        ok |= free & ((rr - r0) ** 2 + (cc - c0) ** 2 <= wall_dist_cells ** 2)
        ok[r0, c0] = True
    return ok


def distance_map(passable, start):
    """Kuerzeste Wege von start zu allen Zellen.
    Gibt (dist, prev) zurueck: dist = Weglaenge in Zellen (inf = nicht erreichbar),
    prev = Vorgaenger-Zelle auf dem Weg (als Index in der flachen Karte, -1 = keiner)."""
    rows, cols = passable.shape
    dist = np.full(rows * cols, np.inf)
    prev = np.full(rows * cols, -1, dtype=np.int64)
    if not (0 <= start[0] < rows and 0 <= start[1] < cols):
        return dist.reshape(rows, cols), prev
    # Rand aussen herum sperren, dann muss in der Schleife nichts am Kartenrand geprueft werden
    w = cols + 2
    ok = np.pad(passable, 1).ravel().tolist()
    d = [math.inf] * len(ok)
    p = [-1] * len(ok)
    moves = [(dr * w + dc, dr * w, dc, cost) for dr, dc, cost in STEPS]
    s = (start[0] + 1) * w + start[1] + 1
    d[s] = 0.0
    heap = [(0.0, s)]
    while heap:
        du, u = heapq.heappop(heap)
        if du > d[u]:
            continue
        for step, drow, dcol, cost in moves:
            v = u + step
            # schraeg nur, wenn beide Zellen daneben frei sind (nicht um Ecken schneiden)
            if ok[v] and du + cost < d[v] and ok[u + drow] and ok[u + dcol]:
                d[v] = du + cost
                p[v] = u
                heapq.heappush(heap, (d[v], v))
    dist = np.array(d).reshape(rows + 2, w)[1:-1, 1:-1]
    pp = np.array(p).reshape(rows + 2, w)[1:-1, 1:-1]
    prev = np.where(pp < 0, -1, (pp // w - 1) * cols + pp % w - 1).ravel()
    return dist, prev


def line_is_free(passable, a, b):
    """True, wenn die gerade Linie von a nach b nur ueber erlaubte Zellen geht."""
    n = 2 * max(abs(b[0] - a[0]), abs(b[1] - a[1])) + 1
    r = np.rint(np.linspace(a[0], b[0], n)).astype(int)
    c = np.rint(np.linspace(a[1], b[1], n)).astype(int)
    return bool(passable[r, c].all())


def path_to(passable, dist, prev, goal):
    """Weg vom Start bis goal als Liste von (zeile, spalte), auf wenige Wegpunkte gekuerzt.
    Leere Liste, wenn goal nicht erreichbar ist."""
    rows, cols = passable.shape
    if not (0 <= goal[0] < rows and 0 <= goal[1] < cols) or not np.isfinite(dist[goal]):
        return []
    cells, u = [], goal[0] * cols + goal[1]
    while u >= 0:
        cells.append((int(u // cols), int(u % cols)))
        u = prev[u]
    cells.reverse()
    # Zwischenpunkte weglassen, solange die gerade Linie frei bleibt
    path, last = [cells[0]], cells[0]
    for here, following in zip(cells[1:], cells[2:]):
        if not line_is_free(passable, last, following):
            path.append(here)
            last = here
    if len(cells) > 1:
        path.append(cells[-1])
    return path
