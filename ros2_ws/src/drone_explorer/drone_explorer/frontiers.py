"""Frontier-Suche auf einer Belegungskarte (nav_msgs/OccupancyGrid).

Frontier = freie Zelle, die direkt neben einer unbekannten Zelle liegt.
Benachbarte Frontier-Zellen werden zu Gruppen (Clustern) zusammengefasst.
Kein ROS noetig: arbeitet nur mit numpy, damit man es leicht testen kann.
"""
from collections import deque

import numpy as np

UNKNOWN = -1


def find_frontier_cells(grid, free_thresh=25):
    """grid: 2D-Array (Zeile = y, Spalte = x) mit -1 unbekannt, 0..100 Belegung.
    Gibt ein bool-Array zurueck: True = Frontier-Zelle."""
    free = (grid >= 0) & (grid < free_thresh)
    unknown = grid == UNKNOWN

    # Hat die Zelle einen unbekannten Nachbarn (oben, unten, links, rechts)?
    near_unknown = np.zeros_like(unknown)
    near_unknown[1:, :] |= unknown[:-1, :]
    near_unknown[:-1, :] |= unknown[1:, :]
    near_unknown[:, 1:] |= unknown[:, :-1]
    near_unknown[:, :-1] |= unknown[:, 1:]

    return free & near_unknown


def cluster_frontiers(frontier, min_size=5):
    """Fasst benachbarte Frontier-Zellen (8er-Nachbarschaft) zu Gruppen zusammen.
    Gibt eine Liste von Gruppen zurueck, jede Gruppe = Liste von (zeile, spalte).
    Gruppen mit weniger als min_size Zellen werden ignoriert (Rauschen)."""
    rows, cols = frontier.shape
    seen = np.zeros_like(frontier, dtype=bool)
    clusters = []
    for r0, c0 in zip(*np.nonzero(frontier)):
        if seen[r0, c0]:
            continue
        queue = deque([(r0, c0)])
        seen[r0, c0] = True
        cells = []
        while queue:
            r, c = queue.popleft()
            cells.append((int(r), int(c)))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < rows and 0 <= cc < cols and frontier[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        queue.append((rr, cc))
        if len(cells) >= min_size:
            clusters.append(cells)
    return clusters


def near_wall(grid, dist_cells, occ_thresh=50):
    """Gibt ein bool-Array zurueck: True = Zelle liegt naeher als dist_cells an einer Wand.
    Wand = Belegung >= occ_thresh. Dafuer wird jede Wand rundherum "dicker" gemacht."""
    wall = grid >= occ_thresh
    near = np.zeros_like(wall)
    rows, cols = wall.shape
    n = int(np.ceil(dist_cells))
    for dr in range(-n, n + 1):
        for dc in range(-n, n + 1):
            if dr * dr + dc * dc >= dist_cells * dist_cells or abs(dr) >= rows or abs(dc) >= cols:
                continue
            # Wand um (dr, dc) verschieben und dazunehmen
            near[max(dr, 0):rows + min(dr, 0), max(dc, 0):cols + min(dc, 0)] |= \
                wall[max(-dr, 0):rows + min(-dr, 0), max(-dc, 0):cols + min(-dc, 0)]
    return near


def cluster_target(cells, blocked=None):
    """Zielzelle einer Gruppe: die Frontier-Zelle, die am naechsten am Schwerpunkt liegt.
    (Der Schwerpunkt selbst kann in einer Wand oder im Unbekannten liegen.)
    blocked: bool-Array mit verbotenen Zellen (zu nah an der Wand).
    Gibt None zurueck, wenn alle Zellen der Gruppe verboten sind."""
    center = np.array(cells, dtype=float).mean(axis=0)
    if blocked is not None:
        cells = [rc for rc in cells if not blocked[rc]]
        if not cells:
            return None
    arr = np.array(cells, dtype=float)
    i = int(np.argmin(((arr - center) ** 2).sum(axis=1)))
    return cells[i]


def cluster_extent(cells):
    """Laenge einer Gruppe in Zellen (Diagonale des Rechtecks um die Gruppe).
    Besser als die Anzahl der Zellen: ein dichter Rauschfleck hat viele Zellen, ist aber kurz."""
    arr = np.array(cells)
    return float(np.hypot(*(arr.max(axis=0) - arr.min(axis=0) + 1)))


def choose_goal(grid, robot_rc, free_thresh=25, min_size=5, min_dist_cells=0,
                wall_dist_cells=0, size_gain=0.0, path_dist=None):
    """Waehlt das naechste Erkundungsziel: kurzer Weg und grosse Oeffnung sind gut.
    Bewertung = Entfernung - size_gain * Laenge der Gruppe, der kleinste Wert gewinnt.
    robot_rc: Position der Drohne als (zeile, spalte).
    min_dist_cells: Ziele naeher als dieser Abstand werden uebersprungen
                    (sonst bleibt die Drohne an einer Stelle haengen).
    wall_dist_cells: Mindestabstand des Ziels zur naechsten Wand (0 = nicht pruefen).
    size_gain: so viele Meter Umweg ist 1 m Oeffnung wert (0 = nur die Entfernung zaehlt).
    path_dist: Weglaengen aus planner.distance_map. Dann zaehlt der echte Weg um Waende herum
               statt der Luftlinie, und nicht erreichbare Ziele werden uebersprungen.
    Gibt (ziel_rc, alle_gruppen) zurueck; ziel_rc ist None, wenn es kein erlaubtes Ziel mehr gibt."""
    frontier = find_frontier_cells(grid, free_thresh)
    clusters = cluster_frontiers(frontier, min_size)
    blocked = near_wall(grid, wall_dist_cells, free_thresh) if wall_dist_cells > 0 else None
    if path_dist is not None:
        unreachable = ~np.isfinite(path_dist)
        blocked = unreachable if blocked is None else blocked | unreachable
    best, best_cost = None, None
    for cells in clusters:
        target = cluster_target(cells, blocked)
        if target is None:           # ganze Gruppe zu nah an der Wand oder nicht erreichbar
            continue
        tr, tc = target
        d = ((tr - robot_rc[0]) ** 2 + (tc - robot_rc[1]) ** 2) ** 0.5
        if d < min_dist_cells:
            continue
        if path_dist is not None:
            d = path_dist[tr, tc]
        cost = d - size_gain * cluster_extent(cells)
        if best_cost is None or cost < best_cost:
            best, best_cost = (tr, tc), cost
    return best, clusters
