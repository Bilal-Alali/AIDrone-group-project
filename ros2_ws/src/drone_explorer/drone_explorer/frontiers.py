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


def cluster_target(cells):
    """Zielzelle einer Gruppe: die Frontier-Zelle, die am naechsten am Schwerpunkt liegt.
    (Der Schwerpunkt selbst kann in einer Wand oder im Unbekannten liegen.)"""
    arr = np.array(cells, dtype=float)
    center = arr.mean(axis=0)
    i = int(np.argmin(((arr - center) ** 2).sum(axis=1)))
    return cells[i]


def choose_goal(grid, robot_rc, free_thresh=25, min_size=5, min_dist_cells=0):
    """Waehlt das naechste Erkundungsziel.
    robot_rc: Position der Drohne als (zeile, spalte).
    min_dist_cells: Ziele naeher als dieser Abstand werden uebersprungen
                    (sonst bleibt die Drohne an einer Stelle haengen).
    Gibt (ziel_rc, alle_gruppen) zurueck; ziel_rc ist None, wenn es keine Frontiers mehr gibt."""
    frontier = find_frontier_cells(grid, free_thresh)
    clusters = cluster_frontiers(frontier, min_size)
    best, best_d = None, None
    for cells in clusters:
        tr, tc = cluster_target(cells)
        d = ((tr - robot_rc[0]) ** 2 + (tc - robot_rc[1]) ** 2) ** 0.5
        if d < min_dist_cells:
            continue
        if best_d is None or d < best_d:
            best, best_d = (tr, tc), d
    return best, clusters
