"""Kleine kuenstliche Testkarte: 10 x 10 m, 5 cm pro Zelle.

Links ein bekannter Raum mit Waenden und einer offenen Tuer nach rechts,
rechts davon und oben ist noch alles unbekannt (-1).
"""
import numpy as np

RES = 0.05          # Meter pro Zelle
SIZE = 200          # 200 x 200 Zellen = 10 x 10 m


def make_test_grid():
    g = np.full((SIZE, SIZE), -1, dtype=np.int8)   # alles unbekannt
    g[40:160, 40:120] = 0                            # bekannter freier Raum (6 x 4 m)
    g[40, 40:120] = 100                              # Wand unten
    g[40:160, 40] = 100                              # Wand links
    g[40:160, 120] = 100                             # Wand rechts ...
    g[90:110, 120] = 0                               # ... mit 1 m breiter Tuer
    # oben (Zeile 159) keine Wand: dort geht der Raum ins Unbekannte weiter
    return g
