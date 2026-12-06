#!/usr/bin/env python3
"""Abstaende in einer gespeicherten Karte messen, zum Vergleich mit dem Massband (Evaluation).

GUI:  python3 tools/map/measure_map.py maps/raum1.yaml [--csv messungen.csv] [--zoom 4]
  Linksklick      Punkt 1, Punkt 2 -> Abstand in m (Konsole + Bild + optional CSV)
  s               Einrasten an der naechsten Wandzelle an/aus (Standard an, Radius 0.3 m)
  m               nach jeder Messung Massband-Wert abfragen und Fehler ausgeben an/aus
  r               Messlinien loeschen,   q / Esc   beenden

Ohne GUI (Skripte, Tests), Koordinaten im map-Frame in m oder Pixel (Spalte, Zeile im PGM):
  python3 tools/map/measure_map.py maps/raum1.yaml --points=-1.2,0.4,3.1,0.4
  python3 tools/map/measure_map.py maps/raum1.yaml --pixels=10,50,95,50 --snap
  (Form --points=... verwenden, sonst haelt argparse eine negative Zahl fuer eine Option)

Genauigkeit: Gemessen wird zwischen Zellmitten. Die Unsicherheit betraegt daher etwa
+-1 Zelle (bei 0.05 m Aufloesung +-5 cm), zusaetzlich zum Kartenfehler.
"""
import argparse
import base64
import csv
import io
import math
import os
import sys
import time

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from maplib import FREE, OCC, UNK, GridMap  # noqa: E402

SNAP_RADIUS_M = 0.3


def snap(m, u, v, radius_m=SNAP_RADIUS_M):
    """Naechste belegte Zelle (Pixel) im Radius, sonst unveraendert."""
    r = int(math.ceil(radius_m / m.res))
    u0, u1 = max(0, int(u) - r), min(m.w, int(u) + r + 1)
    v0, v1 = max(0, int(v) - r), min(m.h, int(v) + r + 1)
    vv, uu = np.nonzero(m.grid[v0:v1, u0:u1] == OCC)
    if len(uu) == 0:
        return u, v, False
    d = (uu + u0 - u) ** 2 + (vv + v0 - v) ** 2
    k = int(np.argmin(d))
    if d[k] > r * r:
        return u, v, False
    return int(uu[k] + u0), int(vv[k] + v0), True


def distance(m, p1, p2):
    x1, y1 = m.pix_to_world(*p1)
    x2, y2 = m.pix_to_world(*p2)
    return float(math.hypot(x2 - x1, y2 - y1)), (float(x1), float(y1)), (float(x2), float(y2))


class CsvLog:
    FIELDS = ['zeit', 'karte', 'x1_m', 'y1_m', 'x2_m', 'y2_m', 'karte_m', 'massband_m', 'fehler_m', 'fehler_%']

    def __init__(self, path, map_name):
        self.path, self.map_name = path, map_name
        if path and not os.path.exists(path):
            with open(path, 'w', newline='') as f:
                csv.writer(f).writerow(self.FIELDS)

    def write(self, a, b, d, tape=None):
        if not self.path:
            return
        err = (d - tape) if tape else None
        row = [time.strftime('%Y-%m-%d %H:%M:%S'), self.map_name, *(f'{v:.3f}' for v in (*a, *b, d)),
               f'{tape:.3f}' if tape else '', f'{err:+.3f}' if tape else '',
               f'{100 * err / tape:+.1f}' if tape else '']
        with open(self.path, 'a', newline='') as f:
            csv.writer(f).writerow(row)


def report(d, a, b, tape=None):
    s = f'Abstand {d:.3f} m   ({a[0]:.2f}, {a[1]:.2f}) -> ({b[0]:.2f}, {b[1]:.2f})'
    if tape:
        s += f'   Massband {tape:.3f} m   Fehler {d - tape:+.3f} m ({100 * (d - tape) / tape:+.1f} %)'
    print(s, flush=True)
    return s


def headless(m, a, log):
    vals = [float(v) for v in (a.points or a.pixels).split(',')]
    if len(vals) != 4:
        sys.exit('4 Werte erwartet: x1,y1,x2,y2')
    if a.points:
        u, v = m.world_to_pix(np.array(vals[0::2]), np.array(vals[1::2]))
        p1, p2 = (int(u[0]), int(v[0])), (int(u[1]), int(v[1]))
    else:
        p1, p2 = (int(vals[0]), int(vals[1])), (int(vals[2]), int(vals[3]))
    if a.snap:
        p1, p2 = snap(m, *p1)[:2], snap(m, *p2)[:2]
    d, wa, wb = distance(m, p1, p2)
    report(d, wa, wb, a.tape)
    log.write(wa, wb, d, a.tape)


def gui(m, a, log):
    import tkinter as tk
    from tkinter import simpledialog

    rgb = np.empty(m.grid.shape + (3,), np.uint8)
    rgb[m.grid == UNK], rgb[m.grid == FREE], rgb[m.grid == OCC] = (205, 208, 212), (255, 255, 255), (20, 20, 20)
    zoom = a.zoom or max(1, min(8, 900 // max(m.w, m.h)))
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format='PNG')

    root = tk.Tk()
    root.title(f'measure_map: {os.path.basename(a.yaml)}  ({m.res:g} m/Zelle)')
    photo = tk.PhotoImage(data=base64.b64encode(buf.getvalue())).zoom(zoom)
    canvas = tk.Canvas(root, width=m.w * zoom, height=m.h * zoom, cursor='crosshair')
    canvas.pack()
    status = tk.StringVar()
    tk.Label(root, textvariable=status, anchor='w', font=('TkFixedFont', 11)).pack(fill='x')
    canvas.create_image(0, 0, image=photo, anchor='nw')
    st = {'p1': None, 'snap': True, 'tape': a.ask_tape}

    def hint():
        return (f"Klick: Punkt waehlen | s: Einrasten {'an' if st['snap'] else 'aus'} | "
                f"m: Massband-Abfrage {'an' if st['tape'] else 'aus'} | r: loeschen | q: Ende")

    status.set(hint())

    def to_canvas(u, v):
        return (u + 0.5) * zoom, (v + 0.5) * zoom

    def click(ev):
        u, v = ev.x // zoom, ev.y // zoom
        if st['snap']:
            u, v, _ = snap(m, u, v)
        cx, cy = to_canvas(u, v)
        canvas.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, outline='red', width=2, tags='m')
        if st['p1'] is None:
            st['p1'] = (u, v)
            status.set('Punkt 1 gesetzt, Punkt 2 waehlen')
            return
        p1, st['p1'] = st['p1'], None
        d, wa, wb = distance(m, p1, (u, v))
        x1, y1 = to_canvas(*p1)
        canvas.create_line(x1, y1, cx, cy, fill='red', width=2, tags='m')
        canvas.create_text((x1 + cx) / 2, (y1 + cy) / 2 - 10, text=f'{d:.2f} m',
                           fill='blue', font=('TkDefaultFont', 12, 'bold'), tags='m')
        tape = None
        if st['tape']:
            tape = simpledialog.askfloat('Massband', f'Karte: {d:.3f} m\nMassband [m] (leer = ueberspringen):',
                                         parent=root, minvalue=0.0)
        status.set(report(d, wa, wb, tape))
        log.write(wa, wb, d, tape)

    def key(ev):
        k = ev.keysym.lower()
        if k in ('q', 'escape'):
            root.destroy()
        elif k == 'r':
            canvas.delete('m')
            st['p1'] = None
            status.set(hint())
        elif k == 's':
            st['snap'] = not st['snap']
            status.set(hint())
        elif k == 'm':
            st['tape'] = not st['tape']
            status.set(hint())

    canvas.bind('<Button-1>', click)
    root.bind('<Key>', key)
    if a.autoclose:
        root.after(a.autoclose, root.destroy)
    root.mainloop()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('yaml')
    p.add_argument('--csv', help='Messungen anhaengen (Evaluation)')
    p.add_argument('--zoom', type=int, default=0, help='Bildschirmpixel pro Zelle (Standard: automatisch)')
    p.add_argument('--ask-tape', action='store_true', help='GUI: Massband-Abfrage von Anfang an')
    g = p.add_mutually_exclusive_group()
    g.add_argument('--points', help='ohne GUI: x1,y1,x2,y2 im map-Frame [m]')
    g.add_argument('--pixels', help='ohne GUI: u1,v1,u2,v2 Pixel im PGM')
    p.add_argument('--snap', action='store_true', help='ohne GUI: an naechster Wandzelle einrasten')
    p.add_argument('--tape', type=float, help='ohne GUI: Massband-Wert zum Vergleich [m]')
    p.add_argument('--autoclose', type=int, default=0, help=argparse.SUPPRESS)  # Test: ms bis Ende
    a = p.parse_args()

    m = GridMap(a.yaml)
    log = CsvLog(a.csv, os.path.splitext(os.path.basename(a.yaml))[0])
    if a.points or a.pixels:
        headless(m, a, log)
    else:
        gui(m, a, log)


if __name__ == '__main__':
    main()
