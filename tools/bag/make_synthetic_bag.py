#!/usr/bin/env python3
"""Erzeugt einen synthetischen Rosbag (/scan) aus einem bekannten L-foermigen Raum.

Zweck: Launch, Replay, Karten-Tools und Parameter ohne Hardware reproduzierbar testen.
Weil die Geometrie bekannt ist, kann tools/map/map_stats.py --truth die Karte gegen die
echten Waende bewerten (Abweichung in m, Fehlbelegungen, Wandabdeckung).

Sensormodell angelehnt an T-mini Plus: 10 Hz, 400 Strahlen, 0.05..12 m. Fehlerbilder:
Rauschen, Aussetzer, Ausreisser, Mischpixel an Kanten, optional die Halterung hinter dem Sensor.

  source /opt/ros/jazzy/setup.bash
  python3 tools/bag/make_synthetic_bag.py bags/sim_handheld
  python3 tools/bag/make_synthetic_bag.py bags/sim_drone --speed 0.8 --yaw-wobble-deg 12 --noise 0.025
"""
import argparse
import json
import math
import os
import sys

import numpy as np

try:
    import rclpy.serialization  # noqa: F401  (nur Import-Check fuer verstaendliche Meldung)
    import rosbag2_py
    from builtin_interfaces.msg import Time
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import LaserScan
except ImportError:
    sys.exit('ROS 2 nicht gefunden: vorher "source /opt/ros/jazzy/setup.bash"')

# Raum (Weltkoordinaten in m). L-Form 8 x 6 m, Saeule, Schrank an der Wand, Tisch.
ROOM = [(0, 0), (8, 0), (8, 3), (5, 3), (5, 6), (0, 6)]
BOXES = [((2.5, 2.5), (2.9, 2.9)),      # Saeule 0.4 x 0.4 m
         ((6.5, 0.0), (7.5, 0.6)),      # Schrank an der Suedwand
         ((0.3, 5.0), (1.3, 5.6))]      # Tisch
WAYPOINTS = [(1.0, 1.0), (7.0, 1.5), (7.0, 2.4), (4.0, 2.0), (4.0, 5.0),
             (2.5, 5.5), (0.8, 3.5)]


def segments():
    segs = [(ROOM[i], ROOM[(i + 1) % len(ROOM)]) for i in range(len(ROOM))]
    for (x0, y0), (x1, y1) in BOXES:
        c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        segs += [(c[i], c[(i + 1) % 4]) for i in range(4)]
    return np.array(segs, dtype=float)          # (M, 2, 2)


def catmull_rom_loop(pts, samples_per_seg=200):
    p = np.array(pts, float)
    n = len(p)
    out = []
    for i in range(n):
        p0, p1, p2, p3 = p[(i - 1) % n], p[i], p[(i + 1) % n], p[(i + 2) % n]
        t = np.linspace(0, 1, samples_per_seg, endpoint=False)[:, None]
        out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t ** 2
                          + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    return np.vstack(out)


def trajectory(speed, rate, loops, wobble_deg, rng):
    path = catmull_rom_loop(WAYPOINTS)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    length = d[-1]
    s = np.arange(0, length * loops, speed / rate) % length
    x = np.interp(s, d, path[:, 0])
    y = np.interp(s, d, path[:, 1])
    heading = np.unwrap(np.arctan2(np.gradient(y), np.gradient(x)))
    # Gleitender Mittelwert gegen Knicke beim Ruecksprung an den Schleifenanfang
    k = max(1, int(rate))
    heading = np.convolve(np.pad(heading, k, mode='edge'), np.ones(2 * k + 1) / (2 * k + 1), 'valid')
    t = np.arange(len(s)) / rate
    yaw = heading + math.radians(wobble_deg) * np.sin(2 * math.pi * 0.4 * t + rng.uniform(0, 6))
    return x, y, yaw, length


def raycast(ox, oy, ang, segs, max_range):
    d = np.stack([np.cos(ang), np.sin(ang)], 1)             # (N, 2)
    a, e = segs[:, 0], segs[:, 1] - segs[:, 0]               # (M, 2)
    ao = a - np.array([ox, oy])
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]          # (N, M)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (ao[None, :, 0] * e[None, :, 1] - ao[None, :, 1] * e[None, :, 0]) / den
        u = (ao[None, :, 0] * d[:, None, 1] - ao[None, :, 1] * d[:, None, 0]) / den
    ok = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
    t = np.where(ok, t, np.inf).min(axis=1)
    return np.where(t <= max_range, t, 0.0)               # Treiber: ungueltig = 0


def corrupt(r, ang, rng, a):
    r = r.copy()
    valid = r > 0
    r[valid] += rng.normal(0, a.noise, valid.sum())
    # Mischpixel: an Tiefenspruengen landet die Messung zwischen Vorder- und Hintergrund
    jump = np.abs(np.diff(r, append=r[0])) > 0.3
    mix = jump & valid & (rng.random(len(r)) < a.mixed)
    nxt = np.roll(r, -1)
    w = rng.random(mix.sum())
    r[mix] = w * r[mix] + (1 - w) * nxt[mix]
    out = valid & (rng.random(len(r)) < a.outliers)
    r[out] = rng.uniform(0.05, np.maximum(r[out], 0.06))
    r[rng.random(len(r)) < a.dropouts] = 0.0
    if a.holder_deg > 0:                                   # Halterung/Hand hinter dem Sensor
        back = np.abs(np.angle(np.exp(1j * (ang - math.pi)))) < math.radians(a.holder_deg)
        r[back] = 0.10 + rng.normal(0, 0.01, back.sum())
    return np.clip(r, 0.0, None)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out', help='Ausgabeordner des Bags (darf nicht existieren)')
    p.add_argument('--speed', type=float, default=0.3, help='m/s (Handheld 0.3, Drohne 0.8)')
    p.add_argument('--loops', type=int, default=2, help='Runden (>= 2 fuer Loop Closure)')
    p.add_argument('--yaw-wobble-deg', type=float, default=5.0)
    p.add_argument('--noise', type=float, default=0.015, help='Entfernungsrauschen sigma [m]')
    p.add_argument('--outliers', type=float, default=0.01, help='Anteil Ausreisser')
    p.add_argument('--dropouts', type=float, default=0.02, help='Anteil Aussetzer')
    p.add_argument('--mixed', type=float, default=0.5, help='Wahrscheinlichkeit Mischpixel an Kanten')
    p.add_argument('--holder-deg', type=float, default=12.0, help='Halbwinkel Halterung hinten, 0 = aus')
    p.add_argument('--beams', type=int, default=400)
    p.add_argument('--rate', type=float, default=10.0)
    p.add_argument('--seed', type=int, default=1)
    a = p.parse_args()

    rng = np.random.default_rng(a.seed)
    segs = segments()
    x, y, yaw, length = trajectory(a.speed, a.rate, a.loops, a.yaw_wobble_deg, rng)
    ang = np.linspace(-math.pi, math.pi, a.beams)           # wie Treiber: (max-min)/(n-1)

    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=a.out, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    writer.create_topic(rosbag2_py.TopicMetadata(0, '/scan', 'sensor_msgs/msg/LaserScan', 'cdr'))

    t0 = 1_800_000_000_000_000_000
    for i in range(len(x)):
        r = raycast(x[i], y[i], ang + yaw[i], segs, 12.0)
        r = corrupt(r, ang, rng, a)
        stamp = t0 + int(i * 1e9 / a.rate)
        m = LaserScan()
        m.header.frame_id = 'laser_frame'
        m.header.stamp = Time(sec=stamp // 10**9, nanosec=stamp % 10**9)
        m.angle_min, m.angle_max = -math.pi, math.pi
        m.angle_increment = 2 * math.pi / (a.beams - 1)
        m.scan_time = 1.0 / a.rate
        m.time_increment = m.scan_time / a.beams
        m.range_min, m.range_max = 0.05, 12.0
        m.ranges = r.astype(np.float32).tolist()
        writer.write('/scan', serialize_message(m), stamp)
    del writer

    truth = {'segments': segs.tolist(), 'room': ROOM, 'boxes': BOXES,
             'start_pose': [float(x[0]), float(y[0]), float(yaw[0])],
             'trajectory': np.c_[x, y, yaw][::5].round(4).tolist(),
             'room_outer_m': [8.0, 6.0], 'args': vars(a)}
    with open(os.path.normpath(a.out) + '_truth.json', 'w') as f:
        json.dump(truth, f)
    print(f'{len(x)} Scans, {len(x) / a.rate:.0f} s, Weglaenge {length * a.loops:.1f} m -> {a.out}')
    print(f'Wahrheit: {os.path.normpath(a.out)}_truth.json')


if __name__ == '__main__':
    main()
