#!/usr/bin/env python3
"""Live-Pruefung des laufenden Mapping-Launch und Auswertung seines Logs.

Wird von tools/check_mapping.sh aufgerufen (nicht einzeln gedacht). Gibt eine Detailausgabe,
eine Ergebnistabelle und den Gesamtstatus aus.

Exit-Code: 0 alles OK, 2 nur Warnungen, 1 mindestens ein Fehler.
"""
import argparse
import math
import re
import sys
import time
from collections import OrderedDict

import numpy as np
import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

OK, WARN, ERR = 'OK', 'WARNUNG', 'FEHLER'
RANK = {OK: 0, WARN: 1, ERR: 2}
COMPONENTS = ('Treiber', 'scan_filter', 'RF2O', 'slam_toolbox', 'TF', 'Logs')
TF_CHAIN = (('map', 'odom'), ('odom', 'base_footprint'), ('base_footprint', 'laser_frame'))
SCAN_HZ = 10.0           # T-mini Plus, frequency in ydlidar_tmini_plus.yaml
TF_MAX_AGE = 0.5         # s
MIN_VALID, LOW_VALID = 50, 150   # gueltige Messungen pro Scan (von ca. 430)


class Colors:
    def __init__(self, on):
        c = (lambda code: f'\033[{code}m') if on else (lambda code: '')
        self.ok, self.warn, self.err, self.bold, self.dim, self.end = (
            c('32'), c('33'), c('31'), c('1'), c('2'), c('0'))

    def status(self, s):
        col = {OK: self.ok, WARN: self.warn, ERR: self.err}[s]
        return f'{col}{s:<8}{self.end}'


# ---------------------------------------------------------------------------------------------
# Live-Messung
# ---------------------------------------------------------------------------------------------
class Probe(Node):
    def __init__(self, sim_time):
        super().__init__('check_mapping_probe',
                         parameter_overrides=[Parameter('use_sim_time', value=sim_time)])
        self.scan, self.filt, self.odom, self.maps = [], [], [], []
        self.collect = False
        self.create_subscription(LaserScan, '/scan', lambda m: self._add(self.scan, m),
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_filtered', lambda m: self._add(self.filt, m),
                                 qos_profile_sensor_data)
        # Best Effort passt zu Reliable- und Best-Effort-Publishern
        self.create_subscription(Odometry, '/odom_rf2o', lambda m: self._add(self.odom, m),
                                 qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.latched_map = None
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _add(self, lst, msg):
        if self.collect:
            lst.append((time.monotonic(), msg))

    def _map_cb(self, msg):
        self.latched_map = msg
        self._add(self.maps, msg)

    def spin_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if until and until():
                return True
        return False

    def lifecycle_state(self, name):
        cli = self.create_client(GetState, f'/{name}/get_state')
        if not cli.wait_for_service(timeout_sec=3.0):
            return None
        fut = cli.call_async(GetState.Request())
        end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result().current_state.label if fut.done() and fut.result() else None


def rate(samples):
    if len(samples) < 2:
        return 0.0
    dt = samples[-1][0] - samples[0][0]
    return (len(samples) - 1) / dt if dt > 0 else 0.0


def valid_mask(msg):
    r = np.asarray(msg.ranges, dtype=float)
    return np.isfinite(r) & (r > 0) & (r >= msg.range_min) & (r <= msg.range_max)


def node_names(node):
    return {('/' + ns.strip('/') + '/' + n).replace('//', '/') for n, ns in
            node.get_node_names_and_namespaces()}


# ---------------------------------------------------------------------------------------------
# Log-Auswertung
# ---------------------------------------------------------------------------------------------
LOG_PATTERN = re.compile(r'ERROR|WARN|dropp|Message Filter|extrapolation|Failed|cannot|'
                         r'process has died|Permission denied|\berror\b|terminate called|what\(\)|'
                         r'Segmentation fault', re.I)
ANSI = re.compile(r'\x1b\[[0-9;]*m')

# (Regex, Begruendung): bekannt und fuer das Kartieren ohne Bedeutung
HARMLESS = [
    (r'Waiting for laser_scans', 'RF2O-Timer (20 Hz) laeuft doppelt so schnell wie der Scan'),
    (r'Publisher already registered for node name', 'RF2O legt intern einen zweiten Node gleichen Namens an'),
    (r'Real points \d+ > fixed points', 'einmalig beim Hochlaufen des Treibers'),
    (r'GLSL|glsl|active samplers', 'RViz-Shader, nur Anzeige'),
    (r'Stereo is NOT SUPPORTED', 'RViz, nur Anzeige'),
]
# Wenige Male beim Start harmlos, gehaeuft ein Problem: (Regex, erlaubte Anzahl, Begruendung)
TOLERATED = [
    (r'Checksum error', 30, 'Treiber synchronisiert sich nach dem Start auf den Datenstrom'),
    (r'rviz2.*extrapolation', 10, 'RViz fragt TF wenige ms zu frueh an'),
    (r'Message Filter dropping', 10, 'slam_toolbox wartet beim Start auf die erste TF'),
]


def normalize(line):
    s = ANSI.sub('', line).strip()
    s = re.sub(r'\[\d{4}-\d\d-\d\d \d\d:\d\d:\d\d\]', '', s)
    s = re.sub(r'\[\d+\.\d+\]', '', s)
    s = re.sub(r'0x[0-9A-Fa-f]+', '0x#', s)
    s = re.sub(r'\d+([.,]\d+)?', '#', s)
    return re.sub(r'\s+', ' ', s)[:160]


def analyze_log(path):
    groups = OrderedDict()
    try:
        lines = open(path, errors='replace').read().splitlines()
    except OSError:
        return None
    for i, raw in enumerate(lines, 1):
        if not LOG_PATTERN.search(raw):
            continue
        key = normalize(raw)
        if key not in groups:
            groups[key] = {'n': 0, 'line': i, 'text': ANSI.sub('', raw).strip()[:200]}
        groups[key]['n'] += 1
    harmless, tolerated, important = [], [], []
    for key, g in groups.items():
        why = next((w for rx, w in HARMLESS if re.search(rx, g['text'])), None)
        if why:
            harmless.append((g, why))
            continue
        tol = next(((lim, w) for rx, lim, w in TOLERATED if re.search(rx, g['text'])), None)
        if tol and g['n'] <= tol[0]:
            tolerated.append((g, tol[1]))
            continue
        important.append(g)
    return {'lines': lines, 'harmless': harmless, 'tolerated': tolerated, 'important': important}


def short(text, n=80):
    """Logzeile ohne [Prozess] [Zeit] [Level]-Praefixe."""
    t = ANSI.sub('', text).strip()
    while True:
        m = re.match(r'^\[[^\]]*\]\s*', t)
        if not m:
            return t.lstrip(': ')[:n]
        t = t[m.end():]


def died(log, executable):
    return any(executable in ln and 'process has died' in ln for ln in log['lines']) if log else False


def log_has(log, pattern):
    rx = re.compile(pattern, re.I)
    return next((ANSI.sub('', ln).strip() for ln in log['lines'] if rx.search(ln)), None) if log else None


# ---------------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', required=True)
    ap.add_argument('--window', type=float, default=6.0, help='Messfenster in s')
    ap.add_argument('--wait', type=float, default=10.0, help='max. Warten auf erste Daten in s')
    ap.add_argument('--filter', choices=('on', 'off'), default='on')
    ap.add_argument('--bag', action='store_true', help='Quelle ist ein Bag (Simulationszeit)')
    ap.add_argument('--color', action='store_true')
    a = ap.parse_args()
    C = Colors(a.color)
    use_filter = a.filter == 'on'
    res, fixes = {}, {}

    def set_res(comp, status, reason, fix=None):
        res[comp] = (status, reason)
        if fix:
            fixes[comp] = fix

    rclpy.init()
    p = Probe(a.bag)
    p.collect = True
    # Warten bis Scans und Odometrie fliessen, dann sauberes Messfenster
    p.spin_for(a.wait, until=lambda: bool(p.scan and p.odom))
    for lst in (p.scan, p.filt, p.odom, p.maps):
        lst.clear()
    p.spin_for(a.window)
    nodes = node_names(p)
    slam_state = p.lifecycle_state('slam_toolbox') if '/slam_toolbox' in nodes else None
    log = analyze_log(a.log)

    # --- Treiber -------------------------------------------------------------------------------
    hz = rate(p.scan)
    nvalid = [int(valid_mask(m).sum()) for _, m in p.scan]
    beams = len(p.scan[-1][1].ranges) if p.scan else 0
    bind = log_has(log, r'cannot bind|Permission denied|Failed to start scan|Error, cannot|'
                        r'Failed to open|check device|Device or resource busy')
    detail = []
    crash = log_has(log, r'ydlidar_ros2_driver_node.*(what\(\)|Segmentation fault)')
    if not a.bag and crash:
        set_res('Treiber', ERR, 'Treiber abgestuerzt: ' + short(crash.split('what():')[-1], 70),
                'Skript einfach erneut starten (sporadischer SDK-Absturz beim Hochlaufen); bei '
                'Wiederholung LiDAR ab- und wieder anstecken, anderen USB-Port/Kabel nehmen')
    elif not a.bag and (died(log, 'ydlidar_ros2_driver_node') or bind):
        set_res('Treiber', ERR, 'kein Zugriff auf den LiDAR: ' + (short(bind, 70) if bind else 'process has died'),
                'Port pruefen (ls /dev/ttyUSB*, dmesg | tail, --port), Rechte (Gruppe dialout), '
                'kein zweites Programm am Port')
    elif not a.bag and '/ydlidar_ros2_driver_node' not in nodes:
        set_res('Treiber', ERR, 'Node ydlidar_ros2_driver_node laeuft nicht',
                'Log pruefen; LiDAR ab- und wieder anstecken, Launch neu starten')
    elif not p.scan:
        set_res('Treiber', ERR, 'keine Daten auf /scan',
                'LiDAR dreht? USB-Kabel/Port wechseln (Strom), dmesg | tail, Launch neu starten')
    else:
        mv = float(np.mean(nvalid))
        detail.append(f'/scan {hz:.1f} Hz, {beams} Strahlen, gueltig {mv:.0f} '
                      f'(min {min(nvalid)}, max {max(nvalid)})')
        if abs(hz - SCAN_HZ) > 0.15 * SCAN_HZ:
            set_res('Treiber', WARN if hz > 5 else ERR, f'/scan mit {hz:.1f} Hz statt {SCAN_HZ:.0f} Hz',
                    'anderen USB-Port/Kabel nutzen, CPU-Last senken, frequency in ydlidar_tmini_plus.yaml')
        elif mv < MIN_VALID:
            set_res('Treiber', ERR, f'nur {mv:.0f} gueltige Messungen pro Scan',
                    'Sicht des LiDAR frei? Schutzfolie/Abdeckung entfernen, nicht direkt an der Wand')
        elif mv < LOW_VALID:
            set_res('Treiber', WARN, f'wenig gueltige Messungen ({mv:.0f} pro Scan)',
                    'freie Sicht schaffen, Halterung/Kabel aus dem Sichtfeld')
        else:
            set_res('Treiber', OK, ('Bag statt Treiber: ' if a.bag else '') +
                    f'/scan {hz:.1f} Hz, {mv:.0f} von {beams} Messungen gueltig')

    # --- scan_filter ---------------------------------------------------------------------------
    if not use_filter:
        set_res('scan_filter', OK, 'abgeschaltet (scan_filter:=false), nicht geprueft')
    elif not p.filt:
        set_res('scan_filter', ERR, 'keine Daten auf /scan_filtered',
                'Overlay bauen (cd ros2_ws && colcon build --symlink-install), Log von scan_filter pruefen')
    else:
        fhz = rate(p.filt)
        n_in = sum(int(valid_mask(m).sum()) for _, m in p.scan)
        n_out = sum(int(valid_mask(m).sum()) for _, m in p.filt)
        drop = 100.0 * max(0.0, 1 - n_out * len(p.scan) / (n_in * len(p.filt))) if n_in and p.filt else 0.0
        logged = [ln for ln in (log['lines'] if log else []) if 'verworfen:' in ln]
        logtxt = ANSI.sub('', logged[-1]).split('verworfen:')[1].strip() if logged else 'noch keine'
        detail.append(f'/scan_filtered {fhz:.1f} Hz, verworfen {drop:.1f} % (berechnet), '
                      f'laut Log {logtxt}')
        if p.scan and fhz < 0.8 * hz:
            set_res('scan_filter', WARN, f'/scan_filtered {fhz:.1f} Hz, langsamer als /scan',
                    'CPU-Last pruefen; scan_filter ohne Einzelpunkt-Test (window: 0)')
        elif drop > 50:
            set_res('scan_filter', WARN, f'verwirft {drop:.0f} % der Messungen',
                    'min_range/ignore_sectors_deg in config/scan_filter.yaml pruefen')
        else:
            set_res('scan_filter', OK, f'{fhz:.1f} Hz, {drop:.1f} % verworfen')

    # --- RF2O ----------------------------------------------------------------------------------
    if not p.odom:
        died_rf2o = died(log, 'rf2o_laser_odometry_node')
        set_res('RF2O', ERR, 'RF2O beendet' if died_rf2o else 'keine Daten auf /odom_rf2o',
                'Launch neu starten (RF2O braucht die Laser-TF beim ersten Scan)')
    else:
        ohz = rate(p.odom)
        poses = np.array([(m.pose.pose.position.x, m.pose.pose.position.y,
                           m.pose.pose.orientation.z, m.pose.pose.orientation.w) for _, m in p.odom])
        stamps = [Time.from_msg(m.header.stamp).nanoseconds for _, m in p.odom]
        last = p.odom[-1][1].pose.pose
        yaw = math.degrees(2 * math.atan2(last.orientation.z, last.orientation.w))
        dist = float(np.hypot(*(poses[-1, :2] - poses[0, :2])))
        speed = dist / a.window
        detail.append(f'/odom_rf2o {ohz:.1f} Hz, Pose x={last.position.x:.2f} y={last.position.y:.2f} '
                      f'yaw={yaw:.1f} Grad, Weg im Fenster {dist:.2f} m')
        frozen = len(p.odom) > 2 and (np.all(poses == poses[0]) or len(set(stamps)) == 1)
        if frozen:
            set_res('RF2O', ERR, 'Pose eingefroren (Werte/Zeitstempel aendern sich nicht)',
                    'Launch neu starten; pruefen, ob /scan_filtered neue Scans liefert')
        elif ohz < 0.6 * SCAN_HZ:
            set_res('RF2O', WARN, f'/odom_rf2o nur {ohz:.1f} Hz',
                    'CPU-Last pruefen, freq in config/rf2o.yaml')
        elif speed > 2.0:
            set_res('RF2O', WARN, f'Odometrie springt ({speed:.1f} m/s im Messfenster)',
                    'LiDAR beim Start stillhalten, freie Sicht; Launch neu starten')
        else:
            set_res('RF2O', OK, f'{ohz:.1f} Hz, Pose aktualisiert sich')

    # --- slam_toolbox --------------------------------------------------------------------------
    m = p.latched_map
    if '/slam_toolbox' not in nodes:
        set_res('slam_toolbox', ERR, 'Node slam_toolbox laeuft nicht' +
                (' (process has died)' if died(log, 'async_slam_toolbox_node') else ''),
                'Config-Pfad pruefen (--config), Log von slam_toolbox lesen')
    elif slam_state != 'active':
        set_res('slam_toolbox', ERR, f'Lifecycle-Zustand {slam_state or "unbekannt"} statt active',
                'Launch neu starten; Config auf Syntaxfehler pruefen')
    elif m is None:
        set_res('slam_toolbox', ERR, '/map wird nicht veroeffentlicht',
                'TF odom->base_footprint (RF2O) pruefen; slam_toolbox bekommt keine Scans')
    else:
        g = np.asarray(m.data, dtype=np.int16)
        occ, free = float(np.mean(g >= 65)), float(np.mean((g >= 0) & (g < 25)))
        info = m.info
        detail.append(f'/map {info.width}x{info.height} Zellen ({info.width * info.resolution:.1f} x '
                      f'{info.height * info.resolution:.1f} m, {info.resolution:.2f} m), belegt '
                      f'{occ * 100:.1f} %, frei {free * 100:.1f} %, Updates im Fenster {len(p.maps)}')
        if occ == 0 or free == 0:
            set_res('slam_toolbox', WARN, 'Karte ohne belegte oder freie Zellen',
                    'LiDAR sieht keine Waende? Abstand/Sicht pruefen')
        elif not p.maps and a.window >= 4:
            set_res('slam_toolbox', WARN, f'kein Kartenupdate in {a.window:.0f} s',
                    'slam_toolbox-Log pruefen (Message Filter / TF)')
        else:
            set_res('slam_toolbox', OK, f'active, Karte {info.width}x{info.height}, '
                                        f'belegt {occ * 100:.1f} % / frei {free * 100:.1f} %')

    # --- TF ------------------------------------------------------------------------------------
    now = p.get_clock().now()
    tf_bad, tf_txt = [], []
    for parent, child in TF_CHAIN:
        try:
            t = p.tf_buffer.lookup_transform(parent, child, Time(), timeout=Duration(seconds=0.5))
        except Exception:  # noqa: BLE001  (tf2 wirft verschiedene Exceptions)
            tf_bad.append(f'{parent}->{child} fehlt')
            continue
        st = Time.from_msg(t.header.stamp)
        if st.nanoseconds == 0:            # statische TF
            tf_txt.append(f'{parent}->{child} statisch')
            continue
        age = (now - st).nanoseconds / 1e9   # negativ: slam_toolbox datiert map->odom vor
        tf_txt.append(f'{parent}->{child} {age:+.2f} s')
        if age > TF_MAX_AGE:
            tf_bad.append(f'{parent}->{child} {age:.2f} s alt')
    detail.append('TF ' + ', '.join(tf_txt + tf_bad))
    if tf_bad:
        first = tf_bad[0]
        fix = ('slam_toolbox laeuft nicht oder bekommt keine Scans' if first.startswith('map') else
               'RF2O liefert keine Odometrie: Launch neu starten' if first.startswith('odom') else
               'static_transform_publisher fehlt: Launch-Log pruefen')
        set_res('TF', ERR, '; '.join(tf_bad), fix)
    else:
        set_res('TF', OK, f'map->odom->base_footprint->laser_frame vollstaendig, Alter < {TF_MAX_AGE} s')

    # --- Logs ----------------------------------------------------------------------------------
    if log is None:
        set_res('Logs', ERR, f'Log nicht lesbar: {a.log}')
    else:
        imp = log['important']
        fatal = [g for g in imp if re.search(r'process has died|cannot bind|Permission denied|'
                                             r'Failed to|\[ERROR\]|terminate called|what\(\)|'
                                             r'Segmentation fault', g['text'], re.I)
                 and 'rviz2' not in g['text']]
        if fatal:
            set_res('Logs', ERR, f'{len(fatal)} Fehlermeldung(en), erste: {short(fatal[0]["text"], 70)}',
                    'erste Fehlermeldung im Log lesen: ' + a.log)
        elif imp:
            set_res('Logs', WARN, f'{len(imp)} unbekannte Warnung(en), erste: {short(imp[0]["text"], 70)}')
        else:
            n_h = sum(g['n'] for g, _ in log['harmless'] + log['tolerated'])
            set_res('Logs', OK, f'keine relevanten Meldungen ({n_h} bekannte harmlose ignoriert)')

    p.destroy_node()
    rclpy.try_shutdown()

    # --- Ausgabe -------------------------------------------------------------------------------
    print(f'\n{C.bold}Messwerte ({a.window:.0f} s){C.end}')
    for d in detail:
        print(f'  {d}')
    if log:
        print(f'\n{C.bold}Log-Meldungen{C.end} ({a.log})')
        if log['important']:
            for g in sorted(log['important'], key=lambda g: g['line'])[:10]:
                print(f'  {C.warn}{g["n"]:>5}x{C.end}  ab Zeile {g["line"]:<5} {g["text"][:150]}')
            if len(log['important']) > 10:
                print(f'  ... {len(log["important"]) - 10} weitere Arten, siehe Log')
        else:
            print('  keine relevanten Meldungen')
        for g, why in log['tolerated'] + log['harmless']:
            print(f'  {C.dim}{g["n"]:>5}x  ignoriert: {short(g["text"], 60)} ({why}){C.end}')

    print(f'\n{C.bold}{"Komponente":<14}{"Status":<10}Grund{C.end}')
    for comp in COMPONENTS:
        s, why = res[comp]
        print(f'{comp:<14}{C.status(s)}  {why}')
    worst = max(RANK[s] for s, _ in res.values())
    print()
    if worst == RANK[ERR]:
        comp = next(c for c in COMPONENTS if res[c][0] == ERR)
        print(f'{C.err}{C.bold}NICHT BEREIT{C.end}  wahrscheinlichste Ursache: {comp}')
        print(f'  Fix: {fixes.get(comp, "Log pruefen: " + a.log)}')
    elif worst == RANK[WARN]:
        comp = next(c for c in COMPONENTS if res[c][0] == WARN)
        print(f'{C.warn}{C.bold}BEREIT mit Warnungen{C.end}  ({comp})')
        if comp in fixes:
            print(f'  Tipp: {fixes[comp]}')
    else:
        print(f'{C.ok}{C.bold}BEREIT zum Kartieren{C.end}')
    return {0: 0, 1: 2, 2: 1}[worst]   # 0 OK, 2 Warnungen, 1 Fehler


if __name__ == '__main__':
    sys.exit(main())
