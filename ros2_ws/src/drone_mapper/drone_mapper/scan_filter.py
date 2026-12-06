"""Scan-Vorverarbeitung /scan -> /scan_filtered fuer RF2O und slam_toolbox.

Verworfene Messungen werden auf 0.0 gesetzt, wie der YDLidar-Treiber ungueltige Werte
liefert (invalid_range_is_inf: false). RF2O und slam_toolbox ignorieren 0.

Stufen (einzeln abschaltbar, Parameter in config/scan_filter.yaml):
  1. Entfernungsbereich min_range..max_range (z. B. Hand/Halterung naeher als 0.15 m)
  2. Winkelsektoren ignore_sectors_deg [von, bis, von, bis, ...] im laser_frame
  3. Einzelpunkte: eine Messung bleibt nur, wenn mindestens min_neighbors Nachbarn
     (+-window Strahlen) aehnlich weit sind: |r_i - r_j| < jump_abs + jump_rel * r_i.
     Entfernt Ausreisser und Mischpixel an Kanten, Waende bleiben unveraendert.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def filter_ranges(r, angles, min_range, max_range, sectors_rad, window, jump_abs, jump_rel, min_neighbors):
    """Reine Funktion (testbar ohne ROS). r: float-Array, gibt (gefiltertes Array, Maske verworfen)."""
    r = np.asarray(r, dtype=np.float32).copy()
    valid = np.isfinite(r) & (r >= min_range) & (r <= max_range)
    for a0, a1 in sectors_rad:
        valid &= ~((angles >= a0) & (angles <= a1))
    if window > 0 and min_neighbors > 0:
        n = len(r)
        good = np.zeros(n, np.int16)
        thr = jump_abs + jump_rel * r
        for k in range(1, window + 1):
            for shift in (k, -k):
                rn = np.roll(r, shift)
                vn = np.roll(valid, shift)
                good += (vn & (np.abs(r - rn) < thr)).astype(np.int16)
        valid &= good >= min_neighbors
    removed = ~valid & (r > 0)
    r[~valid] = 0.0
    return r, removed


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        p = self.declare_parameter
        self.in_topic = p('input_topic', '/scan').value
        self.out_topic = p('output_topic', '/scan_filtered').value
        self.min_range = p('min_range', 0.15).value
        self.max_range = p('max_range', 12.0).value
        secs = list(p('ignore_sectors_deg', [0.0, 0.0]).value)
        if len(secs) % 2:
            raise ValueError('ignore_sectors_deg braucht Paare [von, bis, ...]')
        self.sectors = [(math.radians(secs[i]), math.radians(secs[i + 1]))
                        for i in range(0, len(secs), 2) if secs[i] != secs[i + 1]]
        self.window = p('window', 2).value
        self.jump_abs = p('jump_abs', 0.05).value
        self.jump_rel = p('jump_rel', 0.03).value
        self.min_neighbors = p('min_neighbors', 1).value
        self.pub = self.create_publisher(LaserScan, self.out_topic, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.in_topic, self.cb, qos_profile_sensor_data)
        self.n_in = self.n_removed = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'{self.in_topic} -> {self.out_topic}: {self.min_range}-{self.max_range} m, '
            f'Sektoren {secs}, Einzelpunkte window={self.window} min_neighbors={self.min_neighbors}')

    def cb(self, msg):
        n = len(msg.ranges)
        angles = msg.angle_min + np.arange(n) * msg.angle_increment
        angles = np.angle(np.exp(1j * angles))       # auf -pi..pi
        r, removed = filter_ranges(msg.ranges, angles, self.min_range, self.max_range, self.sectors,
                                   self.window, self.jump_abs, self.jump_rel, self.min_neighbors)
        msg.ranges = r.tolist()
        self.n_in += int((np.asarray(msg.ranges) > 0).sum() + removed.sum())
        self.n_removed += int(removed.sum())
        self.pub.publish(msg)

    def report(self):
        if self.n_in:
            self.get_logger().info(f'verworfen: {100.0 * self.n_removed / self.n_in:.1f} % der Messungen')
        self.n_in = self.n_removed = 0


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
