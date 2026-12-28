"""Wegfolger (Aufgabe 4): laesst die SIMULIERTE Drohne den Weg /explore/path abfliegen.

Ablauf: WAIT (auf Weg, Position, Laser) -> ARM -> TAKEOFF -> FOLLOW -> LAND (wenn Explorer DONE meldet)

Die Drohne bekommt nur Geschwindigkeiten (vor/zurueck, seitlich, hoch/runter), geregelt wird auf
die Position aus der Karte (TF map -> base_link). Sie dreht sich nicht, das LiDAR sieht rundherum.

Sicherheit:
  - startet nur mit ArduPilot-Simulation (Parameter SIM_SPEEDUP), nie mit echter Drohne
  - Position, Weg oder Laser zu alt -> anhalten und schweben, nach land_after Sekunden landen
  - Laser bremst vor Hindernissen und haelt stop_dist Abstand, unabhaengig von der Karte
  - wechselt jemand den Flugmodus, sendet der Knoten nichts mehr
"""
import math

import rclpy
import rclpy.executors
from nav_msgs.msg import Path
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


# ---------- Rechenteil ohne ROS (leicht zu testen) ----------
def carrot(path, pos, lookahead):
    """Punkt auf dem Weg, der lookahead Meter vor der Drohne liegt ("Karotte vor der Nase").
    Gibt (x, y, restweg) zurueck. path: Liste von (x, y), mindestens ein Punkt."""
    if len(path) == 1:
        return path[0][0], path[0][1], math.dist(pos, path[0])
    best = None                                     # naechster Punkt auf dem Weg
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n2 = dx * dx + dy * dy
        t = 0.0 if n2 == 0 else max(0.0, min(1.0, ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / n2))
        q = (a[0] + t * dx, a[1] + t * dy)
        d = math.dist(pos, q)
        if best is None or d < best[0]:
            best = (d, i, q)
    _, i, q = best
    rest = math.dist(q, path[i + 1]) + sum(math.dist(a, b) for a, b in zip(path[i + 1:], path[i + 2:]))
    left = lookahead
    while True:                                     # von dort lookahead Meter weitergehen
        seg = math.dist(q, path[i + 1])
        if seg >= left and seg > 0:
            f = left / seg
            return q[0] + f * (path[i + 1][0] - q[0]), q[1] + f * (path[i + 1][1] - q[1]), rest
        left -= seg
        q = path[i + 1]
        i += 1
        if i + 1 >= len(path):
            return q[0], q[1], rest


def nearest_points(ranges, angle_min, angle_inc, range_min, sectors=36):
    """Naechster Laserpunkt in jedem Sektor rund um die Drohne: Liste von (Entfernung, Winkel)."""
    best = {}
    for i, r in enumerate(ranges):
        if math.isfinite(r) and r > range_min:
            angle = angle_min + i * angle_inc
            k = int((angle % (2 * math.pi)) / (2 * math.pi) * sectors)
            if k not in best or r < best[k][0]:
                best[k] = (r, angle)
    return list(best.values())


def safe_velocity(vx, vy, points, stop_dist, gain, max_speed):
    """Begrenzt die Geschwindigkeit so, dass die Drohne nirgends anstoesst.
    Auf jeden Laserpunkt zu ist hoechstens gain * (Entfernung - stop_dist) erlaubt: weit weg volle Fahrt,
    nahe dran langsam, bei stop_dist null, noch naeher weicht sie zurueck. Seitlich vorbei bleibt erlaubt.
    Gibt (0, 0) zurueck, wenn sich die Grenzen widersprechen (z. B. zu enger Durchgang)."""
    limits = [(math.cos(a), math.sin(a), gain * (r - stop_dist)) for r, a in points]
    for _ in range(50):
        over, ux, uy = max(((vx * ux + vy * uy - lim, ux, uy) for ux, uy, lim in limits), default=(0.0, 0.0, 0.0))
        if over <= 0.01:
            break
        vx, vy = vx - over * ux, vy - over * uy
    else:
        return 0.0, 0.0
    v = math.hypot(vx, vy)
    return (vx, vy) if v <= max_speed else (vx * max_speed / v, vy * max_speed / v)


class PathFollower(Node):
    def __init__(self):
        super().__init__("path_follower")
        self.declare_parameter("connection", "udpin:127.0.0.1:14550")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("altitude", 1.2)      # Flughoehe in m
        self.declare_parameter("speed", 0.5)         # hoechste Geschwindigkeit in m/s
        self.declare_parameter("lookahead", 0.2)     # so weit voraus auf dem Weg zielen (m)
        self.declare_parameter("stop_dist", 0.4)     # so nah darf ein Hindernis kommen, ab Mitte der Drohne (m)
        self.declare_parameter("brake_gain", 0.6)    # erlaubte Geschwindigkeit je Meter Abstand (1/s), kleiner = frueher bremsen
        self.declare_parameter("sensor_timeout", 0.7)  # Laser oder Position aelter -> anhalten (s)
        self.declare_parameter("timeout", 3.0)       # Weg aelter als das -> anhalten (s), kommt nur etwa 1x pro s
        self.declare_parameter("land_after", 10.0)   # so lange auf fehlende Daten warten, dann landen (s)
        self.p = {n: self.get_parameter(n).value for n in
                  ("map_frame", "robot_frame", "altitude", "speed", "lookahead", "stop_dist", "brake_gain", "timeout", "sensor_timeout",
                   "land_after")}

        self.link = mavutil.mavlink_connection(self.get_parameter("connection").value)
        self.is_sim = False
        self.mode = None
        self.armed = False
        self.height = None
        self.phase = "WAIT"
        self.last_request = -1e9
        self.lost_since = None                       # seit wann Daten fehlen
        self.landing = False                         # Modus LAND wurde schon erreicht

        self.path, self.path_time = [], None
        self.scan, self.scan_time = None, None
        self.explore_state = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Path, "explore/path", self.on_path, 10)
        self.create_subscription(String, "explore/state", self.on_state, 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.step)
        self.get_logger().info("Wegfolger gestartet, warte auf ArduPilot-Simulation")

    # ---------- Eingaenge ----------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_path(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.path_time = self.now()

    def on_state(self, msg):
        self.explore_state = msg.data

    def on_scan(self, msg):
        self.scan, self.scan_time = msg, self.now()

    def pose(self):
        """(x, y, yaw) in der Karte oder None, wenn unbekannt oder zu alt."""
        try:
            t = self.tf_buffer.lookup_transform(self.p["map_frame"], self.p["robot_frame"], Time())
        except Exception:
            return None
        if self.now() - Time.from_msg(t.header.stamp).nanoseconds * 1e-9 > self.p["sensor_timeout"]:
            return None
        q, v = t.transform.rotation, t.transform.translation
        return v.x, v.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def fresh(self, stamp, limit="timeout"):
        return stamp is not None and self.now() - stamp <= self.p[limit]

    def read_mavlink(self):
        for _ in range(300):
            m = self.link.recv_match(blocking=False)
            if m is None:
                return
            t = m.get_type()
            if t == "HEARTBEAT" and m.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                self.mode = mavutil.mode_string_v10(m)
                self.armed = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == "LOCAL_POSITION_NED":
                self.height = -m.z
            elif t == "PARAM_VALUE" and m.param_id == "SIM_SPEEDUP" and not self.is_sim:
                self.is_sim = True
                self.get_logger().info("Simulation erkannt")
            elif t == "STATUSTEXT" and self.phase in ("ARM", "TAKEOFF"):
                self.get_logger().info("ArduPilot: " + m.text)

    # ---------- Befehle ----------
    def command(self, cmd, *params):
        params = list(params) + [0] * (7 - len(params))
        self.link.mav.command_long_send(self.link.target_system, self.link.target_component, cmd, 0, *params)

    def send_velocity(self, forward, right, down):
        self.link.mav.set_position_target_local_ned_send(
            0, self.link.target_system, self.link.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED, 0b010111000111,   # Geschwindigkeit + Drehrate
            0, 0, 0, forward, right, down, 0, 0, 0, 0, 0)

    def set_phase(self, phase, text):
        self.phase = phase
        self.last_request = -1e9
        self.get_logger().info("%s: %s" % (phase, text))

    def every(self, seconds):
        """True hoechstens alle seconds Sekunden (fuer wiederholte Anfragen)."""
        if self.now() - self.last_request < seconds:
            return False
        self.last_request = self.now()
        return True

    def warn(self, text):
        self.get_logger().warn(text, throttle_duration_sec=5.0)

    # ---------- Hauptschleife ----------
    def step(self):
        self.read_mavlink()
        if self.mode is None:
            return
        if not self.is_sim:
            if self.every(2.0):
                self.link.mav.param_request_read_send(self.link.target_system, self.link.target_component,
                                                      b"SIM_SPEEDUP", -1)
                self.warn("Noch keine Simulation erkannt: es werden keine Flugbefehle gesendet")
            return

        if self.phase == "WAIT":
            if self.path and self.fresh(self.path_time) and self.fresh(self.scan_time, "sensor_timeout") and self.pose():
                self.set_phase("ARM", "Weg und Position da, starte Motoren")
        elif self.phase == "ARM":
            if self.armed and self.mode == "GUIDED":
                self.set_phase("TAKEOFF", "steige auf %.1f m" % self.p["altitude"])
            elif self.every(2.0):
                self.link.set_mode("GUIDED")
                self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        elif self.phase == "TAKEOFF":
            if self.mode != "GUIDED" or not self.armed:
                self.set_phase("STOPPED", "Start abgebrochen (Modus %s)" % self.mode)
            elif self.height is not None and self.height > 0.85 * self.p["altitude"]:
                self.set_phase("FOLLOW", "Flughoehe erreicht, folge dem Weg")
            elif self.every(3.0) and (self.height or 0.0) < 0.4:
                self.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, self.p["altitude"])
        elif self.phase == "FOLLOW":
            if self.mode != "GUIDED" or not self.armed:
                self.set_phase("STOPPED", "Modus ist %s, ich sende nichts mehr" % self.mode)
            elif self.explore_state == "DONE":
                self.set_phase("LAND", "Erkundung fertig, lande")
            else:
                self.follow()
        elif self.phase == "LAND":
            if not self.armed:
                self.set_phase("STOPPED", "gelandet")
            elif self.mode == "LAND":
                self.landing = True
            elif self.landing or self.mode != "GUIDED":   # jemand hat umgeschaltet: Mensch hat Vorrang
                self.set_phase("STOPPED", "Modus ist %s, ich sende nichts mehr" % self.mode)
            elif self.every(1.0):
                self.link.set_mode("LAND")

    def follow(self):
        down = 0.0
        if self.height is not None:                 # Hoehe halten
            down = max(-0.3, min(0.3, 0.8 * (self.height - self.p["altitude"])))
        pose = self.pose()
        missing = [name for name, ok in (("Position", pose is not None), ("Laser", self.fresh(self.scan_time, "sensor_timeout")),
                                         ("Weg", self.fresh(self.path_time))) if not ok]
        if missing:
            names = ", ".join(missing)
            if self.lost_since is None:
                self.lost_since = self.now()
            if self.now() - self.lost_since >= self.p["land_after"]:
                return self.set_phase("LAND", "%s fehlt seit %.0f s, lande" % (names, self.p["land_after"]))
            self.warn("%s fehlt: anhalten und warten" % names)
            return self.send_velocity(0, 0, down)
        self.lost_since = None
        if not self.path:
            self.warn("Kein sicherer Weg: schweben und warten")

        x, y, yaw = pose
        # ohne Weg auf der Stelle bleiben, aber weiter Abstand zu Hindernissen halten
        cx, cy, rest = carrot(self.path or [(x, y)], (x, y), self.p["lookahead"])
        dx, dy = cx - x, cy - y
        dist = math.hypot(dx, dy)
        speed = min(self.p["speed"], 0.8 * max(rest, dist)) if dist >= 0.05 else 0.0   # vor dem Ziel langsamer
        direction = math.atan2(dy, dx) - yaw                      # Richtung relativ zur Drohne
        s = self.scan
        points = nearest_points(s.ranges, s.angle_min, s.angle_increment, s.range_min)
        vx, vy = safe_velocity(speed * math.cos(direction), speed * math.sin(direction), points,
                               self.p["stop_dist"], self.p["brake_gain"], self.p["speed"])
        if speed > 0.1 and math.hypot(vx, vy) < 0.05:
            self.warn("Hindernis im Weg, %.2f m: anhalten" % min(r for r, _ in points))
        # MAVLink: rechts ist positiv, ROS: links ist positiv
        self.send_velocity(vx, -vy, down)

    def shutdown(self):
        if self.is_sim and self.armed and self.phase in ("TAKEOFF", "FOLLOW", "LAND") and self.mode in ("GUIDED", "LAND"):
            self.link.set_mode("LAND")
            print("Wegfolger beendet: simulierte Drohne landet")


def main():
    rclpy.init()
    node = PathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
