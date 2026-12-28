"""Erkundungs-Knoten (Aufgabe 4).

Liest die live wachsende Karte (/map) und die Position der Drohne (TF map -> base_link),
sucht Frontiers (Grenze bekannt/unbekannt), waehlt ein Ziel (kurzer Weg, grosse Oeffnung) und zeigt alles in RViz.
Gibt es kein erlaubtes Ziel mehr, wird der Startpunkt als Ziel gesetzt (zurueck zum Start).
Taucht auf dem Rueckweg wieder ein Ziel auf, wird weiter erkundet. Erst DONE ist endgueltig.

Eingaenge:  /map (nav_msgs/OccupancyGrid), TF map -> base_link
Ausgaenge:  /explore/goal (geometry_msgs/PoseStamped)  -> spaeter an Nav2 bzw. die Drohne
            /explore/path (nav_msgs/Path) -> sicherer Weg von der Drohne zum Ziel
            /explore/markers (visualization_msgs/MarkerArray) -> Anzeige in RViz
            /explore/state (std_msgs/String): EXPLORING, RETURN_HOME, DONE
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener

from .frontiers import choose_goal, three_states
from .planner import distance_map, passable_cells, path_to


class ExplorerNode(Node):
    def __init__(self):
        super().__init__("explorer")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("free_thresh", 50)        # Belegung < 50 gilt als frei (Cartographer: neue freie Zellen ca. 48)
        self.declare_parameter("occ_thresh", 55)         # ab hier Hindernis, dazwischen unsicher = unbekannt
        self.declare_parameter("min_frontier_size", 10)  # kleinere Gruppen = Rauschen
        self.declare_parameter("min_goal_dist", 0.5)     # Ziele naeher als 0.5 m ueberspringen
        self.declare_parameter("wall_dist", 0.4)         # Mindestabstand Ziel - Wand in m (halbe Drohnenbreite + Reserve)
        self.declare_parameter("size_gain", 0.5)         # so viele Meter Umweg ist 1 m Oeffnung wert (0 = nur Entfernung)
        self.declare_parameter("keep_goal", 1.0)         # Bonus in m fuer das bisherige Ziel (gegen Hin-und-her-Springen)
        self.declare_parameter("visited_radius", 1.0)    # um erreichte Ziele herum (m) kein neues Ziel setzen
        self.declare_parameter("plan_path", True)        # False: nur Luftlinie, z. B. wenn das LiDAR getragen wird
        self.declare_parameter("home_reached_dist", 0.3) # ab hier gilt "am Start angekommen"
        self.declare_parameter("empty_checks", 10)       # so oft hintereinander kein Ziel -> zurueck zum Start
        self.declare_parameter("rate_hz", 1.0)

        self.map_frame = self.get_parameter("map_frame").value
        self.robot_frame = self.get_parameter("robot_frame").value

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "map", self.on_map, map_qos)
        self.goal_pub = self.create_publisher(PoseStamped, "explore/goal", 10)
        self.path_pub = self.create_publisher(Path, "explore/path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "explore/markers", 10)
        self.state_pub = self.create_publisher(String, "explore/state", 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.map = None
        self.home = None          # (x, y) in Metern, erste bekannte Position
        self.state = "EXPLORING"
        self.empty_count = 0
        self.last_goal = None     # letztes Ziel (x, y) in Metern
        self.visited = []         # erreichte Ziele (x, y): dort nicht noch einmal hinfliegen
        self.had_goal = False     # erst nach dem ersten Ziel darf die Erkundung enden
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.step)
        self.get_logger().info("Explorer gestartet, warte auf /map und TF %s -> %s"
                               % (self.map_frame, self.robot_frame))

    # ---------- Eingaenge ----------
    def on_map(self, msg):
        self.map = msg

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.robot_frame, Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y

    # ---------- Umrechnung Meter <-> Zelle ----------
    def to_cell(self, x, y):
        info = self.map.info
        return (int((y - info.origin.position.y) / info.resolution),
                int((x - info.origin.position.x) / info.resolution))

    def to_xy(self, r, c):
        info = self.map.info
        return (info.origin.position.x + (c + 0.5) * info.resolution,
                info.origin.position.y + (r + 0.5) * info.resolution)

    # ---------- Hauptschleife ----------
    def step(self):
        if self.map is None:
            return
        pos = self.robot_xy()
        if pos is None:
            self.get_logger().warn("Keine Position (TF %s -> %s) - warte ..."
                                   % (self.map_frame, self.robot_frame), throttle_duration_sec=5.0)
            return
        if self.home is None:
            self.home = pos
            self.get_logger().info("Startpunkt gemerkt: x=%.2f m, y=%.2f m" % pos)

        info = self.map.info
        grid = np.array(self.map.data, dtype=np.int8).reshape(info.height, info.width)
        grid = three_states(grid, self.get_parameter("free_thresh").value, self.get_parameter("occ_thresh").value)

        # Ziel erreicht? Dann merken, sonst pendelt die Drohne ewig vor Stellen, die unbekannt bleiben
        if self.last_goal is not None and math.dist(pos, self.last_goal) <= self.get_parameter("min_goal_dist").value:
            self.visited.append(self.last_goal)
            self.last_goal = None

        goal_xy, clusters, path = None, [], []
        start = self.to_cell(*pos)
        passable = dist = prev = None
        if self.state != "DONE" and self.get_parameter("plan_path").value:
            passable = passable_cells(grid, start, self.get_parameter("free_thresh").value,
                                      self.get_parameter("wall_dist").value / info.resolution)
            dist, prev = distance_map(passable, start)

        if self.state != "DONE":             # auch auf dem Rueckweg weiter suchen
            goal_rc, clusters = choose_goal(
                grid, start,
                free_thresh=self.get_parameter("free_thresh").value,
                min_size=self.get_parameter("min_frontier_size").value,
                min_dist_cells=self.get_parameter("min_goal_dist").value / info.resolution,
                wall_dist_cells=self.get_parameter("wall_dist").value / info.resolution,
                size_gain=self.get_parameter("size_gain").value,
                path_dist=dist,
                last_goal=self.to_cell(*self.last_goal) if self.last_goal else None,
                keep_cells=self.get_parameter("keep_goal").value / info.resolution,
                visited=[self.to_cell(*v) for v in self.visited],
                visited_cells=self.get_parameter("visited_radius").value / info.resolution)
            if goal_rc is not None:
                if self.state == "RETURN_HOME":
                    self.get_logger().info("Neues Ziel gefunden: Erkundung geht weiter")
                self.state = "EXPLORING"
                self.had_goal = True
                self.empty_count = 0
                goal_xy = self.last_goal = self.to_xy(*goal_rc)
                if dist is not None:
                    path = path_to(passable, dist, prev, goal_rc)
                self.get_logger().info("%d Frontier-Gruppen, naechstes Ziel: x=%.2f m, y=%.2f m"
                                       % (len(clusters), goal_xy[0], goal_xy[1]))
            elif not self.had_goal:
                self.get_logger().info("Noch kein erlaubtes Ziel (%d Frontier-Gruppen, zu eng oder kein sicherer Weg), "
                                       "warte auf mehr Karte ..." % len(clusters),
                                       throttle_duration_sec=5.0)
            elif self.state == "EXPLORING":
                self.empty_count += 1
                if self.empty_count >= self.get_parameter("empty_checks").value:
                    self.state = "RETURN_HOME"
                    self.get_logger().info("Kein erlaubtes Ziel mehr (%d Frontier-Gruppen uebrig, zu eng oder kein sicherer Weg): "
                                           "zurueck zum Start" % len(clusters))

        marker_goal = goal_xy
        if self.state == "RETURN_HOME":
            goal_xy = self.home
            if dist is not None:
                path = path_to(passable, dist, prev, self.to_cell(*self.home))
                if not path:
                    self.get_logger().warn("Kein sicherer Weg zum Start gefunden", throttle_duration_sec=5.0)
            if math.dist(pos, self.home) < self.get_parameter("home_reached_dist").value:
                self.state = "DONE"
                self.get_logger().info("Am Startpunkt angekommen: jetzt landen")

        path_xy = [self.to_xy(*rc) for rc in path] if self.state != "DONE" else []
        self.publish_path(path_xy)
        self.publish_markers(clusters, marker_goal, path_xy)
        if goal_xy is not None and self.state != "DONE":
            self.publish_goal(goal_xy)
        self.state_pub.publish(String(data=self.state))

    # ---------- Ausgaben ----------
    def publish_goal(self, xy):
        p = PoseStamped()
        p.header.frame_id = self.map_frame
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = xy
        p.pose.orientation.w = 1.0
        self.goal_pub.publish(p)

    def publish_path(self, path_xy):
        """Weg als Liste von Wegpunkten; leer = kein Weg."""
        msg = Path()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y in path_xy:
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.w = 1.0
            msg.poses.append(p)
        self.path_pub.publish(msg)

    def publish_markers(self, clusters, goal_xy, path_xy):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        pts = Marker()                       # alle Frontier-Zellen: blau
        pts.header.frame_id, pts.header.stamp = self.map_frame, stamp
        pts.ns, pts.id, pts.type = "frontiers", 0, Marker.POINTS
        pts.scale.x = pts.scale.y = self.map.info.resolution
        pts.color = ColorRGBA(r=0.1, g=0.4, b=1.0, a=1.0)
        for cells in clusters:
            for r, c in cells:
                x, y = self.to_xy(r, c)
                pts.points.append(Point(x=x, y=y, z=0.05))
        arr.markers.append(pts)

        if len(path_xy) > 1:                 # geplanter Weg: orange Linie
            line = Marker()
            line.header.frame_id, line.header.stamp = self.map_frame, stamp
            line.ns, line.id, line.type = "path", 0, Marker.LINE_STRIP
            line.pose.orientation.w = 1.0
            line.scale.x = 0.06
            line.color = ColorRGBA(r=1.0, g=0.55, a=1.0)
            line.points = [Point(x=x, y=y, z=0.1) for x, y in path_xy]
            arr.markers.append(line)

        if goal_xy is not None:              # gewaehltes Ziel: rote Kugel
            arr.markers.append(self.sphere("goal", goal_xy, 0.3, ColorRGBA(r=1.0, a=1.0), stamp))
        if self.home is not None:            # Startpunkt: gruene Kugel
            arr.markers.append(self.sphere("home", self.home, 0.25, ColorRGBA(g=0.8, a=1.0), stamp))
        self.marker_pub.publish(arr)

    def sphere(self, ns, xy, size, color, stamp):
        m = Marker()
        m.header.frame_id, m.header.stamp = self.map_frame, stamp
        m.ns, m.id, m.type = ns, 0, Marker.SPHERE
        m.pose.position.x, m.pose.position.y, m.pose.position.z = xy[0], xy[1], 0.15
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = size
        m.color = color
        return m


def main():
    rclpy.init()
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
