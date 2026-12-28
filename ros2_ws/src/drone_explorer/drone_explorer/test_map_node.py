"""Testquelle ohne Drohne: veroeffentlicht die kuenstliche Testkarte auf /map
und eine feste Position der Drohne (TF map -> base_link).

Spaeter wird dieser Knoten durch das echte SLAM ersetzt; der Explorer merkt keinen Unterschied.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from .testgrid import make_test_grid, RES


class TestMapNode(Node):
    def __init__(self):
        super().__init__("test_map")
        self.declare_parameter("robot_x", 3.0)   # Position der Drohne in Metern
        self.declare_parameter("robot_y", 3.0)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, "map", qos)
        self.tf_pub = TransformBroadcaster(self)
        self.grid = make_test_grid()
        self.create_timer(1.0, self.publish_map)
        self.create_timer(0.1, self.publish_tf)
        self.get_logger().info("Testkarte 10 x 10 m wird auf /map gesendet")

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = RES
        m.info.height, m.info.width = self.grid.shape
        m.info.origin.orientation.w = 1.0
        m.data = self.grid.reshape(-1).tolist()
        self.map_pub.publish(m)

    def publish_tf(self):
        t = TransformStamped()
        t.header.frame_id = "map"
        t.header.stamp = self.get_clock().now().to_msg()
        t.child_frame_id = "base_link"
        t.transform.translation.x = float(self.get_parameter("robot_x").value)
        t.transform.translation.y = float(self.get_parameter("robot_y").value)
        t.transform.rotation.w = 1.0
        self.tf_pub.sendTransform(t)


def main():
    rclpy.init()
    node = TestMapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
