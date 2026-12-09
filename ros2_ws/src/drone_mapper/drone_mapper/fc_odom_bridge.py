import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from pymavlink import mavutil


class FcOdomBridge(Node):
    """Veroeffentlicht die EKF-Position des Flugcontrollers als TF odom -> base_footprint (2D)."""

    def __init__(self):
        super().__init__("fc_odom_bridge")
        self.declare_parameter("connection", "udpin:0.0.0.0:14551")
        self.link = mavutil.mavlink_connection(self.get_parameter("connection").value)
        self.tf_pub = TransformBroadcaster(self)
        self.north = self.east = self.yaw_ned = 0.0
        self.have_pos = self.have_att = False
        self.n0 = self.e0 = None
        self.create_timer(0.01, self.poll)
        self.create_timer(0.05, self.publish)
        self.get_logger().info("Warte auf FC-Daten")

    def poll(self):
        for _ in range(300):
            msg = self.link.recv_match(blocking=False)
            if msg is None:
                break
            t = msg.get_type()
            if t == "LOCAL_POSITION_NED":
                self.north, self.east = msg.x, msg.y
                if self.n0 is None:               # Startpunkt = Nullpunkt der Odometrie
                    self.n0, self.e0 = msg.x, msg.y
                self.have_pos = True
            elif t == "ATTITUDE":
                self.yaw_ned = msg.yaw
                self.have_att = True

    def publish(self):
        if not (self.have_pos and self.have_att):
            return
        th = math.pi / 2.0 - self.yaw_ned          # NED -> ENU
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.translation.x = self.east - self.e0
        tf.transform.translation.y = self.north - self.n0
        tf.transform.rotation.z = math.sin(th / 2.0)
        tf.transform.rotation.w = math.cos(th / 2.0)
        self.tf_pub.sendTransform(tf)


def main():
    rclpy.init()
    node = FcOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
