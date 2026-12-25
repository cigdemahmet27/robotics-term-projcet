"""Oracle collision detector (proposal B2, used in E4): cage contact sensor -> /collision_event.

/collision_event (geometry_msgs/Vector3Stamped, frame "map") is the interface every
detector uses (oracle, Air Bumper B1, C1): stamp = trigger time, vector = unit direction
from the vehicle centre to the contact. One continuous contact gives one event; a new
event needs `release_time` seconds without contact first.
"""
import numpy as np
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts

from .util import spin, stamp_s, xyz


class OracleDetector(Node):
    def __init__(self):
        super().__init__("oracle_detector")
        self.release = self.declare_parameter("release_time", 0.5).value
        self.pos, self.last = None, -1e9
        self.pub = self.create_publisher(Vector3Stamped, "/collision_event", 10)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(Contacts, "/contacts", self.contacts, 10)

    def odom(self, m):
        self.pos = xyz(m.pose.pose.position)

    def contacts(self, m):
        if self.pos is None:
            return
        touch = [c for c in m.contacts if "ground" not in c.collision1.name + c.collision2.name]
        pts = [xyz(p) for c in touch for p in c.positions]
        normals = [xyz(n) for c in touch for n in c.normals]
        if not pts:
            return
        t = stamp_s(m.header.stamp) or self.get_clock().now().nanoseconds * 1e-9
        new, self.last = t - self.last > self.release, t
        if not new:
            return
        # Surface normal, pointing to the obstacle: the contact point itself lies on the rim of
        # the cage when the drone is tilted, which would bias the direction up or down.
        to_contact = np.mean(pts, axis=0) - self.pos
        d = to_contact
        if normals and np.linalg.norm(n := np.mean(normals, axis=0)) > 0.5:
            d = n if n @ to_contact > 0 else -n
        d = d / max(np.linalg.norm(d), 1e-9)
        out = Vector3Stamped()
        out.header.stamp, out.header.frame_id = m.header.stamp, "map"
        out.vector.x, out.vector.y, out.vector.z = (float(v) for v in d)
        self.pub.publish(out)
        self.get_logger().info(f"contact at t={t:.2f} s, direction {np.round(d, 2)}")


def main():
    spin(OracleDetector)
