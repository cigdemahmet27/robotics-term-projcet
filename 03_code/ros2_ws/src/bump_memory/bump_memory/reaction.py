"""Air Bumper recovery (B1): /collision_event -> /reaction_setpoint (PoseStamped, world frame).

D and G come from /lidar_map, which has no collision marks (paper Sec. V-A). The setpoint
goes straight to the low-level controller, not through the planner.
"""
import numpy as np
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node

from .core.grid import Grid
from .core.reaction import reaction_offset
from .util import spin, xyz


class Reaction(Node):
    def __init__(self):
        super().__init__("reaction")
        self.l = self.declare_parameter("cage_radius", 0.40).value
        self.d_star = self.declare_parameter("d_star", 5 * self.l).value
        self.pos, self.grid = None, None
        self.pub = self.create_publisher(PoseStamped, "/reaction_setpoint", 10)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(OccupancyGrid, "/lidar_map", self.map, 1)
        self.create_subscription(Vector3Stamped, "/collision_event", self.event, 10)

    def odom(self, m):
        self.pos = xyz(m.pose.pose.position)

    def map(self, m):
        i = m.info
        g = Grid(i.origin.position.x, i.origin.position.y,
                 i.origin.position.x + i.width * i.resolution,
                 i.origin.position.y + i.height * i.resolution, i.resolution)
        g.logodds = np.where(np.array(m.data).reshape(g.shape) > 50, 3.0, 0.0)
        self.grid = g

    def event(self, m):
        if self.pos is None:
            return
        d, g = self.grid.distance_and_gradient(self.pos) if self.grid else (np.inf, None)
        p = self.pos + reaction_offset(xyz(m.vector), self.l, d, g, self.d_star)
        out = PoseStamped()
        out.header.stamp, out.header.frame_id = m.header.stamp, "map"
        out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(v) for v in p)
        out.pose.orientation.w = 1.0
        self.pub.publish(out)
        self.get_logger().info(f"recover {np.round(self.pos, 2)} -> {np.round(p, 2)} (D={d:.2f} m)")


def main():
    spin(Reaction)
