"""Low-level control adapter for Gazebo's built-in multicopter velocity controller.

This is the only node to replace for PX4 (offboard setpoints): it takes off, holds height
and yaw, follows /velocity_setpoint, and gives /reaction_setpoint priority until reached.
"""
import math

import numpy as np
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .util import rotation, spin, xyz


class SimControl(Node):
    def __init__(self):
        super().__init__("sim_control")
        self.alt = self.declare_parameter("altitude", 1.2).value
        self.pos, self.yaw, self.vel, self.react, self.react_end = None, 0.0, np.zeros(3), None, 0.0
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(TwistStamped, "/velocity_setpoint", self.setpoint, 10)
        self.create_subscription(PoseStamped, "/reaction_setpoint", self.reaction, 10)
        self.create_timer(0.02, self.step)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, m):
        r = rotation(m.pose.pose.orientation)
        self.pos, self.yaw = xyz(m.pose.pose.position), math.atan2(r[1, 0], r[0, 0])

    def setpoint(self, m):
        self.vel = xyz(m.twist.linear)

    def reaction(self, m):
        self.react, self.react_end = xyz(m.pose.position), self.now() + 3.0

    def step(self):
        if self.pos is None:
            return
        v = self.vel.copy()
        if self.react is not None:
            e = self.react - self.pos
            v = 1.5 * e
            if np.linalg.norm(e[:2]) < 0.15 or self.now() > self.react_end:
                self.react = None
        else:
            v[2] = 1.2 * (self.alt - self.pos[2])
        n = np.linalg.norm(v)
        v *= min(1.0, 1.2 / max(n, 1e-6))
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        out = Twist()
        out.linear.x, out.linear.y, out.linear.z = float(c * v[0] + s * v[1]), float(-s * v[0] + c * v[1]), float(v[2])
        out.angular.z = -1.0 * self.yaw
        self.pub.publish(out)


def main():
    spin(SimControl)
