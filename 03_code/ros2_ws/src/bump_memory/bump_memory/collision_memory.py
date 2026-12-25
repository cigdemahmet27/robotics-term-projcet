"""Collision memory node: C2 or Air Bumper's permanent memory (parameter `mode`).

in : /collision_event, /odom, /lidar/points
out: /collision_marks (std_msgs/String, JSON: params + marks; the planner reads this),
     /collision_markers (RViz)
"""
import json

import numpy as np
from geometry_msgs.msg import Point, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .core.memory import (INVISIBLE, UNSEEN, VISIBLE, CollisionMemory, MemoryParams,
                          classify_contact)
from .util import cloud_world_offsets, rotation, spin, xyz


class CollisionMemoryNode(Node):
    def __init__(self):
        super().__init__("collision_memory")
        d, g = MemoryParams(), lambda n, v: self.declare_parameter(n, v).value
        self.p = MemoryParams(
            mode=g("mode", d.mode), cage_radius=g("cage_radius", d.cage_radius),
            tau={INVISIBLE: g("tau_invisible", d.tau[INVISIBLE]), UNSEEN: g("tau_unseen", d.tau[UNSEEN]),
                 VISIBLE: g("tau_visible", d.tau[VISIBLE])},
            lethal_hits=g("lethal_hits", d.lethal_hits), lethal_belief=g("lethal_belief", d.lethal_belief),
            c_max=g("c_max", d.c_max), v_safe=g("v_safe", d.v_safe), slow_radius=g("slow_radius", d.slow_radius))
        self.mem = CollisionMemory(self.p)
        self.pos, self.rot, self.cloud = None, np.eye(3), np.empty((0, 3))
        self.pub = self.create_publisher(String, "/collision_marks", 10)
        self.viz = self.create_publisher(MarkerArray, "/collision_markers", 10)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(PointCloud2, "/lidar/points", self.lidar, qos_profile_sensor_data)
        self.create_subscription(Vector3Stamped, "/collision_event", self.event, 10)
        self.create_timer(0.1, self.publish)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, m):
        self.pos, self.rot = xyz(m.pose.pose.position), rotation(m.pose.pose.orientation)

    def lidar(self, m):
        self.cloud = cloud_world_offsets(m, self.rot)

    def event(self, m):
        if self.pos is None:
            return
        d, t = xyz(m.vector), self.now()
        cls = classify_contact(self.cloud, d, self.p.cage_radius, self.p)
        k = self.mem.add_hit(self.pos, d, t, cls)
        self.get_logger().info(f"[{self.p.mode}] mark at {np.round(k.center, 2)} class={cls} "
                               f"hits={k.hits} lethal={self.mem.is_lethal(k, t)}")
        self.publish()

    def publish(self):
        t = self.now()
        marks = self.mem.snapshot(t)
        self.pub.publish(String(data=json.dumps(dict(
            t=t, mode=self.p.mode, cage_radius=self.p.cage_radius, v_safe=self.p.v_safe,
            slow_radius=self.p.slow_radius, marks=marks))))
        arr = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, (mark, s) in enumerate(zip(self.mem.marks, marks)):
            mk = Marker(type=Marker.POINTS, id=i, ns="marks")
            mk.header.frame_id = "map"
            mk.pose.orientation.w = 1.0
            mk.scale.x = mk.scale.y = 0.06
            mk.color.r, mk.color.g = 1.0, 0.0 if s["lethal"] else 0.6
            mk.color.a = float(max(0.1, s["belief"]))
            mk.points = [Point(x=float(a), y=float(b), z=float(c))
                         for a, b, c in self.mem.patch_points(mark, 0.05)]
            arr.markers.append(mk)
        self.viz.publish(arr)


def main():
    spin(CollisionMemoryNode)
