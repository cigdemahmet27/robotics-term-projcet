"""Stand-in planner + setpoint follower (Egemen's module will replace it).

LiDAR map slice at the flight height + collision marks -> A* -> /velocity_setpoint.
Lethal marks block cells, other marks add cost; near those the speed is capped at v_safe.
"""
import json

import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from .core.grid import Grid, astar
from .util import cloud_world_offsets, rotation, spin, xyz
from .worlds import GOAL_Z, ROOM


class VoxelPlanner(Node):
    def __init__(self):
        super().__init__("voxel_planner")
        g = lambda n, v: self.declare_parameter(n, v).value
        self.goal = np.array([*g("goal", [7.0, 0.0]), GOAL_Z])
        self.home = np.array([*g("home", [0.0, 0.0]), GOAL_Z])
        self.patrol, self.legs = g("patrol", False), 0      # patrol: fly goal, home, goal, ...
        self.v_max, self.inflate = g("v_max", 1.0), g("inflation", 0.55)
        self.grid = Grid(ROOM["xmin"] - 0.5, ROOM["ymin"] - 0.5, ROOM["xmax"] + 0.5, ROOM["ymax"] + 0.5)
        rows, cols = np.indices(self.grid.shape)
        self.cells = np.stack([self.grid.origin[0] + (cols + 0.5) * self.grid.res,
                               self.grid.origin[1] + (rows + 0.5) * self.grid.res], -1)
        self.pos, self.rot, self.mem, self.path, self.scans = None, np.eye(3), {"marks": []}, None, 0
        self.state = "WAIT"
        self.vel_pub = self.create_publisher(TwistStamped, "/velocity_setpoint", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/lidar_map", 1)
        self.path_pub = self.create_publisher(Path, "/planned_path", 1)
        self.state_pub = self.create_publisher(String, "/planner_state", 10)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(PointCloud2, "/lidar/points", self.lidar, qos_profile_sensor_data)
        self.create_subscription(String, "/collision_marks", self.marks, 10)
        self.create_timer(0.5, self.plan)
        self.create_timer(0.05, self.follow)

    def odom(self, m):
        self.pos, self.rot = xyz(m.pose.pose.position), rotation(m.pose.pose.orientation)

    def lidar(self, m):
        if self.pos is None or self.pos[2] < 0.9:
            return
        p = cloud_world_offsets(m, self.rot)
        z = p[:, 2] + self.pos[2]
        self.grid.integrate(self.pos[:2], p[(z > 0.7) & (z < 1.7), :2] + self.pos[:2])
        self.scans += 1

    def marks(self, m):
        new = json.loads(m.data)
        key = lambda d: [(k["center"], k["hits"], k["lethal"]) for k in d["marks"]]
        changed = key(new) != key(self.mem)
        self.mem = new
        if changed:
            self.plan()

    def patch_distance(self, mark, xy):
        """Horizontal distance to the contact patch: a segment of half-length l at the flight height."""
        n = np.array(mark["normal"][:2])
        d = xy - np.array(mark["center"][:2])
        if np.linalg.norm(n) < 0.5:              # hit from above or below: the patch is a disc
            return np.maximum(np.linalg.norm(d, axis=-1) - self.mem["cage_radius"], 0.0)
        n = n / np.linalg.norm(n)
        along = np.abs(d @ np.array([-n[1], n[0]]))
        return np.hypot(d @ n, np.maximum(along - self.mem["cage_radius"], 0.0))

    def plan(self):
        if self.pos is None or self.scans < 5:
            return
        occ = self.grid.occupied
        self.publish_map(occ)
        dist = self.grid.distance(occ)
        blocked = dist < self.inflate
        cost = 5.0 * np.clip((self.inflate + 0.3 - dist) / 0.3, 0.0, 1.0)     # keep clear of walls
        for k in self.mem["marks"]:
            near = self.patch_distance(k, self.cells) < self.inflate
            if k["lethal"]:
                blocked |= near
            else:
                cost[near] += k["cost"]
        p = astar(cost, blocked, self.grid.cell(self.pos), self.grid.cell(self.goal))
        self.path = None if p is None else np.array([self.grid.center(c) for c in p])
        msg = Path()
        msg.header.frame_id, msg.header.stamp = "map", self.get_clock().now().to_msg()
        for q in [] if self.path is None else self.path:
            ps = PoseStamped()
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = float(q[0]), float(q[1]), float(self.goal[2])
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def publish_map(self, occ):
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = "map", self.get_clock().now().to_msg()
        m.info.resolution = self.grid.res
        m.info.height, m.info.width = self.grid.shape
        m.info.origin.position.x, m.info.origin.position.y = (float(v) for v in self.grid.origin)
        m.info.origin.orientation.w = 1.0
        m.data = (occ.astype(np.int8) * 100).ravel().tolist()
        self.map_pub.publish(m)

    def speed_limit(self):
        if any(not k["lethal"] and np.linalg.norm(self.pos - k["center"]) < self.mem["slow_radius"]
               for k in self.mem["marks"]):
            return min(self.v_max, self.mem["v_safe"])
        return self.v_max

    def follow(self):
        if self.pos is None:
            return
        v = np.zeros(3)
        dist = float(np.linalg.norm(self.goal[:2] - self.pos[:2]))
        limit = self.speed_limit()
        if self.scans < 5:
            self.state = "WAIT"
        elif self.state == "GOAL" or dist < 0.25:
            if self.state != "GOAL":
                self.legs += 1
            self.state = "GOAL"
            if self.patrol:
                self.goal, self.home, self.state = self.home, self.goal, "FLY"
                self.plan()
        elif self.path is None:
            self.state = "BLOCKED"
        else:
            i = int(np.argmin(np.linalg.norm(self.path - self.pos[:2], axis=1)))
            target = self.path[min(i + 4, len(self.path) - 1)]
            d = target - self.pos[:2]
            speed = min(limit, max(0.15, 0.8 * dist))
            v[:2] = d / max(np.linalg.norm(d), 1e-6) * speed
            self.state = "SLOW" if limit < self.v_max else "FLY"
        out = TwistStamped()
        out.header.frame_id, out.header.stamp = "map", self.get_clock().now().to_msg()
        out.twist.linear.x, out.twist.linear.y = float(v[0]), float(v[1])
        self.vel_pub.publish(out)
        self.state_pub.publish(String(data=json.dumps(dict(
            state=self.state, limit=limit, goal_dist=round(dist, 2), legs=self.legs))))


def main():
    spin(VoxelPlanner)
