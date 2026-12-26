"""3D Voxel Occupancy Map + EDT + A* planner + velocity-limited setpoint follower.

Integrates full 3D LiDAR point clouds into a 0.1 m VoxelMap3D, projects the flight-corridor
band for `/lidar_map` and A* planning, and applies C2 per-voxel costs and `v_safe` speed limits.

Supports three scenario modes:
  - S1 / S2 / demos : A* path planning + patrol with collision-memory costs & v_safe
  - S3 (stress)     : aggressive multi-waypoint sharp-turn circuit with stop-and-go braking
  - S4 (approach)   : constant-speed, fixed-angle approach into a glass panel for E2
"""
import json
import math

import numpy as np
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from .core.grid import astar
from .core.suite import spec
from .core.voxel_map import VoxelMap3D
from .util import cloud_world_rays, rotation, spin, xyz
from .worlds import GOAL_Z, ROOM


class VoxelPlanner(Node):
    def __init__(self):
        super().__init__("voxel_planner")
        g = lambda n, v: self.declare_parameter(n, v).value
        self.scenario = g("scenario", "door")
        self.spec = spec(self.scenario)
        self.goal = np.array([*g("goal", list(self.spec["goal"])), GOAL_Z], dtype=float)
        self.home = np.array([*g("home", list(self.spec["start"])), GOAL_Z], dtype=float)
        self.patrol, self.legs = g("patrol", False), 0
        self.v_max, self.inflate = float(g("v_max", 1.0)), float(g("inflation", 0.55))

        # S3 stress-circuit state
        self.waypoints = [np.array(wp, dtype=float) for wp in self.spec.get("waypoints") or []]
        self.brake_every = int(self.spec.get("brake_every", 0))
        self.wp_idx = 0
        self.brake_until = 0.0

        # S4 fixed-speed approach state
        self.approach = self.spec.get("approach")
        self.approach_ready_t = None

        self.vmap = VoxelMap3D(
            ROOM["xmin"] - 0.5, ROOM["ymin"] - 0.5, 0.0,
            ROOM["xmax"] + 0.5, ROOM["ymax"] + 0.5, ROOM["height"],
            res=0.1,
        )
        rows, cols = np.indices(self.vmap.shape_2d)
        self.cells = np.stack([
            self.vmap.origin[0] + (cols + 0.5) * self.vmap.res,
            self.vmap.origin[1] + (rows + 0.5) * self.vmap.res,
        ], -1)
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

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, m):
        self.pos, self.rot = xyz(m.pose.pose.position), rotation(m.pose.pose.orientation)

    def lidar(self, m):
        if self.pos is None or self.pos[2] < 0.7:
            return
        hit_off, free_off = cloud_world_rays(m, self.rot)
        sensor_xyz = self.pos + np.array([0.0, 0.0, 0.1])
        hits = hit_off + self.pos if len(hit_off) else hit_off
        frees = free_off + self.pos if len(free_off) else free_off
        if len(hits) or len(frees):
            self.vmap.integrate(
                sensor_xyz, hits, free_xyz=frees,
                z_mark_min=0.15, z_mark_max=ROOM["height"] - 0.1,
            )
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
        if np.linalg.norm(n) < 0.5:
            return np.maximum(np.linalg.norm(d, axis=-1) - self.mem["cage_radius"], 0.0)
        n = n / np.linalg.norm(n)
        along = np.abs(d @ np.array([-n[1], n[0]]))
        return np.hypot(d @ n, np.maximum(along - self.mem["cage_radius"], 0.0))

    def plan(self):
        if self.pos is None or self.scans < 5:
            return
        occ = self.vmap.slice_2d(0.85, 1.55)
        self.publish_map(occ)
        if self.approach or self.waypoints:
            return
        dist = self.vmap.distance_2d(occ)
        blocked = dist < self.inflate
        cost = 5.0 * np.clip((self.inflate + 0.3 - dist) / 0.3, 0.0, 1.0)
        for k in self.mem["marks"]:
            near = self.patch_distance(k, self.cells) < self.inflate
            if k["lethal"]:
                blocked |= near
            else:
                cost[near] += k["cost"]
        p = astar(cost, blocked, self.vmap.cell_2d(self.pos), self.vmap.cell_2d(self.goal))
        self.path = None if p is None else np.array([self.vmap.center_2d(c) for c in p])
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
        m.info.resolution = self.vmap.res
        m.info.height, m.info.width = self.vmap.shape_2d
        m.info.origin.position.x, m.info.origin.position.y = (float(v) for v in self.vmap.origin[:2])
        m.info.origin.orientation.w = 1.0
        m.data = (occ.astype(np.int8) * 100).ravel().tolist()
        self.map_pub.publish(m)

    def speed_limit(self):
        if any(not k["lethal"] and np.linalg.norm(self.pos - k["center"]) < self.mem["slow_radius"]
               for k in self.mem["marks"]):
            return min(self.v_max, self.mem["v_safe"])
        return self.v_max

    def _follow_s4(self, t):
        """Scripted constant-speed approach into glass panel at (speed, angle_deg)."""
        speed = float(self.approach["speed"])
        rad = math.radians(float(self.approach["angle_deg"]))
        if self.pos[2] < GOAL_Z - 0.15:
            self.state = "WAIT"
            return np.zeros(3), speed
        if self.approach_ready_t is None:
            self.approach_ready_t = t
        if t - self.approach_ready_t < 1.5:
            self.state = "WAIT"
            return np.zeros(3), speed
        self.state = "FLY"
        return np.array([speed * math.cos(rad), speed * math.sin(rad), 0.0]), speed

    def _follow_s3(self, t):
        """Aggressive sharp-turn circuit with periodic stop-and-go braking."""
        if self.pos[2] < GOAL_Z - 0.15:
            self.state = "WAIT"
            return np.zeros(3), self.v_max
        if t < self.brake_until:
            self.state = "BRAKE"
            return np.zeros(3), self.v_max
        target = self.waypoints[self.wp_idx]
        d = target - self.pos[:2]
        dist = float(np.linalg.norm(d))
        if dist < 0.35:
            self.legs += 1
            self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
            if self.brake_every > 0 and (self.legs % self.brake_every == 0):
                self.brake_until = t + 0.8
                self.state = "BRAKE"
                return np.zeros(3), self.v_max
            target = self.waypoints[self.wp_idx]
            d = target - self.pos[:2]
            dist = float(np.linalg.norm(d))
        self.state = "FLY"
        v = np.zeros(3)
        v[:2] = d / max(dist, 1e-6) * self.v_max
        return v, self.v_max

    def follow(self):
        if self.pos is None:
            return
        t = self.now()
        dist = float(np.linalg.norm(self.goal[:2] - self.pos[:2]))

        if self.approach:
            v, limit = self._follow_s4(t)
        elif self.waypoints:
            v, limit = self._follow_s3(t)
        else:
            v = np.zeros(3)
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
