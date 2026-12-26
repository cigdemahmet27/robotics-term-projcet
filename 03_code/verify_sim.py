#!/usr/bin/env python3
"""Pre-data simulator verification (proposal Sec. 5 & INTERFACE.md checklist).

Launches a short headless `door` episode and verifies:
  1. Adapter topics (/imu, /odom, /cmd_vel, /contacts, /lidar/points) types, frames, and rates
  2. Check 1: Glass door at x=3.88 m is invisible to gpu_lidar (no returns in doorway band)
  3. Check 2: Caged quadrotor survives glass contact without flipping (max_tilt < 60 deg)

Usage (inside ROS 2 container or via ros.sh):
  ./ros.sh python3 verify_sim.py
"""
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu, PointCloud2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "ros2_ws/src/bump_memory"))
from bump_memory.util import cloud_world_offsets, rotation, stamp_s, xyz  # noqa: E402


class Verifier(Node):
    def __init__(self):
        super().__init__("sim_verifier")
        self.imu_t, self.odom_t, self.cmd_t, self.lidar_t = [], [], [], []
        self.frames = {}
        self.contacts = 0
        self.events = 0
        self.pos, self.rot = None, np.eye(3)
        self.max_tilt = 0.0
        self.glass_returns = 0
        self.total_doorway_checks = 0
        self.t_start = None

        self.create_subscription(Imu, "/imu", self.on_imu, 100)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 50)
        self.create_subscription(Contacts, "/contacts", self.on_contact, 50)
        self.create_subscription(Vector3Stamped, "/collision_event", self.on_event, 20)
        self.create_subscription(PointCloud2, "/lidar/points", self.on_lidar, qos_profile_sensor_data)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, m):
        t = stamp_s(m.header.stamp)
        if t > 0:
            self.imu_t.append(t)
            self.frames.setdefault("/imu", m.header.frame_id)
            self.t_start = self.t_start or t

    def on_odom(self, m):
        t = stamp_s(m.header.stamp)
        if t > 0:
            self.odom_t.append(t)
            self.frames.setdefault("/odom", f"{m.header.frame_id}->{m.child_frame_id}")
        self.pos = xyz(m.pose.pose.position)
        self.rot = rotation(m.pose.pose.orientation)
        tilt = float(np.degrees(np.arccos(np.clip(self.rot[2, 2], -1.0, 1.0))))
        self.max_tilt = max(self.max_tilt, tilt)

    def on_cmd(self, _m):
        self.cmd_t.append(self.now())

    def on_contact(self, m):
        if any("ground" not in c.collision1.name + c.collision2.name for c in m.contacts):
            self.contacts += 1

    def on_event(self, _m):
        self.events += 1

    def on_lidar(self, m):
        t = stamp_s(m.header.stamp)
        if t > 0:
            self.lidar_t.append(t)
            self.frames.setdefault("/lidar/points", m.header.frame_id)
        if self.pos is None or self.pos[2] < 0.9:
            return
        pts = cloud_world_offsets(m, self.rot) + self.pos
        # Check if any LiDAR point falls inside the glass door box: x in [3.78, 3.98], |y| < 0.65, z in [0.5, 2.0]
        in_glass = (
            (pts[:, 0] >= 3.78) & (pts[:, 0] <= 3.98)
            & (np.abs(pts[:, 1]) <= 0.65)
            & (pts[:, 2] >= 0.5) & (pts[:, 2] <= 2.0)
        )
        self.total_doorway_checks += 1
        self.glass_returns += int(in_glass.sum())


def hz(ts):
    if len(ts) < 2:
        return 0.0
    dt = ts[-1] - ts[0]
    return (len(ts) - 1) / dt if dt > 0 else 0.0


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out = tempfile.mkdtemp(prefix="verify_sim_")
    env = dict(os.environ, ROS_DOMAIN_ID="89", GZ_PARTITION="bump_verify")
    cmd = [
        os.path.join(here, "ros.sh"), "ros2", "launch", "bump_memory", "demo.launch.py",
        "scenario:=door", "detector:=oracle", "memory:=c2", "duration:=16.0",
        "record:=false", "log_data:=true", f"out:={out}",
    ]
    print("Launching 16 s headless verification episode (door)...")
    proc = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    os.environ["ROS_DOMAIN_ID"] = "89"
    rclpy.init()
    node = Verifier()
    wall0 = time.monotonic()
    try:
        while time.monotonic() - wall0 < 45.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            if proc.poll() is not None:
                break
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            time.sleep(1.5)
        proc.wait()
        node.destroy_node()
        rclpy.shutdown()

    check1 = node.total_doorway_checks > 0 and node.glass_returns == 0
    check2 = node.contacts > 0 and node.max_tilt < 60.0
    print("\n=== Simulator Verification Report ===")
    print(f"/imu           : {hz(node.imu_t):6.1f} Hz  ({len(node.imu_t)} msgs)  frame={node.frames.get('/imu')}")
    print(f"/odom          : {hz(node.odom_t):6.1f} Hz  ({len(node.odom_t)} msgs)  frame={node.frames.get('/odom')}")
    print(f"/cmd_vel       : {hz(node.cmd_t):6.1f} Hz  ({len(node.cmd_t)} msgs)")
    print(f"/lidar/points  : {hz(node.lidar_t):6.1f} Hz  ({len(node.lidar_t)} msgs)  frame={node.frames.get('/lidar/points')}")
    print(f"/contacts      : {node.contacts} non-ground contact messages | /collision_event: {node.events}")
    print(f"Check 1 (Glass invisible to gpu_lidar) : {'PASS' if check1 else 'FAIL'} "
          f"({node.glass_returns} hits inside glass pane across {node.total_doorway_checks} scans)")
    print(f"Check 2 (Caged drone survives impact)  : {'PASS' if check2 else 'FAIL'} "
          f"(contacts={node.contacts}, max_tilt={node.max_tilt:.1f} deg < 60 deg)")
    print(f"Telemetry saved to                     : {out}/telemetry.npz "
          f"({'OK' if os.path.exists(os.path.join(out, 'telemetry.npz')) else 'MISSING'})")
    sys.exit(0 if (check1 and check2) else 1)


if __name__ == "__main__":
    main()
