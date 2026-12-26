"""Episode telemetry logger for offline E1-E3 / E6 detector evaluation (proposal Sec. 3 & INTERFACE.md).

Records time-stamped arrays of:
  - /imu              : (t, ax, ay, az, gx, gy, gz)
  - /odom             : (t, x, y, z, qx, qy, qz, qw, vx, vy, vz)
  - /cmd_vel          : (t, vx, vy, vz, wz)
  - /contacts         : (t, cx, cy, cz, nx, ny, nz)   [ground-truth cage contacts only]
  - /collision_event  : (t, dx, dy, dz)               [detector alarms]

Saved on node exit to `<out>/telemetry.npz` and `<out>/metadata.json`.
"""
import json
import os

import numpy as np
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import Imu

from .core.suite import spec
from .util import spin, stamp_s, xyz


class DataLogger(Node):
    def __init__(self):
        super().__init__("data_logger")
        g = lambda n, v: self.declare_parameter(n, v).value
        self.out = g("out", "")
        self.scenario = g("scenario", "door")
        self.detector = g("detector", "oracle")
        self.memory = g("memory", "c2")
        self.seed = int(g("seed", 0))
        self.v_max = float(g("v_max", 1.0))
        self.spec = spec(self.scenario)

        self.imu_rows = []
        self.odom_rows = []
        self.cmd_rows = []
        self.contact_rows = []
        self.event_rows = []
        self.saved = False

        self.create_subscription(Imu, "/imu", self.on_imu, 100)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 50)
        self.create_subscription(Contacts, "/contacts", self.on_contacts, 50)
        self.create_subscription(Vector3Stamped, "/collision_event", self.on_event, 20)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_imu(self, m):
        t = stamp_s(m.header.stamp) or self.now()
        a, g = m.linear_acceleration, m.angular_velocity
        self.imu_rows.append((t, a.x, a.y, a.z, g.x, g.y, g.z))

    def on_odom(self, m):
        t = stamp_s(m.header.stamp) or self.now()
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        self.odom_rows.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z))

    def on_cmd(self, m):
        t = self.now()
        self.cmd_rows.append((t, m.linear.x, m.linear.y, m.linear.z, m.angular.z))

    def on_contacts(self, m):
        touch = [c for c in m.contacts if "ground" not in c.collision1.name + c.collision2.name]
        if not touch:
            return
        pts = [xyz(p) for c in touch for p in c.positions]
        normals = [xyz(n) for c in touch for n in c.normals]
        if not pts:
            return
        t = stamp_s(m.header.stamp) or self.now()
        p = np.mean(pts, axis=0)
        n = np.mean(normals, axis=0) if normals else np.zeros(3)
        self.contact_rows.append((t, float(p[0]), float(p[1]), float(p[2]),
                                  float(n[0]), float(n[1]), float(n[2])))

    def on_event(self, m):
        t = stamp_s(m.header.stamp) or self.now()
        v = m.vector
        self.event_rows.append((t, v.x, v.y, v.z))

    def close(self):
        if self.saved or not self.out:
            return
        self.saved = True
        os.makedirs(self.out, exist_ok=True)
        arr = lambda rows, cols: np.array(rows, dtype=np.float64) if rows else np.empty((0, cols), dtype=np.float64)
        np.savez_compressed(
            os.path.join(self.out, "telemetry.npz"),
            imu=arr(self.imu_rows, 7),
            odom=arr(self.odom_rows, 11),
            cmd_vel=arr(self.cmd_rows, 5),
            contacts=arr(self.contact_rows, 7),
            collision_events=arr(self.event_rows, 4),
        )
        meta = dict(
            scenario=self.scenario,
            detector=self.detector,
            memory=self.memory,
            seed=self.seed,
            v_max=self.v_max,
            imu_noise_scale=self.spec.get("imu_noise_scale", 1.0),
            wind=self.spec.get("wind"),
            approach=self.spec.get("approach"),
            samples=dict(
                imu=len(self.imu_rows),
                odom=len(self.odom_rows),
                cmd_vel=len(self.cmd_rows),
                contacts=len(self.contact_rows),
                collision_events=len(self.event_rows),
            ),
        )
        with open(os.path.join(self.out, "metadata.json"), "w") as f:
            json.dump(meta, f, indent=2)
        print(f"[data_logger] Saved telemetry.npz ({len(self.imu_rows)} IMU samples) to {self.out}", flush=True)


def main():
    spin(DataLogger)
