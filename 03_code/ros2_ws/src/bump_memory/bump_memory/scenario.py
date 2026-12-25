"""Scenario script + episode monitor: opens the glass door, records metrics, CSV and video.

Video (sim time, 15 fps): Gazebo overview camera on top, map with the marks below.
"""
import csv
import json
import os
import shutil
import subprocess

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String

from .util import rotation, spin, stamp_s, xyz
from .worlds import GOAL, ROOM, SCENARIOS

W, H, FPS, SCALE = 640, 360, 15, 50
FONT = cv2.FONT_HERSHEY_SIMPLEX


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario")
        g = lambda n, v: self.declare_parameter(n, v).value
        self.name, self.label = g("scenario", "door"), g("label", "")
        self.door_delay, self.duration = g("door_delay", 30.0), g("duration", 120.0)
        self.out, self.record = g("out", ""), g("record", True)
        self.spec = SCENARIOS[self.name]
        self.pos, self.tilt, self.mem, self.path = None, 0.0, {"marks": []}, []
        self.state, self.limit, self.occ, self.trail, self.frame = "WAIT", 0.0, None, [], None
        self.events, self.t0, self.t_goal, self.t_open, self.goal_since = [], None, None, None, None
        self.blocked, self.phantom, self.max_tilt, self.last_t = 0.0, 0.0, 0.0, None
        self.rows, self.video, self.frames, self.finished = [], None, 0, False
        if self.out:
            os.makedirs(self.out, exist_ok=True)
        self.door = self.create_publisher(Float64, "/door_cmd", 1)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(String, "/collision_marks", lambda m: setattr(self, "mem", json.loads(m.data)), 10)
        self.create_subscription(String, "/planner_state", self.planner, 10)
        self.create_subscription(Path, "/planned_path", self.on_path, 1)
        self.create_subscription(OccupancyGrid, "/lidar_map", self.on_map, 1)
        self.create_subscription(Vector3Stamped, "/collision_event", self.event, 10)
        self.create_subscription(Image, "/overview", self.image, 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(20.0, self.check_started, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, m):
        r = rotation(m.pose.pose.orientation)
        self.pos = xyz(m.pose.pose.position)
        self.tilt = float(np.degrees(np.arccos(np.clip(r[2, 2], -1, 1))))
        self.max_tilt = max(self.max_tilt, self.tilt)

    def planner(self, m):
        d = json.loads(m.data)
        self.state, self.limit = d["state"], d["limit"]

    def on_path(self, m):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_map(self, m):
        self.occ = (np.array(m.data).reshape(m.info.height, m.info.width) > 50,
                    m.info.origin.position.x, m.info.origin.position.y, m.info.resolution)

    def event(self, m):
        self.events.append((self.now(), *(float(v) for v in self.pos)))

    def check_started(self):
        """Wall-clock watchdog: give up instead of hanging if the simulation never started."""
        if self.t0 is None:
            self.get_logger().error(f"episode did not start (sim time {self.now():.1f} s)")
            self.finished = True
            raise SystemExit

    def door_open(self):
        return self.t_open is not None and self.now() > self.t_open + 2.0

    def tick(self):
        t = self.now()
        if self.pos is None or t <= 0:
            return
        if self.t0 is None:
            if self.state == "WAIT":
                return
            self.t0 = self.last_t = t            # episode starts when the planner starts
        dt, self.last_t = t - self.last_t, t
        if self.spec["opens"] and self.events and t > self.events[0][0] + self.door_delay:
            self.t_open = self.t_open or t
            self.door.publish(Float64(data=self.spec["glass"][1] - self.spec["glass"][0]))
        if self.t_goal is None:
            self.blocked += dt * (self.state == "BLOCKED")
            if self.door_open():                 # marks with no obstacle behind them any more
                self.phantom += dt * sum(k["belief"] for k in self.mem["marks"])
        if self.state == "GOAL" and self.t_goal is None:
            self.t_goal = t
        top = max(self.mem["marks"], key=lambda k: k["belief"], default=None)
        self.rows.append([round(t - self.t0, 2), *np.round(self.pos, 3), round(self.tilt, 1), self.state, self.limit,
                          len(self.events), len(self.mem["marks"]), top["belief"] if top else 0,
                          top["hits"] if top else 0, int(top["lethal"]) if top else 0, int(self.door_open())])
        done = self.t_goal is not None and t > self.t_goal + 3.0
        if done or t - self.t0 > self.duration:
            self.close()
            raise SystemExit

    # ------------------------------------------------------------------ video
    def image(self, m):
        if not self.record or not self.out or self.t0 is None:
            return
        f = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)[..., ::-1].copy()
        if self.video is None:
            self.video = subprocess.Popen(
                [shutil.which("ffmpeg"), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24",
                 "-s", f"{W}x{2 * H}", "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p", "-crf", "20",
                 os.path.join(self.out, "episode.mp4")], stdin=subprocess.PIPE)
        img = np.vstack([self.banner(f), self.draw_map()]).astype(np.uint8).tobytes()
        want = int((stamp_s(m.header.stamp) - self.t0) * FPS) + 1
        while self.frames < want:                # keep video time equal to sim time
            self.video.stdin.write(img)
            self.frames += 1

    def banner(self, f):
        colors = {"FLY": (60, 170, 60), "SLOW": (0, 150, 255), "BLOCKED": (40, 40, 220), "GOAL": (60, 170, 60)}
        texts = {"FLY": "flying to goal", "SLOW": "slow near uncertain mark", "BLOCKED": "NO PATH: goal blocked",
                 "GOAL": "GOAL REACHED"}
        cv2.rectangle(f, (0, 0), (W, 34), (30, 30, 30), -1)
        cv2.putText(f, self.label, (10, 24), FONT, 0.62, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.rectangle(f, (0, H - 34), (W, H), colors.get(self.state, (90, 90, 90)), -1)
        cv2.putText(f, f"t = {self.now() - self.t0:5.1f} s   {texts.get(self.state, self.state)}   hits: {len(self.events)}",
                    (10, H - 11), FONT, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        return f

    def px(self, x, y):
        return int(70 + (x - ROOM["xmin"]) * SCALE), int(H - 22 - (y - ROOM["ymin"]) * SCALE)

    def draw_map(self):
        img = np.full((H, W, 3), 250, np.uint8)
        if self.occ is not None:
            occ, ox, oy, res = self.occ
            for r, c in np.argwhere(occ):
                x, y = ox + c * res, oy + r * res
                cv2.rectangle(img, self.px(x, y), self.px(x + res, y + res), (70, 70, 70), -1)
        y0, y1 = self.spec["glass"]
        if not self.door_open():                 # ground truth, drawn for the viewer only
            cv2.line(img, self.px(ROOM["wall_x"] - 0.12, y0), self.px(ROOM["wall_x"] - 0.12, y1), (230, 190, 90), 2)
        l = self.mem.get("cage_radius", 0.4)
        for k in self.mem["marks"]:
            n, c = np.array(k["normal"][:2]), np.array(k["center"][:2])
            s = np.array([-n[1], n[0]]) / max(np.linalg.norm(n), 1e-9) * l
            over = img.copy()
            cv2.line(over, self.px(*(c - s)), self.px(*(c + s)), (0, 0, 220) if k["lethal"] else (0, 140, 255), 16)
            a = max(0.12, k["belief"])
            img = cv2.addWeighted(over, a, img, 1 - a, 0)
        for a, b in zip(self.path[:-1], self.path[1:]):
            cv2.line(img, self.px(*a), self.px(*b), (200, 120, 0), 2, cv2.LINE_AA)
        self.trail.append(self.px(*self.pos[:2]))
        cv2.polylines(img, [np.array(self.trail)], False, (150, 150, 150), 1, cv2.LINE_AA)
        cv2.circle(img, self.px(*GOAL[:2]), 9, (60, 170, 60), -1, cv2.LINE_AA)
        cv2.circle(img, self.px(*self.pos[:2]), int(0.4 * SCALE), (0, 110, 255), 2, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (W, 24), (235, 235, 235), -1)
        if self.mem["marks"]:
            k = max(self.mem["marks"], key=lambda k: k["belief"])
            txt = f"memory: {k['cls']} obstacle, belief {k['belief']:.2f}, hits {k['hits']}, " + (
                "BLOCKS the way" if k["lethal"] else "passable")
        else:
            txt = "memory: empty"
        if self.spec["opens"]:
            txt += "   | door " + ("OPEN" if self.door_open() else "closed")
        cv2.putText(img, txt, (8, 17), FONT, 0.45, (30, 30, 30), 1, cv2.LINE_AA)
        return img

    def close(self):
        if self.finished:
            return
        self.finished = True
        if self.video:
            self.video.stdin.close()
            self.video.wait()
        rel = lambda t: None if t is None or self.t0 is None else round(t - self.t0, 1)
        s = dict(scenario=self.name, label=self.label, memory=self.mem.get("mode"), goal_reached=self.t_goal is not None,
                 time_to_goal=rel(self.t_goal), collisions=len(self.events), hit_times=[rel(e[0]) for e in self.events],
                 door_opened_at=rel(self.t_open), blocked_time=round(self.blocked, 1),
                 phantom_mark_seconds=round(self.phantom, 1), max_tilt_deg=round(self.max_tilt, 1),
                 episode_time=rel(self.last_t))
        self.get_logger().info("RESULT " + json.dumps(s))
        if self.out:
            with open(os.path.join(self.out, "summary.json"), "w") as f:
                json.dump(s, f, indent=2)
            with open(os.path.join(self.out, "log.csv"), "w", newline="") as f:
                csv.writer(f).writerows([["t", "x", "y", "z", "tilt_deg", "state", "speed_limit", "hits_total", "n_marks",
                                          "belief", "mark_hits", "lethal", "door_open"]] + self.rows)


def main():
    try:
        spin(Scenario)
    except SystemExit:
        rclpy.try_shutdown()
