"""Scenario script + episode monitor: opens the glass door, records metrics, CSV and video.

Video (sim time, 15 fps): Gazebo overview camera on top, map with the marks below.
Supports S1 (static glass), S2 (transient), S3 (false-alarm stress), and S4 (low-speed approach).
"""
import csv
import json
import math
import os
import shutil
import subprocess
import time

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
from .core.memory import CollisionMemory, Mark
from .core.suite import ROOM, is_phantom, spec, true_obstacles

W, H, FPS, SCALE = 640, 360, 15, 50
FONT = cv2.FONT_HERSHEY_SIMPLEX


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario")
        g = lambda n, v: self.declare_parameter(n, v).value
        self.name, self.label = g("scenario", "door"), g("label", "")
        self.seed, self.duration = g("seed", 0), g("duration", 120.0)
        self.out, self.record = g("out", ""), g("record", True)
        self.spec = spec(self.name)
        self.is_s3 = bool(self.spec.get("waypoints"))
        self.is_s4 = bool(self.spec.get("approach"))
        self.delay = next((p["opens"] for p in self.spec["panes"] if p["opens"] is not None), None)
        self.legs, self.blocked_events, self.false_blocked, self.phantom_w = 0, 0, 0.0, 0.0
        self.wall_hits, self.contacts, self.repeats, self.crashed, self.wall0, self.prev = 0, [], 0, False, None, ""
        self.mv_out, self.mv_end, self.low_since = None, None, None
        self.pos, self.tilt, self.mem, self.path = None, 0.0, {"marks": []}, []
        self.state, self.limit, self.occ, self.trail, self.frame = "WAIT", 0.0, None, [], None
        self.events, self.t0, self.t_goal, self.t_open, self.goal_since = [], None, None, None, None
        self.blocked, self.phantom, self.max_tilt, self.last_t = 0.0, 0.0, 0.0, None
        self.rows, self.video, self.frames, self.finished = [], None, 0, False
        if self.out:
            os.makedirs(self.out, exist_ok=True)
        self.door = self.create_publisher(Float64, "/door_cmd", 1)
        self.mover = self.create_publisher(Float64, "/mover_cmd", 1)
        self.create_subscription(Odometry, "/odom", self.odom, 10)
        self.create_subscription(String, "/collision_marks", lambda m: setattr(self, "mem", json.loads(m.data)), 10)
        self.create_subscription(String, "/planner_state", self.planner, 10)
        self.create_subscription(Path, "/planned_path", self.on_path, 1)
        self.create_subscription(OccupancyGrid, "/lidar_map", self.on_map, 1)
        self.create_subscription(Vector3Stamped, "/collision_event", self.event, 10)
        self.create_subscription(Image, "/overview", self.image, 10)
        self.create_timer(0.1, self.tick)
        self.create_timer(25.0, self.check_started, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom(self, m):
        r = rotation(m.pose.pose.orientation)
        self.pos = xyz(m.pose.pose.position)
        self.tilt = float(np.degrees(np.arccos(np.clip(r[2, 2], -1, 1))))
        self.max_tilt = max(self.max_tilt, self.tilt)

    def planner(self, m):
        d = json.loads(m.data)
        self.state, self.limit, self.legs = d["state"], d["limit"], d["legs"]

    def on_path(self, m):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_map(self, m):
        self.occ = (np.array(m.data).reshape(m.info.height, m.info.width) > 50,
                    m.info.origin.position.x, m.info.origin.position.y, m.info.resolution)

    def event(self, m):
        if self.pos is None:
            return
        c = self.pos + xyz(m.vector) * self.mem.get("cage_radius", 0.4)
        self.repeats += any(np.linalg.norm(c - q) <= 0.5 for q in self.contacts)
        self.contacts.append(c)
        walls = true_obstacles(dict(self.spec, panes=[], mover=None), False, False)
        rest = true_obstacles(dict(self.spec, walls=[]), self.door_open(), self.mv_out is not None and self.mv_end is None)
        self.wall_hits += is_phantom(c, rest, 0.2) and not is_phantom(c, walls, 0.2)
        self.events.append((self.now(), *(float(v) for v in self.pos)))

    def check_started(self):
        """Wall-clock watchdog: give up instead of hanging if the simulation never started."""
        if self.t0 is None:
            self.get_logger().error(f"episode did not start (sim time {self.now():.1f} s)")
            self.finished = True
            raise SystemExit

    def door_open(self):
        return self.t_open is not None and self.now() > self.t_open + 2.0

    def run_mover(self, t):
        """Panel or pole: comes out when the drone passes, leaves 0.5 s after the first hit."""
        m = self.spec["mover"]
        if m is None:
            return
        d = np.hypot(self.pos[0] - m["x"], self.pos[1] - m["y"])
        if self.mv_out is None and d < {"panel": 1.0}.get(m["kind"], 0.40):
            self.mv_out = t
        if self.mv_out is not None and self.mv_end is None:
            hit = next((e[0] for e in self.events if e[0] >= self.mv_out - 0.1), None)
            if (hit is not None and t > hit + 0.5) or t > self.mv_out + 3.0:
                self.mv_end = t
        out = self.mv_out is not None and self.mv_end is None
        full = {"panel": 2 * m["half"] + 0.05}.get(m["kind"], 0.70)
        self.mover.publish(Float64(data=full if out else 0.0))

    def tick(self):
        t = self.now()
        if self.pos is None or t <= 0:
            return
        if self.t0 is None:
            if self.state == "WAIT":
                return
            self.t0 = self.last_t = t
            self.wall0 = time.monotonic()
        dt, self.last_t = t - self.last_t, t
        self.low_since = None if self.pos[2] > 0.35 else (self.low_since or t)
        self.crashed |= self.tilt > 60.0 or (self.low_since is not None and t > self.low_since + 3.0)
        if self.delay is not None and self.events and t > self.events[0][0] + self.delay:
            self.t_open = self.t_open or t
            p = next(p for p in self.spec["panes"] if p["opens"] is not None)
            self.door.publish(Float64(data=p["y1"] - p["y0"] if p["axis"] == "y" else ROOM["height"]))
        self.run_mover(t)
        boxes = true_obstacles(self.spec, self.door_open(), self.mv_out is not None and (self.mv_end is None or t < self.mv_end + 1.5))
        ghosts = [k for k in self.mem["marks"] if is_phantom(k["center"], boxes)]
        for k in ghosts:
            v = self.mark_volume(k)
            self.phantom += dt * v
            self.phantom_w += dt * v * k["belief"]
        if self.state == "BLOCKED":
            self.blocked += dt
            self.blocked_events += self.prev != "BLOCKED"
            self.false_blocked += dt * bool(ghosts)
        self.prev = self.state
        if not self.is_s3 and self.legs > 0 and self.t_goal is None:
            self.t_goal = t
        top = max(self.mem["marks"], key=lambda k: k["belief"], default=None)
        self.rows.append([round(t - self.t0, 2), *np.round(self.pos, 3), round(self.tilt, 1), self.state, self.limit,
                          len(self.events), len(self.mem["marks"]), top["belief"] if top else 0,
                          top["hits"] if top else 0, int(top["lethal"]) if top else 0, int(self.door_open())])
        if self.is_s4:
            done = bool(self.events) and (t > self.events[0][0] + 3.0)
        elif self.is_s3:
            done = False
        else:
            done = self.state == "GOAL" and self.t_goal is not None and t > self.t_goal + 3.0
        if done or t - self.t0 > self.duration:
            self.close()
            raise SystemExit

    def mark_volume(self, k):
        """Volume [m^3] of the 0.1 m voxels the contact patch covers."""
        m = Mark(np.array(k["center"]), np.array(k["normal"]), k["cls"], 0.0)
        return len(np.unique(np.floor(CollisionMemory().patch_points(m, 0.05) / 0.1), axis=0)) * 1e-3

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
        while self.frames < want:
            self.video.stdin.write(img)
            self.frames += 1

    def banner(self, f):
        colors = {"FLY": (60, 170, 60), "SLOW": (0, 150, 255), "BRAKE": (180, 120, 0),
                  "BLOCKED": (40, 40, 220), "GOAL": (60, 170, 60)}
        texts = {"FLY": "flying to goal", "SLOW": "slow near uncertain mark", "BRAKE": "hard braking",
                 "BLOCKED": "NO PATH: goal blocked", "GOAL": "GOAL REACHED"}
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
        for p in self.spec["panes"]:
            if p["opens"] is None or not self.door_open():
                if "center" in p and abs(p.get("yaw", 0.0)) > 1e-4:
                    cx, cy = p["center"]
                    hw = p.get("width", p["y1"] - p["y0"]) / 2.0
                    tx, ty = -math.sin(p["yaw"]) * hw, math.cos(p["yaw"]) * hw
                    cv2.line(img, self.px(cx - tx, cy - ty), self.px(cx + tx, cy + ty), (230, 190, 90), 2)
                else:
                    cv2.line(img, self.px(p["x"], p["y0"]), self.px(p["x"], p["y1"]), (230, 190, 90), 2)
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
        cv2.circle(img, self.px(*self.spec["goal"]), 9, (60, 170, 60), -1, cv2.LINE_AA)
        cv2.circle(img, self.px(*self.pos[:2]), int(0.4 * SCALE), (0, 110, 255), 2, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (W, 24), (235, 235, 235), -1)
        if self.mem["marks"]:
            k = max(self.mem["marks"], key=lambda k: k["belief"])
            txt = f"memory: {k['cls']} obstacle, belief {k['belief']:.2f}, hits {k['hits']}, " + (
                "BLOCKS the way" if k["lethal"] else "passable")
        else:
            txt = "memory: empty"
        if self.delay is not None:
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
                 blocked_events=self.blocked_events, false_blocked_time=round(self.false_blocked, 1),
                 phantom_m3s=round(self.phantom, 3), phantom_weighted_m3s=round(self.phantom_w, 3), legs=self.legs,
                 repeats=self.repeats, wall_hits=self.wall_hits, crashed=bool(self.crashed), classes=[k["cls"] for k in self.mem["marks"]],
                 seed=self.seed, rtf=None if self.wall0 is None else round((self.last_t - self.t0) / (time.monotonic() - self.wall0), 2),
                 max_tilt_deg=round(self.max_tilt, 1),
                 episode_time=rel(self.last_t))
        if self.is_s4:
            s["approach_speed"] = self.spec["approach"]["speed"]
            s["approach_angle_deg"] = self.spec["approach"]["angle_deg"]
        if self.is_s3:
            s["wind"] = self.spec["wind"]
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
