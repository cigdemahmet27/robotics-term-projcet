"""Collision memory: Air Bumper's permanent marks (B1/B2) and our C2 (proposal Sec. 4).

No ROS imports, so the same code runs in the nodes, the tests and offline evaluation.
All times are in seconds, all positions in the world frame.
"""
import math
from dataclasses import dataclass, field

import numpy as np

VISIBLE, INVISIBLE, UNSEEN = "visible", "invisible", "unseen"


@dataclass
class MemoryParams:
    mode: str = "c2"                 # "c2" or "permanent"
    cage_radius: float = 0.40        # l; also the contact patch radius r_c (paper Eq. 8)
    tau: dict = field(default_factory=lambda: {INVISIBLE: 600.0, UNSEEN: 60.0, VISIBLE: 10.0})
    merge_dist: float = 0.3          # a hit this close to a mark belongs to it
    lethal_hits: int = 2             # C2: h_k >= 2 makes a mark lethal ...
    lethal_belief: float = 0.5       # ... while b_k >= this (not in the proposal, see README)
    min_belief: float = 0.05         # C2: forget the mark below this
    min_hit_gap: float = 1.0         # triggers closer than this are the same physical contact
    c_max: float = 50.0              # extra cost per cell of a mark with b = 1
    v_safe: float = 0.3              # speed limit near non-lethal marks; to be set by E2
    slow_radius: float = 1.2         # distance to the mark where v_safe applies
    # LiDAR evidence
    cone_deg: float = 10.0
    visible_margin: float = 0.15
    fov_deg: tuple = (-7.0, 52.0)    # Mid-360 vertical field of view


@dataclass
class Mark:
    center: np.ndarray
    normal: np.ndarray               # unit vector from the vehicle to the obstacle
    cls: str
    t_last: float
    hits: int = 1


def classify_contact(points, direction, contact_dist, p: MemoryParams):
    """LiDAR evidence for one contact. points: (N, 3) finite returns, relative to the
    vehicle in world axes; direction: world-frame vector to the contact.

    The field of view is checked against the horizon (the vehicle is nearly level).
    Beams without any return also passed the contact point, so no return in the cone
    means "invisible", like a return from behind the contact point.
    """
    d = np.asarray(direction, float)
    d = d / np.linalg.norm(d)
    elevation = math.degrees(math.asin(np.clip(d[2], -1.0, 1.0)))
    if not p.fov_deg[0] <= elevation <= p.fov_deg[1]:
        return UNSEEN
    pts = np.asarray(points, float).reshape(-1, 3)
    r = np.linalg.norm(pts, axis=1)
    ok = r > 1e-6
    pts, r = pts[ok], r[ok]
    in_cone = pts @ d >= r * math.cos(math.radians(p.cone_deg))
    return VISIBLE if np.any(r[in_cone] <= contact_dist + p.visible_margin) else INVISIBLE


class CollisionMemory:
    def __init__(self, params=None):
        self.p = params or MemoryParams()
        if self.p.mode not in ("c2", "permanent"):
            raise ValueError(f"unknown memory mode {self.p.mode!r}")
        self.marks = []

    def add_hit(self, position, direction, t, cls=INVISIBLE):
        """Register a collision: contact point c_c = position + C * l. Returns the mark."""
        n = np.asarray(direction, float)
        n = n / np.linalg.norm(n)
        c = np.asarray(position, float) + n * self.p.cage_radius
        self.update(t)
        near = [m for m in self.marks if np.linalg.norm(m.center - c) <= self.p.merge_dist]
        if near:
            m = min(near, key=lambda m: np.linalg.norm(m.center - c))
            if t - m.t_last >= self.p.min_hit_gap:
                m.hits += 1
            m.t_last, m.cls = t, cls
            return m
        self.marks.append(Mark(c, n, cls, t))
        return self.marks[-1]

    def belief(self, m, t):
        if self.p.mode == "permanent":
            return 1.0
        return math.exp(-max(0.0, t - m.t_last) / self.p.tau[m.cls])

    def is_lethal(self, m, t):
        if self.p.mode == "permanent":
            return True
        return m.hits >= self.p.lethal_hits and self.belief(m, t) >= self.p.lethal_belief

    def update(self, t):
        """Forget faded marks (never in permanent mode)."""
        self.marks = [m for m in self.marks if self.belief(m, t) >= self.p.min_belief]

    def cost(self, m, t):
        return self.p.c_max * self.belief(m, t)

    def speed_limit(self, position, t):
        """v_safe near a non-lethal mark, otherwise infinity."""
        for m in self.marks:
            if (not self.is_lethal(m, t)
                    and np.linalg.norm(m.center - np.asarray(position)) <= self.p.slow_radius):
                return self.p.v_safe
        return math.inf

    def patch_points(self, m, step=0.1):
        """Circular contact patch (paper Eq. 8): radius l, centre c_c, normal C."""
        ref = np.array([0.0, 0.0, 1.0]) if abs(m.normal[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
        u = np.cross(m.normal, ref)
        u /= np.linalg.norm(u)
        v = np.cross(m.normal, u)
        s = np.arange(-self.p.cage_radius, self.p.cage_radius + 1e-9, step)
        a, b = np.meshgrid(s, s)
        keep = a**2 + b**2 <= self.p.cage_radius**2 + 1e-9
        return m.center + a[keep][:, None] * u + b[keep][:, None] * v

    def snapshot(self, t):
        self.update(t)
        return [dict(center=[round(float(x), 3) for x in m.center],
                     normal=[round(float(x), 3) for x in m.normal], cls=m.cls, hits=m.hits,
                     belief=round(self.belief(m, t), 4), lethal=self.is_lethal(m, t),
                     cost=round(self.cost(m, t), 3)) for m in self.marks]
