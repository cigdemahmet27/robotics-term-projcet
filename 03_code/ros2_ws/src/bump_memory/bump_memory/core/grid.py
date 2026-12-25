"""Small planning grid: LiDAR occupancy, distance transform and A* at the flight height.

Stand-in for the 3D voxel planner (Egemen's module): one 0.1 m slice of the voxel map.
"""
import heapq
import math

import cv2
import numpy as np


class Grid:
    def __init__(self, xmin, ymin, xmax, ymax, res=0.1):
        self.res, self.origin = res, np.array([xmin, ymin])
        self.shape = (int(round((ymax - ymin) / res)), int(round((xmax - xmin) / res)))
        self.logodds = np.zeros(self.shape, np.float32)

    def cell(self, xy):
        """(row, col), clipped to the grid."""
        c = np.floor((np.asarray(xy, float)[:2] - self.origin) / self.res).astype(int)
        return int(np.clip(c[1], 0, self.shape[0] - 1)), int(np.clip(c[0], 0, self.shape[1] - 1))

    def center(self, rc):
        return self.origin + (np.array([rc[1], rc[0]]) + 0.5) * self.res

    def _mask(self, xy):
        ij = np.floor((xy - self.origin) / self.res).astype(int)
        ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < self.shape[1]) & (ij[:, 1] < self.shape[0])
        m = np.zeros(self.shape, bool)
        m[ij[ok, 1], ij[ok, 0]] = True
        return m

    def integrate(self, sensor_xy, hits_xy):
        """Mark hit cells, clear the cells the beams crossed."""
        if len(hits_xy) == 0:
            return
        d = hits_xy - sensor_xy
        r = np.linalg.norm(d, axis=1, keepdims=True)
        s = np.arange(0.0, float(r.max()), self.res * 0.7)[None, :]
        inside = s < r - 1.5 * self.res
        ray = sensor_xy + (d / np.maximum(r, 1e-6))[:, None, :] * s[..., None]
        hit = self._mask(hits_xy)
        self.logodds[self._mask(ray[inside]) & ~hit] -= 0.4
        self.logodds[hit] += 0.9
        np.clip(self.logodds, -2.0, 3.5, out=self.logodds)

    @property
    def occupied(self):
        return self.logodds > 0.8

    def distance(self, occ):
        """Distance [m] to the nearest occupied cell."""
        if not occ.any():
            return np.full(self.shape, np.inf, np.float32)
        return cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * self.res

    def distance_and_gradient(self, xy):
        """D(p) and its 3D gradient (z = 0) from the LiDAR-only map."""
        d = self.distance(self.occupied)
        r, c = self.cell(xy)
        if not np.isfinite(d[r, c]):
            return math.inf, np.zeros(3)
        gy, gx = np.gradient(d)
        return float(d[r, c]), np.array([gx[r, c], gy[r, c], 0.0])


def astar(cost, blocked, start, goal):
    """8-connected A*; cost = extra cost per cell (>= 0). Returns [(row, col)] or None."""
    if blocked[goal]:
        return None
    if blocked[start]:                       # start inside an inflated zone: leave it first
        free = np.argwhere(~blocked)
        if len(free) == 0:
            return None
        start = tuple(int(x) for x in free[np.argmin(((free - start) ** 2).sum(1))])
    moves = [(a, b, math.hypot(a, b)) for a in (-1, 0, 1) for b in (-1, 0, 1) if a or b]
    h = lambda n: math.hypot(n[0] - goal[0], n[1] - goal[1])
    best, parent, done, heap = {start: 0.0}, {start: None}, set(), [(h(start), start)]
    while heap:
        _, n = heapq.heappop(heap)
        if n == goal:
            path = []
            while n is not None:
                path.append(n)
                n = parent[n]
            return path[::-1]
        if n in done:
            continue
        done.add(n)
        for a, b, step in moves:
            m = (n[0] + a, n[1] + b)
            if not (0 <= m[0] < cost.shape[0] and 0 <= m[1] < cost.shape[1]) or blocked[m]:
                continue
            g = best[n] + step * (1.0 + float(cost[m]))
            if g < best.get(m, math.inf):
                best[m], parent[m] = g, n
                heapq.heappush(heap, (g + h(m), m))
    return None
