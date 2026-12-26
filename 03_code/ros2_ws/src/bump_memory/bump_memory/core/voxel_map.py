"""3D local voxel occupancy map (0.1 m) with 3D Euclidean Distance Transform (proposal Table I).

Pure NumPy/OpenCV module (no ROS dependency) used by VoxelPlanner. Maintains a 3D
log-odds grid over [xmin, xmax] x [ymin, ymax] x [zmin, zmax], performs vectorized
3D raycasting (including free-space sky/no-return rays so retracted dynamic obstacles
clear rapidly across all z layers), computes 3D EDT + gradient, and projects a
flight-corridor horizontal slice for A* and `/lidar_map` visualization.
"""
import math

import cv2
import numpy as np


def _edt_2d(occ):
    """Exact 2D distance [cells] to the nearest occupied cell (at least one must be occupied)."""
    return cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)


class VoxelMap3D:
    def __init__(self, xmin, ymin, zmin, xmax, ymax, zmax, res=0.1, max_rays=640):
        self.res = float(res)
        self.max_rays = int(max_rays)
        self.origin = np.array([xmin, ymin, zmin], dtype=float)
        self.nx = int(round((xmax - xmin) / self.res))
        self.ny = int(round((ymax - ymin) / self.res))
        self.nz = int(round((zmax - zmin) / self.res))
        self.shape = (self.nz, self.ny, self.nx)
        self.logodds = np.zeros(self.shape, dtype=np.float32)
        self._phase = 0

    @property
    def shape_2d(self):
        return (self.ny, self.nx)

    def cell(self, xyz):
        """(iz, iy, ix) clipped to the 3D voxel grid."""
        idx = np.floor((np.asarray(xyz, float)[:3] - self.origin) / self.res).astype(int)
        ix = int(np.clip(idx[0], 0, self.nx - 1))
        iy = int(np.clip(idx[1], 0, self.ny - 1))
        iz = int(np.clip(idx[2], 0, self.nz - 1))
        return iz, iy, ix

    def cell_2d(self, xy):
        """(row=iy, col=ix) matching Grid.cell()."""
        c = np.floor((np.asarray(xy, float)[:2] - self.origin[:2]) / self.res).astype(int)
        return int(np.clip(c[1], 0, self.ny - 1)), int(np.clip(c[0], 0, self.nx - 1))

    def center_2d(self, rc):
        return self.origin[:2] + (np.array([rc[1], rc[0]]) + 0.5) * self.res

    def _mask(self, pts):
        ijk = np.floor((pts - self.origin) / self.res).astype(int)
        ok = (
            (ijk[:, 0] >= 0) & (ijk[:, 0] < self.nx)
            & (ijk[:, 1] >= 0) & (ijk[:, 1] < self.ny)
            & (ijk[:, 2] >= 0) & (ijk[:, 2] < self.nz)
        )
        m = np.zeros(self.shape, dtype=bool)
        if ok.any():
            m[ijk[ok, 2], ijk[ok, 1], ijk[ok, 0]] = True
        return m

    def _subsample(self, pts, limit):
        if len(pts) <= limit:
            return pts
        step = max(1, len(pts) // limit)
        offset = self._phase % step
        return pts[offset::step]

    def _free_beam_mask(self, pts):
        """Mark free voxels along rays with +/-0.05 m vertical beam width to avoid ring-gap stranding."""
        m = self._mask(pts)
        for dz in (-0.05, 0.05):
            shifted = pts.copy()
            shifted[:, 2] += dz
            m |= self._mask(shifted)
        return m

    def integrate(self, sensor_xyz, hits_xyz, free_xyz=None, z_mark_min=0.15, z_mark_max=None):
        """Mark occupied voxels at 3D LiDAR endpoints and clear voxels along rays.

        `hits_xyz` endpoints clear along each ray and mark occupied when within
        [z_mark_min, z_mark_max]. Optional `free_xyz` (e.g. open-sky / max-range rays)
        clears traversed voxels without marking any occupied endpoint.
        """
        origin = np.asarray(sensor_xyz, dtype=float)[:3]
        self._phase += 1
        hit_mask = np.zeros(self.shape, dtype=bool)
        free_mask = np.zeros(self.shape, dtype=bool)

        if len(hits_xyz) > 0:
            hits = self._subsample(np.asarray(hits_xyz, dtype=float), self.max_rays)
            d = hits - origin
            r = np.linalg.norm(d, axis=1, keepdims=True)
            max_r = float(r.max())
            if max_r > 1e-6:
                s = np.arange(0.0, max_r, self.res * 0.75)[None, :]
                inside = s < (r - 1.5 * self.res)
                rays = origin + (d / np.maximum(r, 1e-6))[:, None, :] * s[..., None]
                z_ok = hits[:, 2] >= z_mark_min
                if z_mark_max is not None:
                    z_ok &= hits[:, 2] <= z_mark_max
                if z_ok.any():
                    hit_mask = self._mask(hits[z_ok])
                if inside.any():
                    free_mask |= self._free_beam_mask(rays[inside])

        if free_xyz is not None and len(free_xyz) > 0:
            ends = self._subsample(np.asarray(free_xyz, dtype=float), self.max_rays // 2)
            d = ends - origin
            r = np.linalg.norm(d, axis=1, keepdims=True)
            max_r = float(r.max())
            if max_r > 1e-6:
                s = np.arange(0.0, max_r, self.res * 0.75)[None, :]
                inside = s < r
                rays = origin + (d / np.maximum(r, 1e-6))[:, None, :] * s[..., None]
                if inside.any():
                    free_mask |= self._free_beam_mask(rays[inside])

        clear = free_mask & ~hit_mask
        if clear.any():
            self.logodds[clear] -= 0.7
        if hit_mask.any():
            self.logodds[hit_mask] += 0.9
        np.clip(self.logodds, -2.0, 3.5, out=self.logodds)

    @property
    def occupied(self):
        return self.logodds > 0.8

    def edt_3d(self, occ=None):
        """3D Euclidean distance transform [m]."""
        occ = self.occupied if occ is None else occ
        if not occ.any():
            return np.full(self.shape, np.inf, dtype=np.float32)
        layers = np.flatnonzero(occ.any(axis=(1, 2)))
        sq = np.stack([_edt_2d(occ[k]) ** 2 for k in layers])
        z = np.arange(self.nz, dtype=np.float32)
        d2 = np.stack([(sq + ((zi - layers) ** 2)[:, None, None]).min(axis=0) for zi in z])
        return np.sqrt(d2).astype(np.float32) * self.res

    def distance_and_gradient(self, xyz):
        """3D clearance D(p) [m] and gradient G(p) = [dD/dx, dD/dy, dD/dz]."""
        edt = self.edt_3d()
        iz, iy, ix = self.cell(xyz)
        if not np.isfinite(edt[iz, iy, ix]):
            return math.inf, np.zeros(3)
        gz, gy, gx = np.gradient(edt)
        return float(edt[iz, iy, ix]), np.array([gx[iz, iy, ix], gy[iz, iy, ix], gz[iz, iy, ix]], dtype=float)

    def slice_2d(self, z_min=0.85, z_max=1.55):
        """Project occupied voxels within [z_min, z_max] into a 2D occupancy grid (ny, nx)."""
        z0 = max(0, int(math.floor((z_min - self.origin[2]) / self.res)))
        z1 = min(self.nz, int(math.ceil((z_max - self.origin[2]) / self.res)))
        if z1 <= z0:
            return np.zeros(self.shape_2d, dtype=bool)
        return self.occupied[z0:z1].any(axis=0)

    def distance_2d(self, occ_2d):
        """2D EDT [m] on a projected flight-corridor occupancy slice."""
        if not occ_2d.any():
            return np.full(self.shape_2d, np.inf, dtype=np.float32)
        return _edt_2d(occ_2d).astype(np.float32) * self.res
