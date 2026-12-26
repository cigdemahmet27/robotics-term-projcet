import numpy as np
import rclpy
from sensor_msgs_py import point_cloud2

# Precomputed unit ray directions for the 240x24 gpu_lidar in worlds.py
_AZ = np.linspace(-np.pi, np.pi, 240)
_EL = np.linspace(-0.122, 0.908, 24)
_AZ_VH, _EL_VH = np.meshgrid(_AZ, _EL)  # (24, 240)
_DIRS_VH = np.stack([
    np.cos(_EL_VH) * np.cos(_AZ_VH),
    np.cos(_EL_VH) * np.sin(_AZ_VH),
    np.sin(_EL_VH),
], axis=-1).reshape(-1, 3)
_DIRS_HV = _DIRS_VH.reshape(24, 240, 3).transpose(1, 0, 2).reshape(-1, 3)
_LIDAR_LAYOUT = None


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def xyz(v):
    return np.array([v.x, v.y, v.z])


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def cloud_world_offsets(msg, rot, sensor_offset=(0.0, 0.0, 0.1)):
    """Finite LiDAR returns relative to the vehicle centre, in world axes."""
    p = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")).reshape(-1, 3)
    p = p[np.isfinite(p).all(axis=1)].astype(float)
    return (p + np.asarray(sensor_offset)) @ rot.T


def cloud_world_rays(msg, rot, sensor_offset=(0.0, 0.0, 0.1), free_range=6.0):
    """Return (finite_offsets, free_ray_offsets) relative to the vehicle centre, in world axes.

    For ordered 24x240 gpu_lidar clouds, non-finite (inf/sky) beams also produce free-space
    rays so retracted obstacles are cleared even when beams escape out the open top of the room.
    """
    global _LIDAR_LAYOUT
    raw = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")).reshape(-1, 3)
    finite = np.isfinite(raw).all(axis=1)
    off = np.asarray(sensor_offset, dtype=float)
    hits_world = (raw[finite].astype(float) + off) @ rot.T

    free_world = np.empty((0, 3), dtype=float)
    if len(raw) == len(_DIRS_VH) and (~finite).any() and finite.any():
        if _LIDAR_LAYOUT is None:
            pts = raw[finite].astype(float)
            norms = np.linalg.norm(pts, axis=1, keepdims=True)
            ok = norms[:, 0] > 0.2
            if ok.any():
                u = pts[ok] / norms[ok]
                idx = np.flatnonzero(finite)[ok]
                s_vh = float(np.mean(np.sum(u * _DIRS_VH[idx], axis=1)))
                s_hv = float(np.mean(np.sum(u * _DIRS_HV[idx], axis=1)))
                if max(s_vh, s_hv) > 0.99:
                    _LIDAR_LAYOUT = "vh" if s_vh >= s_hv else "hv"
                else:
                    _LIDAR_LAYOUT = "none"
        if _LIDAR_LAYOUT in ("vh", "hv"):
            dirs = _DIRS_VH if _LIDAR_LAYOUT == "vh" else _DIRS_HV
            free_dirs = dirs[~finite]
            free_world = (free_dirs * float(free_range) + off) @ rot.T

    return hits_world, free_world


def spin(cls):
    rclpy.init()
    node = cls()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if hasattr(node, "close"):
            node.close()
