import numpy as np
import rclpy
from sensor_msgs_py import point_cloud2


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
