"""ROS 2 implementation of the Air Bumper B1 baseline detector."""

from dataclasses import dataclass
from math import sqrt
from typing import List, Optional, Sequence, Tuple

import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32

from .frames import rotate_vector


Vector = Tuple[float, float, float]


@dataclass(frozen=True)
class Detection:
    """A single B1 alarm and its representative corrected acceleration."""

    corrected_acceleration: Vector
    score: float

    @property
    def direction(self) -> Vector:
        """Return the estimated direction away from the contact."""
        x, y, z = self.corrected_acceleration
        norm = sqrt(x * x + y * y + z * z)
        if norm == 0.0:
            return 0.0, 0.0, 0.0
        return -x / norm, -y / norm, -z / norm


class B1Detector:
    """Fixed-threshold, per-axis detector from the Air Bumper paper."""

    def __init__(
        self,
        threshold: float = 20.0,
        gravity: float = 9.80665,
        window_size: int = 10,
        lockout_seconds: float = 0.5,
    ) -> None:
        if threshold <= 0.0:
            raise ValueError("threshold must be positive")
        if window_size < 1:
            raise ValueError("window_size must be at least 1")
        if lockout_seconds < 0.0:
            raise ValueError("lockout_seconds cannot be negative")

        self.threshold = threshold
        self.gravity = gravity
        self.window_size = window_size
        self.lockout_seconds = lockout_seconds
        self._window: List[Vector] = []  # filled only after the threshold is exceeded
        self._last_alarm_time: Optional[float] = None

    def update(self, acceleration: Sequence[float], timestamp: float) -> Optional[Detection]:
        """Process one IMU sample and return an alarm at most once per lockout."""
        if len(acceleration) != 3:
            raise ValueError("acceleration must contain exactly three values")

        corrected = (
            float(acceleration[0]),
            float(acceleration[1]),
            float(acceleration[2]) - self.gravity,
        )
        if not self._window:
            if max(abs(value) for value in corrected) <= self.threshold:
                return None
            if (
                self._last_alarm_time is not None
                and timestamp - self._last_alarm_time < self.lockout_seconds
            ):
                return None
            self._last_alarm_time = timestamp

        # Air Bumper, Sec. IV-A: wait for N samples from the first one above the threshold,
        # then report the strongest one.
        self._window.append(corrected)
        if len(self._window) < self.window_size:
            return None
        representative = max(
            self._window,
            key=lambda sample: max(abs(value) for value in sample),
        )
        score = max(abs(value) for value in representative)
        self._window = []
        return Detection(representative, score)


class B1DetectorNode(Node):
    """ROS 2 adapter for :class:`B1Detector`."""

    def __init__(self) -> None:
        super().__init__("b1_detector")

        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("odometry_topic", "/odom")
        self.declare_parameter("collision_event_topic", "/collision_event")
        self.declare_parameter("collision_topic", "/project/b1/collision")
        self.declare_parameter("direction_topic", "/project/b1/direction")
        self.declare_parameter("score_topic", "/project/b1/score")
        self.declare_parameter("threshold", 20.0)
        self.declare_parameter("gravity", 9.80665)
        self.declare_parameter("window_size", 10)
        self.declare_parameter("lockout_seconds", 0.5)

        threshold = float(self.get_parameter("threshold").value)
        gravity = float(self.get_parameter("gravity").value)
        window_size = int(self.get_parameter("window_size").value)
        lockout_seconds = float(self.get_parameter("lockout_seconds").value)

        self.detector = B1Detector(
            threshold=threshold,
            gravity=gravity,
            window_size=window_size,
            lockout_seconds=lockout_seconds,
        )
        self.latest_orientation = None

        imu_topic = str(self.get_parameter("imu_topic").value)
        self.collision_pub = self.create_publisher(
            Bool,
            str(self.get_parameter("collision_topic").value),
            10,
        )
        self.direction_pub = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("direction_topic").value),
            10,
        )
        self.score_pub = self.create_publisher(
            Float32,
            str(self.get_parameter("score_topic").value),
            10,
        )
        self.imu_sub = self.create_subscription(Imu, imu_topic, self.imu_callback, 50)
        self.collision_event_pub = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("collision_event_topic").value),
            10,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odometry_topic").value),
            self.odometry_callback,
            20,
        )

        self.get_logger().info(
            f"B1 started: threshold={threshold:.3f} m/s^2, "
            f"window={window_size} samples, lockout={lockout_seconds:.3f} s"
        )

    def odometry_callback(self, message: Odometry) -> None:
        q = message.pose.pose.orientation
        self.latest_orientation = (q.x, q.y, q.z, q.w)

    def imu_callback(self, message: Imu) -> None:
        timestamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        acceleration = (
            message.linear_acceleration.x,
            message.linear_acceleration.y,
            message.linear_acceleration.z,
        )
        detection = self.detector.update(acceleration, timestamp)

        if detection is None:
            return

        collision = Bool()
        collision.data = True
        self.collision_pub.publish(collision)

        direction = Vector3Stamped()
        direction.header = message.header
        direction.vector.x, direction.vector.y, direction.vector.z = detection.direction
        self.direction_pub.publish(direction)

        if self.latest_orientation is not None:
            event = Vector3Stamped()
            event.header.stamp = message.header.stamp
            event.header.frame_id = "map"
            world_direction = rotate_vector(
                detection.direction, self.latest_orientation
            )
            event.vector.x, event.vector.y, event.vector.z = world_direction
            self.collision_event_pub.publish(event)

        score = Float32()
        score.data = float(detection.score)
        self.score_pub.publish(score)

        self.get_logger().warn(
            f"B1 collision alarm: score={detection.score:.3f} "
            f"direction=({detection.direction[0]:.3f}, "
            f"{detection.direction[1]:.3f}, {detection.direction[2]:.3f})"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = B1DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

