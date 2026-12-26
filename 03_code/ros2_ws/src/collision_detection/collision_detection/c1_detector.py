"""ROS 2 implementation of the provisional C1 detector."""

from collections import deque
from dataclasses import dataclass
from math import exp, sqrt
from typing import Deque, Optional, Sequence, Tuple

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32, String

from .imu_residual import ResponseModel
from .frames import inverse_rotate_vector, rotate_vector


Vector = Tuple[float, float, float]


def _norm(vector: Sequence[float]) -> float:
    return sqrt(sum(float(value) * float(value) for value in vector))


def _sigmoid(value: float) -> float:
    if value >= 0.0:
        return 1.0 / (1.0 + exp(-value))
    exp_value = exp(value)
    return exp_value / (1.0 + exp_value)


def _unit(vector: Sequence[float]) -> Vector:
    magnitude = _norm(vector)
    if magnitude == 0.0:
        return 0.0, 0.0, 0.0
    return tuple(-float(value) / magnitude for value in vector)


def _dot(a: Sequence[float], b: Sequence[float]) -> float:
    return sum(float(a[i]) * float(b[i]) for i in range(3))


@dataclass(frozen=True)
class C1Detection:
    """An impact or stall alarm produced by C1."""

    score: float
    channel: str
    direction: Vector


class C1Detector:
    """Two-channel model-aware detector.

    The score scales are provisional defaults. They are deliberately exposed
    as parameters so calibration data can replace them without changing the
    detector interface.
    """

    def __init__(
        self,
        response_model: Optional[ResponseModel] = None,
        gravity: float = 9.80665,
        impact_window_seconds: float = 0.1,
        stall_window_seconds: float = 0.5,
        impact_residual_scale: float = 8.0,
        jerk_scale: float = 80.0,
        angular_rate_scale: float = 4.0,
        velocity_deficit_scale: float = 0.2,
        tracking_growth_scale: float = 0.5,
        alarm_threshold: float = 1.5,
        impact_threshold: Optional[float] = None,
        stall_threshold: Optional[float] = None,
        lockout_seconds: float = 0.5,
    ) -> None:
        scales = (
            impact_residual_scale,
            jerk_scale,
            angular_rate_scale,
            velocity_deficit_scale,
            tracking_growth_scale,
        )
        if any(scale <= 0.0 for scale in scales):
            raise ValueError("all feature scales must be positive")
        if impact_window_seconds <= 0.0 or stall_window_seconds <= 0.0:
            raise ValueError("channel windows must be positive")
        if (
            alarm_threshold <= 0.0
            or (impact_threshold is not None and impact_threshold <= 0.0)
            or (stall_threshold is not None and stall_threshold <= 0.0)
            or lockout_seconds < 0.0
        ):
            raise ValueError("invalid alarm threshold or lockout")

        self.response_model = response_model or ResponseModel()
        self.gravity = gravity
        self.impact_window_seconds = impact_window_seconds
        self.stall_window_seconds = stall_window_seconds
        self.impact_residual_scale = impact_residual_scale
        self.jerk_scale = jerk_scale
        self.angular_rate_scale = angular_rate_scale
        self.velocity_deficit_scale = velocity_deficit_scale
        self.tracking_growth_scale = tracking_growth_scale
        self.alarm_threshold = alarm_threshold
        self.impact_threshold = (
            alarm_threshold if impact_threshold is None else impact_threshold
        )
        self.stall_threshold = (
            alarm_threshold if stall_threshold is None else stall_threshold
        )
        self.lockout_seconds = lockout_seconds

        self._impact_history: Deque[Tuple[float, float, Vector]] = deque()
        self._stall_history: Deque[Tuple[float, float, Vector]] = deque()
        self._previous_residual: Optional[Vector] = None
        self._previous_timestamp: Optional[float] = None
        self._previous_tracking_error: Optional[float] = None
        self._last_alarm_time: Optional[float] = None
        self.last_impact_score = 0.0
        self.last_stall_score = 0.0
        self.last_impact_ready = False
        self.last_stall_ready = False

    def update(
        self,
        timestamp: float,
        acceleration: Sequence[float],
        angular_velocity: Sequence[float],
        commanded_velocity: Optional[Sequence[float]] = None,
        measured_velocity: Optional[Sequence[float]] = None,
    ) -> Optional[C1Detection]:
        """Process one synchronized sample and return a new alarm if present."""
        residual = self.response_model.residual(
            acceleration,
            commanded_velocity,
            measured_velocity,
            self.gravity,
        )

        dt = 0.0
        if self._previous_timestamp is not None:
            dt = max(0.0, timestamp - self._previous_timestamp)
        jerk = 0.0
        if self._previous_residual is not None and dt > 0.0:
            jerk = _norm(
                (residual[i] - self._previous_residual[i] for i in range(3))
            ) / dt

        angular_rate = _norm(angular_velocity)
        impact_score = max(
            _norm(residual) / self.impact_residual_scale,
            jerk / self.jerk_scale,
            angular_rate / self.angular_rate_scale,
        )
        impact_score = _sigmoid(impact_score - 1.0) * 2.0
        self._impact_history.append((timestamp, impact_score, residual))
        self._trim(self._impact_history, timestamp, self.impact_window_seconds)

        velocity_deficit = 0.0
        if commanded_velocity is not None and measured_velocity is not None:
            command_norm = _norm(commanded_velocity)
            if command_norm > 0.0:
                direction = tuple(
                    float(value) / command_norm for value in commanded_velocity
                )
                velocity_deficit = min(
                    command_norm,
                    max(
                        0.0,
                        _dot(commanded_velocity, direction)
                        - _dot(measured_velocity, direction),
                    ),
                )

        tracking_error = (
            _norm(
                tuple(
                    float(commanded_velocity[i]) - float(measured_velocity[i])
                    for i in range(3)
                )
            )
            if commanded_velocity is not None and measured_velocity is not None
            else 0.0
        )
        tracking_growth = 0.0
        if self._previous_tracking_error is not None:
            tracking_growth = max(0.0, tracking_error - self._previous_tracking_error)
        stall_score = max(
            velocity_deficit / self.velocity_deficit_scale,
            tracking_growth / self.tracking_growth_scale,
        )
        stall_score = _sigmoid(stall_score - 1.0) * 2.0
        self._stall_history.append((timestamp, stall_score, residual))
        self._trim(self._stall_history, timestamp, self.stall_window_seconds)

        self.last_impact_score = impact_score
        self.last_stall_score = stall_score

        self._previous_residual = residual
        self._previous_timestamp = timestamp
        self._previous_tracking_error = tracking_error

        self.last_impact_ready = self._window_ready(
            self._impact_history, timestamp, self.impact_window_seconds
        )
        self.last_stall_ready = self._window_ready(
            self._stall_history, timestamp, self.stall_window_seconds
        )
        if (
            self._last_alarm_time is not None
            and timestamp - self._last_alarm_time < self.lockout_seconds
        ):
            return None

        candidates = []
        if self.last_impact_ready:
            candidates.append(
                ("impact", max(self._impact_history, key=lambda item: item[1]))
            )
        if self.last_stall_ready:
            strongest_stall = max(self._stall_history, key=lambda item: item[1])
            sustained_score = min(item[1] for item in self._stall_history)
            candidates.append(
                (
                    "stall",
                    (strongest_stall[0], sustained_score, strongest_stall[2]),
                )
            )
        if not candidates:
            return None

        candidates = [
            item
            for item in candidates
            if item[1][1]
            >= (self.impact_threshold if item[0] == "impact" else self.stall_threshold)
        ]
        if not candidates:
            return None

        channel, candidate = max(candidates, key=lambda item: item[1][1])
        self._last_alarm_time = timestamp
        return C1Detection(
            score=candidate[1],
            channel=channel,
            direction=_unit(candidate[2]),
        )

    @staticmethod
    def _window_ready(
        history: Deque[Tuple[float, float, Vector]],
        timestamp: float,
        window_seconds: float,
    ) -> bool:
        return (
            bool(history)
            and timestamp - history[0][0] + 1.0e-9 >= window_seconds
        )

    @staticmethod
    def _trim(
        history: Deque[Tuple[float, float, Vector]],
        timestamp: float,
        window_seconds: float,
    ) -> None:
        while history and timestamp - history[0][0] > window_seconds:
            history.popleft()


class C1DetectorNode(Node):
    """ROS 2 node for C1 using the project adapter topics."""

    def __init__(self) -> None:
        super().__init__("c1_detector")

        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("odometry_topic", "/odom")
        self.declare_parameter("command_topic", "/cmd_vel")
        self.declare_parameter("collision_topic", "/project/c1/collision")
        self.declare_parameter("collision_event_topic", "/collision_event")
        self.declare_parameter("direction_topic", "/project/c1/direction")
        self.declare_parameter("score_topic", "/project/c1/score")
        self.declare_parameter("channel_topic", "/project/c1/channel")
        self.declare_parameter("output_frame", "map")
        self.declare_parameter("gravity", 9.80665)
        self.declare_parameter("response_gain", 2.0)
        self.declare_parameter("velocity_deficit_scale", 0.2)
        self.declare_parameter("tracking_growth_scale", 0.5)
        self.declare_parameter("alarm_threshold", 1.5)
        self.declare_parameter("impact_threshold", 1.5)
        self.declare_parameter("stall_threshold", 1.5)
        self.declare_parameter("lockout_seconds", 0.5)

        detector = C1Detector(
            response_model=ResponseModel(
                gain=float(self.get_parameter("response_gain").value)
            ),
            gravity=float(self.get_parameter("gravity").value),
            velocity_deficit_scale=float(
                self.get_parameter("velocity_deficit_scale").value
            ),
            tracking_growth_scale=float(
                self.get_parameter("tracking_growth_scale").value
            ),
            alarm_threshold=float(self.get_parameter("alarm_threshold").value),
            impact_threshold=float(self.get_parameter("impact_threshold").value),
            stall_threshold=float(self.get_parameter("stall_threshold").value),
            lockout_seconds=float(self.get_parameter("lockout_seconds").value),
        )
        self.detector = detector
        self.latest_command: Optional[Vector] = None
        self.latest_velocity_world: Optional[Vector] = None
        self.latest_orientation: Optional[Tuple[float, float, float, float]] = None

        self.collision_pub = self.create_publisher(
            Bool, str(self.get_parameter("collision_topic").value), 10
        )
        self.collision_event_pub = self.create_publisher(
            Vector3Stamped,
            str(self.get_parameter("collision_event_topic").value),
            10,
        )
        self.direction_pub = self.create_publisher(
            Vector3Stamped, str(self.get_parameter("direction_topic").value), 10
        )
        self.score_pub = self.create_publisher(
            Float32, str(self.get_parameter("score_topic").value), 10
        )
        self.channel_pub = self.create_publisher(
            String, str(self.get_parameter("channel_topic").value), 10
        )

        self.create_subscription(
            Imu,
            str(self.get_parameter("imu_topic").value),
            self.imu_callback,
            50,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter("odometry_topic").value),
            self.odometry_callback,
            20,
        )
        self.create_subscription(
            Twist,
            str(self.get_parameter("command_topic").value),
            self.command_callback,
            20,
        )

        self.get_logger().info("C1 detector started")

    def command_callback(self, message: Twist) -> None:
        self.latest_command = (
            message.linear.x,
            message.linear.y,
            message.linear.z,
        )

    def odometry_callback(self, message: Odometry) -> None:
        self.latest_velocity_world = (
            message.twist.twist.linear.x,
            message.twist.twist.linear.y,
            message.twist.twist.linear.z,
        )
        q = message.pose.pose.orientation
        self.latest_orientation = (q.x, q.y, q.z, q.w)

    def imu_callback(self, message: Imu) -> None:
        timestamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        measured_velocity_body = None
        if self.latest_velocity_world is not None and self.latest_orientation is not None:
            measured_velocity_body = inverse_rotate_vector(
                self.latest_velocity_world, self.latest_orientation
            )
        detection = self.detector.update(
            timestamp=timestamp,
            acceleration=(
                message.linear_acceleration.x,
                message.linear_acceleration.y,
                message.linear_acceleration.z,
            ),
            angular_velocity=(
                message.angular_velocity.x,
                message.angular_velocity.y,
                message.angular_velocity.z,
            ),
            commanded_velocity=self.latest_command,
            measured_velocity=measured_velocity_body,
        )
        if detection is None:
            return

        if self.latest_orientation is None:
            self.get_logger().warn(
                "C1 alarm suppressed because /odom orientation is not available",
                throttle_duration_sec=5.0,
            )
            return

        world_direction = rotate_vector(detection.direction, self.latest_orientation)

        alarm = Bool()
        alarm.data = True
        self.collision_pub.publish(alarm)

        direction = Vector3Stamped()
        direction.header.stamp = message.header.stamp
        direction.header.frame_id = str(self.get_parameter("output_frame").value)
        direction.vector.x, direction.vector.y, direction.vector.z = world_direction
        self.direction_pub.publish(direction)

        score = Float32()
        score.data = float(detection.score)
        self.score_pub.publish(score)

        channel = String()
        channel.data = detection.channel
        self.channel_pub.publish(channel)

        # This is the stable interface consumed by bump_memory.
        self.collision_event_pub.publish(direction)

        self.get_logger().warn(
            f"C1 {detection.channel} alarm: score={detection.score:.3f} "
            f"direction=({world_direction[0]:.3f}, "
            f"{world_direction[1]:.3f}, {world_direction[2]:.3f})"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = C1DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        node.get_logger().error(
            f"C1 spin failed: {type(error).__name__}: {error}"
        )
        raise
    finally:
        if node.context.ok():
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
