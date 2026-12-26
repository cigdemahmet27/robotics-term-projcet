# C1 Interface Contract

This document defines the data interface between Egemen's PX4/Gazebo
simulation and Cumali's C1 collision detector. The topic names below are
project-level adapter topics, not assumptions about raw PX4 topic names.

The contract is provisional until the simulator is running and the topics
have been verified with `ros2 topic type`, `ros2 interface show`, and
`ros2 topic hz`.

## Required adapter topics

| Data | Project topic | Message type | Required fields | Rate |
|---|---|---|---|---|
| IMU | `/imu` | `sensor_msgs/msg/Imu` | `header.stamp`, `header.frame_id`, `linear_acceleration`, `angular_velocity` | Target 250 Hz |
| Vehicle state | `/odom` | `nav_msgs/msg/Odometry` | `header.stamp`, pose, `twist.twist.linear` | To verify |
| Commanded motion | `/cmd_vel` | `geometry_msgs/msg/Twist` | commanded linear velocity | To verify |
| Contact ground truth | `/contacts` | `ros_gz_interfaces/msg/Contacts` | contact positions/normals | Event-based |

The current Gazebo demo already publishes these topics. Egemen's future PX4
adapter may change the underlying source, but C1 should continue to depend
only on this project interface.

## Required conventions

These values must be confirmed before collecting experiment data:

- Acceleration: `m/s^2`
- Angular velocity: `rad/s`
- Linear velocity: `m/s`
- Timestamps: ROS 2 message timestamps, using one clock source
- IMU frame: vehicle body frame
- Odometry frame: world frame
- Coordinate convention: explicitly document the ROS ENU and PX4 NED
  conversion, if the bridge requires one
- Ground truth is used only for labels and evaluation, never as C1 input

## C1 output

C1 should publish a detector result with:

- `/collision_event` (`geometry_msgs/msg/Vector3Stamped`)
- timestamp of the alarm
- unit direction from vehicle centre to the contact, in `map`
- one message per contact event

C1 also publishes debug topics for score, channel, and direction. Ground truth
from `/contacts` is used only for labels and evaluation, never as C1 input.

The exact output message can initially be a project-local message or a
temporary standard message plus logged metadata. Use a custom message once
the fields are stable.

## Data alignment

For every detector decision, C1 needs time-aligned:

1. IMU acceleration and angular velocity
2. commanded velocity, or commanded acceleration if available
3. measured velocity from odometry
4. tracking error or enough pose data to compute it

If a source has a different rate, C1 must resample it using timestamps. Do not
align samples by array index or message arrival order.

## Ground-truth event definition

An event is a physical cage contact reported by the simulator. The ground
truth record should include:

- contact start timestamp
- contact end timestamp, if available
- contact position and normal, if available
- world ID, run ID, speed, and wind level in the experiment metadata

For evaluation, one detector alarm belongs to the first contact within the
lockout window. The proposal currently specifies a `0.5 s` alarm lockout.

## Verification checklist

Verified by Egemen via `./ros.sh python3 verify_sim.py` (26.12.2026, Docker ROS 2 Jazzy + Gazebo Harmonic):

- [x] Actual IMU topic and message type: `/imu` (`sensor_msgs/msg/Imu`), 250 Hz with Gaussian noise + bias (2× in S3)
- [x] Actual odometry topic and message type: `/odom` (`nav_msgs/msg/Odometry`)
- [x] Actual command topic and message type: `/cmd_vel` (`geometry_msgs/msg/Twist`, body frame)
- [x] Actual contact ground-truth topic and message type: `/contacts` (`ros_gz_interfaces/msg/Contacts`, bridged from `/world/demo/model/x3/link/base_link/sensor/contact/contact`)
- [x] Confirmed topic rates: `/imu` 248.7 Hz, `/odom` 49.9 Hz, `/cmd_vel` 47.0 Hz, `/lidar/points` 9.9 Hz
- [x] Confirmed frame IDs: `/imu` = `x3/base_link/imu` (body frame), `/odom` = `map` → `base_link`, `/lidar/points` = `x3/base_link/lidar`, `/collision_event` = `map`
- [x] Confirmed ENU/NED conversion: **Not needed** — Gazebo Harmonic `MulticopterVelocityControl` and ROS 2 both use ENU (`+X` forward/east, `+Y` left/north, `+Z` up; gravity `+9.81 m/s²` on body `+Z` in hover)
- [x] Pre-data simulator checks (proposal §5):
  - Check 1 (glass invisible to `gpu_lidar`): **PASS** — 0 hits inside the glass pane across 167 scans
  - Check 2 (caged drone survives impact): **PASS** — 249 non-ground contacts, max tilt `11.3° < 60°`
- [x] One collision-free sample log (`detector_data/s3_cal/`: 8 calibration flights, 24 min total)
- [x] One collision sample log (`detector_data/s4_cal/`: 30 calibration glass approaches across all 5 speeds × 3 angles)

Useful commands:

```bash
ros2 topic list
ros2 topic type /imu
ros2 interface show sensor_msgs/msg/Imu
ros2 topic hz /imu
ros2 topic echo /imu --once
ros2 bag record \
  /imu \
  /odom \
  /cmd_vel \
  /contacts
ros2 bag info <bag_directory>
```

Do not begin the final E1-E3 data collection until the checklist is complete.
