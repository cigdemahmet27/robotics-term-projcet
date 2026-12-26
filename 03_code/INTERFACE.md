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

Egemen must fill in the actual values below after the simulator starts:

- [ ] Actual IMU topic and message type
- [ ] Actual odometry topic and message type
- [ ] Actual command topic and message type
- [ ] Actual contact ground-truth topic and message type
- [ ] Confirmed topic rates
- [ ] Confirmed frame IDs
- [ ] Confirmed ENU/NED conversion
- [ ] One collision-free sample bag
- [ ] One collision sample bag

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
