# Collision detection package

This package contains the Air Bumper B1 baseline detector. It intentionally
uses only the IMU so it can be compared with C1 on the same recorded runs.

## Build

From the ROS 2 workspace:

```bash
colcon build --packages-select collision_detection
source install/setup.bash
```

## Run

The default input follows the current `bump_memory` interface:

```bash
ros2 run collision_detection b1_detector
```

To use Egemen's verified IMU topic:

```bash
ros2 run collision_detection b1_detector \
  --ros-args -p imu_topic:=/verified/imu
```

Parameters:

- `threshold`: per-axis threshold in `m/s^2`, default `20.0`
- `gravity`: gravity removed from the IMU z-axis, default `9.80665`
- `window_size`: representative sample window, default `10`
- `lockout_seconds`: minimum time between alarm events, default `0.5`

Published topics:

- `/project/b1/collision` (`std_msgs/msg/Bool`)
- `/project/b1/direction` (`geometry_msgs/msg/Vector3Stamped`)
- `/project/b1/score` (`std_msgs/msg/Float32`)

The direction is the normalized opposite of the gravity-corrected
representative acceleration, expressed in the IMU message frame.

## C1 detector

C1 uses the same IMU adapter topic and additionally consumes:

- `/odom` (`nav_msgs/msg/Odometry`)
- `/cmd_vel` (`geometry_msgs/msg/Twist`)

Run it with:

```bash
ros2 run collision_detection c1_detector
```

C1 publishes:

- `/project/c1/collision` (`std_msgs/msg/Bool`)
- `/project/c1/direction` (`geometry_msgs/msg/Vector3Stamped`)
- `/project/c1/score` (`std_msgs/msg/Float32`)
- `/project/c1/channel` (`std_msgs/msg/String`)

C1 runtime parameters include `response_gain`, `velocity_deficit_scale`,
`tracking_growth_scale`, `impact_threshold`, `stall_threshold`, and
`lockout_seconds`. The default thresholds are runtime parameters rather than
hidden constants, so the values fitted by `calibrate.py` can be passed to a
flight with `--ros-args -p impact_threshold:=... -p stall_threshold:=...`.
- `/collision_event` (`geometry_msgs/msg/Vector3Stamped`)

The `/collision_event` direction is transformed from the IMU body frame into
the `map` frame using `/odom` orientation, matching the `bump_memory`
interface. The initial response model is intentionally provisional: it
predicts acceleration from velocity error using `response_gain`. Fit this
gain and the channel scales on collision-free calibration logs before
reporting E1-E3.
