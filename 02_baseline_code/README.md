# 02_baseline_code: original Air Bumper code (ROS 1)

The official source code of our primary paper, Air Bumper (ICRA 2024). We use it to **understand and run the original method**: it is the reference for baseline B1, which we port to ROS 2 in [`03_code/`](../03_code/README.md). Sources, commit hashes and our changes are in [`UPSTREAM.md`](UPSTREAM.md).

| Folder | What it is | Status |
|---|---|---|
| `air_bumper/` | IMU collision detection, collision estimation, recovery control, collision point cloud, PX4 SITL world/models/launch files | ✅ Copied |
| `Collision-Aware-GIE-Mapping/` | GPU (CUDA) voxel map + EDT that stores the collision marks | ✅ Copied |
| `ab_px4_bridge/` | Our minimal PX4 control module + demo launch file (not upstream), used by `docker_nvidia/` | ✅ Works in the SITL demo |
| `docker/` | ROS Noetic + PX4 v1.13 + Gazebo 11 image for running `air_bumper` (Intel/CPU, no CUDA mapper) | ⚠️ Builds and detects collisions; on the RTX 4060 laptop the cage-less drone fell after the first hits and the LiDAR gave no data (24.12.2026) |
| `docker_nvidia/` | ROS Noetic + PX4 v1.13.3 + Gazebo 11 + CUDA 11.8 image and helper scripts, with the GIE mapper and the caged drone | ✅ Full demo runs (24.12.2026) |
| `SETUP.md` | Step-by-step setup guide for `docker/` | ✅ Written |

The original stack is ROS 1 Noetic (Ubuntu 20.04) with MAVROS, so it runs only inside Docker on our Ubuntu 26.04 machines.

## Where the paper is in the code

| Paper section | File | Our module |
|---|---|---|
| §IV-A detection (a* = 20 m/s², window N = 10) | `air_bumper/src/imu_detection.cpp`, `check_collision_accel()` | C1 replaces it |
| §IV-B estimation (a_c = −a, φ, θ) | `air_bumper/src/imu_detection.cpp`, `imu_cb()` | C1(d) uses −r instead |
| §V-A recovery control (Eqs. 6–7) | `air_bumper/src/air_bumper.cpp`, `crash_recover_FSM()`; `src/grad_recover.cpp` (EDT gradient) | B1 |
| §V-B collision point cloud | `air_bumper/src/add_point_cloud_node.cpp`, `config/pclgen.yaml` | B1 |
| §V-C collision-aware map (permanent marks) | `Collision-Aware-GIE-Mapping/src/volumetric_mapper.cpp` (`clustring()` → `ext_obs->append_new_elem`), `src/kernel/point_cloud/pntcld_raycast.cu` (`registerLocObs`) | C2 replaces it |
| Gazebo world (2 glass doors + 1 door) | `air_bumper/simulation/PX4-Autopilot/Tools/sitl_gazebo/worlds/air_bumper.world` | Model for S1 worlds |

## Where the code differs from the paper ⚠️

1. **Detector:** the threshold is an `int` (`imu_thr = 20`) and gravity is a fixed 9.8. The window N = 10 counts IMU messages, not time, so its length depends on the IMU rate.
2. **Recovery:** the EDT term is added as `react_w * grad_dir`, a step of w metres, not w·R_d as in Eq. 6. Hits from above/below (|a_z| > 10) use a fixed 0.3 m vertical step.
3. **Memory:** collision boxes are only ever appended, never removed, and LiDAR points inside them are skipped. In 2D mode each box is extruded to a full wall (z = 0.2–2.6 m). This is limitation L4 in the code.
4. **Missing pieces:** the SITL launch script leaves the PX4 control module and the motion planner as "your own" slots. Air Bumper's `activity_pose` commands need a bridge to MAVROS before the drone flies.
5. **GPU:** the mapper is compiled for Jetson Xavier (`-arch=sm_72`); our RTX 4060 needs `sm_89` (fixed, see `UPSTREAM.md`).
6. **Frames:** `imu_detection` publishes the collision direction in the **body frame** (raw IMU axes) but labels it `world`, and `air_bumper_node` uses it as a world-frame direction. The paper rotates it with R; the code is only correct while yaw = 0, so our bridge holds yaw at 0.
