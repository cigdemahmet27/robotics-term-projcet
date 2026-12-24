# Running the Original Air Bumper Code (`02_baseline_code`) in Docker

This guide builds and runs the original ROS 1 Noetic **Air Bumper** stack (`air_bumper` + PX4-Autopilot v1.13 SITL + Gazebo 11 + `velodyne_simulator`) inside Docker on Ubuntu 24.04 / Linux Mint 22.x (and any other Linux host with X11 + Docker).

> **GPU note:** This image runs on **Intel / AMD / CPU** (no NVIDIA GPU needed) using Mesa OpenGL (`/dev/dri`). `Collision-Aware-GIE-Mapping` requires an NVIDIA CUDA GPU and is excluded from this image; our own project (`03_code/`) replaces it with a CPU Python voxel mapper in ROS 2 Jazzy.

---

## 1. Prerequisites (Linux Mint 22.x / Ubuntu 24.04)

Install Docker Engine if you haven't already (on Linux Mint 22.x, use Ubuntu's codename `noble`, **not** `zena`):

```bash
sudo apt update
sudo apt install -y ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu noble stable" \
  | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt update
sudo apt install -y docker-ce docker-ce-cli containerd.io docker-compose-plugin
sudo usermod -aG docker "$USER"
```

Log out and log back in (or run `newgrp docker`), then verify:

```bash
docker run --rm hello-world
```

Make sure you have **~15 GB free disk space** before building.

---

## 2. Build the Docker Image

From anywhere in the repo:

```bash
./02_baseline_code/docker/build.sh
```

- Default parallelism is `BUILD_JOBS=3` so an 8 GB RAM laptop doesn't run out of memory while compiling PX4 SITL.
- If you have 16+ GB RAM and want a faster build: `BUILD_JOBS=6 ./02_baseline_code/docker/build.sh`
- If memory is tight: `BUILD_JOBS=2 ./02_baseline_code/docker/build.sh`
- Expect the first build to take **~15–25 minutes** (downloading ROS Noetic, cloning PX4 v1.13.3, and compiling PX4 + Gazebo plugins + `air_bumper`). Subsequent rebuilds use Docker layer caching.

---

## 3. Launch the Container & Simulation

### Terminal 1 — Start the container and PX4 SITL + Gazebo

```bash
./02_baseline_code/docker/run.sh
```

Inside the container, launch Gazebo with the Air Bumper world (two glass doors + one open door) and the `iris_3d_gpu_lidar` quadrotor:

```bash
roslaunch px4 px4_air_bumper.launch
```

Wait until Gazebo opens and you see `mavros` print `CON: Got HEARTBEAT, connected. FCU: PX4 Autopilot` (usually 10–20 seconds).

### Terminal 2 — Start the MAVROS bridge & Air Bumper nodes

Open a second shell inside the same running container:

```bash
./02_baseline_code/docker/run.sh shell
```

Start the minimal MAVROS bridge (fills in the `# your_own_px4_control_module` slot from upstream) in the background, plus IMU collision detection and collision point-cloud generation:

```bash
ROS_NAMESPACE=iris_0 mavros_bridge.py &
roslaunch air_bumper imu_detection_sitl.launch &
roslaunch air_bumper pclgen_sitl.launch &
```

Then start the Air Bumper flight / reaction node in the foreground (it prompts for `flight_mode`):

```bash
roslaunch air_bumper air_bumper_sitl.launch
```

When prompted:
- Enter `2` + **Enter** for **Collision reaction** mode (or `1` for normal flight without reaction).
- The drone will switch to `OFFBOARD`, arm, take off to `z = 1.5 m`, and fly along `y` from `0` toward `-5.0`, hitting the first glass door at `(0, -3)`.
- Watch the terminal for `>>>>>>>>>>>> Collision Detected <<<<<<<<<<<<` and `RAPID REACT!`, and watch the drone bounce back in Gazebo.

### Terminal 3 (Optional) — Inspect LiDAR & Collision Point Clouds in RViz

```bash
./02_baseline_code/docker/run.sh shell
```

Inside the container:

```bash
# View live crash point detections:
rostopic echo /iris_0/imu_detection/crash_point

# Or launch RViz to visualize /velodyne_points and /forbid_reg_cloud:
rviz
```

In RViz, set **Fixed Frame** to `map`, then click **Add → By topic** to add `/forbid_reg_cloud` (Air Bumper's collision patch) and `/velodyne_points` (3D LiDAR—notice the glass door does not appear in the LiDAR scan).

---

## 4. Container-Only Fixes (Why `docker/` Has Extra Files)

To keep `02_baseline_code/air_bumper/` untouched (clean upstream copy), three runtime gaps are bridged inside `02_baseline_code/docker/`:

| File / Step | Why it is needed |
|---|---|
| `docker/Dockerfile` (`sed` on `/root/PX4-Autopilot/launch/px4_air_bumper.launch`) | Upstream's launch file uses XTDrone UDP ports (`24540/34580`); vanilla PX4 v1.13 SITL listens on `14540/14580`. |
| `docker/Dockerfile` (`add_dependencies` on `/root/catkin_ws/src/air_bumper/CMakeLists.txt`) | Upstream's `CMakeLists.txt` doesn't declare dependencies on its own generated message headers (`CostMap.h`, `activity_pose.h`, `confirmation.h`), causing build races. |
| `docker/imu_gazebo/` | `iris_3d_gpu_lidar.sdf` includes `model://imu_gazebo` from XTDrone, which does not exist in vanilla PX4 v1.13. |
| `docker/mavros_bridge.py` | Upstream omits the PX4 offboard controller (`# your_own_px4_control_module`); this script bridges `engage`, `move_act`, and `action_confrim` to MAVROS and sets `COM_RCL_EXCEPT=4` / `NAV_RCL_ACT=0` for RC-less SITL flight. |

---

## 5. Troubleshooting

- **Gazebo opens a black window or crashes on startup:** Try software rendering:
  ```bash
  LIBGL_ALWAYS_SOFTWARE=1 ./02_baseline_code/docker/run.sh
  ```
- **`cannot connect to X server`:** Make sure you ran `./02_baseline_code/docker/run.sh` from a normal desktop terminal (where `$DISPLAY` is set, e.g. `:0`), and run `xhost +local:docker` on the host.
- **Build killed (`g++: fatal error: Killed signal terminated program`):** Out of RAM during PX4 compilation. Close heavy apps (browsers) and rerun with `BUILD_JOBS=2 ./02_baseline_code/docker/build.sh`.
- **Resetting a stuck Gazebo / PX4 session inside the container:**
  ```bash
  killall -9 gzserver gzclient px4 2>/dev/null || true
  ```
