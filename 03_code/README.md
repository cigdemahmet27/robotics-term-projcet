# 03_code: our ROS 2 code

ROS 2 Jazzy + Gazebo Harmonic. First module: **recovery (B1) and collision memory (B1 permanent + C2)**, with a demo.

## Run the demo

Works in **Docker** (recommended, identical on every laptop) or with the course's `pixi` ROS 2 environment (`~/Desktop/ROS2_Ubuntu`; set `ROS_PIXI=<folder>` if yours is elsewhere).

### Option A: ROS 2 Jazzy + Gazebo Harmonic in Docker (proposal Table I)
```bash
./03_code/docker/build.sh          # once (~4 min, pure apt packages)
./03_code/docker/run.sh            # opens an interactive shell in /workspace/03_code
```

### Inside Docker (or native/pixi shell in `03_code/`)
```bash
./ros.sh build                     # once, and after adding files
./ros.sh test                      # unit tests of the core code
./ros.sh python3 verify_sim.py     # pre-data simulator checks (topics, rates, glass invisibility, cage impact)
./demo.sh record door              # B1 vs. C2 side by side -> demo/door.mp4   (~1.5 min)
./demo.sh record detour            # -> demo/detour.mp4                        (~30 s)
./demo.sh live c2 door             # live, with Gazebo and RViz windows (also: live permanent door)
```

The demo detector can be selected explicitly:

```bash
ros2 launch bump_memory demo.launch.py detector:=oracle memory:=permanent
ros2 launch bump_memory demo.launch.py detector:=b1 memory:=permanent
ros2 launch bump_memory demo.launch.py detector:=c1 memory:=c2
```

`oracle` is the ground-truth detector used for E4. `b1` and `c1` consume the
shared `/imu`, `/odom`, and `/cmd_vel` interface and publish
`/collision_event` for the recovery and memory nodes.

| Scenario | What happens | What it shows |
|---|---|---|
| `door` | The only way is a closed glass door. It opens 30 s after the first hit | L4: the permanent mark blocks the goal forever; C2 forgets and flies through |
| `detour` | Fixed glass, a second passage further away | C2 still remembers real glass: one hit, then it takes the other passage |

In the video, red marks block the way and orange marks only add cost. Fading = falling belief. The glass is drawn for the viewer; the LiDAR does not see it.

## E4 experiment (permanent vs. C2) ✅ done with the stand-in simulation

**All experiment results (E1–E6): [`EXPERIMENTS.md`](EXPERIMENTS.md).** Protocol, results and limits: [`E4.md`](E4.md). τ_invisible = 240 s was chosen on the calibration worlds. Runs are headless and can be resumed.

```bash
./ros.sh python3 batch.py cal --split cal --memory c2 --tau 30,60,120,240,600 --seeds 1 -j 4
./ros.sh python3 analyze.py cal                      # picks tau
./ros.sh python3 batch.py e4 --split test --memory permanent,c2 --tau 240 --seeds 1,2,3 -j 4
./ros.sh python3 analyze.py e4                       # table, statistics, figure
```

## Detector recordings

Recorded flights and scripts that run and calibrate C1 and B1 on them without a simulator: [`detector_data/`](detector_data/README.md). Open C1 work: [`C1_HANDOFF.md`](C1_HANDOFF.md).

## What is where

`ros2_ws/src/bump_memory/bump_memory/`

| File | What it does | Status |
|---|---|---|
| `core/memory.py` | Marks, LiDAR evidence, decay, merging, costs, speed limit (proposal §4 C2; permanent mode = B1) | ✅ |
| `core/reaction.py` | Recovery setpoint, paper Eqs. 6–7 | ✅ |
| `collision_memory.py`, `reaction.py` | ROS 2 nodes around the two files above | ✅ |
| `oracle_detector.py` | Cage contact sensor → `/collision_event` (B2, the detector E4 uses) | ✅ |
| `core/voxel_map.py`, `voxel_planner.py` | 3D voxel occupancy map (0.1 m) + 3D EDT + A* + velocity follower + S3 stress circuit & S4 approach modes | ✅ |
| `sim_control.py`, `worlds.py` | Gazebo Harmonic multicopter controller, caged quadrotor, 250 Hz IMU with noise+bias, `WindEffects`, S1–S4 worlds | ✅ |
| `core/suite.py` | Procedural S1–S4 generators with fixed seeds and train/calibration/test splits | ✅ |
| `data_logger.py` | Records `/imu`, `/odom`, `/cmd_vel`, `/contacts`, `/collision_event` to `telemetry.npz` for offline E1–E3/E6 | ✅ |
| `scenario.py` | Opens doors, drives movers, measures metrics, records video | ✅ |

## Connecting the other modules

- **Detector (Cumali):** publish `/collision_event` (`geometry_msgs/Vector3Stamped`, frame `map`): stamp = trigger time, vector = unit direction from the drone to the obstacle (Ĉ). One message per contact. `/imu` runs at 250 Hz (no noise or bias configured yet).
- **PX4 (Egemen):** replace `sim_control.py`. Inputs: `/reaction_setpoint` (`PoseStamped`, has priority) and `/velocity_setpoint` (`TwistStamped`). It must provide `/odom`.
- **Planner (Egemen):** read `/collision_marks` (JSON: centre, normal, belief, hits, lethal, cost, v_safe) and publish `/lidar_map` without collision marks.

## Differences from the proposal ⚠️

1. **`lethal_belief` = 0.5 is new.** The proposal says a mark is lethal if h ≥ 2, but not when that ends. Without an end, a door hit twice stays blocked until the mark is deleted. Here a mark is lethal only while h ≥ 2 **and** b ≥ 0.5; with τ = 600 s that is about 416 s after the last hit. Marks are deleted at b < 0.05.
2. **`door` uses τ_invisible = 60 s** by default to keep the video short. The proposal's value is 600 s (`TAU=600 DURATION=480 ./demo.sh record door`).
3. **Cage radius l = 0.40 m**, not 0.25 m: the propellers reach 0.36 m (open decision 1 in the project plan).
4. **v_safe = 0.3 m/s is a placeholder** until E2 sets it.
5. The demo videos are single episodes, not E4 results.
6. **E4 episodes last 300 s** and fly back and forth, not 60 s one way (reason in `E4.md`).
