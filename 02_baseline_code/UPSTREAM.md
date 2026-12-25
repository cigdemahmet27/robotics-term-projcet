# Upstream sources and our changes

The two folders here are copies of the official Air Bumper code [1]. They are licensed under **GPLv3**, and each keeps its original `LICENSE`. We copied the files without the upstream git history so that the whole team can edit them in this repo.

| Folder | Upstream | Commit | Date | License |
|---|---|---|---|---|
| `air_bumper/` | https://github.com/ryrobotics/air_bumper | `6f1b21c99de350fffb33c6b61993b570575fedca` | 2024-09-05 | GPLv3 |
| `Collision-Aware-GIE-Mapping/` | https://github.com/ryrobotics/Collision-Aware-GIE-Mapping | `cd5cb4ec49e69a7a3c7a9683231ebee7521d0793` | 2024-09-05 | GPLv3 |

To see the original code, compare with the upstream repository at the commit above.

## Our changes (GPLv3 §5a: modified files are listed here)

| Date | File(s) | Change | Why |
|---|---|---|---|
| 2026-12-12 | `Collision-Aware-GIE-Mapping/lib/*_nx_*` | Deleted the 4 prebuilt Jetson (`nx`) CUDA libraries | Nobody on the team uses a Jetson; it saves space. The x86 (`pc`) libraries are kept |
| 2026-12-12 | `Collision-Aware-GIE-Mapping/CMakeLists.txt` | GPU target `-arch=sm_72` → `GIE_CUDA_ARCHS` (default `75;86;89`); link cuTT from `/opt/cutt/lib` (built from source in our Docker image; falls back to the bundled `cutt_pc_cuda_11.8`) and the CUDA toolkit's `cudadevrt`, instead of the generic (CUDA 11.4) libraries. Both marked `[YZV406E change]` | sm_72 code does not run on RTX 20xx/30xx/40xx GPUs; the bundled cuTT has GPU code only up to sm_75 and no PTX; our image uses CUDA 11.8 |
| 2026-12-12 | `air_bumper/CMakeLists.txt` | Appended `add_dependencies(... air_bumper_generate_messages_cpp)` for all targets, marked `[YZV406E change]` | A parallel `catkin build` failed: targets compiled before `activity_pose.h` / `CostMap.h` were generated |
| 2026-12-12 | `air_bumper/simulation/PX4-Autopilot/Tools/sitl_gazebo/models/iris_3d_gpu_lidar/iris_3d_gpu_lidar.sdf` | Added a collision-only ring cage to `base_link` (cylinder r = 0.40 m, h = 0.15 m, no visual), marked `[YZV406E change]` | The released sim drone has no cage (the paper's real MAV does): it hit the glass door with its rotors and flipped. Iris rotors reach 0.384 m, so r = 0.40 m; a ring instead of a sphere so it can stand on the ground. Covers horizontal hits only |

## Our additions (new files, not upstream)

| Path | What it is |
|---|---|
| `ab_px4_bridge/` | ROS 1 package: the "PX4 control module" that the upstream SITL setup leaves to the user. `px4_bridge.py` turns `activity_pose` commands into MAVROS setpoints and replies with `confirmation`; `airbumper_sitl_demo.launch` starts the Air Bumper nodes with the same parameters as the upstream `*_sitl.launch` files |
| `docker_nvidia/` | Dockerfile (Ubuntu 20.04, CUDA 11.8, ROS Noetic, MAVROS, PX4 v1.13.3 + Gazebo 11), `run.sh` (host helper), `entrypoint.sh` (links the repo into PX4 and the catkin workspace), `build_ws.sh`, `start_demo.sh` |

[1] R. Wang, Z. Guo, Y. Chen, X. Wang, and B. M. Chen, "Air Bumper: A collision detection and reaction framework for autonomous MAV navigation," in *Proc. IEEE ICRA*, 2024, pp. 15735–15741.
