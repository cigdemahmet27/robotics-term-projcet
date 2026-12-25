#!/bin/bash
# Links the repo's files into PX4 and the catkin workspace (idempotent), then runs CMD.
set -e
AB_DIR=/workspace/repo/02_baseline_code
PX4_DIR=/root/PX4-Autopilot
SIM=$AB_DIR/air_bumper/simulation/PX4-Autopilot

if [ -d "$AB_DIR" ]; then
    # Air Bumper's world, models and launch files -> PX4 tree (README §3: "move into PX4-Autopilot")
    link() { rm -rf "$2"; ln -s "$1" "$2"; }
    link "$SIM/launch/px4_air_bumper.launch"            "$PX4_DIR/launch/px4_air_bumper.launch"
    link "$SIM/launch/single_vehicle_spawn_basic.launch" "$PX4_DIR/launch/single_vehicle_spawn_basic.launch"
    link "$SIM/Tools/sitl_gazebo/worlds/air_bumper.world" "$PX4_DIR/Tools/sitl_gazebo/worlds/air_bumper.world"
    for m in "$SIM"/Tools/sitl_gazebo/models/*/; do
        link "${m%/}" "$PX4_DIR/Tools/sitl_gazebo/models/$(basename "$m")"
    done

    # catkin workspace sources (build/devel stay in the /catkin_ws volume, not in the repo)
    mkdir -p /catkin_ws/src
    link "$AB_DIR/air_bumper"                            /catkin_ws/src/air_bumper
    link "$AB_DIR/air_bumper/simulation/velodyne_simulator" /catkin_ws/src/velodyne_simulator
    link "$AB_DIR/Collision-Aware-GIE-Mapping"           /catkin_ws/src/Collision-Aware-GIE-Mapping
    link "$AB_DIR/ab_px4_bridge"                         /catkin_ws/src/ab_px4_bridge
else
    echo "WARNING: $AB_DIR not found; is the repo mounted at /workspace/repo?" >&2
fi

exec "$@"
