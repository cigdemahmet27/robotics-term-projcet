"""ros2 launch bump_memory demo.launch.py memory:=c2|permanent scenario:=door|detour|S1-07|... [gui:=true] [rviz:=true]"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from bump_memory.core.suite import spec
from bump_memory.worlds import start_pose, world

ARGS = dict(memory="c2", scenario="door", tau_invisible="600.0", v_safe="0.3", v_max="1.0",
            duration="120.0", out="", label="", gui="false", rviz="false", record="true",
            seed="0", patrol="false")


def setup(ctx):
    a = {k: LaunchConfiguration(k).perform(ctx) for k in ARGS}
    share = get_package_share_directory("bump_memory")
    sdf = tempfile.NamedTemporaryFile("w", suffix=".sdf", prefix="bump_", delete=False)
    seed, w = int(a["seed"]), spec(a["scenario"])
    record = a["record"] == "true"
    sdf.write(world(a["scenario"], seed, camera=record))
    sdf.close()
    gui = a["gui"] == "true"
    gz = ["gz", "sim", "-r", "-v", "1", "--seed", str(seed + 1)] + ([] if gui else ["-s", "--headless-rendering"]) + [sdf.name]
    sim = {"use_sim_time": True}
    label = a["label"] or ("C2 (ours): forgets" if a["memory"] == "c2" else "Air Bumper: permanent memory")

    def node(exe, **p):
        return Node(package="bump_memory", executable=exe, output="screen", parameters=[sim, p])

    scen = node("scenario", scenario=a["scenario"], label=label, seed=seed,
                duration=float(a["duration"]), out=a["out"], record=record)
    # Start the bridge only when Gazebo is publishing: started together, the bridge sometimes
    # never receives /clock, and then no node with sim time runs.
    ready = ExecuteProcess(cmd=["bash", "-c", "until timeout 4 gz topic -e -n 1 -t /lidar/points > /dev/null 2>&1 "
                                              "&& timeout 4 gz topic -e -n 1 -t /clock > /dev/null 2>&1; do sleep 0.3; done"],
                           output="log")
    acts = [
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
             parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml")}, sim]),
        node("oracle_detector"),
        node("collision_memory", mode=a["memory"], tau_invisible=float(a["tau_invisible"]), v_safe=float(a["v_safe"])),
        node("reaction"), node("voxel_planner", v_max=float(a["v_max"]), goal=list(w["goal"]),
                                home=list(start_pose(w, seed)), patrol=a["patrol"] == "true"), node("sim_control"), scen,
        RegisterEventHandler(OnProcessExit(target_action=scen, on_exit=[EmitEvent(event=Shutdown(reason="episode done"))])),
    ]
    if a["rviz"] == "true":
        acts.append(Node(package="rviz2", executable="rviz2", output="log", parameters=[sim],
                         arguments=["-d", os.path.join(share, "config", "demo.rviz")]))
    return [ExecuteProcess(cmd=gz, output="log"), ready,
            RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=acts))]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [OpaqueFunction(function=setup)])
