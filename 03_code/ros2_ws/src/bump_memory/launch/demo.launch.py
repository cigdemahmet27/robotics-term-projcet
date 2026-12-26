"""Launch the demo with detector:=oracle|b1|c1 and memory:=c2|permanent. Runs on Linux and Windows."""
import os
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from bump_memory.core.suite import spec
from bump_memory.worlds import start_pose, world

ARGS = dict(detector="oracle", memory="c2", scenario="door", tau_invisible="600.0",
            v_safe="0.3", v_max="1.0", duration="120.0", out="", label="", gui="false",
            rviz="false", record="true", seed="0", patrol="false", log_data="false",
            imu_noise_scale="-1.0", b1_threshold="20.0", response_gain="0.0",
            impact_threshold="15.0", stall_threshold="0.6",
            velocity_deficit_scale="0.2", tracking_growth_scale="0.5")

WINDOWS = os.name == "nt"
GZ = "gz.bat" if WINDOWS else "gz"
# Waits until Gazebo publishes; gives up after 60 s, then the scenario's own watchdog reports it.
WAIT_FOR_GAZEBO = f"""
import subprocess, time
end = time.monotonic() + 60
for topic in ("/lidar/points", "/clock"):
    while time.monotonic() < end:
        try:
            if subprocess.run(["{GZ}", "topic", "-e", "-n", "1", "-t", topic], timeout=4,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
                break
        except subprocess.TimeoutExpired:
            pass
        time.sleep(0.3)
"""


def setup(ctx):
    a = {k: LaunchConfiguration(k).perform(ctx) for k in ARGS}
    share = get_package_share_directory("bump_memory")
    sdf = tempfile.NamedTemporaryFile("w", suffix=".sdf", prefix="bump_", delete=False)
    seed, w = int(a["seed"]), spec(a["scenario"])
    record = a["record"] == "true"
    noise_override = float(a["imu_noise_scale"])
    imu_noise_scale = None if noise_override < 0.0 else noise_override
    sdf.write(world(a["scenario"], seed, camera=record, imu_noise_scale=imu_noise_scale))
    sdf.close()
    gui = a["gui"] == "true"
    gz = [GZ, "sim", "-r", "-v", "1", "--seed", str(seed + 1)] + ([] if gui else ["-s", "--headless-rendering"]) + [sdf.name]
    sim = {"use_sim_time": True}
    label = a["label"] or ("C2 (ours): forgets" if a["memory"] == "c2" else "Air Bumper: permanent memory")

    def node(exe, **p):
        return Node(package="bump_memory", executable=exe, output="screen", parameters=[sim, p])

    scen = node("scenario", scenario=a["scenario"], label=label, seed=seed,
                duration=float(a["duration"]), out=a["out"], record=record)
    # Start the bridge only when Gazebo is publishing: started together, the bridge sometimes
    # never receives /clock, and then no node with sim time runs.
    ready = ExecuteProcess(cmd=[sys.executable, "-c", WAIT_FOR_GAZEBO], output="log")
    package = {"oracle": "bump_memory", "b1": "collision_detection", "c1": "collision_detection"}.get(a["detector"])
    if package is None:
        raise ValueError("detector must be oracle, b1, or c1")
    executable = a["detector"] + "_detector"
    detector_params = dict(sim)
    detector_args = ["--ros-args", "-p", "use_sim_time:=true"]
    if a["detector"] == "b1":
        detector_params["threshold"] = float(a["b1_threshold"])
        detector_args.extend(["-p", f"threshold:={a['b1_threshold']}"])
    elif a["detector"] == "c1":
        detector_params.update(
            response_gain=float(a["response_gain"]),
            impact_threshold=float(a["impact_threshold"]),
            stall_threshold=float(a["stall_threshold"]),
            velocity_deficit_scale=float(a["velocity_deficit_scale"]),
            tracking_growth_scale=float(a["tracking_growth_scale"]),
        )
        for name in (
            "response_gain",
            "impact_threshold",
            "stall_threshold",
            "velocity_deficit_scale",
            "tracking_growth_scale",
        ):
            detector_args.extend(["-p", f"{name}:={a[name]}"])
    if WINDOWS and package == "collision_detection":
        exe = os.path.join(get_package_prefix(package), "lib", package, executable + ".exe")
        detector = ExecuteProcess(cmd=[os.environ.get("ComSpec", "cmd.exe"), "/c", exe, *detector_args],
                                  output="screen")
    else:
        detector = Node(package=package, executable=executable, output="screen", parameters=[detector_params])

    acts = [
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="log",
             parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml")}, sim]),
        detector,
        node("collision_memory", mode=a["memory"], tau_invisible=float(a["tau_invisible"]), v_safe=float(a["v_safe"])),
        node("reaction"), node("voxel_planner", scenario=a["scenario"], v_max=float(a["v_max"]), goal=list(w["goal"]),
                                home=list(start_pose(w, seed)), patrol=a["patrol"] == "true"), node("sim_control"), scen,
        RegisterEventHandler(OnProcessExit(target_action=scen, on_exit=[EmitEvent(event=Shutdown(reason="episode done"))])),
    ]
    if a["log_data"] == "true" and a["out"]:
        acts.append(node("data_logger", out=a["out"], scenario=a["scenario"],
                         detector=a["detector"], memory=a["memory"], seed=seed,
                         v_max=float(a["v_max"])))
    if a["rviz"] == "true":
        acts.append(Node(package="rviz2", executable="rviz2", output="log", parameters=[sim],
                         arguments=["-d", os.path.join(share, "config", "demo.rviz")]))
    return [ExecuteProcess(cmd=gz, output="log"),
            ready, RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=acts))]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()] + [OpaqueFunction(function=setup)])
