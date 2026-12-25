#!/bin/bash
# Starts the full Air Bumper SITL demo in a tmux session "demo" (inside the container).
#   window 0 sim     : Gazebo + PX4 SITL + MAVROS (px4_air_bumper.launch)
#   window 1 mapper  : GIE collision-aware map + RViz   (skipped with --no-gie)
#   window 2 airbump : air_bumper_node, imu_detection, add_point_cloud, px4_bridge
# Usage: ab-demo [--no-gie] [--headless]      Detach: Ctrl-b d   Stop all: tmux kill-session -t demo
source /etc/bashrc_airbumper.sh
SESSION=demo
GUI_ARG=""
for a in "$@"; do [ "$a" = "--headless" ] && GUI_ARG="gui:=false"; done
tmux kill-session -t $SESSION 2>/dev/null
pkill -9 gzserver 2>/dev/null; pkill -9 gzclient 2>/dev/null

tmux new-session -d -s $SESSION -n sim
# fcu_url: the upstream launch file uses custom ports (24540/34580); stock PX4 v1.13 SITL
# instance 0 talks MAVLink on 14540/14580.
tmux send-keys -t $SESSION:sim "roslaunch px4 px4_air_bumper.launch fcu_url:=udp://:14540@localhost:14580 $GUI_ARG" C-m

if [[ " $* " != *" --no-gie "* ]]; then
    tmux new-window -t $SESSION -n mapper
    tmux send-keys -t $SESSION:mapper "sleep 15; roslaunch GIE gie_airbumper_sitl.launch" C-m
fi

tmux new-window -t $SESSION -n airbump
tmux send-keys -t $SESSION:airbump "sleep 20; roslaunch ab_px4_bridge airbumper_sitl_demo.launch" C-m

tmux select-window -t $SESSION:airbump
[ -t 1 ] && tmux attach -t $SESSION || echo "tmux session '$SESSION' started (attach: tmux attach -t $SESSION)"
