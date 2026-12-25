#!/usr/bin/env bash
# Collision-memory demo (C2 vs. Air Bumper's permanent memory), same world and oracle detector.
#   ./demo.sh record [door|detour]             both runs side by side -> demo/<scenario>.mp4
#   ./demo.sh live [c2|permanent] [door|detour]  one run with the Gazebo and RViz windows
# TAU=<s> changes tau_invisible. Default 60 s for `door` so the video is short; the proposal's
# value is 600 s (TAU=600 DURATION=480 ./demo.sh record door takes about 8 minutes).
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -d "$HERE/ros2_ws/install/bump_memory" ] || "$HERE/ros.sh" build

episode() {   # memory scenario ros_domain [launch args]
    local mem=$1 scn=$2 dom=$3 tau=${TAU:-600}; shift 3
    [ "$scn" = door ] && tau=${TAU:-60}
    ROS_DOMAIN_ID=$dom GZ_PARTITION="bump_$dom" "$HERE/ros.sh" ros2 launch bump_memory demo.launch.py \
        memory:="$mem" scenario:="$scn" tau_invisible:="$tau.0" duration:="${DURATION:-64}.0" "$@"
}

record_one() {   # memory scenario ros_domain out ; retries if the simulation did not start
    for try in 1 2 3; do
        episode "$1" "$2" "$3" out:="$4/$1" > "$4/$1.log" 2>&1 || true
        [ -f "$4/$1/summary.json" ] && return 0
        echo "'$1' did not start (attempt $try), retrying ..."
    done
    return 1
}

case "${1:-}" in
record)
    scn=${2:-door}; out="$HERE/results/$scn"
    rm -f "$out"/{permanent,c2}/{episode.mp4,summary.json,log.csv}
    mkdir -p "$out" "$HERE/demo"
    echo "Recording '$scn' with both memories (up to ${DURATION:-64} s of flight) ..."
    record_one permanent "$scn" 61 "$out" & a=$!
    record_one c2 "$scn" 62 "$out" & b=$!
    wait $a $b || true
    for m in permanent c2; do
        [ -f "$out/$m/summary.json" ] || { echo "Run '$m' failed, see $out/$m.log"; exit 1; }
    done
    "$HERE/ros.sh" ffmpeg -loglevel error -y -i "$out/permanent/episode.mp4" -i "$out/c2/episode.mp4" \
        -filter_complex "[0][1]hstack" -pix_fmt yuv420p -crf 20 "$HERE/demo/$scn.mp4"
    cat "$out"/permanent/summary.json "$out"/c2/summary.json
    echo; echo "Video: $HERE/demo/$scn.mp4"
    ;;
live)
    episode "${2:-c2}" "${3:-door}" 63 gui:=true rviz:=true record:=false ;;
*)  sed -n '2,6p' "$0" ;;
esac
