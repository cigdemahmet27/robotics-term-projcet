#!/bin/bash
# launch-prefix helper: air_bumper_node asks "Enter 1 -> Normal flight, 2 -> Collision reaction"
# on stdin at startup. Usage: feed_stdin.sh <answer> <command...>
answer="$1"; shift
echo "$answer" | exec "$@"
