#!/usr/bin/env bash
# Run the custom STS3215 gripper as a ROS 2 node (services + /gripper/command topic).
#
#   scripts/gripper_node.sh                  real gripper on /dev/ttyACM0
#   scripts/gripper_node.sh --sim            simulated servos, no hardware
#   options: --port /dev/ttyACM1   --speed 100 (percent, default = fastest)   --config FILE
#
# Then, from another ROS terminal:
#   ros2 service call /toggle_gripper std_srvs/srv/Trigger
#   ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: close}"   # open|close|toggle|off
#   ros2 topic echo /gripper/state
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_throwbot_env.sh"
usage() { sed -n '2,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
case "${1:-}" in -h|--help) usage 0 ;; esac
enter_ros "${BASH_SOURCE[0]}" "$@"

params=()
while [ $# -gt 0 ]; do
  case "$1" in
    --sim) params+=(-p sim:=true); shift ;;
    --port) [ $# -ge 2 ] || die "--port needs a device"; params+=(-p "port:=$2"); shift 2 ;;
    --speed) [ $# -ge 2 ] && is_percent "$2" || die "--speed needs a percentage"; params+=(-p "speed_percent:=$2"); shift 2 ;;
    --config) [ $# -ge 2 ] || die "--config needs a file"; params+=(-p "config:=$(realpath "$2")"); shift 2 ;;
    -h|--help) usage 0 ;;
    *) echo "Unknown option: $1" >&2; usage 2 ;;
  esac
done
ros2 pkg executables ur7e_throw 2>/dev/null | grep -q sts_gripper_node \
  || die "sts_gripper_node is not built: run scripts/build.sh"
note "the FINGERS move on command. Ctrl+C stops the node and leaves the torque as it is; /gripper_torque_off makes them limp"
exec ros2 run ur7e_throw sts_gripper_node --ros-args ${params[@]+"${params[@]}"}
