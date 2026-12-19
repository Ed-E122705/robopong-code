#!/usr/bin/env bash
# Scan once, then prompt for discovered ArUco IDs. Each selection is centered and published
# on /throw_target/pose before the next prompt. Type q to quit.
#
#   scripts/perception_new.sh
#   scripts/perception_new.sh --dry   # check startup without scanning or moving
#   options: --no-rviz   --config FILE (lab21 alignment.yaml)
#
# THE ROBOT MOVES unless --dry. Start in tuck (scripts/tuck.sh).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_throwbot_env.sh"
usage() { sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
case "${1:-}" in -h|--help) usage 0 ;; esac
enter_ros "${BASH_SOURCE[0]}" "$@"

dry=false rviz=true config=""
while [ $# -gt 0 ]; do
  case "$1" in
    --dry) dry=true; shift ;;
    --no-rviz) rviz=false; shift ;;
    --config) [ $# -ge 2 ] || die "--config needs a file"; config="$(realpath "$2")"; shift 2 ;;
    -h|--help) usage 0 ;;
    *) echo "Unknown option: $1" >&2; usage 2 ;;
  esac
done
need_built
[ "$dry" = true ] || need_robot

node_args=(--repeat-targets --yes)
[ "$dry" = true ] || node_args+=(--execute)
[ -z "$config" ] || node_args+=(--config "$config")

# Run the alignment node in the foreground so it can read the operator's input.
launch_log="/tmp/throwbot_lab21_launch_$$.log"
ros2 launch aruco_throw_alignment lab21.launch.py align:=false "launch_rviz:=$rviz" > "$launch_log" 2>&1 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" 2>/dev/null || true' EXIT
trap 'exit 130' INT
note "launch log: $launch_log; waiting 15 s for the camera and MoveIt"
sleep 15
[ "$dry" = true ] || note "THE ROBOT WILL MOVE. Keep the e-stop in hand."
PYTHONNOUSERSITE=1 ros2 run aruco_throw_alignment align "${node_args[@]}"
