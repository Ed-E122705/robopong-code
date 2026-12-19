#!/usr/bin/env bash
# Perception experiment: record every ArUco tag in the search sector, then compare estimators.
#
#   scripts/perception_experiment.sh                       sweep the search sector, record, evaluate
#   scripts/perception_experiment.sh --truth FILE          also score against tape-measured pairs
#   scripts/perception_experiment.sh --still               record at the current pose (no motion)
#   scripts/perception_experiment.sh --eval RUN [--truth FILE]   re-evaluate a recorded run only
#   options: --passes N (sweeps, default 2)  --frames N (per stop, default 5)  --step RAD
#            --no-depth  --no-rviz  --config FILE  --stationary-frames N (extra return to best stop)
#   capture: --truth layout.yaml --passes 2 --frames 15 --step 0.06 --stationary-frames 60
#   offline: --eval RUN --full-analysis [--time-budget 1200] [--out DIR] [--truth FILE]
#   workspace: --workspace-truth FILE (two 15-frame sweeps at 0.06 rad, separate offline analysis)
#
# THE ROBOT MOVES (search pose, then a shoulder-pan sweep over search.shoulder_pan_min/max) unless
# --still. Start in tuck (scripts/tuck.sh). Runs are saved to perception_runs/<date_time>/.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_throwbot_env.sh"
enter_ros "${BASH_SOURCE[0]}" "$@"

usage() { sed -n '2,14p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
stationary=0 full=false budget="" out="" workspace=false
truth="" still=false depth=true rviz=true config="" eval_only="" passes=2 frames=5 step=""
while [ $# -gt 0 ]; do
  case "$1" in
    --workspace-truth) [ $# -ge 2 ] || die "--workspace-truth needs a file"; workspace=true; truth="$(realpath "$2")"; shift 2 ;;
    --truth) [ $# -ge 2 ] || die "--truth needs a file"; truth="$(realpath "$2")"; shift 2 ;;
    --still) still=true; shift ;;
    --stationary-frames) [ $# -ge 2 ] && [[ "$2" =~ ^[1-9][0-9]*$ ]] || die "Expected positive frame count"; stationary="$2"; shift 2 ;;
    --full-analysis) full=true; shift ;;
    --time-budget) [ $# -ge 2 ] && [[ "$2" =~ ^[1-9][0-9]*$ ]] || die "Expected positive seconds"; budget="$2"; shift 2 ;;
    --out) [ $# -ge 2 ] || die "--out needs a directory"; out="$2"; shift 2 ;;
    --eval) [ $# -ge 2 ] || die "--eval needs a run folder"; eval_only="$(realpath "$2")"; shift 2 ;;
    --passes) [ $# -ge 2 ] && [[ "$2" =~ ^[0-9]+$ ]] || die "--passes needs a count"; passes="$2"; shift 2 ;;
    --frames) [ $# -ge 2 ] && [[ "$2" =~ ^[0-9]+$ ]] || die "--frames needs a count"; frames="$2"; shift 2 ;;
    --step) [ $# -ge 2 ] && is_number "$2" || die "--step needs radians"; step="$2"; shift 2 ;;
    --no-depth) depth=false; shift ;;
    --no-rviz) rviz=false; shift ;;
    --config) [ $# -ge 2 ] || die "--config needs a file"; config="$(realpath "$2")"; shift 2 ;;
    -h|--help) usage 0 ;;
    *) echo "Unknown option: $1" >&2; usage 2 ;;
  esac
done
if [ "$workspace" = true ]; then
  [ -z "$eval_only" ] && [ "$still" = false ] && [ "$stationary" = 0 ] || die "Workspace mode is for two-pass capture only"
  passes=2 frames=15 step=0.06
fi
if [ "$full" = true ] || [ -n "$out" ] || [ -n "$budget" ]; then
  [ -n "$eval_only" ] || die "Offline analysis needs --eval RUN"
fi
if [ "$stationary" != 0 ]; then
  [ "$still" = false ] && [ -z "$eval_only" ] && [ -n "$truth" ] && [ "$passes" = 2 ] \
    || die "--stationary-frames needs a two-pass capture with --truth FILE"
fi
need_built
export PYTHONNOUSERSITE=1   # system OpenCV, as lab21.launch.py does for the node

evaluate() {
  local eval_args=("$1")
  [ -n "$truth" ] && eval_args+=(--truth "$truth")
  [ "$full" = true ] && eval_args+=(--full-analysis)
  [ -n "$budget" ] && eval_args+=(--time-budget "$budget")
  [ -n "$out" ] && eval_args+=(--out "$out")
  ros2 run aruco_throw_alignment perception_eval "${eval_args[@]}"
}

if [ -n "$eval_only" ]; then
  evaluate "$eval_only"
  exit 0
fi

if [ "$workspace" = true ]; then
  python3 -c 'from aruco_throw_alignment.perception_eval import workspace_truth; import sys; print(workspace_truth(sys.argv[1]))' "$truth"
elif [ -n "$truth" ]; then
  python3 -c 'from aruco_throw_alignment.perception_eval import read_truth; import sys; read_truth(sys.argv[1])' "$truth"
fi
if [ "$stationary" != 0 ]; then
  python3 -c 'import scipy.optimize, matplotlib' || note "For analysis install python3-scipy and python3-matplotlib in ROS"
fi
[ "$still" = true ] || need_robot
folder=perception_runs
[ "$workspace" = false ] || folder=workspace_runs
run_dir="$REPO/$folder/$(date +%Y%m%d_%H%M%S)"
note "Saving recording to $run_dir"
launch_args=(align:=false "launch_rviz:=$rviz" "align_depth:=$depth")
[ -n "$config" ] && launch_args+=("config:=$config")
note "starting camera$([ "$depth" = true ] && echo ' (with aligned depth)'), MoveIt and RViz in the background"
log="/tmp/throwbot_perception_experiment_$$.log"
ros2 launch aruco_throw_alignment lab21.launch.py "${launch_args[@]}" > "$log" 2>&1 &
launch_pid=$!
trap 'note "stopping the camera/MoveIt launch"; kill -INT $launch_pid 2>/dev/null; wait $launch_pid 2>/dev/null' EXIT
note "launch log: $log; waiting 15 s for the camera and MoveIt"
sleep 15

capture_args=(--out "$run_dir" --frames "$frames" --passes "$passes")
[ -n "$truth" ] && capture_args+=(--truth "$truth")
[ "$stationary" = 0 ] || capture_args+=(--stationary-frames "$stationary")
[ "$still" = true ] || capture_args+=(--execute)
[ "$depth" = true ] || capture_args+=(--depth-topic "")
[ -n "$step" ] && capture_args+=(--step "$step")
[ -n "$config" ] && capture_args+=(--config "$config")
[ "$still" = true ] || note "THE ROBOT WILL MOVE. Keep the e-stop in hand."
ros2 run aruco_throw_alignment perception_capture "${capture_args[@]}"
if [ "$workspace" = true ]; then
  python3 -c 'from aruco_throw_alignment.perception_eval import check_capture; import sys; check_capture(sys.argv[1], 0)' "$run_dir"
elif [ "$stationary" = 0 ]; then
  evaluate "$run_dir"
else
  python3 -c 'from aruco_throw_alignment.perception_eval import check_capture; import sys; check_capture(sys.argv[1], int(sys.argv[2]))' "$run_dir" "$stationary"
  note "Next: scripts/perception_experiment.sh --eval $run_dir --full-analysis"
fi
note "run saved in $run_dir"
