#!/usr/bin/env bash
# Terminal 2: read the ArUco target, aim, pick the ball and throw it at the tag (lab20 aruco_throw).
#
#   scripts/throw.sh                                    preview only (no robot motion): prints the aim and checks
#   scripts/throw.sh --execute                          run it with EMPTY jaws at 20 % (swing and route)
#   scripts/throw.sh --execute --speed 60               faster swing; the route stays at --transit-speed
#   scripts/throw.sh --execute --ball --speed 100       pick and throw a real ball (asks to confirm)
#   scripts/throw.sh --target 1.189 -0.221 -0.861       a typed target (base_link, m) instead of the camera
#   options: --transit-speed PCT (default 20)  --config FILE (throw_ranges config, default Nov24 v6)
#            --wait S (how long to wait for the target, default 60)  -- ARGS (passed to aruco_throw)
#
# Start after scripts/perception.sh prints HANDOFF (or give --target). Steps wait for ENTER.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_throwbot_env.sh"
enter_ros "${BASH_SOURCE[0]}" "$@"

usage() { sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }
execute=false ball=false speed=20 transit=20 config="$DEFAULT_CONFIG" wait=60 target=() extra=()
while [ $# -gt 0 ]; do
  case "$1" in
    --execute) execute=true; shift ;;
    --ball) ball=true; shift ;;
    --speed) [ $# -ge 2 ] && is_percent "$2" || die "--speed needs 1-100"; speed="$2"; shift 2 ;;
    --transit-speed) [ $# -ge 2 ] && is_percent "$2" || die "--transit-speed needs 1-100"; transit="$2"; shift 2 ;;
    --config) [ $# -ge 2 ] || die "--config needs a file"; config="$(realpath "$2")"; shift 2 ;;
    --wait) [ $# -ge 2 ] && [[ "$2" =~ ^[0-9]+$ ]] || die "--wait needs seconds"; wait="$2"; shift 2 ;;
    --target) [ $# -ge 4 ] && is_number "$2" && is_number "$3" && is_number "$4" || die "--target needs X Y Z (m)"
              target=(--target "$2" "$3" "$4"); shift 4 ;;
    --) shift; extra=("$@"); break ;;
    -h|--help) usage 0 ;;
    *) echo "Unknown option: $1" >&2; usage 2 ;;
  esac
done
[ "$ball" = false ] || [ "$execute" = true ] || die "--ball needs --execute"
need_built
cd "$LAB20"
[ -f "$config" ] || die "config not found: $config"

cmd=(ros2 run ur7e_throw aruco_throw --config "$config" "${target[@]}" --target-timeout "$wait")
if [ "$execute" = true ]; then
  need_robot
  cmd+=(--execute --speed "$speed" --transit-speed "$transit")
  if [ "$ball" = true ]; then
    echo
    echo "  REAL BALL: the arm picks the ball and throws it at ${speed} % swing speed."
    echo "  Clear the throw area and the landing spot, keep the e-stop in hand."
    read -r -p "  Type 'throw' to continue: " answer
    [ "$answer" = throw ] || die "not confirmed"
  else
    cmd+=(--no-ball)
  fi
  note "swing at $speed %, route at $transit %. Every move waits for ENTER."
else
  note "PREVIEW: no robot motion. Add --execute to run it."
fi
cmd+=("${extra[@]}")
note "${cmd[*]}"
exec "${cmd[@]}"
