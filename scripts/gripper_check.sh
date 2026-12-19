#!/usr/bin/env bash
# Verify / bring up the custom STS3215 gripper (no ROS needed; runs on the host).
#
#   scripts/gripper_check.sh verify            full step-by-step check (empty gripper)
#   scripts/gripper_check.sh verify --ball     ... and grip the real ball at the end
#   scripts/gripper_check.sh scan | limits [--fix] | calibrate | toggle | grip | latency
#   add --sim to rehearse without hardware, --port /dev/ttyACM1 to change the port
#
# The arm never moves. The FINGERS do (except scan / limits / calibrate).
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in ""|-h|--help) sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;; esac
exec python3 -B "$here/../lab20/src/ur7e_throw/tools/sts_gripper_check.py" "$@"
