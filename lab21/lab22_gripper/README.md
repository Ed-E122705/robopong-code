# Custom STS3215 gripper

Three Feetech STS3215 servos (IDs 6, 3, 4) on a Waveshare bus-servo adapter, USB `1a86:55d3`
→ `/dev/ttyACM0`, 1 Mbaud, jumper on **B**, 12 V on. Only **c105-8** has the USB permission rule.

| File | What |
|---|---|
| `lab20/src/ur7e_throw/ur7e_throw/sts_gripper.py` | Driver. Same methods as the Hand-E driver (`hande.py`) |
| `lab20/src/ur7e_throw/config/sts_gripper.yaml` | Calibration + grip settings (`gripper:` block) |
| `lab20/src/ur7e_throw/tools/sts_gripper_check.py` | Bring-up / verification tool (`scripts/gripper_check.sh`) |
| `lab20/src/ur7e_throw/ur7e_throw/sts_gripper_node.py` | ROS 2 node: services + `/gripper/command` topic (`scripts/gripper_node.sh`) |
| `lab20/src/ur7e_throw/test/test_sts_gripper.py` | Unit tests on a simulated servo bus (`ur7e_throw/sts_sim.py`) |

## Bring-up, in order (arm stopped)

```bash
scripts/gripper_check.sh scan             # read only: every ID answers, voltage, limits
scripts/gripper_check.sh limits --fix     # if the angle limits block the calibrated range
scripts/gripper_check.sh calibrate        # only if fingers were re-mounted; paste the output into the yaml
scripts/gripper_check.sh verify           # empty: torque-on, open/close cycles, empty-grip, release timing
scripts/gripper_check.sh verify --ball    # ... plus a real ball grip; prints the stroke_mm to use
scripts/gripper_check.sh toggle           # ENTER = open/close, q = torque OFF + quit
scripts/gripper_check.sh latency          # release timing -> opening_delay_seconds
```

Add `--sim` to any command to rehearse it with no hardware.

## ROS 2 node

```bash
scripts/build.sh                 # once, to install the sts_gripper_node entry point
scripts/gripper_node.sh          # real gripper (--sim for none, --speed 100, --port ...)
```

| Interface | Type | What |
|---|---|---|
| `/toggle_gripper` | `std_srvs/Trigger` | open if closed, close if open (same name as the course Hand-E node) |
| `/open_gripper`, `/close_gripper` | `std_srvs/Trigger` | answer when the move has finished |
| `/gripper_torque_off` | `std_srvs/Trigger` | fingers limp; the next command turns the torque back on |
| `/gripper/command` | `std_msgs/String` in | `open`, `close`, `toggle`, `off` |
| `/gripper/state` | `std_msgs/String` out, latched | `open`, `closed`, `holding` (stalled on an object), `off`, `error: ...` |

```bash
ros2 service call /toggle_gripper std_srvs/srv/Trigger
ros2 topic pub --once /gripper/command std_msgs/msg/String "{data: close}"
ros2 topic echo /gripper/state
```

At start-up the node turns the torque on holding the fingers where they are (no motion).
Ctrl+C leaves the torque as it is. Only one program may use `/dev/ttyACM0` at a time: stop
the node before `gripper_check.sh` or a throw that drives the STS gripper itself.

## Using it in a throw

Copy the `gripper:` block of `config/sts_gripper.yaml` into the throw config (replacing the
Hand-E one). `fitted_throw` / `pick_throw` / `aruco_throw` then build the STS driver via
`fitted_ros.make_gripper`; nothing else changes. Re-measure `opening_delay_seconds` with
`latency` (the old value is the Hand-E's) and set `stroke_mm` from `verify --ball`.

Ready-made: `config/range_v6_sts/` (all ten range throws) and `config/Nov24_sts/` (the range
table for `pick_throw` / `aruco_throw`) are the v6 throws with this gripper: same swings as
`range_v6/` and `Nov24/`, which stay the Hand-E ones. `tools/make_sts_configs.py` makes them from
the gripper block in `range_v6_sts/throw_range_1p30m.yaml`: tune it there and rerun. The fingers
cage the ball (they never stall on it), so run with `--no-ball` and put the ball in at the
"Jaws must be EMPTY" prompt. `opening_delay_seconds: 0.06` is an estimate until `latency` is run.

The scripts' `need_robot` still asks for `EE106_UR_ROBOT_IP` (it was for the Hand-E); keep it set.
Closing the driver leaves the torque ON, so a held ball is never dropped by a shutdown.
