# ArUco perception → pick-and-throw integration

This connects lab21's `aruco_throw_alignment` package, from the `perception` branch, to lab20's
throwing stack. The robot finds an ArUco tag, aims at it, picks a ball and throws it at the tag.

The `perception` branch was merged into `vedant-throwbot-gpt-v2` (merge commit `38ef54d`). It only
added `lab21/`, so there were no conflicts.

## Contents

- [What happens in a run](#what-happens-in-a-run)
- [Running it](#running-it)
- [How the target becomes a throw](#how-the-target-becomes-a-throw)
- [What changed](#what-changed)
- [Checks and limits](#checks-and-limits)
- [Troubleshooting](#troubleshooting)
- [Tests and what is not yet verified](#tests-and-what-is-not-yet-verified)

## What happens in a run

```
lab21  aruco_throw_alignment   (terminal 1)
  scan the base range -> pick a tag ID -> centre it -> estimate the target
  -> publish /throw_target/pose (base_link) -> HANDOFF: stop, keep publishing
                                    |
lab20  aruco_throw             (terminal 2)
  read /throw_target/pose
  -> aim: (x, y, z) -> --range, --base-angle        (ur7e_throw/aim.py)
  -> checked route from where the scan left the arm -> throw start pose
  -> pick the ball (down, grip, up) -> back to the start pose
  -> throw at the tag
  -> prompt: p next ball at the same tag | ENTER start pose | t tuck | q stay
```

## Running it

**Before you start:**
1. Bring up the robot driver and activate the Hand-E.
2. Run `export EE106_UR_ROBOT_IP=<robot ip>` in every terminal that moves the robot.
3. Put the arm in tuck: `ros2 run ur7e_utils tuck`.

**Build both workspaces:**

```bash
cd 106a-labs/lab20 && colcon build --symlink-install && source install/setup.bash
cd ../lab21        && colcon build --symlink-install && source install/setup.bash
```

**Terminal 1 (lab21).** Under `ros2 launch` the node cannot read typed input, so give its answers
on the command line:

```bash
ros2 launch aruco_throw_alignment lab21.launch.py execute:=true handoff:=true yes:=true target_id:=3
```

To answer the prompts by hand instead, start only the camera, MoveIt and RViz from the launch file,
and run the node in a normal terminal:

```bash
ros2 launch aruco_throw_alignment lab21.launch.py align:=false
ros2 run aruco_throw_alignment align --execute --handoff        # another terminal
```

**Terminal 2 (lab20).** Start this after terminal 1 prints `HANDOFF`, and leave terminal 1 running
until terminal 2 has printed the target. Preview first, then add `--execute`:

```bash
ros2 run ur7e_throw aruco_throw --config src/ur7e_throw/config/Nov24/throw_range_v6_0p8_to_1p7m.yaml
ros2 run ur7e_throw aruco_throw --config src/ur7e_throw/config/Nov24/throw_range_v6_0p8_to_1p7m.yaml \
    --execute --no-ball --speed 20 --transit-speed 20
```

**Without the camera:** `--target X Y Z` stands in for the topic. Values are metres in `base_link`.

```bash
ros2 run ur7e_throw aruco_throw --config ... --target 1.189 -0.221 -0.861
```

**In the sim:** `aruco_throw` prints the `--range` and `--base-angle` it chose. Pass those to the
pick-and-throw sim:

```bash
python3 src/ur7e_sim/play_pick.py --config src/ur7e_throw/config/Nov24/throw_range_v6_0p8_to_1p7m.yaml \
    --range 1.2075 --base-angle -12.04
```

## How the target becomes a throw

Only the target's position is used, not the tag's orientation. Their node publishes it as the tag
centre plus `marker_to_goal`, in `base_link`. The throw config is a family of throws
(`throw_ranges:` table) controlled by two parameters:

- `--range`: which throw of the family (its landing distance at the sim floor).
- `--base-angle`: the throw direction. The whole swing turns about the base axis.

`ur7e_throw/aim.py` works them out from the target (x, y, z):

| Step | What it computes |
|---|---|
| 1. Release | For a throw of the family at base angle 0: the ball's position, velocity and spin when it leaves the jaws. Taken at the Hand-E grasp centre (0.1425 m along the tool axis, from the sim's model), on the swing as the robot plays it (`robot_limits` flange-speed cap), spin = the hand's angular velocity. |
| 2. Flight | Flown with the contact sim's air model (drag, Magnus lift, spin damping) until it comes down through the target's height z. With no correction this lands within 0.2–0.5 cm of every row's contact-sim landing, so it holds at any height. |
| 3. Throw plane | The vertical plane through the release point (the tool TCP) along the ball's horizontal release direction. It sits about 4.7 cm to the side of the base axis (the UR's shoulder and wrist offsets), and turning the base keeps that offset. |
| 4. Range | The throw whose ball comes down through z at the target's distance `r = hypot(x, y)` from the base axis: interpolated between the table rows at that height, then refined on the real swing at that range to within 1 mm. A higher target needs a longer throw for the same distance, because the ball is still high when it gets there. |
| 5. Base angle | The turn that puts the throw plane through the target: `base_angle = bearing(target) - bearing(landing point at base angle 0)`, i.e. `bearing + asin(e / r) - plane heading`. `aruco_throw` prints the plane's offset and how far the turned plane passes from the target (about 1.5 mm, the sideways curve from the ball's spin). |
| 6. Check | Joint limits, back wall, floor, arm-against-itself, and the pick route. |

The rows' `sim_landing_m` / `sim_heading_deg` are still used, for the small rest the model does not
explain (at most about 0.5 cm at the floor), split along and across the plane and scaled by the
flight time to the target height.

Example, tag 3 as seen on the robot on 2026-11-25, at (1.189, −0.221, −0.861) m: 1.209 m from the
base axis, bearing −10.5° → `--range 1.2075 --base-angle −12.04`. The throw plane is 4.7 cm off the
base axis and, turned, passes 1.5 mm from the tag.

**Frames, checked 2026-11-25:** lab20's kinematics (`forward()`) equal ROS's `base_link → tool0`
from the UR7e URDF exactly, and the MuJoCo sim's world is `base_link` raised 0.9 m with no rotation.
So the ArUco target, the planner and the sim use the same `base_link`.

## What changed

### lab21 (`aruco_throw_alignment`)

| Change | Where |
|---|---|
| `--handoff` / `handoff:=true`: stop after publishing the target (no backswing) and keep it published | `alignment_node.py`, `lab21.launch.py` |
| `--target-id N` / `target_id:=N`: choose the tag without a prompt; stop with the found IDs if it was not seen | `alignment_node.py`, `lab21.launch.py` |
| `align:=false`: start the camera, MoveIt and RViz only, to run the node in a normal terminal | `lab21.launch.py` |
| The RealSense include now gets only `publish_tf:=false`, which ends the "Parameter … is not supported" warnings | `lab21.launch.py` |
| `tools/find_tags.py`: shows which tag families and IDs the camera sees, and whether the scan accepts them | new |
| Hand-off section | `README.md` |

Default behaviour is unchanged: without these flags the node asks its questions and moves to its
backswing as before.

### lab20 (`ur7e_throw`, `ur7e_sim`)

| Change | Where |
|---|---|
| Aiming: target → `--range`, `--base-angle`, as in [How the target becomes a throw](#how-the-target-becomes-a-throw): the base angle puts the TCP's throw plane through the target, the range is solved at the target's height. Pure numpy, no ROS or MuJoCo; it caches each throw's release state. Rewritten 2026-11-25 (grasp centre, robot slowdown, spin, refinement on the real swing). | `ur7e_throw/aim.py` (new) |
| `aruco_throw` command: read `/throw_target/pose` (or `--target`), aim, then run `pick_throw` with those values | `ur7e_throw/aruco_throw.py` (new), `setup.py` |
| `route_from_pose`: the upright → base → lower route from any current pose, fully checked before it moves | `fitted_transit.py` |
| `AimedPickRunner`: as `pick_throw`, but falls back to `route_from_pose` when the arm is not near tuck or the start pose | `pick_ros.py` |
| `sim_heading_deg` per range-table row (contact-sim landing direction), now also written by the generator | `config/Nov24/throw_range_v6_0p8_to_1p7m.yaml`, `whip.py`, `make_range_family.py` |
| Shared fake-ROS test fixture | `test/conftest.py` (new) |

## Checks and limits

- **Distance from the base axis, by target height** (base_link z; the sim floor is −0.88 m):

  | Target z | Reachable |
  |---|---|
  | −0.88 m (sim floor) | 0.80–1.71 m |
  | −0.60 m | 0.77–1.61 m |
  | −0.40 m | 0.74–1.52 m |
  | −0.20 m | 0.71–1.42 m |
  | 0.00 m (base height) | 0.65–1.27 m |
  | +0.10 m | 1.03–1.12 m only |

  Out-of-reach targets are refused, and the message gives the reachable span at that height.
- **Direction:** −25° to +45° and +115° to +180° with the pick (about −25° to +180° for
  `fitted_throw` alone). Toward −y the route hits the back wall's margin. Between about +50° and
  +110° the throw's start pose sits over the pick spot.
- **Route from the scan pose:** checked from the exact current pose against the wall, floor, arm and
  joint limits. It passed from the search pose for base angles 3.5–5.8 rad. The camera bracket is
  not in the model, so watch the first raise to upright.
- **Accuracy in the contact sim (2026-11-25, 33 targets, miss where the ball comes down through the
  target's height):** at most 0.26 cm from the sim floor up to 0.4 m below the base, and at most
  0.9 cm at the base's own height. The earlier aiming (20 cm ball point, swing at planned speed,
  floor-only correction) missed by up to 2.8 cm at 0.4 m below the base, always long. Full
  pick-and-throw sims (route, pick, carry, throw) for three tags at different heights and bearings
  picked and held the ball and missed by at most 0.11 cm. Not included: the camera's position error
  (published as the pose covariance, and printed by `aruco_throw`), and real-robot effects such as
  gripper release timing.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Prompt never appears, or typing does nothing | Under `ros2 launch` the node has no terminal. Use `yes:=true target_id:=N`, or `align:=false` plus `ros2 run … align`. |
| "Environment scan found no configured ArUco tags" | The scan only accepts `markers.dictionary` (`DICT_5X5_250`) and IDs listed under `markers.targets` with their size; others are dropped without a log line. Run `tools/find_tags.py` to see what the camera sees. |
| Tags never in view | At the search pose the camera looks 72° below horizontal from 0.69 m up, so it sees a ring about 0.7 m out. Re-teach with `capture_pose search`. |
| "No target on /throw_target/pose" | Terminal 1 was not run with `handoff:=true`, has not finished, or was stopped. |
| "route from the current pose fails a check" | Tuck the arm (`ros2 run ur7e_utils tuck`) and run again. |
| `Found empty JointState message`, `above the maximum bounds` | MoveIt noise; the plans succeed. |
| `align` dies with exit code -11 right after "Camera intrinsics received" | A broken pip OpenCV in `~/.local` segfaulted in `cv2.aruco.detectMarkers` (fixed 2026-11-25: it was uninstalled, and `lab21.launch.py` starts `align` with `PYTHONNOUSERSITE=1` so it always uses the system OpenCV that ROS is built with). If it comes back, check `python3 -c "import cv2; print(cv2.__file__)"` inside the ROS environment: it should be `/usr/lib/python3/dist-packages`. |
| Tag z ≈ −0.86 m for a tag on the floor | The base may be mounted about 0.86 m up, not the `mount_height_m: 0.72` in the configs. That value only feeds the floor-clearance check, so the check is more cautious than it needs to be. Measure the base height and set the value to match. |

## Tests and what is not yet verified

**Tests:**
- `ur7e_throw`: 121 tests. The aiming ones cover: the air-model constants and the grasp-centre offset
  match the sim; the flight model alone reproduces every row's contact-sim landing (< 0.8 cm); the
  turned throw plane passes within 4 mm of the target; rows round-trip; bearing and height;
  out-of-reach refusal. Also the route from the scan pose, the runner fallback and the command.
  The one known failure is `v5_grip.yaml`'s gripper values (`squeeze_mm` 4 is not above
  `accept_below_mm` 5), which is unrelated.
- Sim and playground: 12 tests.
- lab21: 11 of 12 pass in the ROS container. The detector tests now also run on ROS's OpenCV 4.5
  (`drawMarker` when `generateImageMarker` is missing). The remaining failure,
  `test_config.py`, still expects the old marker IDs `[5, 7]`; `alignment.yaml` now lists
  `[1, 5, 10, 2, 11]`.

**Verified on the robot:** the scan found tag 3, and with `target_id:=3` it moved to the tag's
bearing.

**Not verified yet:**
- The full hand-off on the robot: centring, the `HANDOFF` message, then `aruco_throw` reading the
  topic and running.
- `aruco_throw` starting ROS twice in one process: once to read the target, once to run the robot.
- `find_tags.py` with the camera. It starts (`--help`) in the ROS container; it has not looked at a
  real image yet.
- Whether lab21's published tag position is right. The throw goes exactly where that position says,
  so check it once: put a tag down, measure its x, y, z from the base, and compare with the
  `ArUco target (base_link)` line that `aruco_throw` prints.

**Checked in the ROS container (2026-11-25):** `lab21.launch.py` builds, and `--show-args` lists only
lab21's and MoveIt's arguments, so the RealSense include no longer receives the CLI arguments.
