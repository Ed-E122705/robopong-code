# ArUco perception → RL policy throw

Branch `rl-perception-merge` = `vedant-throwbot-gpt-v2` (lab21 ArUco perception + the fitted
pick-and-throw) merged with `lakshya_rl` (the NP-Throw jerk-residual policy in
`lab20/src/ur7e_sim/rl`). The two sides touched different files, so the merge had no conflicts.
This document covers what was added on top so the policy can throw at a tag the camera found.

## Pipeline

```
lab21 aruco_throw_alignment  (scripts/perception.sh, unchanged)
  scan -> centre on the tag -> publish /throw_target/pose (base_link) -> HANDOFF
                                   |
rl.robot --aruco             (scripts/rl_throw.sh)
  read the tag (x, y, z)
  -> rl/aim_target.py: which policy bin (distance, angle) brings the ball down through the tag
  -> policy mean action -> jerk residual on the v6 swing -> the same checks as the family throw
     (joint limits, flange cap, checked route, pick pose)
  -> route from where the scan left the arm -> pick -> throw -> p: next ball
```

## Commands

Test offline first (no robot, no ROS). Every target is aimed, checked and thrown in the MuJoCo
contact cell; the exit status is 0 only if all of them land within 5 cm:

```bash
scripts/rl_sim.sh 1.20 0.05 -0.88              # one tag position, base_link metres
scripts/rl_sim.sh 1.20 0.05 -0.88 --view       # watch it
scripts/rl_sim.sh --sweep 40                   # random floor targets in the trained range
scripts/rl_sim.sh --sweep 40 --z -0.75         # tags on a raised surface
```

On the robot, two terminals (or `scripts/pick_and_throw.sh --tag 3 --rl ...` in tmux):

```bash
scripts/perception.sh --tag 3                          # terminal 1: scan, publish, HANDOFF
scripts/rl_throw.sh                                    # terminal 2: preview the aim and checks
scripts/rl_throw.sh --show                             #   tuck, pick and throw in the sim
scripts/rl_throw.sh --execute                          #   empty jaws, swing 100 %, route 20 %
scripts/rl_throw.sh --execute --ball                   #   real ball (asks to confirm)
scripts/rl_throw.sh --target 1.20 0.05 -0.88 --show    # typed target, no camera
```

`--speed` below 100 plays the trained swing more slowly, so the ball lands short. Treat
slow runs as route and clearance checks only.

The RL code runs on `lab20/src/ur7e_sim/.venv/bin/python` (or `THROWBOT_RL_PYTHON`). To read the
tag or move the robot, that Python must also import `rclpy`, so it must be Python 3.10 (ROS Humble).

## How a tag becomes a policy bin (`rl/aim_target.py`)

The policy was trained to land in a 10 cm bin on the sim floor: the ball centre 0.02 m above the
floor, base_link z = −0.88 m. The sim's x and y are base_link's, the same as `ur7e_throw/aim.py`.

- **Tag at floor height:** the bin is the tag, `distance = hypot(x, y)`, `angle = atan2(y, x)`.
- **Tag at another height:** the ball crosses the tag's height before (raised tag) or after the
  floor bin. Starting from the policy's release state, `ur7e_throw.aim.fly` (drag, Magnus, spin,
  the same model `aruco_throw` uses) gives the offset between crossing the tag height and crossing
  the floor. The bin moves by that offset until the predicted crossing is on the tag. The policy's
  training covers the floor landing; the model supplies only the height correction (3–6 cm for a
  tag 13–18 cm above the floor).
- **Out of range:** a bin outside the trained range (0.80–1.70 m, −8° to +12°) is refused, not
  extrapolated.

## Changes to Lakshya's files

- `rl/robot.py`
  - New `--target X Y Z` and `--aruco` options. They are alternatives to `--distance` and `--angle`.
  - The pick loop now subclasses `AimedPickRunner`, so it can start from the scan pose.
  - **Fix:** bins left of about +5.8° used to put `shoulder_pan` past +2π, so `validate` rejected
    them. `PolicyPlan` now goes one base turn back, as the family configs do, and `policy_plan()`
    turns the route's via pose with it. Without the via-pose turn, the route to the start crossed
    the back-wall margin.
- `rl/robot.py`: also threads a height policy's bin height through `build()` and the pick loop.
- `rl/watch.py`: `play_swing(..., land_z=0.02)` can score a landing at another height, next to
  Lakshya's later `target=` and `frame_observer=` arguments. The default is unchanged, so
  training is unaffected.

## Results (contact sim, macOS, MuJoCo 3.17; not yet on the robot)

Same sweeps for both checkpoints (`scripts/rl_sim.sh --sweep 40 --seed 7` on the floor,
`--sweep 40 --seed 3 --z -0.75` raised):

| Checkpoint | Targets | In the bin | Miss median / max | Refused by the checks |
|---|---|---|---|---|
| `policy_45min.npz` (first run) | floor | 36/40 | 0.46 / 1.88 cm | 4 |
| `policy_45min.npz` | z −0.75 | 37/40 | 0.60 / 2.43 cm | 3 |
| `policy.npz` (second checkpoint, current) | floor | 35/40 | 0.25 / 1.38 cm | 5 |
| `policy.npz` | z −0.75 | 36/40 | 0.29 / 0.79 cm | 4 |

Every target that passed the checks landed in the bin. The refusals come from the policy, not
the aiming:

- **Short bins with the current checkpoint (under ~0.92 m):** the swing needs 1.4–2.0 m/s at the
  flange, above the 1.35 m/s cap. On the robot, the speed cap would slow that swing, so the ball
  would land short. `rl.robot` only prints a WARNING for this; the test harness refuses it.
  The first checkpoint failed the same bins on self-clearance and wrist_1 speed instead.
  Training scores the residual's joint speed and acceleration but not its flange speed. This is
  probably worth adding to the reward.
- **The far raised corner (~1.66 m):** just over the limits (1.36 m/s flange now; elbow
  acceleration before).
- **The perception docs' example tag (1.189, −0.221, −0.861):** it is at −10.5°, outside the
  trained −8° limit.

## Checkpoints

`rl.robot` and `scripts/rl_*.sh` load `outputs/rl/policy.npz` by default. Pass `--policy FILE`
to use another one. A height policy (`rl.train --height`, saved to `outputs/rl_z/policy.npz`,
three inputs) is detected automatically. It gets the tag's height as the bin height (sim world
z = base_link z + 0.9, 0–2 m) instead of the floor bin plus the flight-model correction.
`outputs/rl_trajectory_*` is Lakshya's separate from-scratch attempt; it is not this policy's
format.

Tests: `cd lab20/src/ur7e_sim && PYTHONPATH=../ur7e_throw:. .venv/bin/python -m pytest -q test_rl_pipeline.py`
(13 tests). Three tests in `test_playground.py`, `test_joint_limits.py` (imports a missing `sim`
module) and `test_safe_throw.py::test_v5_grip...` already failed on both parent branches.

## Not yet verified

- On the robot: the tag read, the route from the scan pose, the pick and the policy swing. The
  pan branch change also makes the base turn the long way from tuck for bins left of ~+5.8°.
- Whether the lab Python can import both `mujoco` and `rclpy`.
- Contact-sim accuracy compared with real landings.
