# UR7e safe approach handoff

`106a-labs` · `lab20/src/ur7e_throw` · branch `vedant-trhowbot-gpt` · commit `831997c` · 2026-11-17

Replace the unsafe move from tuck to the start of the fitted throw. The fitted path
works offline and is committed. The automatic approach in front of it nearly hit the
back wall, so this document splits its replacement into jobs two people can build at
the same time.

> [!CAUTION]
> **Do not run `fitted_throw --execute` on the robot.**
> The code at `831997c` still contains the unsafe approach. From tuck it turns the base
> 271° the long way round, through the back of the cell. On its last robot run it almost
> hit the back wall. Job 1 below removes it. Offline previews and tests are safe.

## Current state

| Item | Status | Where / detail |
|---|---|---|
| Fitted trajectory from the unfold (frame 56, 9.0 s, release at 3.3 s) | Working offline | `fitted_trajectory.py`, `start_frame` setting |
| `--execute`, `--no-ball`, `--speed PCT` | Reached the robot | `fitted_throw.py`. The slider change was confirmed by the robot. |
| Hardware review gate (profile and execution hashes) | Working | `config/fitted_throw_reviewed.yaml`, approved for yaw 0 only |
| Automatic three-stage approach | **Unsafe, remove** | `FittedRunner.approach()` in `fitted_ros.py`, called from `execute()` |
| Back wall and table model | Missing | The wall position has not been measured |
| Workspace check on this branch | Missing | Exists on `vedant-throwbot`: `check_workspace` in `trajectory.py`, `arm_points` in `grip.py` |
| Gripper grip and release | Out of scope | `fitted_throw` never commands the gripper. Run with empty jaws. |

All 36 package tests pass at this commit. They use stand-ins for ROS, so they say
nothing about clearance in the real cell.

## Why the current approach is unsafe

- **Long-way base turn.** Tuck is at 4.730 rad and the path starts at 0, and joint values
  do not wrap. The base turns −4.73 rad with the gripper about 0.63 m from the base axis.
- **Close to a known stop.** That sweep passes within 2 cm of the point where the robot
  stopped at its workspace limit earlier.
- **Pointless wrist_3 turn.** It moves from −π to +π, a full revolution that winds the
  cable and ends at the same physical orientation.
- **No room check.** Only the hashed path is validated. Approach moves are not checked
  against the wall, table or stop pose.

## Target route

Fold into a compact transit pose, turn the base the short way, flip the wrist there, then
lower into the path's start pose. The return to tuck uses the same legs in reverse.

```text
Tuck -> Leg 1: fold to transit -> Leg 2: turn base -> Leg 3: flip wrist_2 -> Leg 4: lower to start
```

```text
order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3 (rad)

tuck      [ 4.7298, -1.8500, -1.4312, -1.3963,  1.5882, -3.1416]
transit   [ 4.7298, -1.5708,  0.0000, -1.5708,  1.5882, -3.1416]
start     [ 6.2000, -0.8120,  1.7653, -2.0560, -1.5708, -3.1416]   # yaw_rad 6.20, wrist_3 shifted by -2*pi
```

| Leg | Joint moves (rad) | Time at 100% | Max reach | Lowest point | Clear of stop plane |
|---|---|---:|---:|---:|---:|
| 1 Fold to transit | shoulder +0.279, elbow +1.431, wrist_1 −0.175 | 5.4 s | 0.690 m | +0.163 m | 0.628 m |
| 2 Turn base | base +1.470 | 5.5 s | 0.326 m | +0.163 m | 0.628 m |
| 3 Flip wrist_2 | wrist_2 −3.159 | 11.8 s | 0.433 m | +0.163 m | 0.651 m |
| 4 Lower to start | shoulder +0.759, elbow +1.765, wrist_1 −0.485 | 6.6 s | 0.789 m | −0.161 m | 0.567 m |

Total 29.3 s at 100%, about 147 s at `--speed 20`. Heights are relative to the base plane
and the highest tracked point is +1.079 m. Each leg uses a cubic rest-to-rest profile with
peak joint speed 0.4 rad/s and a 3 s minimum: `T = max(1.5 * largest_move / 0.4, 3.0)`.

**Limits of these numbers.** They come from the nominal kinematics in `forward()` with a
0.20 m tool offset. They track joint origins and the ball point only, so they do not model
link thickness, the gripper body, cables, self-collision or the back wall. Leg 1 reaches
further than tuck does (0.690 m against 0.63 m). Treat the transit pose as a proposal until
Job 2 validates it against the measured room.

## Parallel work plan

Job 1 lands first. Jobs 2 and 3 are pure Python and need no robot, so they can start
straight away. Jobs 4 and 5 are done by whoever is in the lab. Agree on the interface below
before splitting up.

| Job | Owner | Needs | Touches |
|---|---|---|---|
| 1 Lock out old approach | Vedant | Nothing | `fitted_ros.py` |
| 2 Room model and clearance check | Friend | Interface; wall pose for final values | New `fitted_workspace.py` |
| 3 Route planner | Friend | Interface | New `fitted_approach.py` |
| 4 Plan branch: yaw and wrist_3 | Vedant | Job 1 | `fitted_trajectory.py`, reviewed config |
| 5 ROS execution and commissioning | Vedant, with friend for integration | Jobs 1 to 4 | `fitted_ros.py`, `fitted_throw.py` |

## Shared interface

Both new modules stay free of ROS imports so they can be tested offline. Keep these names
so the jobs merge cleanly.

```python
# fitted_approach.py
@dataclass(frozen=True)
class Leg:
    name: str
    start: tuple[float, ...]    # six joints, rad
    target: tuple[float, ...]   # six joints, rad
    seconds: float              # duration at 100% slider

def plan_approach(current, path_start, settings) -> list[Leg]: ...
def plan_return(path_end, settings) -> list[Leg]: ...

# fitted_workspace.py
@dataclass(frozen=True)
class Clearance:
    ok: bool
    margin_m: float   # smallest clearance found; negative means a violation
    where: str        # e.g. "flange during Leg 2 (back wall)"

def load_room(settings) -> Room: ...
def check_leg(leg, room, tcp_offset_m, samples=121) -> Clearance: ...
def check_plan(plan, room, samples=1001) -> Clearance: ...
```

New config keys:

```yaml
room:
  back_wall_pose: [ ... six joints captured next to the wall ... ]
  wall_margin_m: 0.15
  table_height_m: null      # height relative to the base plane; measure it
  table_margin_m: 0.10
transit_pose: [4.7298, -1.5708, 0.0, -1.5708, 1.5882, -3.1416]
approach_speed_rad_s: 0.4
```

## Jobs

### Job 1. Lock out the old approach (Vedant, do first)

In `FittedRunner.execute()`, remove the `self.approach()` call and raise `ConfigError` when
the arm is off the start pose. Delete `approach()`, `APPROACH_STAGES` and the two approach
tests in `test_fitted_ros.py`.

**Done when:** `--execute` from tuck exits with an error before any goal is sent, and a test
proves it.

### Job 2. Room model and clearance check (Friend, offline)

- Model the back wall as a vertical plane through the outermost tool point of
  `back_wall_pose`, and the table as a horizontal plane.
- Check the elbow, all wrist frames, the flange and the ball point. Add a radius around the
  gripper (start with 0.08 m) so the tool is not treated as a point.
- Keep the captured stop pose as a second limit:
  `[4.71528435, -0.82115890, -0.61752731, 0.78426330, 1.60245228, -3.14848644]`.
- Use `links` from `forward()`. Do not copy `arm_points` from the other branch without
  testing it: an earlier version had its link labels shifted by one.

**Done when:** tests show the old −4.73 rad base sweep fails, the target route passes with
the real wall pose, and a point just past each plane is rejected.

### Job 3. Route planner (Friend, offline)

- Build the four legs above from any `current` pose within 0.05 rad of tuck or transit.
  Refuse any other start pose.
- Reject a base move larger than π, so the long way round can never be planned.
- Skip legs that move less than 0.01 rad. Make `plan_return` use the same transit pose.

**Done when:** each leg moves only its listed joints, the final target equals `path_start`,
and every leg passes `check_leg`.

### Job 4. Plan branch: yaw and wrist_3 (Vedant, offline)

- Set `yaw_rad: 6.20`. This points about 4.7° from yaw 0 and keeps 0.08 rad from the ±2π
  base limit.
- Add a `wrist_3_turns: -1` setting that subtracts 2π from wrist_3 across the path, and
  include it in `execution_fingerprint`.
- Keep the default `fitted_throw.yaml` hash unchanged. Reset `approved` to false and update
  the hash in the reviewed config.

**Done when:** the start pose matches the route table, path speeds are unchanged, and
`check_plan` passes.

### Job 5. ROS execution and commissioning (Vedant and friend, on robot)

- Execute legs with the existing `move_joints()`. Before any motion, validate the whole
  sequence: approach, path and return.
- Print each leg's joints, time and clearance, then wait for ENTER. Stop on tracking faults,
  stale joint states or a rejected goal.
- Add `--approach-only`, so the route can be tested without playing the throw.

**Done when:** the commissioning sequence below passes.

## Commissioning on the robot

1. Measure the wall: jog the gripper near the back wall on the pendant, run
   `ros2 run ur7e_throw capture_pose home`, and store the printed joints as `back_wall_pose`.
   The command only prints the pose.
2. Measure the table height relative to the robot base.
3. Keep one person on the emergency stop. Clear the cell and use an empty gripper.
4. Run `--approach-only --speed 10`, one leg at a time, and watch the cable and gripper on
   Legs 3 and 4.
5. Repeat at `--speed 20`, including the return to tuck.
6. Complete the hardware review, then play the path with `--execute --no-ball --speed 20`.

## Setup

```bash
git fetch origin
git switch vedant-trhowbot-gpt          # commit 831997c or newer
git switch -c safe-approach/<your-name>

distrobox enter ros2
cd lab20
rm -rf build/ur7e_throw install/ur7e_throw   # needed after switching branches or adding config files
colcon build --symlink-install --packages-select ur7e_throw
source install/setup.bash

(cd src/ur7e_throw && python3 -m pytest -q test)
ros2 run ur7e_throw fitted_throw --config src/ur7e_throw/config/fitted_throw_reviewed.yaml   # offline preview
```

The robot terminal also needs `EE106_UR_ROBOT_IP` and the course bringup running.

## Open decisions

| Decision | Recommendation | Owner |
|---|---|---|
| Scripted transit route or MoveIt planning with wall and table collision objects | Build the scripted route first. Add MoveIt later if the self-collision risk needs it. | Vedant |
| Throw direction | Yaw 6.20 throws about 90° to the side of the earlier throws. Confirm that area is clear. | Vedant |
| Gripper model radius | Start at 0.08 m and measure the real Hand-E with its fingers and camera mount. | Friend |
