# Lab 20: UR7e Dry Throw Test

This workspace captures three taught joint poses and runs a guarded,
empty-gripper trajectory through them. Start slowly. This software is not a
safety controller: clear the robot's entire swept volume, keep the pendant and
emergency stop immediately accessible, and use the physical speed slider.

Do not put a ball in the gripper during the initial tests.

## 1. Enter ROS and build

From the repository root on the host:

```bash
distrobox enter ros2
cd lab20
colcon build --symlink-install
source install/setup.bash
```

Open each additional terminal with `distrobox enter ros2`, then run:

```bash
cd lab20
source install/setup.bash
```

The course robot setup must already be running. Check it before touching the
robot:

```bash
ros2 topic echo --once /joint_states
ros2 action info /scaled_joint_trajectory_controller/follow_joint_trajectory
ros2 control list_controllers
```

`/joint_states` should print a message, and the scaled trajectory controller
should be listed.

## 2. Capture the three freedrive poses

The editable pose file is:

```text
src/ur7e_throw/config/throw_poses.yaml
```

For each pose, use the pendant/course procedure to put the robot in freedrive,
guide it into position, hold it still, and run the matching command:

```bash
ros2 run ur7e_throw capture_pose backswing
ros2 run ur7e_throw capture_pose release
ros2 run ur7e_throw capture_pose follow_through
```

The command reads the live `/joint_states` topic and prints the six joints in
the required order. It produces a line like:

```yaml
  backswing: [1.23400000, -1.45600000, 1.10200000, -1.22100000, -1.57000000, 0.02000000]
```

Paste each printed line over the corresponding `null` line under `poses:` in
`src/ur7e_throw/config/throw_poses.yaml`. Do not reorder values from the raw
`/joint_states` output; the capture node performs that reordering for you.

The commands below pass this source file explicitly, so edits are used without
rebuilding.

## 3. Preview without moving

Preview is the default and does not initialize ROS or send commands:

```bash
ros2 run ur7e_throw dry_throw \
  --config src/ur7e_throw/config/throw_poses.yaml
```

The preview rejects missing values, non-finite numbers, position-limit
violations, and trajectories whose sampled cubic interpolation exceeds the
configured speed or acceleration limits. It prints per-joint peaks and the
commanded joint velocity at the release waypoint.

The limits and intentionally slow initial timing are in
`config/throw_poses.yaml`. The broad `position_min` and `position_max` values
only catch malformed input; confirm installation-specific limits with the lab
staff before increasing speed.

## 4. Execute an empty-gripper dry test

Exit freedrive, clear the workspace, lower the physical speed slider, and keep
an operator at the pendant. Then run:

```bash
ros2 run ur7e_throw dry_throw \
  --config src/ur7e_throw/config/throw_poses.yaml \
  --execute
```

The node will:

1. Require `/joint_states` to be updating and contain all six finite positions.
2. Ask before moving slowly to the backswing pose.
3. Check the measured robot pose against the configured backswing pose.
4. Ask again before executing the dry swing.
5. Pass through the release pose without opening the gripper.

Press Ctrl+C at either prompt or during execution to cancel. The ROS controller
and the robot's physical safety controls remain the authoritative stop paths.

If the goal is rejected, use the normal course procedure to leave freedrive and
activate `scaled_joint_trajectory_controller`, then retry.

## 5. Check the gripper separately

First verify the service while the robot is stationary and the gripper is
empty:

```bash
ros2 service type /toggle_gripper
ros2 service call /toggle_gripper std_srvs/srv/Trigger "{}"
```

This first version deliberately does not combine gripper timing with arm motion.
Do not test with a ball until the dry trajectory is repeatable and a physical
enclosure/backstop is in place.

## Video-fitted trajectory (separate V4 implementation)

The new `fitted_throw` command previews/exports the measured V4 trajectory and
provides an opt-in ROS preview and guarded empty-gripper execution. It does not
change the three taught poses above or open the gripper. Start with the complete
[trajectory handoff](docs/TRAJECTORY_HANDOFF.md), especially the coordinate-branch
and approximately 80-degree reconstructed release limitations.

```bash
ros2 run ur7e_throw fitted_throw --output /tmp/throwbot-preview
```

The shipped fitted profile is uncalibrated for the lab. Its default duration is
13.8 seconds. There is no hardware-review step any more: `--execute` runs any
config that passes the checks below, so follow the SOP before every new trajectory.

## SOP for a new throw trajectory

Every new or changed trajectory config follows these steps, in order. Put new
configs in a dated folder under `src/ur7e_throw/config/` (for example `config/Nov20/`)
and keep earlier versions there instead of editing them in place.

1. **Give it a checked route from tuck.** The config must have a `transit:` section,
   copied from `config/fitted_throw_candle_fast.yaml`. The robot then always starts in
   tuck and moves by the checked candle route: raise upright, turn the base, turn the
   wrists, lower. To end that route at the known candle start and then make one straight
   checked move into the swing, add
   `via_pose_rad: [6.2, -0.81196852, 1.7653418, -2.05599637, -1.57079633, -3.14159265]`
   (example: `config/Nov20/throw_2p5m_from_candle_start_v3.yaml`).
   **To change the release, edit a `release:` block** (example:
   `config/Nov21/throw_2p5m_release_params_v4.yaml`) instead of joint angles: the ball's
   release point in metres and its release speed, elevation and azimuth. The loader solves
   the joint pose and joint speeds, sets the speed-up time from
   `swing.max_joint_acceleration_rad_s2`, and the preview prints what it solved. A release
   that needs a joint over 180 deg/s, a point out of reach, or a pose past a joint limit is
   refused with the joint and the value. `swing.release_offset_s` then moves where the jaws
   open along that same swing (the arm path does not change), within the release region the
   preview prints; releases that would send the ball up and back over the robot are refused.
   **To throw another object**, set `gripper.object_width_mm` (its width across the jaws,
   up to 48.5 mm) and `squeeze_mm` / `accept_below_mm` / `accept_above_mm` / `force`
   (example: `config/Nov21/throw_2p5m_release_params_v5_grip.yaml`). The preview prints a
   `Gripper:` line with the jaw target and the accepted stall window. The MuJoCo contact sim
   still models only the 40 mm ball, so its landing is not your object's.
2. **Keep the hand 30 cm from the base wherever the arm stops.** At the path start, the
   path end and the via pose, the wrist and gripper must be at least
   `transit.min_hand_radius_m` (default 0.30 m) from the base axis, measured
   horizontally. The route check refuses the config otherwise. Do not lower this value.
   If a swing starts or stops too close, start it later or stop it sooner along the
   same path (see v3), or pick another swing.
3. **Do not lower the other margins to make a config pass.** Keep `wall_margin_m` 0.10,
   `floor_margin_m` 0.15 and `self_clearance_m` 0.10. A config that only passes with a
   lowered margin is not ready for the robot.
4. **Preview offline** and read the whole output. It never moves the robot:
   ```bash
   ros2 run ur7e_throw fitted_throw --config src/ur7e_throw/config/<folder>/<file>.yaml
   ```
   Check that it ends with `OFFLINE PREVIEW ONLY`, that every route line shows positive
   wall, floor and arm clearance, and that the "Where the arm stops" list is all at or
   above 30 cm.
   **To explore releases interactively**, use the playground. It runs the same solver,
   the same checks and the same MuJoCo contact sim, headless, behind a page in your browser,
   and saves a throw you like as a new config in today's folder:
   ```bash
   python3 src/ur7e_sim/playground.py        # then open http://localhost:8765
   ```
   `--config <file>` starts from another config with a `release:` block; `--port` changes
   the port. It never talks to the robot.
5. **Watch it in the simulator** before the robot:
   ```bash
   cd src/ur7e_sim && python play_fitted.py --config ../ur7e_throw/config/<folder>/<file>.yaml
   ```
   Use `--headless` when no display is available. Note the landing distance.
6. **First robot run: tuck, empty gripper, 20 % speed.**
   ```bash
   colcon build --packages-select ur7e_throw && source install/setup.bash
   ros2 run ur7e_throw fitted_throw --config src/ur7e_throw/config/<folder>/<file>.yaml --execute --no-ball --speed 20 --transit-speed 20
   ```
   `--speed` sets the speed slider for the swing. `--transit-speed` sets it for the checked
   route from tuck to the start pose and for the route back to tuck; the node switches the
   slider to `--speed` just before the swing and back afterwards. Without `--transit-speed`
   the route from tuck runs at `--speed` and the return at 20 %. The slider is always set
   back to 20 % when the run ends.
   The pendant must be in remote control with the speed slider unlocked. If the log says
   "Asked for 20% but the robot reports 0%", stop and fix the pendant first. Press ENTER
   for one step at a time. Keep a hand on the e-stop and stop if the hand comes close to
   the base, the arm, the camera mount, cables or the table: none of these is fully
   modelled by the route check.
   **Repeat throws.** After the swing, press ENTER to move straight back to the start
   pose (the swing path in reverse, checked like the route and listed as `reset` in the
   preview), then run the same command again: it starts there without the route from
   tuck. Type `t` instead to return to tuck, or `q` to stay. If the arm was left at the
   end of a throw, the next run moves it back to the start pose first.
7. **Raise the speed in steps** (20, 40, 60, 80, 100) only after a clean run at the
   previous speed, and only then try a ball. Raise `--speed` for the swing; the route
   does not need to get faster, so keep `--transit-speed` low (20–30 %).
8. **Write down what you changed and why** in the comment header of the config,
   including the preview's clearances and the simulated landing.
