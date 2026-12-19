# UR7e TossingBot-style trajectory handoff

Branch: `vedant-trhowbot-gpt` in `abath104/106a-labs`.

## Delivered behavior

`fitted_throw` ports the V4 web simulation’s 24 fitted joint poses and continuous
trajectory to the existing `ur7e_throw` ROS 2 package. It implements lift/fold,
shoulder/elbow/wrist unfolding, nonzero-velocity nominal release, follow-through,
and downward return. Default invocation is an offline preview. JSON/CSV export,
a separate ROS preview topic, and explicitly selected empty-gripper controller
execution are implemented. Existing `dry_throw`, `capture_pose`, and
`throw_poses.yaml` are unchanged.

This is a video-fitted reference trajectory, **not an original TossingBot policy
or a calibrated trajectory for the lab installation**. No robot was connected or
commanded during development. The software does not open the gripper.

## Evidence and provenance

- Web source commit: `80fcac15ffbd04618dca27f216635d8a72bb4ea5`.
- Simulation: https://throw-lab-vedant.vedantagrawal198.chatgpt.site
- Paper: https://arxiv.org/abs/1903.11239
- Authors’ video: https://www.youtube.com/watch?v=f5Zn2Up2RjQ
- Analyzed clip: Google Research’s TossingBot article, `image4.gif`, left panel,
  native 320 × 179 pixels, zero-indexed frames 48–71:
  https://research.google/blog/unifying-physics-and-deep-learning-with-tossingbot/
- Source depicts UR5/RG2 throwing a small arbitrary object, not a ping-pong ball.
- Arm geometry is the UR7e nominal ROS description from Universal Robots revision
  `0eb1a861f7772fceb38510d90fa2f98ec668070c`:
  https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/0eb1a861f7772fceb38510d90fa2f98ec668070c
- `data/tossingbot_v4.json` preserves the exact fitted joint arrays, camera fit,
  observations, projected points, and train/validation frame lists.
- `data/tossingbot_landmarks.csv` preserves manual image measurements. Estimated
  marking uncertainty was ±3 px at joints and ±5 px at the grasp-point proxy;
  early occluded/blurred points are less reliable.

A single scaled orthographic camera and planar arm motion were assumed. The base,
wrist 2 and wrist 3 were held fixed while shoulder, elbow and wrist 1 were fitted.
Alternating frames were held out; their reprojection RMS errors were 2.28 px for
arm joints and 7.06 px for the grasp-point proxy. These are image-space errors,
not metric 3D accuracy. A single view cannot uniquely recover all six joint
angles or physical release velocity. The grasp-point proxy also differs between
the original RG2 and our approximate Robotiq tool.

**The fitted launch elevation is 79.71°, not the paper’s nominal 45°.** The port
preserves this limitation rather than silently changing the motion. Reconstructing
or designing a physically appropriate 45° throw requires additional calibration
and constrained planning; passing these tests does not settle that issue.

## Coordinate and unit contract

Joint order everywhere (radians, radians/s, radians/s²):

1. `shoulder_pan_joint`
2. `shoulder_lift_joint`
3. `elbow_joint`
4. `wrist_1_joint`
5. `wrist_2_joint`
6. `wrist_3_joint`

Distances are metres, times seconds. `forward()` uses the same nominal link origins
as the web simulation, starts with `Rz(pi)`, and evaluates a ball-center offset
`[0, 0, tcp_offset_m]` in tool0. The exported reference base is **not asserted to
be the lab’s ROS `base_link`**. `mount_height_m` is used only for the sampled
world-floor sanity check; it does not transform joint commands. `yaw_rad` adds to
joint 1; it is not a calibrated lab azimuth transform.

The Jacobian is geometric at the ball center with linear velocity rows first,
angular velocity rows second. `v_ball = J_linear(q) q_dot`; it includes the
rotating tool offset. This is not the linear part of a spatial twist at the base
origin. Verify TF and the calibrated tool transform before using exported TCP
coordinates with other lab code.

No joint wrapping is applied. A value near +π is not silently replaced by −π.
Cable winding and the controller’s joint-coordinate branch must be preserved.

## Path and timing

The profile contains frames 48–71, indexed by continuous phase `u ∈ [0,23]`.
For total duration `T`, `dt = T/23` and `u = t/dt`.

| Phase | Source frames | Phase coordinate | Default time (T=13.8 s) |
|---|---|---|---|
| Lift / fold | 48–56 | 0–8 | 0–4.8 s |
| Unfold | 56–61.5 | 8–13.5 | 4.8–8.1 s |
| Release bracket | 61–62 | 13–14 | 7.8–8.4 s |
| Follow-through | 62–66 | 14–18 | 8.4–10.8 s |
| Return | 66–71 | 18–23 | 10.8–13.8 s |

Release phase 13.5 is the midpoint of an ambiguous last-attached/first-separated
frame bracket, not a measured separation timestamp. Clip playback is labelled
2×; no hardware timing is recovered from that label.

Each segment is a quintic in phase. Interior first differences are
`v_i = (q_(i+1) - q_(i-1))/2`; second differences are
`a_i = q_(i+1) - 2 q_i + q_(i-1)`. Endpoint v/a are zero.
For `d=q1-q0` and local `x∈[0,1]`, coefficients in increasing power order are:

```text
c0=q0
c1=v0
c2=a0/2
c3=10d-6v0-4v1-1.5a0+0.5a1
c4=-15d+8v0+7v1+1.5a0-a1
c5=6d-3v0-3v1-0.5a0+0.5a1
```

Physical derivatives are divided by `dt`, `dt²`, and `dt³`. Position, velocity
and acceleration are continuous; jerk need not be continuous. Uniform retiming
preserves the path, scales speed as 1/T and acceleration as 1/T². There is no
stop at the release phase.

Default offline reference values (not lab calibration):

- Duration 13.8 s; nominal separation 8.1 s.
- Ball position in reference base: `[0.877666, 0.133300, 0.368439]` m.
- Ball velocity: `[0.055833, 0, 0.307569]` m/s; magnitude 0.312595 m/s.
- Elevation 79.711°.
- Default maximum joint speed ≈0.458 rad/s, acceleration ≈1.243 rad/s².
- World-floor TCP minimum ≈0.300 m with the assumed 0.72 m mount.

This default is intentionally a slow dry-motion reference, not a target-hitting
ball throw. `--launch-speed` retimes this geometry; it does not choose another
release pose, angle, or target.

## Files and interfaces

| File | Purpose |
|---|---|
| `ur7e_throw/fitted_trajectory.py` | Profile/config validation, C2 quintics, nominal FK/Jacobian, exact polynomial joint extrema, release summary |
| `ur7e_throw/fitted_throw.py` | Offline CLI, CSV/JSON export, opt-in ROS modes |
| `ur7e_throw/fitted_ros.py` | Preview topic and guarded empty-gripper action adapter |
| `config/fitted_throw.yaml` | Slow reference settings; hardware review disabled |
| `data/tossingbot_v4.json` | Exact V4 fit and reprojection evidence |
| `test/v4_golden.json` | Values generated directly from the actual V4 JavaScript code |
| `test/test_fitted_trajectory.py` | Numerical regression, continuity, retiming, extrema and failure cases |

## Run without ROS or hardware

From repository root:

```bash
python3 -m pip install numpy pyyaml pytest
export PYTHONPATH="$PWD/lab20/src/ur7e_throw${PYTHONPATH:+:$PYTHONPATH}"
python3 -m ur7e_throw.fitted_throw --output /tmp/throwbot-preview
python3 -m pytest -q lab20/src/ur7e_throw/test
```

The preview imports no ROS packages and sends no commands. Output contains the
profile hash, execution-settings hash, exact joint bounds/peaks and nominal release
state. The generated JSON includes all samples, event metadata, units and frame
limitations; CSV has q/qd/qdd, TCP position and velocity. Export samples include
all knots, the exact release instant, and the exact endpoint without duplicate
timestamps. Default sample period is 4 ms. This is an export resolution, not a
promise of host scheduling or gripper timing precision.

```bash
python3 -m ur7e_throw.fitted_throw --duration 20 --output /tmp/slower-path
python3 -m ur7e_throw.fitted_throw --launch-speed 0.25 --output /tmp/speed-path
```

`--duration` and `--launch-speed` are mutually exclusive. Requests that exceed
configured limits fail rather than being silently clamped. For example, a 1 s
swing fails under the supplied limits. A different profile can be supplied with
`--profile /absolute/path/profile.json`; it must preserve the 24-frame schema.

## Build and preview in the course ROS 2 environment

```bash
distrobox enter ros2
cd /path/to/106a-labs/lab20
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select ur7e_throw
source install/setup.bash
ros2 run ur7e_throw fitted_throw --output /tmp/throwbot-preview
```

Optional ROS message preview, with no controller action goal:

```bash
# Terminal 1
ros2 topic echo /throwbot_preview/joint_trajectory
# Terminal 2
ros2 run ur7e_throw fitted_throw --publish-preview
```

The preview publisher runs for about 10 s with transient-local durability. This
is a diagnostic topic, not the controller’s `/joint_trajectory` topic. No real
controller should be remapped/subscribed to this preview topic.

The hardware adapter targets the existing action:
`/scaled_joint_trajectory_controller/follow_joint_trajectory`.
It supplies positions, velocities **and accelerations** at the 24 knots plus the
release phase, with a 0.1 s lead-in. Confirm the installed controller uses quintic
interpolation when all three fields are supplied; other interpolation settings
can change the commanded path. The polynomial validation assumes quintic
interpolation. The export remains usable independently of controller settings.

## Lab commissioning before empty-gripper execution

The existing taught poses have base ≈4.72 rad, **negative elbow**, wrist2≈+1.59,
and wrist3≈−3.13. The video fit has base 0, **positive elbow**, wrist2=−π/2,
and wrist3=+π. These are not interchangeable by adding a single base offset or
flipping one joint sign. Preserve the original captured data. Retarget the path
in the calibrated robot model/IK branch and inspect the entire swept volume,
including the long camera mount, cable, jaws and custom ring.

1. Verify joint order, encoder branch, installation limits, payload/tool mass,
   calibrated TCP, TF convention, mounting and tool geometry against the lab setup.
2. Check the full arm/tool sweep in a collision model or supervised slow dry
   commissioning. The code only checks joint bounds and a sampled TCP floor;
   it does not certify self-collision, table/camera collisions or motor torques.
3. Review the chosen profile and settings; run offline export and record both
   printed hashes. Record the installation checks in a local config copy:
   `hardware_review.approved: true`, matching `profile_sha256` and
   `execution_sha256`, and nonempty `notes`. This is an operator acknowledgement,
   not automated collision validation. Any plan/settings change invalidates the
   execution hash and requires re-review.
4. With an empty gripper, either move to the reviewed first pose with the pendant, or
   start from tuck and let `--execute` run the checked candle route (see above).
5. Verify controller/state availability and leave the robot stationary:

```bash
ros2 topic echo --once /joint_states
ros2 action info /scaled_joint_trajectory_controller/follow_joint_trajectory
ros2 control list_controllers
ros2 run ur7e_throw fitted_throw --config /absolute/path/reviewed.yaml --execute --no-ball --speed 20
```

The run flags match `dry_throw`:

| Flag | Meaning |
|---|---|
| `--execute` | Send the reviewed path to the robot. Without it the command is an offline preview. |
| `--no-ball` | Empty jaws. **Required** with `--execute`: `fitted_throw` never grips or releases a ball, so it refuses to run without this acknowledgement. |
| `--speed PCT` | Set the pendant speed slider to `PCT` % (1-100) through `/io_and_status_controller/set_speed_slider` before moving, and confirm it from `/speed_scaling_state_broadcaster/speed_scaling`, exactly like `dry_throw --speed`. The scaled controller then runs the same path proportionally slower; the execution timeout is sized from the confirmed slider value. |

**Safe candle route.** With a `transit:` section (`config/fitted_throw_candle.yaml`),
`--execute` starts only from the course tuck pose and moves in checked steps, each started
with ENTER: raise the arm upright, turn the base, turn the wrists, lower to the path start.
After the path it offers the same route back to tuck. The base and wrists move only while
the arm is upright. Every sampled pose of every move is checked against the back wall
(assumed 0.60 m behind the base axis), the floor and the arm; the preview and `--execute`
refuse a run that breaks a margin. The capsule model does not include the camera mount,
cables, table or side walls. Configs without `transit:` have no automatic approach.

**Gripper.** With a `gripper:` section (`config/fitted_throw_candle.yaml`), `--execute`
grips at the stopped start pose: the jaws open, the operator holds the ball between them,
ENTER closes them, and a wrong grip stops the run before the path plays. The jaws open once
when controller feedback reaches the nominal release phase, with no delay compensation.
`--no-ball` closes the empty jaws, skips the ball check and still opens them at release.

**Optimized timing.** `config/fitted_throw_candle_fast.yaml` keeps the candle route and path
poses, and uses `data/candle_fast_retime.json`: the fastest smooth timing within 2.9 rad/s and
14 rad/s², with the jaw-opening point chosen for the best landing distance. Rebuild the table
with `python3 -m ur7e_throw.fitted_retime`; a new table needs a new hardware review.

After the path finishes, `--execute` sets the speed slider back to 20 % before offering the
return to tuck. It also tries this when a run stops early, and prints the manual command if
the robot cannot be reached.

Start low (`--speed 20`) and raise it on later runs. `--speed` changes how fast the
robot plays the path without changing the reviewed plan, so it does not invalidate
`execution_sha256`; `--duration`/`--launch-speed` change the plan itself and do.
`--execute-dry` is still accepted as the old name for `--execute --no-ball`.

The adapter refuses unreviewed inputs, stale/missing positions or velocities,
wrong initial pose, or a moving start. It monitors fresh joint states and action
feedback, tracking error, controller result and execution timeout. Ctrl+C and
faults request action cancellation; cancellation is not a safety-rated stop.
If controller acceptance/cancellation cannot be confirmed, use the physical stop
path. Keep the course robot’s pendant and physical stop available. A ROS
shutdown, network failure or unknown action-acceptance state cannot be made
physically safe by a Python timeout alone.

## Release timing integration contract

The export records `t_open = t_separation - measured_opening_delay`. The shipped
0.09 s delay is an assumption. **No callback sleeps and then opens the gripper.**
The repository exposes `/toggle_gripper` (`std_srvs/srv/Trigger`) but does not
establish an idempotent open operation, closed-state verification or calibrated
opening-to-ball-separation delay. Reusing a toggle during motion could close an
already-open gripper and cannot establish separation timing.

Before adding loaded throwing, the gripper integration must provide:

- Verified closed/held state and an explicit idempotent open command.
- Measured command-to-separation delay and jitter under motion, not just jaw
  command acknowledgement. Measure using external video/ball tracking.
- A controller-phase/actual-state trigger with a one-shot latch and logged
  request/acknowledgement/separation events. Never retry a toggle automatically.
- Handling of controller speed scaling, pauses, aborted goals and stale feedback.
  Desired `time_from_start` is a phase indicator; physical opening latency is in
  wall time. Subtracting a fixed wall-time delay from scaled trajectory phase is
  invalid if scaling changes. Feedback callbacks are not hard-real-time.
- A policy to abort/skip release when the launch-state window is missed, then
  handle the retained object through an operator-reviewed recovery.

The dry adapter (`--execute --no-ball`) logs the nominal release phase from
controller feedback but never actuates the gripper. Do not treat a ball remaining inside the pictured
ring/fixture as free projectile release. Slip, contact, spin and ping-pong drag
are not calibrated by the arm-motion fit.

## Acceptance and diagnostics

See [validation results](VALIDATION.md) (27 tests passed) and the generated
[default reference summary](reference_preview.json).

To reproduce the monocular fit offline:

```bash
python3 -m pip install -r lab20/tools/requirements-fit.txt
python3 lab20/tools/refit_motion.py --output /tmp/refitted-motion.json
```

This refit is diagnostic and does not overwrite the shipped profile.

Offline acceptance: existing package tests still pass; the Python state matches
the actual JS q/qd/qdd/TCP/velocity fixtures to 1e-10; C2 continuity holds across
all knots; retiming derivatives scale correctly; analytical joint extrema bound
dense samples; malformed inputs, excessive speed, wrong start and unreviewed
hardware execution fail. ROS message shape is covered with test doubles; a real
ROS controller is not available in the development environment.

Lab acceptance must be measured: replay empty, record q/qd against desired
trajectory; verify no collision/protective stop; measure start/end/phase behavior
under speed scaling; verify stop/cancellation; only then integrate measured
release timing and evaluate ball landing error over repeated trials. Do not
infer throw accuracy from image reprojection error.

Example recording during dry commissioning:

```bash
ros2 bag record /joint_states \
  /scaled_joint_trajectory_controller/controller_state
```

Check actual topic availability with `ros2 topic list` first. Inspect feedback
and tracking logs if the controller aborts. No outcome or success rate on physical
hardware is claimed by this handoff.
