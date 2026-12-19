# Lab 21: ArUco Throw Alignment

This package scans the configured shoulder-pan range with the UR7e wrist camera and
retains rough `base_link` poses for every configured ArUco ID it sees. The operator then
selects a discovered ID in the terminal. The robot returns to that tag, centers it by
moving only `shoulder_pan_joint`, estimates the target, compares visual and geometric
shoulder-pan candidates, and uses the visual candidate in a YAML-provided backswing pose.

Configure each recognized ID and its physical size under `markers.targets`. Measure the
side length of each black marker square, excluding its white margin:

```yaml
markers:
  dictionary: DICT_5X5_250
  targets:
    - {id: 5, size_m: 0.05}
    - {id: 7, size_m: 0.10}
```

IDs not listed here are ignored because their physical scale, and therefore their 3D
position, cannot be determined reliably.

The launch file disables the RealSense TF publisher because this package publishes Lab
7's direct `wrist_3_link -> camera_color_optical_frame` transform. If the camera is
started separately, ensure it is not also publishing a different parent for that optical
frame.

## Configure poses

Capture poses from `/joint_states`:

```bash
ros2 run aruco_throw_alignment capture_pose search
ros2 run aruco_throw_alignment capture_pose backswing
```

Paste the printed arrays under `poses` in `config/alignment.yaml`. Confirm the search
joint-1 limits and the Lab 7 camera-mount transform on the physical robot.

## Build and preview

From `lab21`:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch aruco_throw_alignment lab21.launch.py execute:=false
```

Preview mode validates configuration and waits for camera, TF, joint-state, MoveIt, and
trajectory-controller interfaces, but sends no motion.

## Execute

The UR driver and scaled joint trajectory controller must already be running.

```bash
ros2 launch aruco_throw_alignment lab21.launch.py execute:=true
```

After completing preview and the low-speed safety checks, launch execution with explicit
safety confirmations bypassed if desired:

```bash
ros2 launch aruco_throw_alignment lab21.launch.py execute:=true yes:=true
```

Without `yes:=true`, the node requests confirmation before scan and backswing motion and
safely aborts if its process has no terminal input. A geometric/visual disagreement is
always printed prominently; `yes:=true` also acknowledges that warning. Target-ID
selection is always requested after the complete scan and is not bypassed by `yes:=true`.

The discovery scan moves to one configured shoulder bound and then scans once to the
opposite bound without stopping at the first detection. If no configured tags are found,
the full scan repeats. If the selected marker becomes stale during centering or
estimation, the node returns to a bounded search for that ID. Controller and trajectory
failures still abort.

Published outputs use transient-local QoS:

- `/throw_target/pose` (`geometry_msgs/PoseWithCovarianceStamped`)
- `/throw_target/visual_shoulder_pan` (`std_msgs/Float64`)
- `/throw_target/geometric_shoulder_pan` (`std_msgs/Float64`)
- `/throw_target/angle_difference` (`std_msgs/Float64`)
- `/throw_target/angles_agree` (`std_msgs/Bool`)
- `/aruco_scan/markers` (`visualization_msgs/MarkerArray`): all discovered tags, sized and
  labeled by ID; the selected tag is orange and the others are blue

The included RViz configuration subscribes to `/aruco_scan/markers` automatically.

MoveIt planning is requested through the `/plan_kinematic_path` service using
`moveit_msgs/srv/GetMotionPlan`. MoveIt's `AddTimeOptimalParameterization` request adapter
time-parameterizes the returned trajectory. The node then sends that `JointTrajectory`
as a `control_msgs/action/FollowJointTrajectory` goal to
`/scaled_joint_trajectory_controller/follow_joint_trajectory`. Scan and centering steps
are single-point trajectories sent directly to that same controller action. The node
does not separately publish planned trajectories on a topic.

## Hand-off to the pick-and-throw (lab20 `aruco_throw`)

From the repo root, `scripts/perception_new.sh` runs one discovery scan and then prompts
for an ID from that scan. Each valid selection centers the tag and publishes a fresh
`/throw_target/pose` before prompting again. The last published pose stays available
while the script is running. Type `q` to exit, or use `--dry` to check startup without motion.

With `handoff:=true` the node stops right after publishing `/throw_target/pose`: it does
not plan or execute the backswing, and it keeps the transient-local target alive. Then, from
`lab20`, `aruco_throw` reads the target, works out the throw distance and base angle that
land the ball on it (including the target's height), picks the ball and throws:

```bash
# terminal 1 (lab21). Under ros2 launch the node cannot read the terminal, so answer from the
# command line: yes:=true for the yes/no prompts, target_id:=N for the tag.
ros2 launch aruco_throw_alignment lab21.launch.py execute:=true handoff:=true yes:=true target_id:=5
# ...or, to answer the prompts by hand: camera + MoveIt + RViz from launch, the node in a terminal
ros2 launch aruco_throw_alignment lab21.launch.py align:=false
ros2 run aruco_throw_alignment align --execute --handoff          # (another terminal)
# terminal 2 (lab20), after the target is published; preview first, then add --execute
ros2 run ur7e_throw aruco_throw --config src/ur7e_throw/config/Nov24/throw_range_v6_0p8_to_1p7m.yaml
ros2 run ur7e_throw aruco_throw --config src/ur7e_throw/config/Nov24/throw_range_v6_0p8_to_1p7m.yaml \
    --execute --no-ball --speed 20 --transit-speed 20
```

`aruco_throw` starts from wherever the scan left the arm, by a route it checks from that exact
pose (or asks for tuck if that route fails a check). The ball is aimed at the target position
itself (marker centre plus `marker_to_goal`), so set `marker_to_goal` to where the ball should
come down.

Without `handoff`, robot motion stops after reaching the modified backswing; this package
never executes a throw. The node remains alive so late-starting subscribers can receive the retained
target estimate. Stop it with Ctrl+C when the handoff is complete.
