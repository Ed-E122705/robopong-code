# UR7e Throwbot: trajectory history and the range-parameterized toss

**Branch:** `vedant-throwbot-gpt-v2` (local HEAD `03a0088`, 2026-11-11 → 2026-12-05). Every plot here is regenerated from the repo's own solver by `make_figures.py`, next to this file. Nothing is redrawn by hand.

## Summary

- **The trajectory went through six designs in two weeks.** It started as three hand-taught poses joined by cubics, became a 24-knot fit to the TossingBot video, and ended as a generated "whip" swing solved from a task-space release.
- **All motion goes through one ROS 2 action.** That action is `/scaled_joint_trajectory_controller/follow_joint_trajectory`. The swing is sent as dense position/velocity/acceleration samples every 8 ms. The gripper never goes through ROS during a throw: it is driven over the Robotiq URCap socket (TCP port 63352), so the release command is fast.
- **The key hardware finding (2026-11-21):** the UR7e safety system holds the tool flange at **≈1.35 m/s**. It does this by cutting speed scaling, to 0.30 in our run, even with the slider at 100 %. The 2.5 m throw we had planned was physically impossible. Every trajectory since then is planned to peak at 97 % of that cap.
- **The final throw has two parameters per distance:** `reach_m` (where the ball leaves) and `speed_fraction` (how fast the same path is played). Ten rows, 0.8–1.7 m, were each solved so the MuJoCo contact sim lands within 1 cm.
- **The continuous version (`--range` on one file) interpolates those two parameters linearly between rows.** It then re-solves the whole swing from scratch. Swept every 1 cm from 0.80 to 1.70 m, the predicted landing stays **+0.3 to +0.6 cm** from the requested range, the same offset the MuJoCo rows show.

![Timeline](figs/fig01_timeline.png)

---

## 1. What happened on the branch

| Date | Commit | Author | What changed in the trajectory or robot interface |
|---|---|---|---|
| Nov 11 | `a3a9fde` | Aarav | `lab20` added: `capture_pose` + `dry_throw`. Three freedrive poses (backswing, release, follow-through) joined by cubic interpolation, sent to the scaled trajectory controller. Gripper tested separately with `/toggle_gripper`. |
| Nov 11 | `9439ff5`, `c810c26`, `66e622e` | Aarav | Pose values filled into `throw_poses.yaml`, plus a parameter dump. |
| Nov 17 | `901ab14` | Vedant | **V4 video-fitted trajectory**: 24 joint poses fitted to frames 48–71 of the TossingBot clip, C² quintic segments (`fitted_trajectory.py`). Guarded ROS adapter (`fitted_ros.py`) and preview topic. |
| Nov 17 | `831997c` | Vedant | TossingBot preview export (CSV/JSON), reviewed config. |
| Nov 17 | `e8191ea` | Vedant | **Safe "candle" transit** from tuck: raise upright → turn base → turn wrists → lower. Every sample is checked against the back wall, floor and self-collision capsules (`fitted_transit.py`). |
| Nov 17 | `e1f72d8` | Vedant | **Gripper enabled**: Hand-E over the URCap socket (`hande.py`), grip-acceptance logic (`grip.py`), one-shot open at the release point. |
| Nov 17 | `60e6918` | Vedant | **Retime**: fastest smooth timing along the unchanged fitted path (2.9 rad/s, 14 rad/s²), with the jaw-open point chosen for best landing (`fitted_retime.py`). |
| Nov 19 | `0731988` | Lakshya | **Whip swing** (`whip.py`) and the MuJoCo sim (`ur7e_sim/`): a straight joint-space line through a release state. Least-motion 2.5 m throw found with differential evolution (`optimize_throw.py`). |
| Nov 19 | `d961b05`, `000c0a9`, `d85d1cb` | Vedant | MoveIt approach option, whip swing attached to the candle route (v1–v3), `via_pose_rad`, the 30 cm hand-radius rule. |
| Nov 19 | `3240848` | Vedant | Separate `--speed` (swing) and `--transit-speed` (route) slider settings. |
| Nov 19 | `e02cac8` | Vedant | Repeat throws: `reset` move back to the start pose along the swing path in reverse. |
| Nov 21 | `a3c0ff3` | Vedant | **Release parameters**: the config gives the ball's release point, speed, elevation and azimuth, and the loader solves the IK. Browser playground (`playground.py`). |
| Nov 21 | `1e27391`, `bf31fde` | Vedant | Telemetry tools (`record_throw.py`, `compare_throw.py`, `gripper_latency.py`), grip variants, recorded runs `run1.csv` / `run_heavy.csv`. |
| Nov 21 | `b79c2e3` | Vedant | **Measured tool-speed cap** modelled (`robot_limits.py`). Search for the longest throw under it (`plan_within_limits.py`) → **v6, 1.70 m**. |
| Nov 24 | `3b75378` | Vedant | **Range family**: ten configs, 0.8–1.7 m, in `config/range_v6/` (`make_range_family.py`). |
| Nov 24 | `94028cb` | Vedant | **Single file** `Nov24/throw_range_v6_0p8_to_1p7m.yaml` with a `throw_ranges:` table and `--range`. |
| Nov 24 | `66192fd`, `d73c35b`, `0d310dc` | Vedant | Ball pick route (`pick_route.py`, `pick_throw`), 3-move "fast route" transit, `--base-angle`. |
| Nov 24–25 | `38ef54d`, `484773f` | Vedant | Perception branch merged: lab21 publishes `/throw_target/pose`, and `aim.py` / `aruco_throw` turn it into `(range, base angle)`. |
| Nov 25 | `7c4f628`, `7354785` | Vedant | Aim model refined (Hand-E grasp point, drag + Magnus flight, residuals from the sim). One-command `scripts/*.sh`. |
| Dec 3–5 | `d416e36`, `03a0088` | Aarav | Alignment-config tweaks in lab21 (two lines each). |

**Outside this branch.** `origin/vedant-throwbot-gpt-v2` has one more commit (`4547c37`) that your local copy has not pulled. The RL policy throw and the "optimized for demo" trajectories (Dec 6–8) live on `rl-perception-merge`. The custom STS3215 gripper node lives on `custom_gripper-v12`.

---

## 2. How we talk to the UR7e

All arm motion is joint space. There is no Cartesian servoing: "pose commands" are joint targets that our own code solves, then sends as `FollowJointTrajectory` goals.

### Topics, services, actions and sockets

| Purpose | Interface | Type | Used by | Notes |
|---|---|---|---|---|
| Read the arm state | `/joint_states` | `sensor_msgs/JointState` (sub) | every node | Arrives in a different joint order; always reordered by name to pan, lift, elbow, w1, w2, w3. Watchdog: stale after 0.5 s. |
| **Move the arm** | `/scaled_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `dry_throw`, `fitted_throw`, `pick_throw`, `aruco_throw`, lab21 | The only motion path. Feedback is used for tracking error (limit 0.35 rad) and the trajectory phase. |
| Set the speed slider | `/io_and_status_controller/set_speed_slider` | `ur_msgs/srv/SetSpeedSliderFraction` | `fitted_ros` | `--speed` for the swing, `--transit-speed` for the route; always reset to 20 % at the end. |
| Confirm the speed | `/speed_scaling_state_broadcaster/speed_scaling` | `std_msgs/Float64` (sub) | `fitted_ros`, `record_throw` | Accepts % or a fraction. This topic exposed the safety slowdown. |
| Controller reference | `/scaled_joint_trajectory_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | `record_throw` | Commanded vs measured, for `compare_throw.py`. |
| **Gripper (throws)** | Robotiq URCap socket `ROBOT_IP:63352` | raw TCP: `SET POS n SPE s FOR f`, `GET POS` / `GET OBJ` | `hande.py` | One persistent socket with `TCP_NODELAY`: no ROS round trip at release. IP from `$EE106_UR_ROBOT_IP` or `--robot-ip`. |
| Gripper (course node) | `/toggle_gripper`, `/reset_gripper` | `std_srvs/srv/Trigger` | manual checks only | Not used during a throw: toggling is not idempotent, and its open/closed flag goes stale if we also use the socket. |
| Trajectory preview | `/throwbot_preview/joint_trajectory` | `trajectory_msgs/JointTrajectory`, transient-local | `fitted_throw --publish-preview` | Diagnostic only; no controller listens to it. |
| MoveIt approach (optional) | `/plan_kinematic_path`, `/apply_planning_scene` | `moveit_msgs/srv/GetMotionPlan`, `ApplyPlanningScene` | `moveit_approach.py`, lab21 | Alternative to the candle route (`--moveit-approach`). |
| Target from perception | `/throw_target/pose` | `geometry_msgs/PoseWithCovarianceStamped` in `base_link`, transient-local | lab21 → `aruco_throw` | Also `/throw_target/{visual,geometric}_shoulder_pan`, `/angle_difference`, `/angles_agree`, `/aruco_scan/markers`. |
| Go to tuck | `ros2 run ur7e_utils tuck` | course node | `scripts/tuck.sh` | Tuck = `[271°, −106°, −82°, −80°, 91°, −180°]`. |

On `custom_gripper-v12` only (not this branch): `sts_gripper_node` exposes `/toggle_gripper`, `/open_gripper`, `/close_gripper` and `/gripper_torque_off` (`Trigger`), takes `/gripper/command` (`String`), and publishes `/gripper/state`.

### How commands are actually shaped

| Move | What is sent | Why |
|---|---|---|
| Transit (tuck → start, start → pick, back) | One `JointTrajectoryPoint`: target positions, zero velocity, `time_from_start` set from 0.25 rad/s (0.08 rad/s for the pick descent). The controller plays it as a rest-to-rest cubic. | Slow and predictable. The planner checks the same cubic `s = 3u² − 2u³` at 61 samples per move. |
| V4 fitted path | Positions, velocities and accelerations at the 24 knots plus the release phase, with a 0.1 s lead-in. | P/V/A at each knot reproduces the quintic exactly on a quintic-interpolating controller. |
| Whip swing (final) | Dense table every 8 ms: `q`, `q̇`, `q̈` from the analytic profile, plus exact samples at the jaw command, release and end. | The swing isn't a knot spline. Dense samples make the controller follow the analytic curve. |
| Reset after a throw | The swing path in reverse, checked like the route. | Repeat throws without going back to tuck. |

### The release trigger (gripper timing)

1. Grip at the stopped start pose: the jaws open, the operator presses ENTER, and the jaws close to `ball − squeeze_mm`. The grip is accepted only if the fingers stall within `[−3, +1.5]` mm of the 40 mm ball; otherwise the run stops before the swing.
2. Before the swing, the node takes the straight chord between the pose 80 ms before the jaw command and the jaw-command pose.
3. In the `/joint_states` callback, it projects the measured `q` onto that chord. When progress reaches 1, it sends one `SET POS <open>` over the socket without waiting.
4. Backup: if the action feedback's `desired.time_from_start` passes the command time + 50 ms first, it fires then.
5. The command goes out **34 ms** (`opening_delay_seconds`, measured) before the planned release, so the ball comes free at the release point. The trigger uses position, not time, so it still fires at the right place when the robot slows the clock.

### Commands we run

```bash
# preview (never moves)
ros2 run ur7e_throw fitted_throw --config src/ur7e_throw/config/Nov24/throw_range_v6_0p8_to_1p7m.yaml --range 1.25
# robot, empty jaws, 20 % swing and route speed
ros2 run ur7e_throw fitted_throw --config <cfg> --range 1.25 --base-angle 0 --execute --no-ball --speed 20 --transit-speed 20
# pick the ball, then throw
ros2 run ur7e_throw pick_throw  --config <cfg> --pick src/ur7e_throw/config/Nov24/ball_pick.yaml --range 1.2 --execute ...
# aim at an ArUco tag (lab21 publishes /throw_target/pose)
ros2 run ur7e_throw aruco_throw --config <cfg> --execute --no-ball --speed 20 --transit-speed 20
ros2 run ur7e_throw aruco_throw --config <cfg> --target 1.0 0.4 -0.72      # typed target, no camera
# simulator / tooling
python3 src/ur7e_sim/play_fitted.py --config <cfg> --range 1.25
python3 src/ur7e_sim/view_family.py  --config <cfg>
python3 src/ur7e_sim/playground.py   # http://localhost:8765
python3 src/ur7e_throw/tools/record_throw.py --out run.csv   # telemetry while a throw runs
# wrappers
scripts/tuck.sh · scripts/perception.sh --tag N · scripts/throw.sh [--execute] [--ball] · scripts/pick_and_throw.sh --tag N
```

---

## 3. How the trajectory evolved

### Stage 0: taught poses (Nov 11)
Three freedrive poses captured from `/joint_states`, joined by cubic interpolation with speed and acceleration checks. The robot passes through the release pose with the jaws closed. No release timing and no physics.

### Stage 1: the TossingBot video fit (Nov 17)
24 joint poses were fitted to frames 48–71 of Google's TossingBot clip. A single orthographic camera was assumed and only shoulder, elbow and wrist 1 were fitted. Held-out reprojection error was 2.3 px. Each segment is a quintic in phase `u ∈ [0, 23]`, using central-difference velocities and accelerations at the knots:

```
v_i = (q_{i+1} − q_{i−1}) / 2      a_i = q_{i+1} − 2 q_i + q_{i−1}      (zero at the ends)
c3 = 10d − 6v0 − 4v1 − 1.5a0 + 0.5a1
c4 = −15d + 8v0 + 7v1 + 1.5a0 − a1        with d = q1 − q0, x ∈ [0, 1]
c5 = 6d − 3v0 − 3v1 − 0.5a0 + 0.5a1
```

Position, velocity and acceleration are continuous (C²). At the default T = 13.8 s it is a slow dry reference: 0.46 rad/s peak. Its fitted launch elevation was **79.7°**, far steeper than a useful throw.

![V4 fit](figs/fig02_v4_video_fit.png)

### Stage 2: safe route and retime (Nov 17)
To keep the arm away from the back wall and table, it rises to an upright "candle", turns the base and wrists only while upright, then lowers. `fitted_retime.py` kept the fitted path and searched for the fastest smooth speed profile along it (≤ 2.9 rad/s, ≤ 14 rad/s²), choosing the jaw-open point for the best landing.

### Stage 3: the generated whip swing (Nov 19 →)
The video path was replaced by a swing built from a single release state `(q_rel, q̇_rel)`. It is a **straight line in joint space** through that state, so every joint moves in fixed proportion:

```
q(t) = q_rel + σ(t) · q̇_rel          q̇(t) = σ̇(t) · q̇_rel          q̈(t) = σ̈(t) · q̇_rel
σ̇(t) = ½(1 − cos(πt/T_up))            half-cosine speed-up, 0 → 1
σ̇ = 1                                   coast through release (5 ms before, 30 ms after)
σ̇(t) = ½(1 + cos(πτ/T_down))           half-cosine slow-down, 1 → 0
T_up = T_down = π · max|q̇_rel| / (2 · a_max)      peak σ̈ = π/(2T), so the fastest joint just touches a_max
```

The arm starts and ends at rest, and every joint is at full speed through the release. The jaw command goes out at `t_release − 0.034 s`. The jaws may let go anywhere in the *release region*: every joint above half speed and the ball leaving forward at 0–75° elevation. That is `release_offset_s`.

![Whip anatomy](figs/fig03_whip_anatomy.png)

### Stage 4: release parameters, then the robot's speed cap (Nov 21)
**Task-space release → joints.** Instead of joint angles, a config now states where and how the ball leaves (`release:` block). The loader solves:

- **Pose (Newton, ≤ 60 iterations, step clamped to 0.3 rad):** four unknowns (pan, lift, elbow, wrist 1). There are four equations: ball centre = `point_m` (3), and gripper pitch `lift + elbow + wrist1 = gripper_pitch_rad` (1). Wrist 2 and 3 stay at the seed. The solve is rejected if it changes the elbow sign, moves more than 90° from the seed, or gets near a singularity (cond > 1e3).
- **Joint velocity (linear solve):** `[J_v(q)[:, 0:4] ; 0 0 −k 1] · q̇ = [v_ball ; 0]`, where `v_ball = s·(cosθ cosψ, cosθ sinψ, sinθ)` and `k = wrist1_to_elbow_speed_ratio`. Wrist 1 is tied to the elbow, which is what makes the "whip".

**What the real robot did.** We ran v4 (planned 5.06 m/s release for 2.5 m) at 100 %. The arm tracked the planned *path* to within 0.001 rad, but the UR safety system dropped speed scaling to **0.30** and held the **flange at ≈1.35 m/s**. The ball point, 20 cm out, kept speeding up to 1.72 m/s because the wrist was still turning. Ball weight made no difference (`run_heavy.csv`).

![Robot cap](figs/fig04_robot_tool_speed_cap.png)

This went into the planner as a model of how the controller plays any plan:

```
rate(τ) = min( slider , 1.35 / |v_flange(τ)| )        real time t(τ) = ∫ dτ / rate(τ)
```

Under that model, v4's planned 4.45 m/s flange peak is stretched from 0.67 s to 1.27 s. Its ball leaves at 1.58 m/s and 54°, not 5.06 m/s and 63°: hence the short throws.

**The optimization under the cap (`plan_within_limits.py`).** We searched the release shape for the longest landing the robot can play **without being slowed**:

| Search variable | Range |
|---|---|
| release x (reach) | 0.55 – 1.10 m |
| release z | −0.25 – 0.45 m |
| elevation | 15 – 75° |
| gripper pitch | −3.0 – −0.6 rad |
| wrist1 : elbow speed ratio | 0 – 3 |

- **Inner step, for every candidate:** fit `release.speed_m_s` so the *planned* flange peak equals **0.97 × 1.35 m/s**. This is fixed-point iteration `s ← s · 0.97·1.35 / peak(s)`, also capped at 99 % of the 180°/s joint limit. Then run every `fitted_throw` check: joint limits, the 30 cm hand rule, wall/floor/self clearances, and the release region.
- **Objective:** drag-only landing distance. Candidates that fail a check or would still be slowed score −1.
- **Search:** 200 uniform random samples, then a coordinate pattern search from the best 4. Steps start at 15 % of each range and halve down to 0.4 %. The best few are re-run in the MuJoCo contact sim.
- **Result:** the **v6** shape (`Nov21/throw_within_cap_v6_elev32.yaml`, saved through the playground). Release at x 0.882 m, z −0.002 m, 31.97° elevation, gripper pitch −1.818 rad, wrist1/elbow 1.074, 2.18 m/s. Planned flange peak 1.31 m/s (not slowed). Landing **1.70 m** drag-only and **1.71 m** in MuJoCo. A 35.9° variant (`elev36`) also lands 1.70 m.

The ball goes faster than the flange (2.18 vs 1.31 m/s) because the wrist swings the ball around the flange. That is the only way to beat the cap.

![v4 vs v6](figs/fig05_v4_vs_v6_flange.png)

---

## 4. From one throw to a parameterized family (`config/range_v6/`)

Generated by `ur7e_sim/make_range_family.py` from v6. Each distance is v6 with a `throw_level:` of two numbers:

```yaml
throw_level:
  reach_m: 0.7253        # release.point_m[0]: where the ball leaves, out from the base
  speed_fraction: 0.6491 # share of the fastest swing the robot plays unslowed
```

**What the loader does with the two parameters (`robot_limits.resolve_throw_level`):**

1. Set `release.point_m[0] = reach_m`, keeping v6's elevation, pitch, azimuth and wrist ratio.
2. **Fit the speed to the cap at that reach**: `fit_speed_to_limit` gives the release speed whose planned flange peak is 97 % of 1.35 m/s. For example, 2.084 m/s at 0.725 m.
3. **Slow the whole swing uniformly by f = `speed_fraction`** (`scale_swing`): joint speeds × f, acceleration limit × f², coasts and offset ÷ f. Since `T_up = π f|q̇| / (2 f² a) = T_up / f`, the **path is identical and only the clock is slower**. The 34 ms gripper delay stays in real time.
4. Solve the release IK and timing as in Stage 4, then run every check.

**How each row was solved:**

1. Reach is **linear in the target by construction**: `reach = 0.60 + (target − 0.80)/0.90 × (0.882 − 0.60)`. A speed-only family cannot go below about 0.9 m, because the ball already leaves 0.87 m out.
2. `speed_fraction` comes from **bisection** (14 steps on [0.05, 1]) against the fast drag-only estimate.
3. Then up to **4 Newton corrections against the MuJoCo contact sim**, using the estimate's finite-difference slope, until the sim landing is within **1 cm**.

![Knobs](figs/fig06_knobs.png)

| Range | reach_m | speed_fraction | Release speed (param) | Ball at jaw release | Swing | Peak joint speed | Planned flange peak | MuJoCo landing |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.80 m | 0.600 | 0.306 | 0.63 m/s | 0.56 m/s @ 34.2° | 1.75 s | 0.72 rad/s | 0.40 m/s | 0.803 m |
| 0.90 m | 0.631 | 0.397 | 0.82 m/s | 0.73 m/s @ 34.2° | 1.37 s | 0.95 rad/s | 0.52 m/s | 0.904 m |
| 1.00 m | 0.663 | 0.484 | 1.00 m/s | 0.89 m/s @ 34.2° | 1.14 s | 1.18 rad/s | 0.63 m/s | 1.005 m |
| 1.10 m | 0.694 | 0.568 | 1.18 m/s | 1.05 m/s @ 34.3° | 0.99 s | 1.41 rad/s | 0.74 m/s | 1.105 m |
| 1.20 m | 0.725 | 0.649 | 1.35 m/s | 1.20 m/s @ 34.3° | 0.89 s | 1.65 rad/s | 0.85 m/s | 1.206 m |
| 1.30 m | 0.757 | 0.726 | 1.52 m/s | 1.35 m/s @ 34.3° | 0.81 s | 1.90 rad/s | 0.95 m/s | 1.306 m |
| 1.40 m | 0.788 | 0.800 | 1.69 m/s | 1.50 m/s @ 34.4° | 0.76 s | 2.17 rad/s | 1.05 m/s | 1.406 m |
| 1.50 m | 0.819 | 0.870 | 1.85 m/s | 1.64 m/s @ 34.4° | 0.73 s | 2.45 rad/s | 1.14 m/s | 1.506 m |
| 1.60 m | 0.851 | 0.936 | 2.02 m/s | 1.78 m/s @ 34.5° | 0.71 s | 2.76 rad/s | 1.23 m/s | 1.605 m |
| 1.70 m | 0.882 | 1.000 | 2.18 m/s | 1.91 m/s @ 34.6° | 0.70 s | 3.11 rad/s | 1.31 m/s | 1.705 m |

"Ball at jaw release" is the Hand-E grasp centre (0.1425 m along the tool), where the ball actually is. The config's `speed_m_s` / 32° refer to the 0.20 m reference point used by the solver. Every row stays under the cap, so the robot plays it unslowed.

![Family flights](figs/fig07_family_flights.png)

The shape of the swing is shared across the family. Divided by `speed_fraction`, the wrist-1 profiles nearly collapse. What's left is the reach: a longer reach needs a slightly faster swing to hit the same cap.

![Joint profiles](figs/fig09_family_joint_profiles.png)

---

## 5. Making it continuous (`Nov24/throw_range_v6_0p8_to_1p7m.yaml`)

The ten files were merged into one config with a table. `--range` picks any distance in 0.80–1.70 m (default 1.20):

```yaml
throw_ranges:
  default_m: 1.2
  table:
  - {range_m: 0.8, reach_m: 0.6,    speed_fraction: 0.3061, sim_landing_m: 0.803, sim_heading_deg: 2.54}
  ...
  - {range_m: 1.7, reach_m: 0.882,  speed_fraction: 1.0,    sim_landing_m: 1.705, sim_heading_deg: 0.99}
base_angle_deg: 0.0        # --base-angle turns the whole throw about the base axis
```

**What happens for an in-between distance (`whip.select_range` → `load_whip_raw`):**

1. **Interpolate only the two parameters, linearly** between the neighbouring rows: `reach = np.interp(r, ranges, reaches)` and `f = np.interp(r, ranges, fractions)`. Requests outside [0.80, 1.70] are refused.
2. Write them as a `throw_level:` and **re-solve everything from scratch**: speed fit to the cap at that reach, uniform slow-down by f, release IK, half-cosine timing, release region, and all clearance checks.
3. **Nothing in joint space or time is blended.** Every intermediate throw is a real, smooth whip swing that passed the same checks as a table row. This is why it can be continuous without averaging two trajectories, which could break the joint limits or the release timing.
4. **`--base-angle θ`** adds θ to `shoulder_pan` at every pose: a rigid turn. Range, speed and flange peak don't change. The checks allow −25° to +180° for `fitted_throw`, and −25° to +45° or +115° to +180° for `pick_throw`.

**Does the interpolation hit the target?** I swept `--range` every 1 cm, 91 throws, each through the full loader. The ball was flown with the same drag + Magnus + spin model the aiming code uses, which matches the MuJoCo sim to 0.2–0.5 cm. Landing minus requested range stays between **+0.3 and +0.6 cm** (mean +0.50 cm). That is the same small long bias the MuJoCo rows show, with no bulges between rows. For `--range 1.25`, which is not a table row, the saved MuJoCo report lands **1.255 m**.

![Interpolation](figs/fig08_interpolation_check.png)

Caveat: between the rows, this check is the flight model, not MuJoCo. Only the ten rows and the 1.25 m run were run in the contact sim.

**Aiming at an ArUco tag (`aim.py`).** lab21 publishes the tag centre `(x, y, z)` in `base_link`. Then:

1. For each table row, find where the ball comes down through height `z`. Interpolate to the target's horizontal distance, then refine on the real swing (secant method, ≤ 4 steps, 1 mm).
2. The base angle is `bearing(target) − bearing(landing at 0°)`. The UR's shoulder/wrist offsets put the throw plane a few cm to the side of the base axis, and this accounts for that.

Range and angle then go to `pick_throw`: route → pick → back to start → throw.

---

## 6. Numbers to quote

| Item | Value |
|---|---|
| Measured flange cap (UR tool-speed safety) | ≈ 1.35 m/s (overshoot 1.44 m/s when scaling kicks in) |
| Planning margin | 97 % of the cap |
| Speed scaling on the 2.5 m v4 run | 0.30 at slider 100 % |
| Hand-E command → ball free | 34 ms (`opening_delay_seconds`) |
| Joint limits used | 180°/s speed, 14.8 rad/s² acceleration (v6 full speed) |
| Clearances enforced | wall 0.10 m, floor 0.15 m, self 0.10 m, hand ≥ 0.30 m from the base axis at every stop |
| Range | 0.80 – 1.70 m, any value, ±1 cm in sim |
| Swing time | 1.75 s (0.8 m) → 0.70 s (1.7 m) |
| Peak torque at 1.20 m (MuJoCo) | 36 % of the limit (shoulder lift) |

*Reproduce the figures:* `python3 lab20/docs/branch_report/make_figures.py lab20/docs/branch_report/figs` (needs numpy, pyyaml, matplotlib; MuJoCo is not required).
