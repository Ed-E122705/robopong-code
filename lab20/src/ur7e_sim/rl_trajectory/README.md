# Full-trajectory throw training

From `ur7e_sim`, with the existing MuJoCo environment:

```bash
PYTHONPATH=../ur7e_throw .venv/bin/python -m rl_trajectory.train
```

Training runs until Ctrl-C by default. Use `--iters 100` for a bounded run and
`--out outputs/rl_trajectory_experiment` for a separate run. The default
`--device auto` measures one warm batch on each available backend and picks the
faster one. Use `--device cpu` or `--device gpu` to force a backend. CPU workers
run MuJoCo in parallel. The GPU runs contact physics in MuJoCo Warp.
Path generation and clearance checks use the CPU worker pool on either backend.
`--workers 8` is the default on machines with eight or more logical CPUs. Check
`path_prep_s` and `rollout_s` in `metrics.csv` when tuning worker count. The
clearance check skips fixed boxes whose distance from the entire sampled path
already exceeds the closest obstacle distance. It uses the same path samples and
margins for all boxes that can affect the result.

On the RTX 4070 Laptop GPU, use `--device gpu --batch 256` for more parallel
rollouts. This changes the number of throws per policy update. Compare wall-clock
time, `throws_per_s`, and holdout hit rate when comparing batch sizes. The trainer
uses the GPU's existing driver settings. For a live view of load, memory and
temperature, run `nvidia-smi -l 2` in a separate terminal.

The policy sees the bin XYZ and learns the shoulder lift, elbow, and wrist 1
curves and the jaw-open phase from a fixed grasp shape. The base aims the
vertical grasp plane through the bin XY, accounting for the UR wrist offset.
Base pan and wrists 2 and 3 hold fixed throughout the swing. The simulator
starts at the aimed grasp pose. The clearance check also covers the base-only
path from the neutral grasp pose to that angle. No V6 motion is used.

The planner retimes against the joint command velocity and acceleration limits,
which default to 80% of the configured maxima, and the measured flange speed
cap. The simulation uses effort-limited motors and the furnished cell.
The mounting cylinder is 0.90 m tall and the rear cabinet is 0.72 m tall.
The camera extends 0.20 m from the origin of `wrist_3_link` along its local
negative Z axis. The 0.08 × 0.06 m cross-section is provisional, using the two
short dimensions from the MoveIt scene. The planner checks the camera's swept
envelope during base aiming and the swing. The box in playback shows its pose,
and the simulated wrist inertia excludes camera mass.

The planner checks sampled arm, gripper, and held-ball clearance against the
floor, pedestal, both walls, the table, the cabinet, and possible gripper
self-collisions. The default extra buffer is 5 cm. Increase it with
`--clearance-buffer 0.08` for 8 cm. Paths that violate the margin are rejected
before rollout. These are checks on commanded simulation paths using a
geometric envelope. Verify the real cell, fixtures, grasp, and transit route
before hardware use.

Add unmodeled fixtures with `--keepout-box X Y Z WIDTH_X WIDTH_Y HEIGHT_Z`.
Use each fixture's measured center and full dimensions in metres in the
simulator world frame, with Z measured from the floor. Repeat the option to
cover several fixtures or parts of an irregular fixture. Training and video
evaluation load those same boxes. The default margin only applies around
geometry the planner knows about. Warp may compile new collision kernels on
the first GPU run after changing the fixture geometry.

The bin is a virtual opening with a 5 cm radius. A hit requires the released ball
to cross the opening plane downward within that radius. Training samples X from
0.8 to 1.6 m, Y from −0.25 to 0.25 m, and Z from 0 to 1.5 m independently.
At floor level, the scoring plane for the center of the ball is one ball radius
(2 cm) above the floor. This also applies to targets lower than 2 cm.
Override these with `--x-range`, `--y-range`, and `--z-range`. The reachable
portion of those ranges depends on the arm limits and grasp pose.

`metrics.csv` records reward, hit rate, closest-flight miss, release rate,
throughput, peak commanded joint velocity and acceleration, and the rate and
minimum margin of clearance rejections. Compare the
`holdout` rows, which use deterministic throws on the same fixed target sample.
`latest.npz` stores the most recent policy and `best.npz` stores the policy with
the highest holdout hit rate, using mean reward to break ties.

Every 100 updates, training replays `best.npz` in CPU MuJoCo and saves slow-motion
GIFs and an `eval.csv` in `videos/update_000100/`, `videos/update_000200/`, and so
on. The six video targets are sampled once per seed independently of the online
training targets and checkpoint-selection holdout. Every recording uses those
same targets, including misses. The update folder names indicate when the replay
was made. The clips and CSV identify the checkpoint update that was replayed.
Rejected plans appear in the CSV as `clearance_rejected` and have no clip.
Use `--video-every 50` to change the cadence, `--video-every 0` to disable it, and
`--video-throws 12` to evaluate more targets. Headless rendering defaults to EGL.

To record an existing checkpoint, including one from an active run:

```bash
MUJOCO_GL=egl PYTHONPATH=../ur7e_throw .venv/bin/python -m rl_trajectory.record \
  outputs/rl_trajectory/best.npz --out outputs/rl_trajectory/videos/manual
```

Pass the training run's `--seed` to reuse its video targets. CPU replay scores
may differ from GPU holdout scores because the contact solvers differ.
