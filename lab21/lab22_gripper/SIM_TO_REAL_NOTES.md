# Custom gripper: simulation and sim-to-real notes (2026-12-08)

Why do the v6 range throws land about 0.3 m long with the custom STS3215 gripper, and what does
the simulation say? This file records the model, the measurements and what has been ruled out.

## Summary

- The real throws land **1.18× the sim distance**: the 1.3 m throw lands at 1.60 m (sim 1.35 m),
  the 1.5 m throw at 1.83 m (sim 1.55 m).
- The cause is **not found yet**. Within the sim, no release timing, swing speed-up, drag change
  or plausible ball spin reaches the real distances (table below).
- **Workaround until the cause is found:** with the `Nov24_sts` table, run
  `--range = target / 1.18`. This rests on two throws; test it on a short throw first (below).
- **Next measurement:** record the arm during one throw with `record_throw.py`; this shows
  whether the arm or the gripper/ball is responsible.

## Real throws

| Config | Label | Real landing (x from base centre) | Source |
|---|---|---|---|
| `config/range_v6_sts/throw_range_1p30m.yaml` | 1.3 m | 1.60 m | measured |
| `config/Nov24_sts/throw_range_v6_0p8_to_1p7m.yaml --range 1.5` | 1.5 m | 1.83 m | measured, ball lands in the cup (video `VIDEO-2026-12-08-02-01-53.mp4`) |

The ball is held 7 cm further from the flange than with the Hand-E (measured).

## The gripper model

Files in `lab20/src/ur7e_sim/`:

| File | What it does |
|---|---|
| `sts_gripper_model.py` | MuJoCo model of the three-finger gripper, built from `cad_v2/ASSEMBLY_REFERENCE_DO_NOT_PRINT.stl` |
| `play_sts.py` | Plays an STS throw config through that gripper. The fingers open with the servo speed and acceleration from the config's `gripper:` block, and the ball leaves when it stops touching them |
| `replay_ball_offset.py` | Older quick check: the Hand-E pads moved along the tool axis to a chosen ball distance |
| `outputs/sts_gripper.png` | Picture of the model holding the ball |

How the model is set up:

- **Mounting:** the U bracket bolts to the two holes on each side face of the Hand-E body
  (0.086 m from the flange; the Hand-E's own fingers are off). This puts the caged ball
  0.2095 m from the flange, about 7 cm beyond the sim's Hand-E grip point (0.1425 m), which
  matches the measured offset.
- **Orientation:** the servo block labelled **BACK** (CAD +y) faces tool −y, the robot side
  during the swing: one finger behind the ball, two in front. `--flip` turns it round; it
  changes landing by about 1 cm.
- **Checked against the video:** the CAD was fitted to a frame of the hand-held video
  (`IMG_2463.MOV`), with screw holes matching to about 2 px. The modelled fingers line up with
  the real ones, and the ball rests low on the fingertips in both.
- **Collision shapes:** the ball touches a chain of capsules along each finger (within about
  1 mm of the CAD surface) and a disc under the servos. The meshes are for looks only.
- **Assumed, not measured:** gripper mass 0.40 kg, finger mass 8 g, PLA friction 0.3, and 5 ms
  from the open command to the servos moving.

The `cad/` folder is the first CAD export (kept for reference); `cad_v2/` is the current one.

## Results

All results use base height 0.84 m above the floor (from the video; the configs say 0.72 m, the
old sim used 0.9 m).

| Case | 1.3 m throw | 1.5 m throw |
|---|---|---|
| **Real** | **1.60** | **1.83** |
| Custom-gripper sim, as configured | 1.35 | 1.55 |
| Gripper releases later (best case) | ≈1.45 | ≈1.65 |
| Best possible release instant anywhere on the swing (no gripper, no drag change) | ≈1.42 | ≈1.63 |
| Whole swing played 12 % faster | 1.44 | 1.67 |
| No air at all | 1.37 | 1.59 |
| 60 rev/s backspin (with the sim's lift model) | 1.59 | 1.84 |

Details of the as-configured sim:

- The ball stays caged until the fingers move.
- It leaves 30–37 ms before the planned release instant, because `opening_delay_seconds: 0.06`
  is an estimate and has not been measured.
- It leaves at about 23° elevation, not the planned 32°.
- In the sim, the arm tracks the plan to within 0.7°, at under 45 % of the torque limit.

## What has been ruled out, and what is left

1. **Release timing alone:** no. Even the best release instant on the swing falls 0.2 m short.
2. **The sim arm lagging:** no. Tracking and torque are well within limits.
3. **The tape's zero being offset from the base centre:** no. The cup was measured at x = 1.83 m
   from the base.
4. **Drag:** at most 4 cm.
5. **Backspin:** it would take about 60 rev/s, a surface speed of 7.5 m/s on a ball moving at
   1.9 m/s. The fingers cannot impart that, and the sim's lift model (C_L = rω/v) already
   overestimates lift. At most a partial contributor.
6. **Left open:** either the real arm moves faster than the plan the sim plays, or the ball
   leaves the gripper faster than the gripper point itself (something in the real release the
   model misses). The Nov 21 Hand-E recording (`ur7e_throw/data/run1.csv`, see
   `ur7e_throw/robot_limits.py`) found the arm followed the plan closely, but no throw with
   this gripper has been recorded.

**Video flight reconstruction:** inconclusive. A camera model was fitted to the robot, the tape
and the cup, and the ball was tracked over frames 170–185, but the fitted gravity came out at
16–22 m/s². At 30 fps, with the camera looking almost along the throw, forward speed is not
observable. The video does show the swing-to-release time (about 0.35–0.41 s) and the flight
time (about 0.5 s) roughly as in the sim.

## Workaround: correct the requested range

| Target | `--range` |
|---|---|
| 1.20 m | 1.02 |
| 1.50 m | 1.27 |
| 1.83 m | 1.55 |
| 2.00 m | 1.70 (the table's longest) |

A constant offset (target − 0.31) fits the two throws equally well, but the two rules diverge
on short throws: for a target of 1.20 m, the ratio rule gives `--range 1.02` and the offset
rule gives 0.89. Throw at that target first to see which rule holds.

## Next measurements, in order

1. **Arm recording:** from `lab20`, in a second terminal before throwing:
   ```bash
   python3 src/ur7e_throw/tools/record_throw.py --out throw_1p5.csv
   python3 src/ur7e_throw/tools/compare_throw.py --config src/ur7e_throw/config/Nov24_sts/throw_range_v6_0p8_to_1p7m.yaml --csv throw_1p5.csv
   ```
   If the measured joint speeds match the plan, the extra speed comes from the release;
   otherwise it comes from the swing.
2. **Release latency:** `scripts/gripper_check.sh latency` with the ball in, then set
   `opening_delay_seconds`.
3. **Side-on video:** phone still, square to the tape, 2–3 m away, with the release point and
   landing in frame and a known length visible.

## Running the sim

Needs `pip install mujoco numpy scipy pyyaml` (plus `pillow` for `--snapshot`). From `lab20/src`:

```bash
python3 ur7e_sim/play_sts.py --config ur7e_throw/config/range_v6_sts/throw_range_1p30m.yaml --mount 0.84
python3 ur7e_sim/play_sts.py --config ur7e_throw/config/Nov24_sts/throw_range_v6_0p8_to_1p7m.yaml --range 1.5 --mount 0.84
# add --view --slow 5 for the viewer (use mjpython on macOS); --latency, --delay, --flip, --ball for what-ifs
```
