# RoboPong perception — lab checklist

## 0. Back up the old checkerboard photos before switching branches
On the lab computer, find the original 9×7 calibration session:
```bash
find ~ -name 'sample-001.npz' 2>/dev/null
```
Set `CAL` to the **containing folder** (omit `/sample-001.npz`). Archive the whole session, including the YAMLs:
```bash
CAL="/path/to/calibration-9x7"
tar -czf ~/robopong-checkerboard.tar.gz -C "$CAL" .
tar -tzf ~/robopong-checkerboard.tar.gz | grep -cE '^\./sample-[0-9]{3}\.npz$'
```
Expect **30**. Upload `~/robopong-checkerboard.tar.gz` to Drive and send me the link. The photos are inside the `.npz` files.

## 1. Setup
From the `106a-labs` root, with the updated `multiview-new-perception` branch on the lab computer:

```bash
git switch multiview-new-perception
CFG=lab21/src/aruco_throw_alignment/config
# Verify markers.targets in $CFG/alignment.yaml: black square only, 49 mm = 0.049 m.
scripts/build.sh
cp "$CFG/perception_ground_truth_new.yaml" perception_truth_a.yaml
```

**Before moving the robot**, test the lab installation on the old recording:
```bash
scripts/perception_experiment.sh --eval perception_runs/20261208_233238 \
  --truth "$CFG/perception_ground_truth.yaml" --full-analysis --out perception_runs/smoke-test
```
Expect `Finished` and a report. `INCONCLUSIVE` is normal for this old recording. Resolve any import errors in the ROS environment first.

## 2. Place and measure
Tape the five reprinted tags flat inside the search area, away from the edges. No cups. Take a photo.

```text
 Far    1        2
            5
 Near   8        7
          Robot
```

Edit **`perception_truth_a.yaml`** in the repo root. Replace `null` with **meters**:
- Ten center-to-center distances in the listed order: 1–2, 2–7, 7–8, 8–1, 1–5, 2–5, 8–5, 7–5, 1–7, 2–8.
- `floor_z_m`: vertical distance from the `base_link` origin to the printed tag surface, **negative** below the base. Example: 88.5 cm below → `-0.885`.

## 3. Record
Start the course UR driver, set `EE106_UR_ROBOT_IP`, connect the wrist RealSense. The script starts the camera and MoveIt. Clear the workspace; keep the e-stop in hand.

```bash
scripts/tuck.sh
scripts/perception_experiment.sh --truth perception_truth_a.yaml \
  --passes 2 --frames 15 --step 0.06 --stationary-frames 60
```

Type `yes` when ready. **Before moving tags**, check `CAPTURE CHECK: PASS` (570 sweep + 60 stationary frames). If `REVIEW`, inspect the listed missing frames, depth or IDs.

## 4. Analyze and share
Copy the printed `Next:` command, or substitute the actual timestamp below:

```bash
RUN=perception_runs/YYYYMMDD_HHMMSS
scripts/perception_experiment.sh --eval "$RUN" --full-analysis
```

Analysis is offline (20-minute budget). If analysis fails, rerun **only this step**. For a tape correction, edit `$RUN/ground_truth.yaml` first.

Send **`$RUN/report/REPORT.md`** and **`$RUN/report/recommended_config.yaml`**, labeled A or B. Back up the entire `$RUN` folder, including raw images, `stationary/`, `report/results/` and `report/plots/`.

**Layout B:** copy the template to `perception_truth_b.yaml`, rearrange, remeasure, and repeat steps 2–4 with that filename and the new timestamp. Delete unused pair rows if using fewer tags.
