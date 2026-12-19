# Absolute marker localization

Use the original rigid 49 mm five-tag board, flat and face up. Aim for 6–8 placements across near/far and left/right, including interior points. Four placements are the minimum for a recommendation. Keep a letter for the same physical placement if you repeat a capture.

## 1. Lab setup

From the repo root on `multiview-new-perception`, run `bash scripts/build.sh`. Confirm the executables `perception_capture` and `perception_eval` are installed. Start the UR driver, set `EE106_UR_ROBOT_IP` and connect the wrist RealSense as for the previous sweep.

## 2. Survey the board

1. Confirm `z_m` in `workspace_truth.yaml` is the signed height of the printed surface relative to `base_link`, not the floor or the gripper. Override inside a slot if it changes.
2. Check that the line hangs freely from a fixed point centered 140.1 mm along `tool0` +Z from the flange. Use the last contact point before the free vertical segment. Override with `--offset-mm X Y Z` in **tool0 axes** if needed. Keep the weight just above the board.
3. Run `python3 scripts/workspace_measure.py A` and use pendant-managed freedrive. The script only reads TF and displays the suspension point in `base_link` meters. Tilt is informational; the offset rotates with the tool. Displayed Z is the suspension height, not the board height.
4. Align over **5**, wait for the line to settle and `READY`, then press Enter. Repeat for **2**. Type `5` or `2` then Enter for another independent alignment. `u5`/`u2` undo the latest reading; `r5`/`r2` clear that tag. Check the displayed deviations. `s` saves both coordinate-wise medians and exits; `q` discards the session. You can also fill the YAML manually in `base_link` meters.
   - For A, take three readings per tag, moving away and realigning with different wrist tilts. If XY shifts by more than 1–2 mm, recheck the suspension point and offset. Otherwise one reading per tag is enough for B–H.
5. End freedrive on the pendant. Exiting the script does not control the robot. Verify External Control is ready before any automated motion.
6. Run `python3 scripts/workspace_capture.py A --check`. Verify IDs and signs. The script requires 147.2 ± 3 mm separation and infers 1, 7 and 8. The check cannot detect a shared shift, axis reversal or swapped IDs.

## 3. Record

Remove the measuring setup, clear the workspace and keep the e-stop accessible. With the board fixed:

```bash
scripts/tuck.sh
python3 scripts/workspace_capture.py A
```

Confirm when ready. Expect 570 frames with poses, two passes and `CAPTURE CHECK: PASS`. Inspect any `REVIEW` before moving the board. Back up the entire `workspace_runs/<timestamp>/` folder. Each contains its own `ground_truth.yaml`. Repeat steps 2–3 with B through H as time allows.

## 4. Laptop

```bash
python3 scripts/workspace_analysis.py workspace_runs/20*
```

Supply explicit complete run directories instead of the glob if any runs were interrupted. Default budget: 1200 seconds; change with `--time-budget`. Requires NumPy, PyYAML, OpenCV with ArUco, SciPy and Matplotlib. No ROS or network.

Read `workspace_report/REPORT.md`, `heatmap.png`, `scores.csv`, `points.csv` and `review.yaml`. Each XY map trains without the entire test placement. Candidate weights are refitted on all observations for later independent testing, never applied live. Horizontal constraints assume level tags. These results concern marker centers, before the 79 mm cup offset.
