# RoboPong — project implementation

UC Berkeley EECS/ME C106A/C206A · Fall 2026

RoboPong is a target-directed robotic throwing system using the UR7e, a wrist-mounted RealSense camera, trajectory planning, reinforcement learning and a custom three-finger gripper. The [project website](https://ed-e122705.github.io/robopong-original/) describes the design, implementation and experimental results.

## Code branches

### [`rl-perception-merge`](https://github.com/Ed-E122705/robopong-code/tree/rl-perception-merge)

End-to-end integration of wrist-camera ArUco localization with ball pickup, calibrated trajectory planning and the reinforcement-learning throwing policy. This is the combined stack used to demonstrate target-directed throws and record additional experiments.

Source snapshot: `cd8e437f9e3f971344b3a699304019571a86ebe0`.

### [`multiview-new-perception`](https://github.com/Ed-E122705/robopong-code/tree/multiview-new-perception)

Further characterization of the perception system, including checkerboard calibration, configurable camera intrinsics, multi-view target estimation and workspace-survey tools. The branch was used to investigate localization accuracy, depth estimation and systematic camera-mount errors.

Source snapshot: `a86264aa6170b7764ac7f8c1281b3bff325704ba`.

### [`multiview-estimation`](https://github.com/Ed-E122705/robopong-code/tree/multiview-estimation)

Multi-view ArUco pose estimation using a lowered wrist-camera scanning pose, refined tag corners and measured tag sizes. Combines observations into robot-frame target estimates for more robust alignment and downstream throwing.

Source snapshot: `da47b57dbd9e553286effd8707f197f10a20d07d`.

### [`lakshya_rl`](https://github.com/Ed-E122705/robopong-code/tree/lakshya_rl)

MuJoCo and MuJoCo Warp training for residual reinforcement learning and full-trajectory optimization. The policies learn corrections to the calibrated swing, and the separate full-trajectory approach explores throws at different XYZ target positions.

Source snapshot: `ef1eccf9c6b6de04ff5d96f8bca95b24a16e61be`.

### [`custom_gripper-v12`](https://github.com/Ed-E122705/robopong-code/tree/custom_gripper-v12)

Control and integration of the custom three-finger, direct-drive STS3215 servo gripper. Includes driver code, ROS 2 interfaces, calibration and verification tools, gripper-specific trajectory configurations, and project CAD models for the independently tested hardware.

Source snapshot: `81804e8ed0a35dc27a626cbb92af589e76ae548a`.

## Repository structure

- `lab20/`: throwing motion, simulation, robot learning, and UR7e execution code.
- `lab21/`: perception and ArUco alignment; the custom-gripper branch also contains the gripper CAD and documentation.
- `scripts/`: project build, perception, simulation, and throwing utilities (where present in each source branch).

The default `main` branch contains the integrated `rl-perception-merge` project snapshot. Each named branch preserves the project files at the source commit identified above, rather than merging incompatible experimental versions. This is a project-only archive: unrelated course labs, raw experimental recordings and bulk simulation media are excluded. Selected calibration configurations, policy checkpoints and compact result files are retained. Generated third-party Hand-E visual meshes are omitted; the existing import script can regenerate them from the appropriate upstream description package. Hardware operation requires the original ROS 2/UR driver environment, lab authorization and safety checks; use simulation or preview mode first.
