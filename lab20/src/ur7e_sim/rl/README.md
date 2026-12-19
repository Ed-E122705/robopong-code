# Cup throw, following NP-Throw

Reference: Abdullah Mustafa, Ryo Hanai, Ixchel G. Ramirez-Alpizar, Floris Erich, Ryoichi Nakajo, Yukiyasu Domae, and Tetsuya Ogata, “Non-Prehensile Throwing: A Reinforcement Learning Perspective,” arXiv:2609.00771.

The paper plans a throw offline. A target goes in, a joint-jerk trajectory comes out. The policy runs at 20 Hz. Joint velocity and acceleration are clipped. The reward is their weighted sum (live/thrown, position error, velocity toward the target, a success kernel, and penalties on speed after release, acceleration, and jerk). Training is parallel rollouts in a physics simulator. That is the loop in this folder.

This lab is not their UR5e-with-a-tray setup, so three things change:

- The ball is grasped in the Hand-E and let go on the swing. Their object slides off a tray, and they turn the safety system off to reach 5 m/s at the tool. This robot’s flange plateaus at 1.35 m/s. Joint speed is clipped at π rad/s and joint acceleration at 14.8 rad/s², which is inside the pendant’s 191 °/s Normal mode.
- The initial trajectory is the v6 range swing aimed at the cup. The action is a jerk residual on lift, elbow, and wrist 1, integrated with their Eq. 4 and added to that swing. A zero action is the family swing. Their search starts from a stopped arm because the tray can use the whole workspace; random jerks here run into the flange cap immediately.
- Their basket is a hit inside 0.25 m, half the basket width. The target here is a 10 cm bin, so a hit is a landing inside 5 cm. The reward weights are the paper’s, except the joint-speed penalty. They say to scale that penalty to the success term. Printed at −100 it is hundreds of points per step on this swing and hides the bin, so it is scaled by 0.01.

The cell scene, `play_fitted.py`, and the range configs are unchanged. This folder only adds the trainer.

On a machine with an NVIDIA GPU the batch is scored in MuJoCo Warp. Each world runs the Hand-E contact grasp, the same inverse-dynamics arm torque as the viewer, and the same air load. The landing is where the ball crosses the floor. `--cpu` keeps the old drag flight instead.

```bash
cd /home/lakshya/ur7e_throw/106a-labs/lab20/src/ur7e_sim
.venv/bin/python -m rl.train --iters 12 --batch 24
.venv/bin/python -m rl.train --cpu --workers 8 --iters 12 --batch 24
.venv/bin/python -m rl.from_rest --distance 1.25 --theta 0 --iters 8 --batch 24
```

The run writes `outputs/rl/policy.npz` and `outputs/rl/report.json`. It prints the family swing’s miss on held-out cups, then the learned mean action on those same cups.

The training scores are drag flights with no window. To watch the arm, add `--show`. That opens the cell and plays one sampled throw after each iteration (lift, elbow, and wrist 1 are the joints the residual can move). The other samples in the batch stay headless. Close the window and training continues.

To watch the saved policy without another training run:

```bash
DISPLAY=:1 .venv/bin/python -m rl.watch
DISPLAY=:1 .venv/bin/python -m rl.watch --slow 2
```

The green cylinder is the 10 cm bin. `--slow 2` plays the swing at half speed. `--throws` sets how many bins to play, and `--distance` with `--theta` (degrees) repeats one bin. Close the window to exit.
