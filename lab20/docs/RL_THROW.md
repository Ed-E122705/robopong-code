# Throw RL

The saved policy is a small correction on top of the v6 family swing. It does not invent the trajectory. A cup goes in. The v6 table supplies the swing. The network adds a jerk residual on lift, elbow, and wrist 1. The base turns to the cup and stays there. Wrist 2 and wrist 3 stay at the v6 seed.

v6 is one swing every 10 cm from 0.80 m to 1.70 m, angles −8° to +12°. Cups between those rows are linear interpolation of reach and speed, then the whip solver. A zero residual is that swing.

## Update

Gaussian REINFORCE. One action per throw: 12 jerk coefficients (4 sine modes × 3 joints). The last layer starts at 0, so training begins on the v6 swing. Each sample is the mean plus Gaussian noise, standard deviation about 0.05. The batch reward is centered, and the mean is nudged toward the samples that landed closer. Playback uses the mean only.

Reward: inside the 10 cm bin, +1.00 at the rim and +1.25 at the centre. Outside, the miss is negative, down to −4. A hit is a landing within 5 cm of the bin centre. Scored in MuJoCo contact (Hand-E grasp, air drag, Magnus), not a drag-only flight.

Physics is fixed: ball 2.7 g / 40 mm, drag 0.47, pad friction 0.5, arm gain 800, jaw speed 255, open command 34 ms before the planned release. Nothing is resampled per throw except the cup and the action noise. The pendant slider is set, not bypassed: `--speed 100` is the swing the policy was trained at; `--transit-speed` is only the tuck and pick moves.

## Checkpoint

`outputs/rl/policy.npz` is the residual kept after the second 45-minute run (1112 iterations, CPU, 14 workers, batch 42, seed 2). Same 16 holdout cups:

| | binned | median miss | reward |
|---|---|---|---|
| v6 family | 16/16 | 0.87 cm | +1.210 |
| first 45 min | 16/16 | 0.59 cm | +1.215 |
| saved (`policy.npz`) | 16/16 | 0.36 cm | +1.223 |

The first 45 minutes are still in `outputs/rl/policy_45min.npz`. The last iteration of the second run was worse (14/16) and was not saved. `outputs/rl_trajectory_*` is a separate from-scratch attempt. It is not this policy.

## Commands

All from `106a-labs/lab20/src/ur7e_sim`.

```bash
# watch the saved mean action. distance in metres, angle in degrees from +x
DISPLAY=:1 PYTHONPATH=../ur7e_throw .venv/bin/python -m rl.watch --distance 1.20 --angle 5

# train from scratch, 45 min, same setup as the kept run
PYTHONPATH=../ur7e_throw .venv/bin/python -m rl.train --cpu --workers 14 --batch 42 --minutes 45 --seed 2

# continue from outputs/rl/policy.npz. Replaces it only if the same holdout improves.
# The file you resume from is copied to policy_45min.npz first.
PYTHONPATH=../ur7e_throw .venv/bin/python -m rl.train --cpu --workers 14 --batch 42 --minutes 45 --seed 2 --resume

# noisy training samples that missed, written to outputs/rl/misses
PYTHONPATH=../ur7e_throw .venv/bin/python -m rl.record_misses

# robot. --speed 100 is the trained swing. --transit-speed is tuck and pick only.
# Drop --no-ball to grip a real ball. Without --execute nothing is sent.
PYTHONPATH=../ur7e_throw .venv/bin/python -m rl.robot --distance 1.25 --angle 5 --pick --execute --no-ball --speed 100 --transit-speed 20
```
