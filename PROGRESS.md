# Progress report (10 Dec 2026)

Library of Hands (LoH) on a real Franka Panda with the frozen V-JEPA 2-AC planner, at the Bristol Robotics Laboratory. For the numbers, see [RESULTS.md](RESULTS.md). For each session, see [LOG.md](LOG.md).

![Overview](figures/experiments_overview.png)

## What is done

| Step | Question | Result |
|---|---|---|
| Set-up (30 Nov, 7 Dec) | Does the arm, gripper, camera and model work together? | Yes. libfranka 0.9.2, Robotiq 2F, ZED 2, V-JEPA 2-AC on the laptop GPU (one plan 70 s) |
| E0-A (7-8 Dec) | Can the frozen model read the executed move from the camera? | Yes. R² 0.665 (rule 0.5). It sees the 90 degree turn (87.6 degrees) |
| E1 (8-9 Dec) | Does the frozen planner fail when the controller is turned 90 degrees? | Yes. Normal 10/10, turned 0/10 |
| E2 pilot (8 Dec) | First LoH episode on the arm | Frozen fail, LoH success in 5 moves |
| E2 blocks 0-2 (9-10 Dec) | Does LoH recover, do no harm, switch back and recall? | Turned: frozen 0/10, LoH 10/10. Normal: frozen 5/5, LoH 5/5. LoH learnt the turned hand from one move, changed back to normal after one move, and recalled the stored turned hand after two moves |

![E2 distance to goal](figures/e2_curves.png)

![E2 end frames: start, goal, frozen, LoH](figures/e2_end_frames.jpg)

## What is next

| Step | What | Time |
|---|---|---|
| E2 blocks 3-8 | 60 episodes (turned, normal, turned, turned, normal, turned). Then the rules P1-real and P2-real | About 12 h, 4-6 sessions |
| E3 | Pick the green block, place it on the yellow block; turned controller; frozen against LoH. Draft: [E3_DESIGN.md](E3_DESIGN.md), to be approved | About 12-16 h after E2 |
| Paper figures | `analysis/fig_*.py` make `figures/` from the run data | After each block |

## Limits to state

- One scene, one block, 5 fixed goals, one camera position. The goals repeat in each block.
- The frozen planner is the only baseline. An oracle (the true inverse turn) would give the upper bound.
- LoH costs 31 s more compute for each move, and needs the E0 calibration (θ, gain).
- The 90 degree turn is the kind of change that LoH models directly.

## Data

On the loan laptop: `~/e1/A2`, `~/e2/A2` (with the LoH library `library.pkl`), `~/goals/A2`, `~/wrist` (wrist camera video, demos only). Copies on Google Drive ("BRL EXPERIMENTS (LOH)"): `brl_2026-12-09.tar`. Copy the 10 Dec data at the next session.
