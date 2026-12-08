# The method under test: Library of Hands (LoH)

The robot work tests one method: Library of Hands (LoH), from the paper "Library of Hands: Fix the Hands, Not the World Model" (arXiv preprint, 2026). This file gives the method at the level of the paper and shows how it maps onto the robot test. The robot is a test bed for LoH. The set-up stages and V-JEPA 2-AC are the tools.

## The problem

- A frozen world model predicts the next latent state from the current image and an action. A planner (CEM) searches for the actions that reach the latent state of a goal image.
- A **hand** sits between the planner and the robot and changes each command: u = M · c(k − d) + b. M turns and scales the command, d is a delay of 0–5 steps, and b is an offset.
- In training, the hand is the identity. In deployment, a new camera position, controller or operator changes the hand. The world does not change, but the plans go the wrong way.
- Example from the paper: a turn of 90 degrees drops a frozen LeWM planner from 77.5% to 7.8% success.

## The method (four stages)

LoH trains nothing. The weights of the world model never change.

| Stage | What it does |
|---|---|
| **Sense** | After each block, find the action that best explains the change from z(t) to z(t+1) under the frozen predictor: argmin over a of ‖z(t+1) − f(z(t), a)‖². Use gradient descent from 9 starting points. This action is the "reading". Use a block only if its error is below the surprise threshold θ (the 95th percentile of the one-block error of the frozen model with no change). A Laplace approximation gives the uncertainty of each reading |
| **Explain** | Explain the readings with a map from commands to readings. Compare 5 classes of map (identity, turn and scale, mirror, linear, affine) × 6 delays = 30 models, with exact Bayesian evidence. The identity with no delay has prior 0.5. A clip model handles actuator limits |
| **Remember** | Keep every identified hand in a library. In each episode, the stored hands and a "new" source compete to explain the readings. A sticky prior favours the hand of the last episode. A returning hand needs only enough readings to be recognised, not identified again |
| **Act** | CEM plans through the chosen map, so the frozen model sees the actions that will really reach the robot. Replan when the one-block error exceeds θ |

Calibration before deployment, with no hand and known actions: the sensor R² (bar: 0.5 or more), the sensor gain g, and the threshold θ.

## How it maps onto this robot

| Paper term | On the Franka |
|---|---|
| World model | V-JEPA 2-AC, official release, frozen (see MODELS.md; backup: DINO-WM) |
| Camera for the model | The left image of the ZED 2 on its tripod. The model uses one exterior camera. The wrist RealSense D435i is not a model input (record it for the video only) |
| Block | One V-JEPA 2-AC step: one end-effector move, about 1 s |
| Command c | The x and y end-effector translation that the planner sends. z passes through with no map, as in the RoboCasa tests of the paper. Reach does not use the gripper |
| Hand (main test, E2-ctrl) | The controller frame: the controller interface reads the x and y of each command in a frame turned by 90 degrees, before they reach libfranka. This is applied in our code; report it as such |
| Hand (pilot, E0-B) | A camera move: the ZED 2 tripod moves from position A to position B (tape marks on the floor). V-JEPA 2-AC reads the action axes from the camera view, so a new view turns the action frame. Sensor only |
| Reading | Invert the V-JEPA 2-AC predictor on the images before and after each move (the planner's own rollout) |
| Calibration | The E0 random moves at position A: sensor R², gain g, threshold θ |

The three planners of the main test (TEST_DESIGN.md, E2):

1. **Frozen**: V-JEPA 2-AC with its planner unchanged.
2. **LoH**: the same planner through the map that LoH chooses.
3. **Told planner**: the frozen planner with the normal controller on the same goals. A plan through the true map (the inverse of the 90-degree turn) gives the same motion (the upper bound).

## Evidence for V-JEPA 2-AC (simulation, RoboCasa, place task)

These runs used the jepa-wms release and planner of V-JEPA 2-AC, not the official planner that the robot uses (MODELS.md, "Two releases").

| Item | Value |
|---|---|
| Sensor at the home camera: R² / gain / turn of the frame | 0.68 / 0.95 / 35.2 degrees |
| Success after returns: frozen / true hand / LoH | 21.9% / 35.9% / 35.9% |
| LoH minus frozen after returns | +14.1 pp, 95% interval [−3.1, +29.7] (8 seeds) |
| LoH minus frozen with no change | +8.8 pp [+2.5, +13.8] (4 seeds) |
| Frame turn against camera move θ | −0.85 · θ (offline on DROID images: −0.67 · θ) |

What this means for the robot:

- A camera move is a hand for V-JEPA 2-AC, inside the range of camera positions that DROID used.
- LoH equalled the planner told the true hand, but the interval is wide. The real robot is a stronger test.
- Recall saved little in RoboCasa: a fresh fit was confident by the third of 12 plans. The main claim on the robot is correction after the camera moves, not recall.
- In RoboCasa, the frozen V-JEPA 2-AC planner was weak at reach (3 of 16, then 0 of 16 episodes). On real Franka arms, V-JEPA 2 reports reach at 100% with the official planner. E1 checks this on this robot first.

## Rules

- Use the method of the paper with its constants. Do not tune LoH on the robot results. If a constant must change for the robot (for example the block length), write the change and the reason in LOG.md before the counted runs.
- Fix the rules of each experiment (success distance, number of episodes, pass bars) in LOG.md before its runs.

## Code

The frozen planner is the official vjepa2 planner (MODELS.md). LoH adds three small parts to it:

1. **Sensor.** Invert the predictor on the tokens before and after each move (gradient descent on the action, 9 starts). E0 already needs this part.
2. **Library.** The Explain and Remember stages. They are in the `loh` package of the companion repository `ssrhaso/library-of-hands` (numpy and torch only). A copy is in [loh/](loh/) (unchanged; source commit and API in [loh/README_ROBOT.md](loh/README_ROBOT.md)).
3. **Plan through the map.** In `cem`, the samples are commands. Pass their x and y through the chosen map before the predictor call. Send the command itself (not the mapped action) to the arm.

The `loh` package follows the interface of LeWM (`action_encoder`, `predict`), so V-JEPA 2-AC needs an adapter. The adapter of the project code for the official model (load, encode, predict, invert) is in [robot/vjepa_adapter.py](robot/vjepa_adapter.py). The glue between the two is not written yet (loh/README_ROBOT.md, "Open points").

E1 needs no LoH code. E0 needs only the sensor. E2 needs all three parts.
