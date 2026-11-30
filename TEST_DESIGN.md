# Proposed real-robot test

This design is a proposal. It is not agreed with the BRL. Update the ethics record of the project before E1, the first time that the model moves the arm.

## Question

A frozen world model reads the direction of its actions from the camera view. If the camera moves, the same command moves the arm in a different direction in the model's view, so the planner goes the wrong way. The project calls this map from commands to applied actions the "hand". The "Library of Hands" (LoH) method of the project keeps the model frozen. It reads the hand from the robot's own moves and corrects the commands. Does LoH recover the success that a camera move removes on a real arm?

## Model

| Role | Model | Reason |
|---|---|---|
| Main | V-JEPA 2-AC (released checkpoint, no training) | The only model with published zero-shot results on a real Franka (reach 100%). It was trained on DROID: a Panda, ZED cameras and 7-value end-effector moves |
| Backup | DINO-WM from JEPA-WMs (pretrained on DROID) | Use it if one V-JEPA 2-AC plan takes minutes on the 12 GB GPU. It had the strongest LoH result in simulation (RoboCasa) |

## The task: reach to a goal image

1. Record the goals first. Move the arm to a goal position, save the image from the active ZED and the end-effector pose, then move it back. Use a few goals for each camera, inside a safe box above the table.
2. Each episode starts at a fixed home pose.
3. Each step: the planner gets the current image (the left image of one ZED) and the goal image. CEM searches for an end-effector move (xyz only, rotation zero, each axis in [-0.05, 0.05] m). The arm makes the move.
4. The episode ends at the goal or after a maximum number of steps. Set this maximum after the plan time is known (SETUP.md, stage 6).
5. Success: the final end-effector position is within a distance of the recorded goal pose. Fix the distance (for example 5 cm) before the counted runs.

The camera move is the change: the software switches the active camera from ZED A to ZED B, then back to A. Nobody moves a tripod during a pass.

Planner on the robot: horizon 1, as in the V-JEPA 2 paper (faster than the project setting of horizon 3). The paper uses 800 samples and 10 iterations. Reduce the samples if the plan is too slow, and record the setting.

## Experiments, in order

| # | Experiment | Robot time | Rule to continue |
|---|---|---|---|
| E0 | Sensor check, no planning. About 150 random small flat moves at each camera position. For each move, find the action that best explains the image change through the frozen model, and compare it with the commanded move | 1 half-day | The reading follows the commands at both cameras, and the turn between A and B is large (aim for 60 degrees or more) |
| E1 | Headroom gate. Frozen planner, reach, about 10 episodes at camera A and 10 at camera B | 1 half-day | Camera B costs the frozen planner about 15 points or more. If not, turn the commands by 90 degrees in software (as in the main tests of the paper) |
| E2 | Main test. Cameras A, B, A. Three planners: frozen, LoH, and calibrated (the true hand from the E0 moves at each camera, the upper bound) | 2–3 half-days | Report the result |
| E3 | Stretch: pick-and-place (V-JEPA 2, Figure 10), and the video for the Presentation in Practice | 1–2 half-days | |

Metrics: reach success, the direction error of the first action, and the number of steps to the goal.

## Camera positions

- In simulation (RoboCasa), the turn of the V-JEPA 2-AC action frame follows the camera: turn ≈ −32 − 0.67 × camera yaw (degrees). A camera move inside the range that DROID used is a natural hand.
- DROID cameras look from the sides and the front of the robot. From behind the robot, the reading fails (R² 0.03–0.36 in simulation). Do not put a camera there.
- So put ZED A and ZED B far apart around the table (about 90–120 degrees of yaw), both inside the DROID range. E0 measures the real turn and confirms the positions.

## Data

- No training data. The models and LoH stay frozen.
- Record: goal images and poses, the E0 random moves (the robot state gives the labels), and every episode (images, robot state, planned and applied actions, plan times).

## Cautions

- On DROID data, recognising a returning camera from one or two moves failed. Make "correction after the camera moves" the main claim, not "recall when the camera comes back".
- One plan took 2–4.5 min in the project logs (horizon 3, other GPUs). Measure the plan time before you set the number of episodes.

## Outputs

- A video for the Presentation in Practice (21 Jan 2027).
- Possibly a live demonstration in the BRL at the viva.
