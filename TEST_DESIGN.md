# Plan: test LoH on the real arm

This is the plan of the project. It is not yet agreed with the BRL. The ethics record of the project must be updated before E0, the first recorded experiment.

## Question

A frozen world model infers the direction of its actions from the camera image. When the camera moves, the planner sends the arm the wrong way. Library of Hands (LoH, see [LOH.md](LOH.md)) keeps the model frozen, reads this error from the robot's own moves and corrects the commands. Does LoH recover the success that a camera move removes on a real arm?

## Decisions

| Item | Decision |
|---|---|
| Method under test | LoH, as in the paper, with its constants |
| Model | V-JEPA 2-AC, official release (see [MODELS.md](MODELS.md)). Backup: DINO-WM, only if a plan is too slow |
| Code path | The official vjepa2 planner (`WorldModel`, `cem`) is the frozen planner. LoH is a thin layer on it (LOH.md, "Code") |
| Task | Reach to a goal image |
| The change (the hand) | The ZED 2 tripod moves: position A, then B, then A again. Fallback: a turn of the x and y commands by 90 degrees in software |
| Model input | The left image of the ZED 2 (1280 x 720), preprocessed as in MODELS.md. The wrist RealSense is not a model input |
| Planner setting | The paper setting: 800 samples, 10 iterations, top 10, horizon 1, xyz clip ±0.05 m. If one plan takes more than 60 s, use 400 samples and record it |
| Gripper | Not used. Reach needs no gripper command, so the "Disconnected" Hand does not block E0 to E2 |

## The task

1. **Goals.** Choose 5 goal positions inside a safe box above the table, 10–30 cm from the home pose. For each camera position, move the arm to each goal by code, save the ZED image and the end-effector pose, and move back.
2. **Episode.** Start at the home pose. At each step, plan from the current image, the current state and the goal image. Send the xyz move to the arm. Stop at the goal or after 10 steps.
3. **Success.** The end effector ends within 5 cm of the goal position (from the robot state).

Fix these three numbers (goals, steps, distance) in LOG.md before the counted runs. Change them only before a counted run, with the reason.

## Steps, in order

| Step | What to do | Arm moves | Rule to continue |
|---|---|---|---|
| S6 | SETUP.md stage 6: load the model, pass the offline check on the example trajectory, time one plan from a ZED image | No | The offline check passes. The plan time is recorded |
| L | The robot loop: state from libfranka, ZED image, plan, slow Cartesian move. Add a workspace box (limits on x, y, z; z above the table), a 5 cm limit for each step and a low speed. First a dry run: plan and print, no motion | Yes, after the dry run | Small commanded moves arrive where the state says, inside the box |
| E0 | **Sensor check**, no planning. At A and at B: 150 random x and y moves of 3–5 cm, with an image before and after each move. Offline: read each move through the frozen predictor (LOH.md, "Sense") and fit the map from commands to readings | Yes (scripted) | Sensor R² of 0.5 or more at A and at B. The turn of the map is small at A and 60 degrees or more at B. If not, move the tripod and repeat |
| E1 | **Headroom gate.** Frozen planner, 10 episodes at A and 10 at B, the same goals | Yes (model) | A works (aim: 7 of 10 or more). A is 15 points or more above B. If A fails, fix the set-up first (camera position, light, MODELS.md risks). If B does not cost success, use the software turn of 90 degrees at A as the hand |
| E2 | **Main test.** Blocks A, B, A. In each block, each of the three planners runs 5 episodes on the same goals: frozen, LoH, true hand. The LoH object lives through all blocks, so its library persists | Yes (model) | Report all episodes |
| E3 | Stretch: pick-and-place as in V-JEPA 2 Figure 10 (it needs the Hand connection), and the video | Yes (model) | |

True hand = the planner through the map that E0 measured at that camera position (the upper bound).

Metrics for E1 and E2: reach success, the direction error of the first action, the number of steps to the goal, and the plan time.

## Camera positions

- Position A: a normal DROID view, from the front left or the front right of the robot. The current tripod position (front left) is the first candidate.
- Position B: about 90–120 degrees around the table from A, and not behind the robot. In simulation, the action frame turned by about 0.85 degrees for each degree of camera yaw, and the reading failed behind the robot.
- Mark the tripod feet of A and B with tape. Save a reference image at each position, and use it to put the tripod back.
- E0 measures the real turn at each position. It decides the positions, not this text.

## Time

| Item | Estimate |
|---|---|
| One plan | 30–60 s on the laptop (not measured; the paper reports 16 s) |
| One episode | 10 steps or fewer: about 5–10 min |
| E0 | 1 half-day (about 20 min of moves at each position, then the offline analysis) |
| E1 | 1 half-day (20 episodes) |
| E2 | 2–3 half-days (45 episodes, 2 tripod moves) |

## Data

- No training. The model and LoH stay frozen.
- Record for each move and each episode: the ZED left image, the wrist image (for the video only), the robot state, the planned and the applied action, the plan time, and the tripod position.

## Cautions

- The main claim is correction after the camera moves. Recall when the camera comes back is second: on DROID data, recognising a returning camera from one or two moves failed.
- Do not tune LoH or the planner on E1 or E2 results.

## Outputs

- A video for the Presentation in Practice (21 Jan 2027).
- Possibly a live demonstration in the BRL at the viva.
