# Plan: test LoH on the real arm

This is the plan of the project. It is not yet agreed with the BRL. The ethics record of the project must be updated before E0, the first recorded experiment.

Updated 6 Dec 2026: the controller frame is the change of the main test; the camera is a sensor-only pilot at the end; 12 steps for each episode; the rules of E2 are fixed before any run.

## Question

A frozen world model infers the direction of its actions from the camera image. When the camera moves, or when the controller reads the commands in another frame, the planner sends the arm the wrong way. Library of Hands (LoH, see [LOH.md](LOH.md)) keeps the model frozen, reads this error from the robot's own moves and corrects the commands. Does LoH recover the success that such a change removes on a real arm?

## Decisions

| Item | Decision |
|---|---|
| Method under test | LoH, as in the paper, with its constants |
| Model | V-JEPA 2-AC, official release (see [MODELS.md](MODELS.md)). Backup: DINO-WM, only if a plan is too slow, and only with the agreement of the user |
| Code path | The official vjepa2 planner (`WorldModel`, `cem`) is the frozen planner. LoH is a thin layer on it (LOH.md, "Code") |
| Task | Reach to a goal image |
| Change 1 (first) | **The controller frame.** The x and y of each command are turned by +90 degrees about the z axis of the robot base before they reach libfranka, as by a controller that reads the commands in a frame turned from the base. This turn is applied in our code: always report it as such. It needs no new LoH code for E1 and no tripod move |
| Change 2 (pilot only) | **The camera.** The ZED 2 tripod moves from position A to a position B. Sensor only (E0-B), and only if sessions remain after E2-ctrl. In simulation a moved camera changed more than the action frame, so a closed-loop camera test needs its own plan |
| Model input | The left image of the ZED 2 (1280 x 720), preprocessed as in MODELS.md. The wrist RealSense is not a model input |
| Planner setting | The paper setting: 800 samples, 10 iterations, top 10, horizon 1, xyz clip ±0.05 m. 7 Dec 2026: an offline check of 400 against 800 samples on DROID data (rules fixed before the run) did not show that 400 plans as well (share of plans within 30 degrees: −1.4 points, lower bound −5.6 against a bar of −5). E1 and E2 keep 800 samples (72.5 s for each plan) |
| Episode | 5 goals, 10–20 cm from the home pose. At most 12 steps. Success: the end effector ends within 5 cm of the goal position (from the robot state). All arms use the same numbers |
| Gripper | Not used. Reach needs no gripper command |

## The task

1. **Goals.** Choose 5 goal positions inside a safe box above the table, 10–20 cm from the home pose. For each camera position, move the arm to each goal by code, save the ZED image and the end-effector pose, and move back.
2. **Episode.** Start at the home pose. At each step, plan from the current image, the current state and the goal image. Send the xyz move to the arm. Stop at the goal or after 12 steps.
3. **Success.** The end effector ends within 5 cm of the goal position.

Record the numbers above in LOG.md before the first counted run. Change them only before a counted run, with the reason.

## Steps, in order

| Step | What to do | Arm moves | Rule to continue |
|---|---|---|---|
| S6 | Load the model, time one plan (done on 30 Nov: 72.5 s at the paper setting) | No | Done |
| L | The robot loop: state from libfranka at the real tool point, ZED left image, plan, slow Cartesian move (the tested `guarded_move` program). Workspace box (limits on x, y, z; z above the table), a 5 cm limit for each step, a low speed. First a dry run: plan and print, no motion. Time one plan at 400 samples | Yes, after the dry run | 5 commanded moves of 3 cm arrive within 1 cm, inside the box |
| Goals | Goal images and poses at position A | Yes (scripted) | 5 goals saved |
| E0-A | **Sensor check at A**, no planning. 120 random x and y moves of 3–5 cm with the normal controller, then 30 with the turned controller (change 1). An image before and after each move. Offline: read each move through the frozen predictor (LOH.md, "Sense") and fit the map from commands to readings. Also compare two state conventions (the Desk tool point and the Robotiq fingertip point): keep the one with the lower one-step error | Yes (scripted) | Sensor R² of 0.5 or more with the normal controller. Report the angle of the map, and its change with the turned controller (expected: about 90 degrees) |
| E1-ctrl | **Headroom of change 1.** Frozen planner at A: 10 episodes with the normal controller (5 goals, 2 each), then 10 with the turned controller | Yes (model) | Normal: 7 of 10 or more. Normal minus turned: 15 points or more. If normal fails, fix the set-up first (MODELS.md risks) |
| E2-ctrl | **Main test, change 1.** 9 blocks of 5 episodes: turned, normal, turned, turned, normal, turned, turned, normal, turned (30 turned and 15 normal episodes for each arm, 3 returns). The 5 goals in the same order in every block. Arms: frozen and LoH. Inside a block, run the arms in alternation (frozen goal 1, LoH goal 1, frozen goal 2, ...). The LoH object lives through all blocks: save it at the end of a session and load it at the start of the next. 2–3 sessions | Yes (model) | Rules of E2 (below) |
| E0-B | **Camera pilot, sensor only, only if sessions remain after E2-ctrl.** Move the tripod 90–120 degrees around the table from A (not behind the robot). 120 random moves with the normal controller | Yes (scripted) | Reported only: R² and the frame angle at B. A closed-loop camera test (E1-cam, E2-cam) needs a new plan and the user's agreement |
| E3 | Stretch: pick-and-place as in V-JEPA 2 Figure 10, and the video | Yes (model) | |

Told planner of change 1 = the frozen planner with the normal controller on the same goals (this is the same motion as a plan through the true map).

Metrics for E1 and E2: reach success, the direction error of the first action, the number of steps to the goal, and the plan time.

## Rules of E2 (fixed on 6 Dec 2026, before any run)

- **P1-real (returns).** LoH minus frozen on the turned episodes after the first turned block (blocks 3, 4, 6, 7 and 9: 25 pairs, matched by block and goal). The estimate is 10 points or more, and the lower bound of the 95% percentile bootstrap over pairs (20,000 resamples, seed 0) is above 0.
- **P2-real (no harm).** On the 15 normal pairs (blocks 2, 5 and 8): LoH minus frozen is −10 points or more.
- **Told planner.** The frozen planner with the normal controller on the same goals (its normal blocks). A plan through the true map gives the same motion.
- **Reported, no bar.** All 30 turned pairs; LoH on the turned frame against the told planner; the final distance to the goal; the steps to the goal; the direction error of the first action; the angle of LoH's map against 90 degrees; for the library, the share of returns where LoH chooses the stored hand at the first informed plan, and the plans that it needs to settle on the first visit against the returns.
- Report all episodes, also the failed ones.

## Camera positions

- Position A: a normal DROID view, from the front left or the front right of the robot. The current tripod position (front left) is the first candidate.
- Position B: about 90–120 degrees around the table from A, and not behind the robot. In simulation, the action frame turned by about 0.85 degrees for each degree of camera yaw, and the reading failed behind the robot. One direction of the move increases the frame error and the other decreases it: E0-B decides.
- Mark the tripod feet of A and B with tape. Save a reference image at each position, and use it to put the tripod back.

## Time

| Item | Estimate |
|---|---|
| One plan | 72.5 s at 800 samples (used); about 35 s at 400 samples (measured 7 Dec, not used) |
| One episode | 12 steps or fewer: about 5–16 min |
| E0 at one position | About 30 min of moves, then the offline analysis |
| E1 | 20 episodes: about 2.5–5 h |
| E2-ctrl | 90 episodes: about 12–24 h (3–4 sessions) |

## Data

- No training. The model and LoH stay frozen.
- **E0 format** (one folder for each camera position and session, for example `e0/A_2026-12-07/`): `moves.jsonl` with one line for each move (`i`, `controller` "normal" or "turned", `command` [dx, dy, dz] in metres as the planner side sends it, before the turn of change 1, `O_T_EE_before` and `O_T_EE_after` (the 16 values of libfranka `RobotState.O_T_EE`, column-major, as read; the Desk tool point), `gripper` (0 open to 1 closed), `t_before`, `t_after`, `img_before`, `img_after`), and the ZED left images as PNG files (1280 x 720, RGB) in `img/`. Take each image after the arm is still.
- Record for each move and each episode: the ZED left image, the wrist image (for the video only), the robot state, the planned and the applied action, the plan time, the change (normal, turned, camera position) and the tripod position.

## Cautions

- The main claim is correction after the change. Recall when a change comes back is second: on DROID data, recognising a returning camera from one or two moves failed.
- Do not tune LoH or the planner on E1 or E2 results.
- Change 1 is applied in our code. Do not call it a natural change.

## Outputs

- A video for the Presentation in Practice (21 Jan 2027).
- Possibly a live demonstration in the BRL at the viva.
