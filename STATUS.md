# Status and proposal

What is tested on the BRL Panda, the results, and the proposed next steps. The dates in this file are the dates of the sessions at the arm. For the full detail of each session, see [LOG.md](LOG.md). For the plan, see [TEST_DESIGN.md](TEST_DESIGN.md).

## 1. What is tested

### Set-up (session of 30 Nov 2026)

| Item | Result |
|---|---|
| Network | Robot FCI at 172.16.0.3. Desk opens in Chrome only (the robot certificate is revoked) |
| libfranka | 0.9.2 built from source (system 4.2.1). Read-only test `echo_robot_state`: pass |
| Load | The wrist carries a RealSense camera and mount: about 0.5 kg more than Desk knows. Set in code (`setLoad`). Zero-torque hold: 0.04 degrees of drift in 10 s |
| Real-time kernel | Not used. Control success rate 0.985 on the normal kernel: good enough for slow moves |
| Gripper | Robotiq 2F on USB serial to the laptop (not a Franka Hand). Activate, open and close work |
| Cameras | ZED 2 (SDK 5.6) and the wrist RealSense D435i work |
| Model | V-JEPA 2-AC loads on the RTX 5070 Ti (12 GB). One plan at the paper setting (800 samples, 10 steps, horizon 1): 72.5 s, 7.4 GB |
| First pick | Guarded descent, grip, lift 10 cm, put back: pass |

### Steps L, Goals and E0-A (session of 7 Dec 2026)

| Step | Result |
|---|---|
| L check | 5 of 5 moves of 3 cm within 0.01 cm |
| Goals at position A | 5 goals, 12 to 19 cm from home, each reached within 0.02 cm. The hand is in view in all 6 images |
| E0-A | 150 moves (120 normal, 30 turned by +90 degrees), 153 clean images. Miss: median 0.01 cm, max 0.03 cm. Turned moves measured at 90.0 degrees to the command |
| ZED image fault | Corrupted frames (blocks of older frames) when the cable was not seated directly. Fixed. Self-calibration is now off, so every session uses the same rectification |

### First plans of the frozen planner (7 Dec 2026, no motion)

The planner (CEM, 400 samples, 10 steps, horizon 1, about 35 s for each plan) got the home image and each goal image, and planned the first action. The arm did not move.

| Goal | Planned xy (cm) | True xy to goal (cm) | Angle error |
|---|---|---|---|
| 0 | (-5.0, -5.0) | (-13.4, -13.4) | -0.1 deg |
| 1 | (+3.8, -5.0) | (+1.9, -12.1) | +27.8 deg |
| 2 | (-5.0, +4.3) | (-5.8, +17.8) | +31.3 deg |
| 3 | (+5.0, +5.0) | (+18.2, +0.6) | +43.0 deg |
| 4 | (-2.3, +5.0) | (-0.4, +14.5) | +23.1 deg |

5 of 5 within 45 degrees (median 28 degrees). This is the first sign that E1 can pass at position A. It is one plan for each goal, not a closed loop.

Caution: the planner clips each xyz value at 5 cm. All five plans hit the clip on one or both axes, so the planned direction is pulled toward a diagonal. The angle errors are a coarse check only.

### Scripted demos (7 Dec 2026, no model)

| Demo | Result |
|---|---|
| Pick and place (`robot/pick_place.py`, teach and repeat) | Pass |
| Stack the blue cube on the grey bar lying flat (18 cm carry) | Pass |
| Stack the blue cube on the grey bar standing up | Pass: the cube is centred on the end of the bar |

These demos test the arm, the gripper and the force guard. They do not test the model or LoH.

### E0-A, E1 and E2 (sessions of 8 and 9 Dec 2026)

| Step | Result |
|---|---|
| E0-A analysis | R² 0.665 (rule 0.5): pass. The hand angle changes by 87.6 degrees with the turned controller. θ 0.373, gain 0.62 (`calib/e0a.json`) |
| E1 at A2 | Normal 10/10, turned 0/10: pass |
| E2 pilot (not counted) | Turned, goal 0: frozen fail, LoH success in 5 moves |
| E2 block 0 (turned) | Frozen 0/5, LoH 5/5. LoH reused the stored hand from episode 3 |
| E2 block 1 (normal, 10 Dec) | Frozen 5/5, LoH 5/5. LoH changed back to a normal hand after one move. θ check pass (95%) |
| E2 block 2 (turned, 10 Dec) | Frozen 0/5, LoH 5/5. LoH recalled the stored turned hand after 2 moves |
| E2 block 3 (turned, 11 Dec) | Frozen 0/5, LoH 5/5. LoH kept the stored turned hand from the first move. Frozen goal 4: joint-limit reflex, counted as fail (new rule) |
| E2 block 4 (normal, 11 Dec) | Frozen 5/5, LoH 5/5. LoH changed back to the normal hand after one move |

The tables for the paper are in [RESULTS.md](RESULTS.md).

## 2. What is not yet shown

1. The same over all 9 blocks (block 1 shows no harm and a switch back once).
2. The full E2 (90 episodes, 50 done).
3. E3, pick and place.

## 3. Proposal

Next (9 Dec): E2 blocks 1 to 8, in sessions of 10 episodes (`--episodes 10`, the runner resumes). Block 1 is normal: check there that about 95% of the command errors are below θ (the A2 decision). Write the E3 design while E2 runs. The table below is the older plan; steps 1 to 5 are done.

| Order | Step | What | Time | Arm moves |
|---|---|---|---|---|
| 1 | E0-A analysis | Read each E0 move through the frozen predictor. Fit the map from commands to readings. Rule: R-squared of 0.5 or more with the normal controller; the angle of the map changes by about 90 degrees with the turned controller | Offline, on the project laptop | No |
| 2 | E1 script | Done (7 Dec): `robot/e1_episode.py` with `robot/vjepa_planner.py`. One episode: ZED image, state, goal image, plan (CEM, horizon 1), each xyz value at most 5 cm, the hand kept inside a box around home and above the table, moves through `guarded_move` (force guard when z goes down). Stop within 5 cm of the goal or after 12 moves. `--step` asks for Enter before each move. Tested with `--dry-run` and `--mock` (20 episodes, resume, an aborted episode). Not yet tested on the arm | Done | No |
| 3 | E1 pilot | One episode to goal 0 with the normal controller, in `--step` mode. Not counted | About 10–15 min | Yes |
| 4 | E1-ctrl | 10 normal episodes, then 10 turned (5 goals, 2 each) | About 2.5–5 h at 800 samples | Yes |
| 5 | LoH on the robot | The LoH object of LOH.md, with the E0 reading as its sensor. `vjepa_planner.Planner.xy_map` is the hook for "plan through the map" | Offline, then a test with `--mock` | No |
| 6 | E2-ctrl | The main test, as fixed in TEST_DESIGN.md | 3 to 4 sessions at 800 samples | Yes |

### Decisions for the user

- **Plan size: decided on 7 Dec 2026, 800 samples.** An offline check of 400 against 800 samples on DROID data, with rules fixed before the run (144 paired plans): the mean angle passes (+0.6 degrees [−1.7, +3.1], bar: upper bound +5); the share of plans within 30 degrees fails (−1.4 points [−5.6, +2.1], bar: lower bound −5). By its rule, the robot keeps 800 samples.
- **Order of E0 analysis and E1.** TEST_DESIGN.md puts the E0 analysis first. E1 does not need it. Proposal: run the E1 pilot at the next session even if the analysis is not finished, and keep E2 after the analysis.
- **Scripted demos and E3.** Decided on 8 Dec: E3 is pick and place with the turned controller, frozen against LoH. Use `pick_place.py` to record the sub-goal images. Write the E3 design and its rule in TEST_DESIGN.md before any E3 run.

### Risks

| Risk | Effect | Action |
|---|---|---|
| The gripper is a Robotiq 2F-85 with a RealSense mount (the DROID gripper is also a 2F-85, but without this mount) | The model sees a different wrist | Check the closed-loop reach in the E1 pilot |
| The state uses the Desk tool point (Franka Hand frame), about 6 cm above the Robotiq fingertips | A small error in the state of the model | Compare the two conventions on the E0 data (step 1) |
| Short cables | A cable came out at move 122 of E0 | Put the laptop nearer, or use longer cables (the ZED directly in the laptop) |
| Objects added to the scene after Goals; the stacking demos moved the blue cube and the grey bar | The goal images and the current image differ in more than the hand | Before E1: put the scene back as in `~/goals/A/img/home.png` and mark the cube place with tape, or capture Goals again at the same home before any counted episode. Keep this scene for E1 and E2 |
