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

### Scripted demos (7 Dec 2026, no model)

| Demo | Result |
|---|---|
| Pick and place (`robot/pick_place.py`, teach and repeat) | Pass |
| Stack the blue cube on the grey bar lying flat (18 cm carry) | Pass |
| Stack the blue cube on the grey bar standing up | Pass: the cube is centred on the end of the bar |

These demos test the arm, the gripper and the force guard. They do not test the model or LoH.

## 2. What is not yet shown

The robot work must show the claim of LoH on a real arm:

1. The frozen planner reaches goals with the normal controller (E1, normal).
2. The frozen planner fails when the controller is turned by 90 degrees (E1, turned).
3. LoH recovers the success on the turned controller (E2).

None of these is done. E0-A gives the data for the sensor check of LoH, but the analysis is not done.

## 3. Proposal

| Order | Step | What | Time | Arm moves |
|---|---|---|---|---|
| 1 | E0-A analysis | Read each E0 move through the frozen predictor. Fit the map from commands to readings. Rule: R-squared of 0.5 or more with the normal controller; the angle of the map changes by about 90 degrees with the turned controller | Offline, on the project laptop | No |
| 2 | E1 script | One episode: ZED image, state, goal image, plan (CEM, horizon 1), clip each xyz move to 5 cm, keep the hand inside the workspace box and above the table, send through `guarded_move`. Stop within 5 cm of the goal or after 12 steps. A `--step` mode asks for Enter before each move | About 1 h to write and test with `--mock` | No |
| 3 | E1 pilot | One episode to goal 0 with the normal controller, in `--step` mode. Not counted | About 10 min | Yes |
| 4 | E1-ctrl | 10 normal episodes, then 10 turned (5 goals, 2 each) | About 2.5 h at 400 samples | Yes |
| 5 | LoH on the robot | The LoH object of LOH.md, with the E0 reading as its sensor | Offline, then a test with `--mock` | No |
| 6 | E2-ctrl | The main test, as fixed in TEST_DESIGN.md | 2 to 3 sessions | Yes |

### Decisions for the user

- **Plan size.** 400 samples (about 35 s for each plan) or 800 samples (about 72 s, the paper setting). 400 halves the time of E1 and E2. Proposal: 400, and report it.
- **Order of E0 analysis and E1.** TEST_DESIGN.md puts the E0 analysis first. E1 does not need it. Proposal: run the E1 pilot at the next session even if the analysis is not finished, and keep E2 after the analysis.
- **Scripted demos.** They are good for a video, but they are not results. Proposal: keep them for E3 (stretch), and use them to record sub-goal images if E3 is done.

### Risks

| Risk | Effect | Action |
|---|---|---|
| The gripper is a Robotiq 2F-85 with a RealSense mount (the DROID gripper is also a 2F-85, but without this mount) | The model sees a different wrist | Check the closed-loop reach in the E1 pilot |
| The state uses the Desk tool point (Franka Hand frame), about 6 cm above the Robotiq fingertips | A small error in the state of the model | Compare the two conventions on the E0 data (step 1) |
| Short cables | A cable came out at move 122 of E0 | Put the laptop nearer, or use longer cables (the ZED directly in the laptop) |
| Objects added to the scene after Goals | The goal images and the current image differ in more than the hand | Keep the scene of Goals A for E1 and E2 (the blue cube only) |
