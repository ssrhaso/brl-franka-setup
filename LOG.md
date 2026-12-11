# Session log

Add one entry for each session: date, what was done, results, next step. Newest entry at the end.

## 12 Nov 2026: induction and set-up meeting

- The BRL loaned a laptop: Ubuntu 24.04.3, RTX 5070 Ti laptop GPU (12 GB). The BRL technician made the user account.
- The arm is a Franka Panda with the stock Franka Hand. The cameras are two Stereolabs ZED cameras on tripods.
- FCI is activated in Franka Desk. The laptop has a wired network profile "Franka Connection".
- The code of an earlier student (ROS, DROID-style set-up) is mostly gone. The BRL asked for a copy.

## 22 Nov 2026: e-mail from the BRL technician

- For FCI, the laptop connects to the network port of the control box, not the arm base.
- Desk works on Ubuntu. Motion through FCI was not yet shown.

## 23 Nov 2026: first session alone at the arm

- The arm label is "FARSCOPE FRANKA 2". The base label gives the robot IP and a shop-floor IP.
- The emergency stop was pressed during the set-up. The arm went dark. After the release and a restart of the control box, the arm came back with red lights. Desk then loaded.
- The Ethernet cable was in the port of the arm base, not the control box.
- Not done: motion through FCI, the ZED cameras, the model on the GPU.

## 30 Nov 2026: second session

- Wi-Fi on the BRL laptop did not work at the start. It now works (the fix was not recorded).
- The Ethernet cable now goes to the network port of the control box.
- The set-up notes moved to this public repository, so that an agent on the BRL laptop can use them.

### Stage 1: network (pass)

- At the start, the laptop Ethernet port had no link. After a cable check, the link came up.
- The robot does not answer at 172.16.0.2. A scan of the subnet found it at **172.16.0.3**. Desk (Dashboard) shows: Shop Floor IP 172.16.0.3 (the control box port, used for FCI), Robot IP 192.168.3.1 (arm base port).
- The laptop profile "Franka Connection" has the fixed address 172.16.0.10/24.
- Firefox does not open Desk. The robot certificate (for robot.franka.de, issued 2021, expired 2022) is revoked, and Firefox gives no way past `SEC_ERROR_REVOKED_CERTIFICATE`. Chrome works: Advanced, then Proceed.
- Desk Dashboard: system version **4.2.1**. Joints, base and pilot connected. Franka Hand "Disconnected" (the Hand is fitted, but Desk has no data link to it).

### Stage 2: libfranka and read-only test (pass)

- Installed `libpoco-dev`. Built libfranka **0.9.2** from source in `~/franka/libfranka`. GCC 13 built it with no change.
- Changed the 14 examples to `RealtimeConfig::kIgnore`.
- `echo_robot_state 172.16.0.3`: 101 states, no errors. Start joints q = [-0.283, 0.105, 0.442, -2.037, -0.060, 1.638, 0.964] rad.
- Desk showed "Configured force thresholds reached" (cartesian reflex) more than once. Cause: see the load below.

### Stage 3: first motion (pass, with a load fix)

- No BRL technician was present. The user decided to continue.
- `tiny_wrist_test` (new, see `libfranka_extras/`): joint 7 turns +5 degrees and back at low speed. Result: pass ("Done. Back at the start position.").
- `communication_test`: the move to the start pose worked. The 10 s zero-torque hold then failed after about 1.5 s: `tau_J_range_violation`. The arm sagged, and joint 4 went to -3.004 rad (near its limit). The user pressed the user stop, then guided the arm back by hand.
- Cause: the wrist carries an Intel RealSense camera and mount in addition to the Franka Hand. Desk has only the Hand (0.73 kg). The estimated external force at rest gave about **0.5 kg** of extra load (5.1 N and 5.4 N in two poses).
- Fix: `robot.setLoad(0.5, {0, 0, 0.05}, ...)` in `setDefaultBehavior` (examples_common.cpp). Desk was not changed. See `libfranka_extras/examples_load_and_build.patch`.
- `hold_test` (new): holds the current pose for 10 s with zero torque, no start-pose move. Result: max drift 0.04 degrees, success rate average 0.985 (min 0.94), 43 lost states in 10 000 ms. Pass.

### Stage 4: real-time kernel (decision)

- Keep the normal kernel and `kIgnore` for now. The success rate is near 1 for slow motions. Check again before fast or contact-rich motion.

### Other

### Stage 5: cameras (in progress)

- There is **one ZED 2** (one stereo camera with two lenses, `2b03:f780`), not two. It is on a USB 3 port (5 Gbit/s), `/dev/video4`. Side-by-side stereo image, 2560 x 720. The tripod now views the arm, the gripper and the table from the front left. The laptop is off the robot table.
- The wrist camera is an **Intel RealSense D435i** (`8086:0b3a`), on USB 3. Colour stream: `/dev/video10` (YUYV, 1280 x 720). It sees the table and one gripper finger. The metal table gives strong glare under the ceiling lights.
- After the hand guiding, joint 7 is near -2.47 rad (about -141 degrees). The full `communication_test` start pose turns it to +0.785 rad. Check the wrist camera cable before a move with a large joint 7 change.

- ZED SDK 5.6 installed (with the CUDA 12.9 toolkit; the NVIDIA driver 580 did not change). Test with the Python API: ZED 2, serial 29056249, 30 of 30 frames at HD720, depth works (NEURAL_LIGHT). Stage 5 passes.

### Gripper: it is a Robotiq 2F, not a Franka Hand

- The gripper has a USB cable (FTDI USB to RS-485 adapter). It connects to the **laptop** (`/dev/ttyUSB0`), not to the robot. It answers as a Robotiq 2F on Modbus RTU (115200 baud, slave 9). This is why Desk shows "Franka Hand: Disconnected".
- The user is now in the `dialout` group (serial port access). Log out and in again for the group to apply.
- `libfranka_extras/robotiq_gripper.py`: status, activate, open, close, goto. Activation, open and close work.
- Desk still has the Franka Hand as the end-effector (0.73 kg, and a tool frame 10.3 cm below the flange). The real fingertips are about 6 cm lower than the reported hand height. Ask the BRL technician to set the correct end-effector in Desk.

### Straight-line moves and the first pick (pass)

- `small_step_test`: the hand moves a few cm in x, y or z and back (Cartesian pose control). 3 cm up and back: pass.
- `guarded_move`: a straight-line move that stays at the end, with an optional force guard (stops at a 6 N change).
- First pick: gripper open above a block, move down, close, `guarded_move` 10 cm up with the block held, 9.5 cm down, open. Pass. The full `pick_test.py` sequence (guarded descent to the table, 1 cm up, close, 10 cm lift, put back, release) then ran to the end: "The pick worked."

### Stage 6: model on the GPU (first results, no arm motion)

- Python environment `~/venvs/vjepa`: PyTorch 2.11.0+cu128. `torch.cuda.is_available()` is True on the RTX 5070 Ti laptop GPU.
- V-JEPA 2 code at commit 204698b in `~/vjepa/vjepa2`. Weights `vjepa2-ac-vitg.pt` (11.76 GB) in `~/vjepa/weights`, size checked against the server.
- Test script: `model_tests/time_plan.py`. It loads the encoder and the action-conditioned predictor from the local checkpoint (all keys match), and plans one action with CEM on the example Franka trajectory of the vjepa2 repository.
- Precision: encoder weights in bf16, predictor weights in float32 with bf16 autocast (the predictor fails with bf16 weights: a dtype error in the attention). Tokens are kept in bf16 and the predictor runs in batches of 100 samples (50 for a horizon above 1).

| Item | Result |
|---|---|
| Model load | 14 s, 3.0 GB GPU |
| Encode 2 frames | 0.30 s |
| Plan, quick (100 samples, 5 steps, horizon 1) | 4.7 s, 4.5 GB peak |
| Plan, paper (800 samples, 10 steps, horizon 1) | **72.5 s**, 7.4 GB peak |
| Plan, project (300 samples, 15 steps, horizon 3) | Not timed (run stopped). Without the memory changes it was out of GPU memory |

- Sanity check: the true action of the example is xyz = [0.092, 0.031, 0.084] m. The plans give [0.05, 0.05, 0.05] m (the limit of 0.05 m on each axis). The direction agrees.
- Before the memory changes (all weights in float32, tokens in float32), the paper and project settings were out of GPU memory on the 12 GB GPU.


### End of the session

**Next step:** time the project planner setting (300 samples, 15 steps, horizon 3). Then write the loop code (ZED image, model, planner, arm, gripper) and run it first without motion (print the actions only).

**Open items before the model drives the arm:**
- Python control of the arm: choose panda-py or franky for libfranka 0.9.2, or call the `guarded_move` program from Python (as `pick_test.py` does).
- The state for the model (7 values: end-effector pose and gripper) must come from the real tool point. Desk has a Franka Hand tool frame; the Robotiq fingertips are about 6 cm lower.
- Ask the BRL technician to set the Robotiq gripper and the camera as the end-effector in Desk (mass and tool frame). Then remove the 0.5 kg `setLoad` from the code.
- The metal table gives glare in the wrist camera. A matte mat can help.
- Update the ethics record of the project.
- Log out and in again on the laptop (the `dialout` group for the gripper serial port).

## 7 Dec 2026: plan for this session (steps L, Goals and E0-A)

Changes since the last session (made off the arm, on the project laptop):

- The main test is now the controller frame: our code turns the x and y of each command by +90 degrees. The camera is a sensor-only pilot at the end. See [TEST_DESIGN.md](TEST_DESIGN.md).
- The robot uses the official V-JEPA 2-AC planner at horizon 1. Do not time the project setting (300 samples, 15 steps, horizon 3): the robot does not use it. `model_tests/time_plan.py` now times 400 samples in its place.
- New: the scripts for the steps L, Goals and E0-A in [robot/](robot/README.md), and the read-only pose program `libfranka_extras/read_pose.cpp`. They pass `--dry-run` and `--mock` (all 150 E0 moves) on the project laptop. They are not yet tested on the arm.
- Python control of the arm (an open item of 30 Nov): the scripts call `guarded_move` and `read_pose` from Python, as `pick_test.py` does.
- The state convention (Desk tool point or Robotiq fingertip point) is compared offline on the E0 data. The hand keeps its orientation in all moves, so the x and y moves are the same for both points.
- Ethics record: the user deals with it. It does not block this session.

**Next step (this session):** follow "Order at the arm" in [robot/README.md](robot/README.md), one step at a time:

1. Checks with no motion: `git pull`, pyzed in `~/venvs/vjepa`, build and test `read_pose`.
2. Gripper open. Tripod at position A, with the feet marked with tape.
3. Home pose (hand pointing down, user stop released), then the L check, Goals and E0-A.
4. Optional, no motion: time one plan at 400 samples.
5. At the end: leave the hand at home, lock the joints, copy `~/e0` and `~/goals` off the laptop (not into this repository), and add an entry to this log.

**After this session:** the E0-A analysis on the project laptop (rule: sensor R² of 0.5 or more; report the angle of the turned controller). Then the episode script for E1-ctrl.

## 7 Dec 2026: steps L, Goals and E0-A at position A (done)

### Checks with no motion

- `git pull` gave the new robot scripts. `pyzed` was missing in `~/venvs/vjepa`: installed `requests`, then `/usr/local/zed/get_python_api.py`. The import check prints `ok`.
- `read_pose` built and works (it needs FCI active).
- Gripper (Robotiq): activated; opened to position 3 for all steps.

### ZED image fault (fixed)

- With the ZED cable through a USB hub or adapter, about half of the frames were corrupted (blocks of older frames, shifted sideways). With the cable directly in a laptop USB port: 0 of 30 bad frames, 30 fps, with depth off and with depth on.
- `robot/brl.py`: depth stays `NONE`; self-calibration is off (`camera_disable_self_calib`), so that every session uses the same factory rectification; the open warning `POTENTIAL CALIBRATION ISSUE` is not fatal. Comment added: connect the ZED directly to the laptop.
- The cables are short. A cable came out at move 122 of E0. Before the next session, put the laptop nearer, or use longer cables (no hub for the ZED).

### Home pose

- The hand was at z = 0.168 m (too low; the block was under it). Moved up 8 cm with `guarded_move`.
- Home: x 0.427, y -0.015, z 0.248 m (Desk tool point), hand pointing down.
- Home `Q`: -0.156989076 -0.256077443 0.117460803 -2.57610296 0.0604421747 2.32928336 -0.116243319
- Camera position A: ZED 2 on the tripod at the front left of the table, feet marked with tape. The robot +y (left) points toward the camera.

### Step L (pass)

- 5 of 5 moves within 1 cm (worst 0.01 cm). Image `~/e0/l_check.png`: the hand is in view.
- Note: the last L move (a diagonal) ends 2.1 cm from home in x and y, not at the start as the docstring of `l_check.py` says. The hand was moved back with `guarded_move -2.12 -2.12 0`.

### Goals at A (done)

- 5 goals reached, miss 0.02 cm at most. The hand is in view and not hidden in all 6 images (home and goals 0 to 4). Folder `~/goals/A`.

| Goal | Position (m) |
|---|---|
| 0 | 0.293, -0.150, 0.248 |
| 1 | 0.446, -0.136, 0.248 |
| 2 | 0.369, 0.163, 0.248 |
| 3 | 0.609, -0.009, 0.248 |
| 4 | 0.422, 0.129, 0.248 |

### E0-A (done)

- Folder `~/e0/A_2026-12-07`: 150 moves (120 normal, 30 turned), 153 images (1280 x 720 RGB), none missing or corrupted.
- Miss: median 0.01 cm, max 0.03 cm. Height change: 0.02 cm at most.
- Turned moves: the measured motion is at 90.0 degrees to the command, as designed.
- The run was in three parts (5 moves; then a cable came out after move 122; then `--resume`). Moves 5 and 123 have a new before image; the chain of images is otherwise continuous.
- A chair came into the lower left of the images near move 100. It does not hide the hand.
- Data packed as `~/brl_2026-12-07.tar` (about 206 MB). Copy it off the laptop for the offline analysis. It is not in this repository.

### Not done

- Plan time at 400 samples (optional, no motion).

### After E0-A: planner check and stacking demos

- `robot/plan_check.py` (new, no motion): the frozen V-JEPA 2-AC planner (CEM, 400 samples, 10 steps, horizon 1, about 35 s for each plan) from the home image to each goal image of Goals A. The first planned xy action points within 45 degrees of the true direction for 5 of 5 goals (errors -0.1, +27.8, +31.3, +43.0, +23.1 degrees; median 28). The box and a metal bar were on the table in the current image but not in the goal images.
- `robot/pick_place.py` (new): teach and repeat. `teach pick` and `teach place` save the current hand pose (no motion). `run` moves through guarded_move and the gripper; `--place-guard` lowers the held object until it touches, then releases.
- Pick test (`pick_test.py`): pass. Contact with the table at a Desk tool height of about 0.058 m.
- Stack 1: blue cube onto the grey bar lying flat, carried 18 cm (pick y +0.164, place y -0.016). Pass: grip at finger position 142, place contact after 12.1 cm.
- Stack 2: blue cube onto the grey bar standing up (`--travel 0.27`). Pass: the wrist camera shows the cube centred on the end of the bar. Images in `~/demos/`.
### E1 pilot (not counted): first closed-loop reach by the frozen planner

- The E1 script of the other laptop (commit b9eecbf) was read and checked: dry run correct; `--mock` E1 ran 10 of 10 normal, 0 of 10 turned after a fix (the mock arm now has the real home orientation; commit df5091e). The real hand was 0.38 degrees and 0.5 mm from home: `move_to_q` was built but not needed.
- `e1_episode.py --k 0 --controller normal --step` into `~/e1/pilot` (800 samples, 70 to 71 s for each plan):

| Step | Distance to goal | Sent (cm) | Angle error |
|---|---|---|---|
| 0 | 19.0 cm | (-5.0, -5.0, +2.1) | 0 deg |
| 1 | 12.1 cm | (-5.0, -3.9, -0.5) | -7 deg |
| 2 | 5.9 cm | (-0.8, -2.6, -1.2) | +20 deg |

- **Success after 3 moves, 3.4 cm from goal 0.** The last step is smaller: the planner slows near the goal. The final image matches `goal_0.png`. Back at home within 0.4 cm.
- Attempt 0 was aborted before any move (the user stop was pressed: "User stopped"). It stays in `episodes.jsonl` as aborted.

- Camera shift (phase correlation on the background, against `goals/A/img/home.png`): E0 moves 0 to 120: 0 px. Moves 121 and 122 (the cable came out): -4 to -7 px in x. Moves 123 to 149: +2 to +3 px in x. Tell the E0 analysis; the shift is under 1 px after the resize to 256 x 256.
- Scene reset for E1 (end of 7 Dec): bar and box off the table; the robot put the blue cube back under home; hand at home within 0.4 mm. The live image differs from the goal home image by a 2 px camera shift, about 1 cm of cube position, and 5 % more light.
- ZED note: after a cable is reconnected, the ZED can fail to open for some seconds ("CAMERA MOTION SENSORS NOT DETECTED"). Wait and open again. The ZED has its own internal USB hub; this is the "USB3.2 Hub" in `lsusb -t`.

**Next step:** the E0-A analysis on the project laptop (rule: sensor R-squared of 0.5 or more with the normal controller; report the angle of the map and its change with the turned controller). Then the episode script for E1-ctrl.

## 7 Dec 2026 (off the arm): plan size and the E1 script

- **Plan size: 800 samples.** The offline check of CEM 400 against 800 samples on DROID data (rules fixed before the run, 144 paired plans) ended: mean angle +0.6 degrees [−1.7, +3.1], pass; share of plans within 30 degrees −1.4 points [−5.6, +2.1], fail (bar: lower bound −5). By its rule, E1 and E2 keep 800 samples (72.5 s for each plan). TEST_DESIGN.md and STATUS.md are updated.
- **E1 script.** `robot/e1_episode.py` (episodes, resume, `--step`, `--mock`) and `robot/vjepa_planner.py` (the model code of `plan_check.py` as a class; `xy_map` is the hook for LoH in E2). `brl.py` has `move_xyz` (x, y and z through `guarded_move`). Tested with `--dry-run` and `--mock`: 20 episodes, the safety box, resume, and an aborted episode. Not yet tested on the arm.
- **Home orientation.** `e1_episode.py` stops if the hand is turned more than 5 degrees from the home orientation of the goal images. New program `libfranka_extras/move_to_q.cpp` puts the arm back at the home joints (`Q` above). Not yet built or tested on the arm.
- **Scene.** The stacking demos moved the blue cube and the grey bar. Before E1, put the scene back as in `~/goals/A/img/home.png`, or capture Goals again at the same home before any counted episode.
- `plan_check.py`: all five first plans hit the 5 cm clip on one or both axes, so their angle errors are a coarse check only.

**Next step:** E1, in the order of [robot/README.md](robot/README.md), "Step E1": build `move_to_q`, check the home pose and the scene, the dry run, the pilot in `--step` mode (not counted), then E1-ctrl. The E0-A analysis runs on the project laptop at the same time; E2 waits for it.

## 8 Dec 2026 (off the arm): E0-A analysis (pass)

Rule (fixed on 7 Dec): sensor R² of 0.5 or more with the normal controller. Report the angle of the map and its change with the turned controller.

- Data: `~/e0/A_2026-12-07` from `brl_2026-12-07.tar` (150 moves: 120 normal, 30 turned).
- Run on the project GPU cluster, one A100 in bf16, 13:36 to 13:56.
- Settings as in [loh/README_ROBOT.md](loh/README_ROBOT.md), "E0-A analysis":
  - the planner's preprocessing (checked: the same values as `robot/vjepa_planner.py` on an E0 image);
  - `VJepaAC.invert`: xyz free, 40 steps, learning rate 0.004, clamp 0.075 m, 9 starts;
  - L1 error.
- Calibration for E2: [calib/e0a.json](calib/e0a.json). The file also has the code versions.

| Item | Value |
|---|---|
| **Gate: sensor R² (reading against the applied action, normal moves)** | **0.665: pass** (bar 0.5) |
| Frame angle of the model (normal moves) | 15.6 degrees |
| Hand angle: normal / turned controller | 15.6 / 103.2 degrees |
| Change of the angle with the turned controller (expected about +90) | +87.6 degrees |
| Turned controller read against the normal map | 90.3 degrees, gain 1.22 |
| θ: L1 error of the command, 95th percentile, normal moves | 0.3734 |
| θ_sq: the same with the squared error | 0.4320 |
| g: full map from command to reading, normal moves, turn-and-gain part (R² 0.736) | 0.620 |
| s2: mean squared norm of 5 × the command (x, y), normal moves | 0.0401 |
| Tool point (lower one-step error) | Desk tool point (0.3462 against 0.3463 at the fingertip: no real difference) |
| Readings below θ | 97% |
| Moves where the applied action beats no action | 77% |

Notes on the data (reported only; the rule uses all moves):

- **Chair** (lower left, from about move 100). With the normal moves 0–99 only: R² 0.672, θ 0.3734, g 0.635. The frame angle is 18.1 degrees on moves 0–99 and 0.7 degrees on moves 100–119 (only 20 moves).
- **Camera shift** at moves 121–122. These are turned moves. Without moves 120–122, the turned hand angle is 106.7 degrees (27 moves).
- **Frame of the model.** The full map of the normal moves is not a pure turn: axis ratio 1.94. LoH uses one scalar gain (proposed answer 6). In RoboCasa, an axis ratio of 2–3 made LoH fail on JEPA-WM with one scalar gain. Watch this in E2.
- **E2 sensor not checked.** `robot/loh_robot.py` (`VJepaSensor`) and `robot/e2_episode.py` are not in this repository yet.

**Next step:** push `robot/loh_robot.py` and `robot/e2_episode.py`. Then the sensor is checked against this analysis before E2.

## 8 Dec 2026: E1 at position A2

- At the start: the hand was 14 mm and 2.1 degrees from home (it moved overnight); `move_to_q` to the home `Q` put it back (0.2 mm, 0.36 degrees). The ZED view had moved 14 to 24 px in x from Goals A (the tripod was nudged), and the light was darker (mean 108, was 124).
- As TEST_DESIGN.md says for a scene that cannot be put back: Goals again at the same home into `~/goals/A2` (same seed, same 5 offsets; each goal within 0.02 cm; only the blue cube on the table). E1 uses `~/goals/A2` and writes to `~/e1/A2`. E0-A stays at position A (the views differ by about 3 to 5 px after the resize to 256 x 256).
- Camera distance (a known limit): the ZED is about 1 m from the work area. In the 256 x 256 model input, a 5 cm hand move is about 5 px. The planner check (5 of 5) and the pilot (3 moves) show that this is enough for reaching. If E1 normal is below 7 of 10, check the camera distance first.
- **Decision of the user (8 Dec):** E2 stays as planned (reach to the goal images, turned controller, frozen against LoH). E3 becomes pick and place with the turned controller, frozen against LoH (not only a demo). E3 needs its own design in TEST_DESIGN.md before any run: the task, sub-goal images for each stage (record them with `pick_place.py`), the number of episodes and the rule.


## 8 Dec 2026 (off the arm): E2 sensor checked against the E0-A analysis

`robot/loh_robot.py` (`VJepaSensor`, `RobotLoH`) and `robot/e2_episode.py` at 2efe578, read line by line against the E0-A analysis and loh/README_ROBOT.md.

| Part | E2 code | Result |
|---|---|---|
| Tokens | `planner.encode` (planner preprocessing, bf16); the sensor casts them to float32 (exact) | Same |
| Tokens before and after | the tokens of the plan of the move, and of the next plan | Same as E0 (image after the arm is still) |
| State | `state_of(pose before, gripper 0, --tip-offset)` | Same if `--tip-offset` is 0 (see 1) |
| Rotation and gripper | rotation R1 R0ᵀ from `O_T_EE`, gripper 0 | Same as `poses_to_diff`, if E0 ran with the default `--gripper 0` of e0_capture.py (check `meta.json`) |
| Inversion | `VJepaAC.invert`, 40 steps, lr 0.004, clamp 0.075 m, xyz free, z start 0 | Same |
| 9 starts | turns 0, +45, −45, +90, −90, 180; (−x, y); (x, −y); zero | Same, same order |
| Error of the command | `step_error` of the command x, y, z with the applied rotation and gripper | Same definition as θ |
| Write gate | err_a < θ, or err_a < 3θ and err_a < 0.25 err_c | Same |
| Covariance | central differences 0.01 box units on x, y, z; residual / √D; s_z = θ_sq / D; (x, y) block | Same as `cov_v` of loh_ref/sensor.py |
| eff, cov | 5 × reading (x, y) / g; B C Bᵀ / g², B = diag(0.25) | Same as proposed answer 2 |

The sensor matches the analysis. Notes:

1. **Tool point.** `calib/e0a.json` says `"tool_point": "desk"`, but `tip_offset_m` and `settings.tip_offset` are 0.06 (the fingertip offset). The E0-A entry above confirms the Desk point (0.3462 against 0.3463). E2 must run with `--tip-offset 0` (the default). Fix: `e2_episode.py` now refuses to start when the `tool_point` of the calibration and `--tip-offset` do not agree. Correct `tip_offset_m` in the JSON to 0.0, or rename it to the offset that was compared.
2. **Covariance in bf16.** The predictor runs under bf16 autocast. A step of 0.01 box units is 0.5 mm, so the token change can be close to the bf16 rounding. This can make the Jacobian noisy and C too small. Not a change to E0-A. Check before E2: on 5 E0 moves, compare C at step 0.01 and 0.05, and with autocast off. If they differ by more than 20%, compute C with autocast off.
3. **Position A2.** E0-A was at position A; E2 runs at A2 (camera nudged 3 to 5 px after the resize, darker light). θ can be different there. Check in the first E2 normal episodes that about 95% of the command errors are below θ.

**Next step:** the check of note 2 on the GPU, then E2.
## 8 Dec 2026 (off the arm): second check of the E2 sensor, on the project laptop

`robot/loh_robot.py` and `robot/e2_episode.py` at c0e015d, read line by line against `memwm/vjepa/robot_e0.py` (the E0-A analysis as run):

- **Same as E0-A:**
  - tokens (planner preprocessing, bf16, cast to float32);
  - state (Desk point, gripper 0; all 150 E0 moves have gripper 0);
  - rotation R1 R0ᵀ;
  - the 9 starts and their order;
  - `VJepaAC.invert` settings, and the L1 error of the command;
  - the write gate, `eff` and `cov`.

  Only the batch differs: E0 inverted 16 moves at a time, E2 inverts one. The effect is small rounding only.
- The note on the tool point of the first check was correct.

Fixes in this commit:

1. **Covariance in fp32.** The check ran on 12 normal E0-A moves, on one A100. It compared C from central differences of 0.01 box units (0.5 mm) under bf16 autocast with C in fp32:

   | Measure | bf16 | fp32 |
   |---|---|---|
   | Trace of C | 6–17 times smaller | reference |
   | Axis ratio | 1.4–2.7 | 6–27 |
   | Major axis | up to 68 degrees from fp32 | reference |
   | Cosine of the Jacobian rows to fp32 | x: 0.4–0.8; y: −0.03 to 0.44 | reference |

   With a step of 0.1 box units, bf16 came close: the major axis within 4 degrees, and tr C 0.67–1.13 of fp32. `cov_box` now runs the predictor in fp32, at the step of the RoboCasa glue (0.01). The inversion stays in bf16, as in E0-A.
2. **No gradient on the predictor weights.** `VJepaSensor` sets `planner.predictor.requires_grad_(False)`, as `VJepaAC` and the E0-A analysis do. Before, each inversion also computed and kept a gradient for all 305M weights (about 1.2 GB of GPU memory, and slower). The readings do not change.
3. **`calib/e0a.json`:** `tip_offset_m` is 0.0, the offset of the Desk point that E0-A used. The 0.06 was the tested fingertip offset, now in `fingertip_offset_tested_m`. θ, θ_sq, g and s2 do not change.

**Position A2.** E0-A was at A. A short calibration at A2 before the counted E2 runs is one option: 30–40 normal random moves, analysed in the same way. The other option is the check of the first sensor check (about 95% of the command errors below θ in the first normal episodes). The user decides.

**Next step:** a dry run of `e2_episode.py` with the real model (no motion), to time one sensor read on the laptop GPU.


## 8 Dec 2026: E1 at position A2, done

`e1_episode.py --goals ~/goals/A2 --out ~/e1/A2 --e1`, frozen V-JEPA 2-AC, 20 episodes, ended 15:39.

| Controller | Success |
|---|---|
| Normal | 10 / 10 |
| Turned 90 degrees | 0 / 10 (9 fail after 12 moves; 1 aborted by a reflex) |

- The pass rule is met: the frozen planner works with the normal controller and fails with the turned controller.
- Episode 19 (turned, goal 4) was stopped by the robot after 3 moves: `cartesian_motion_generator_joint_position_limits_violation`, moved 2.7 cm. The user cleared it (blue lights), and `move_to_q` put the arm home: 0.4268, -0.0154, 0.2482.
- Data: `~/e1/A2` (episodes.jsonl, steps.jsonl, img).
- At 13:44 an automatic Ubuntu update changed the NVIDIA driver from 580.173 to 580.196 (the module was built by DKMS). E1 kept running, because its process had the old libraries loaded. After E1, CUDA was not available ("Driver/library version mismatch") until a restart. The automatic update was not caused by us. Ask the BRL technician whether to hold the NVIDIA packages during experiments.

**Next step:** restart the laptop, then a dry run of `e2_episode.py` with the real model (no motion), to time one sensor read.

## 8 Dec 2026: E2 sensor timed on the laptop GPU; decisions before the E2 pilot

After the restart: driver 580.196.07, CUDA available. Real `VJepaSensor` on 8 E0-A moves (4 normal, 4 turned), RTX 5070 Ti, no arm:

- One read: 31 s (9 starts x 40 iterations, plus the fp32 covariance). GPU peak 4.1 GB.
- err_a 0.33-0.39 (θ 0.373). Normal readings are about 0.6 of the command (gain 0.62). Turned readings follow the turned move; 1 of 4 had the wrong sign in y.
- An LoH move takes about 105 s (plan 72 s + read 31 s), frozen 78 s. Full E2: about 18-20 h, over several sessions (the runner resumes).

Decisions of the user ("defaults"):
1. Gain: one scalar gain for both directions, as designed (axis ratio 1.94 is accepted as a known limit).
2. Position A2: no new calibration. Check in the first normal E2 episodes that about 95% of the command errors are below θ.

**Next step:** E2 pilot in `--step` mode into `~/e2/pilot` (2 episodes, not counted).

## 8 Dec 2026: E2 pilot (not counted), `~/e2/pilot`

Goal 0, turned controller, `--episodes 2` (the first try in `--step` mode was stopped by the user after 1 move and run again without `--step`).

| Arm | Result | Distance to goal (cm) |
|---|---|---|
| Frozen | fail, 12 moves | 18.9 → 37.7 |
| LoH | success, 5 moves | 19.0 → 20.3 → 15.1 → 10.7 → 5.9 → <5 |

- LoH read the first move and chose a new hand with a turn of 90.6 degrees (gain 1.62). The angle stayed at 84-91 degrees. All readings were written (err_a 0.33-0.35, below θ 0.373).
- Plan time 70 s on the laptop GPU.

**Next step:** E2 counted, `--out ~/e2/A2`, in sessions (the runner resumes).

## 8 Dec 2026: E2 counted started, then stopped (user had to leave)

`e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json --episodes 10` started at 17:52 and was stopped with Ctrl+C during episode 0. No episode is finished. The stopped episode is "aborted" and runs again at the next start.

**Next session:**
1. Start the robot (Desk, unlock joints, FCI on, blue lights). Check the blocks against the goal images of `~/goals/A2`.
2. Run the same command again from `robot/`. It moves home first and resumes at episode 0.
3. 90 episodes, about 18-20 h in total. Sessions of 10 episodes take about 2.5-3 h.

## 9 Dec 2026: E2 counted, block 0 (turned), `~/e2/A2`

Start: arm 23 cm from home after the shutdown; `move_to_q` home. ZED check against `~/goals/A2/img/home.png`: camera shift 4 px; the blue block was moved back by the user to within 2-3 px; brightness 130 (the same as the goal images). Only the blue block is on the table.

`e2_episode.py --goals ~/goals/A2 --out ~/e2/A2 --calib ../calib/e0a.json --episodes 10`, 12:46-14:50.

| Goal | Frozen | LoH |
|---|---|---|
| 0 | fail (12) | success (6) |
| 1 | fail (12) | success (2) |
| 2 | fail (12) | success (4) |
| 3 | fail (12) | success (5) |
| 4 | fail (12) | success (3) |
| Total | 0/5 | 5/5 |

- Frozen: 15 min per episode. LoH: 4-11 min.
- From episode 3, LoH chose library entry 0 (the hand learnt in episode 1) at the start, with no change. Hand angle about 114 degrees, gain about 1.4 (90 degrees turn plus the frame angle of about 16 degrees of E0-A).
- 10 of 90 E2 episodes done. Next block: normal controller.

**E1 correction:** E1 turned has 9 finished episodes and 1 aborted (reflex, episode 19). The design runs an aborted episode again. Run `e1_episode.py --goals ~/goals/A2 --out ~/e1/A2 --e1` once to finish it (1 episode, about 15 min).

**Next step:** the missing E1 episode, then E2 block 1 (normal), with the θ check of the A2 decision.

## 9 Dec 2026: E1 complete

The aborted episode 19 (turned, goal 4) was run again: fail, 12 moves, 23.8 cm at the end. E1 at A2: normal 10/10, turned 0/10 (plus 1 aborted attempt in the record). The pass rule is met.

## 10 Dec 2026: E2 block 1 (normal), `~/e2/A2`

Start: arm 1.4 cm from home, `move_to_q` home. ZED check against `home.png` (ORB features, affine fit): the camera had moved 11 px; the user turned the camera head back to 1 px, rotation 0.5 degrees. Blue block moved back to within 5 px. Brightness: the ZED uses auto exposure (EXPOSURE 67, GAIN 12, AEC_AGC on), so the mean brightness (101-130) changes with the camera and is no longer a check.

`e2_episode.py ... --episodes 10`, about 12:18-13:38.

| Goal | Frozen | LoH |
|---|---|---|
| 0 | success (3) | success (5) |
| 1 | success (2) | success (2) |
| 2 | success (5) | success (4) |
| 3 | success (5) | success (6) |
| 4 | success (3) | success (3) |
| Total | 5/5, 18 moves | 5/5, 20 moves |

- Return to the normal controller: episode 11 started with library entry 0 (the turned hand, 114 degrees, p 0.84). The first move was read, and LoH chose a new hand (13 degrees). At the end of the episode the library got entry 1 (the normal hand). Episodes 13-19 started with entry 1 (angle 13-33 degrees, gain 1.3-1.7). In episodes 15, 17 and 19 a new hand was proposed for 1-3 moves, then entry 1 again.
- θ check (A2 decision): 19 of 20 block 1 readings have err_a below θ 0.373 (95%; max 0.382). Pass.
- No aborted episode.

**Next step:** E2 block 2 (turned).

## 10 Dec 2026: E2 block 2 (turned), `~/e2/A2`

Same scene and camera as block 1 (no new check). About 13:40-15:25.

| Goal | Frozen: result, final cm, first-move angle error | LoH: result (moves), final cm, first-move angle error |
|---|---|---|
| 0 | fail, 39.1, 90° | success (5), 4.3, 85° |
| 1 | fail, 23.3, 125° | success (2), 2.7, 4° |
| 2 | fail, 38.6, 165° | success (4), 4.3, 88° |
| 3 | fail, 40.1, 133° | success (4), 3.5, 25° |
| 4 | fail, 24.9, 116° | success (2), 4.7, 1° |
| Total | 0/5 | 5/5 |

- Return to the turned controller: episode 21 started with library entry 1 (the normal hand, 16 degrees). After move 1, LoH proposed a new hand (72 degrees); after move 2 it chose library entry 0 (the turned hand of block 0, 113 degrees, p 0.995). Episodes 23-29 started with entry 0 and kept it (angle 113-117 degrees, gain 1.32-1.52, p 0.64-1.0).
- Episode 25 (goal 2): entry 0 at the start, but the first move was 88 degrees off; then success in 4 moves.
- All readings written (err_a 0.32-0.36, below θ). No aborted episode.
- Time: frozen 14.7-15.0 min, LoH 3.8-8.7 min.
- From 16:00 the wrist camera is recorded for demos (`robot/wrist_record.py`, `~/wrist/`). It is not a model input.

E2: 30 of 90 episodes. **Next step:** block 3 (turned).

## 10 Dec 2026: end of session

- Block 3 not started (the user had to leave). E2 stays at 30 of 90.
- New: `PROGRESS.md` (report for the demo), `figures/` (overview, distance curves, end frames, film strip) and `analysis/fig_*.py` (make the figures from the run data), `E3_DESIGN.md` (draft), `robot/wrist_record.py` (tested: 640x480, about 15 fps; 1 min recorded in `~/wrist/2026-12-10`).
- The arm is at home. **Next step:** [NEXT_SESSION.md](NEXT_SESSION.md), blocks 3-5.

## 11 Dec 2026: E2 block 3 (turned), episodes 30-38; rule change for joint-limit stops

Start: robot off at first (no lights), then started from the control box. Arm 1.4 cm from home, `move_to_q` home.
Scene: new tools `robot/scene_check.py` (camera shift and block position against `~/goals/A2/img/home.png`) and
`robot/scene_live.py` (live overlay window to align the camera). Camera after alignment: 0.0 / -2.9 px, rotation
-0.73 deg. Blue block: -8 px in y in the image, but the table near it moved the same amount (camera pitch); judged in
place on the hole grid. ZED uses auto exposure, so brightness is not a check. Wrist recorder ran in the background.

Block 3 results (episodes 30-37):

| Goal | Frozen | LoH |
|---|---|---|
| 0 | fail (12) | success (3) |
| 1 | fail (12) | success (2) |
| 2 | fail (12) | success (4) |
| 3 | fail (12) | success (4) |
| 4 | fail: joint-limit reflex, see below | not yet run |

Block 3 test (two turned blocks in a row): LoH kept library entry 0 (117-119 deg, gain 1.28-1.32) from the first
move of every episode. No wrong first move, no switch.

Episode 38 (frozen, turned, goal 4) was stopped twice by the robot's reflex
(`cartesian_motion_generator_joint_position_limits_violation`): attempt 39 at 13:17 after 2 moves, attempt 40 at
13:38 after 3 moves. The planner pulls the hand back towards the base on this goal and the elbow reaches its limit.
The same happened in E1 (episode 19, turned, goal 4). The other two frozen turned goal-4 episodes of E2 (8, 28) ended
as normal fails at 12 moves. LoH has never hit a joint limit.

Rule change (agreed with the user, 11 Dec): a joint-limit reflex caused by the planner's own moves is a task fail of
that arm, for both arms, and is not run again. Reason: the planner drove the arm out of its reachable space; this is
not an equipment fault. Rerunning could loop, and NEXT_SESSION.md says to stop after two aborts in a row.
- `robot/e2_episode.py`: such a stop is now saved as `outcome: fail` with the reason; the run still stops, because
  the reflex must be cleared in Desk.
- Episode 38 was recorded by hand as a fail (attempt 40, 3 moves, 17.4 cm from the goal, from the pose read after
  the stop). The two aborted rows stay in `episodes.jsonl`.
- Report this in the paper. E1 episode 19 was rerun under the old rule (fail at 12 moves); the result is the same.

Next: clear the reflex in Desk, then `e2_episode.py ... --episodes 11` (episode 39, then block 4, normal).

## 11 Dec 2026 (afternoon): E2 block 3 complete and block 4 (normal)

Run with `--episodes 11` (episode 39, then block 4) from 14:41 to 15:51, after the reflex was cleared in Desk.

- Block 3 final: frozen 0/5 (goal 4 counted as fail by the joint-limit rule), LoH 5/5 (episode 39: success in 2
  moves, stored turned hand from the first move).
- Block 4 (normal): frozen 5/5 (5, 3, 5, 6, 3 moves), LoH 5/5 (5, 2, 5, 6, 3 moves). LoH started with the turned
  hand, read one move in episode 41 and changed to a normal hand (13 deg); later episodes started with library
  entry 1 (normal). Switch back works after two turned blocks.
- E2 so far (50 of 90): turned frozen 0/15, LoH 15/15 (Fisher one-sided p = 6e-9); normal frozen 10/10, LoH 10/10.
- RESULTS.md (tables 5 and 6), STATUS.md, NEXT_SESSION.md (blocks 5-8, `--episodes 20` twice) and the figures updated.
- Arm at home (0.4266, -0.0156, 0.2482), MODE 1. Wrist recorder stopped.

Next: blocks 5 to 8 (40 episodes, about 6.5 h). Then P1-real and P2-real, then E3.
