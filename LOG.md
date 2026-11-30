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
- ZED SDK 5.6 (Ubuntu 24, CUDA 12.8, TensorRT 10.9) downloaded to `~/Downloads/zed_sdk`. The user started the installer. No CUDA toolkit was on the laptop before.
- After the hand guiding, joint 7 is near -2.47 rad (about -141 degrees). The full `communication_test` start pose turns it to +0.785 rad. Check the wrist camera cable before a move with a large joint 7 change.

**Next step:** finish the ZED SDK install and test it with `ZED_Explorer`. Then stage 6: PyTorch, V-JEPA 2-AC, and the time of one plan from a real ZED image (no arm motion).

**Open items before the model drives the arm:**
- Franka Hand: Desk shows "Disconnected". Check the Hand cable and the end-effector settings. Gripper commands do not work until this is fixed.
- Python control of the arm: choose panda-py or franky for libfranka 0.9.2.
- The loop code (camera, model, planner, arm), first without motion.
- Update the ethics record of the project.
- Optional: set the correct load in Desk with the BRL technician, so that Desk tasks and other users also have it.
