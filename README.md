# BRL Franka set-up

Set-up notes for a Franka Panda arm in the Bristol Robotics Laboratory (BRL). The goal is to test the Library of Hands (LoH) method on a real arm: a frozen V-JEPA 2-AC world model plans, the camera moves, and LoH corrects the commands. This work is an extension of a final-year Digital Systems Project at UWE Bristol.

This repository holds notes and small check scripts only. It holds no passwords and no research code.

## Files

| File | Content |
|---|---|
| [CLAUDE.md](CLAUDE.md) | Rules for a coding agent that helps with the set-up |
| [SETUP.md](SETUP.md) | The set-up in six stages, with the commands and the test for each stage |
| [CHECKLIST.md](CHECKLIST.md) | Start, shut-down and emergency-stop steps for each session at the arm |
| [STATUS.md](STATUS.md) | What is tested, the results, and the proposed next steps |
| [RESULTS.md](RESULTS.md) | The results of E0 to E3 in the form for the paper |
| [PROGRESS.md](PROGRESS.md) | Short report with figures: what is done and what is next |
| [E3_DESIGN.md](E3_DESIGN.md) | Draft design of E3 (pick and place), to be approved |
| [LOG.md](LOG.md) | What happened in each session, and the next step |
| [TEST_DESIGN.md](TEST_DESIGN.md) | The plan: decisions, the task and the steps S6, L, E0 to E3 with their rules |
| [LOH.md](LOH.md) | The method under test (Library of Hands) and how it maps onto the robot |
| [MODELS.md](MODELS.md) | Checked facts for V-JEPA 2-AC (main) and DINO-WM (backup) |
| [libfranka_extras/](libfranka_extras/) | Small programs (`read_pose`, `guarded_move`, `move_to_q` and others) and the load patch for the libfranka 0.9.2 examples |
| [robot/](robot/) | The scripts for the steps L, Goals, E0-A and E1 (and the demos), and their order of use |
| [model_tests/](model_tests/) | The script that loads V-JEPA 2-AC and times one plan |
| [scripts/check_setup.sh](scripts/check_setup.sh) | A read-only check of the network, the drivers and the software. It does not move the robot |

## Hardware

| Part | Details |
|---|---|
| Arm | Franka Emika Panda, labelled "FARSCOPE FRANKA 2", with a Robotiq 2F gripper (USB to the laptop; Desk wrongly has a Franka Hand). A wrist camera (Intel RealSense) is on a mount. Hand, camera and mount: about 0.5 kg more than the Hand alone |
| Control box | The black box on the shelf under the robot table. The thick arm cable connects to its left end (silver round plug) |
| Cameras | One Stereolabs ZED 2 stereo camera on a tripod (the camera type of DROID). Wrist camera: Intel RealSense D435i |
| Laptop | BRL loan laptop: Ubuntu 24.04.3, Intel Core Ultra 9, 32 GB RAM, NVIDIA RTX 5070 Ti laptop GPU (12 GB, Blackwell). On loan until early January 2027 at least |
| Scene | Small blocks and one small heavy metal block on the table |

## Stages

| # | Stage | Status (30 Nov 2026) |
|---|---|---|
| 1 | Network to the control box, Desk in the browser | Pass. Robot at 172.16.0.3. Use Chrome for Desk |
| 2 | libfranka 0.9.x, read-only test (`echo_robot_state`) | Pass. libfranka 0.9.2, system 4.2.1 |
| 3 | First motion (`communication_test`, one small move) | Pass with a 0.5 kg load fix in code. Straight-line moves and a first block pick also pass |
| 4 | Real-time kernel decision | Keep the normal kernel for now (success rate 0.985) |
| 5 | ZED cameras | Pass. One ZED 2 (SDK 5.6, depth works) and the wrist RealSense D435i |
| 6 | GPU, PyTorch and V-JEPA 2-AC (time one plan) | Model loads and plans. Paper setting: 72.5 s for each plan, 7.4 GB. 400 samples: to time in step L |

Each stage needs the stage before it. See [SETUP.md](SETUP.md).

After stage 6, follow the steps of [TEST_DESIGN.md](TEST_DESIGN.md). Done: L, Goals, E0-A, E1 and E2 blocks 0-2. Next: E2 blocks 3 to 8 ([NEXT_SESSION.md](NEXT_SESSION.md)), then E3. See [STATUS.md](STATUS.md).

## Safety

- Do not start a command that can move the arm unless the person at the arm has a hand on the stop button and the workspace is clear.
- Ask a BRL technician to be present for the first motion.
- Do not change the kernel or the NVIDIA driver on the loan laptop without the agreement of the BRL technician.
- Update the ethics record of the project before E0, the first recorded experiment (TEST_DESIGN.md).
