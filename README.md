# BRL Franka set-up

Set-up notes for a Franka Panda arm in the Bristol Robotics Laboratory (BRL). The goal is to run a frozen V-JEPA 2-AC world model as a planner on the real arm. This work is an extension of a final-year Digital Systems Project at UWE Bristol.

This repository holds notes and small check scripts only. It holds no passwords and no research code.

## Files

| File | Content |
|---|---|
| [CLAUDE.md](CLAUDE.md) | Rules for a coding agent that helps with the set-up |
| [SETUP.md](SETUP.md) | The set-up in six stages, with the commands and the test for each stage |
| [CHECKLIST.md](CHECKLIST.md) | Start, shut-down and emergency-stop steps for each session at the arm |
| [LOG.md](LOG.md) | What happened in each session, and the next step |
| [TEST_DESIGN.md](TEST_DESIGN.md) | The proposed real-robot test (not agreed with the BRL) |
| [scripts/check_setup.sh](scripts/check_setup.sh) | A read-only check of the network, the drivers and the software. It does not move the robot |

## Hardware

| Part | Details |
|---|---|
| Arm | Franka Emika Panda, labelled "FARSCOPE FRANKA 2", with the Franka Hand. A wrist camera is on a gooseneck mount |
| Control box | The black box on the shelf under the robot table. The thick arm cable connects to its left end (silver round plug) |
| Cameras | Two Stereolabs ZED cameras on tripods (the camera type of DROID). The wrist camera model is not confirmed |
| Laptop | BRL loan laptop: Ubuntu 24.04.3, Intel Core Ultra 9, 32 GB RAM, NVIDIA RTX 5070 Ti laptop GPU (12 GB, Blackwell). On loan until early January 2027 at least |
| Scene | Small blocks and one small heavy metal block on the table |

## Stages

| # | Stage | Status (30 Nov 2026) |
|---|---|---|
| 1 | Network to the control box, Desk in the browser | Cable moved to the control box. Ping not yet confirmed |
| 2 | libfranka 0.9.x, read-only test (`echo_robot_state`) | Not started |
| 3 | First motion (`communication_test`, one small move) | Not started |
| 4 | Real-time kernel decision | Not started |
| 5 | ZED cameras | Not started |
| 6 | GPU, PyTorch and V-JEPA 2-AC (time one plan) | Not started |

Each stage needs the stage before it. See [SETUP.md](SETUP.md).

## Safety

- Do not start a command that can move the arm unless the person at the arm has a hand on the stop button and the workspace is clear.
- Ask a BRL technician to be present for the first motion.
- Do not change the kernel or the NVIDIA driver on the loan laptop without the agreement of the BRL technician.
- Update the ethics record of the project before the first test with the model on the arm.
