# Results

The results of the steps E0 to E3 on the BRL Panda, in the form for the paper. Update this file after each session. For the detail of each session, see [LOG.md](LOG.md). For the rules, see [TEST_DESIGN.md](TEST_DESIGN.md).

Set-up: Franka Panda, Robotiq 2F gripper, ZED 2 camera at the side (position A2), frozen V-JEPA 2-AC (official weights, CEM 800 samples, 10 steps, horizon 1, at most 5 cm in each of x, y and z). Success: the hand within 5 cm of the goal, at most 12 moves. 5 goals, 12 to 19 cm from home. The turned controller turns each command by +90 degrees in our code.

Last update: 11 Dec 2026 (E2: 50 of 90 episodes).

## Table 1. Main results

| Step | Question | Condition | n | Success | Moves (median) | Final distance, cm (median) |
|---|---|---|---|---|---|---|
| E0-A | Does the frozen predictor read the executed action? | 150 random moves (120 normal, 30 turned) | 150 | R² 0.665 (rule: 0.5 or more): pass | - | - |
| E1 | Does the frozen planner fail when the controller changes? | Normal | 10 | 10/10 | 3 | 3.6 |
| | | Turned | 10 | 0/10 | 12 (limit) | 31.4 |
| E2, block 0 | Does LoH recover the success? | Turned, frozen | 5 | 0/5 | 12 (limit) | 35.1 |
| | | Turned, LoH | 5 | 5/5 | 4 | 3.1 |
| E2, block 1 | Does LoH do harm, and does it switch back? | Normal, frozen | 5 | 5/5 | 3 | 2.8 |
| | | Normal, LoH | 5 | 5/5 | 4 | 2.7 |
| E2, block 2 | Does LoH recall the turned hand? | Turned, frozen | 5 | 0/5 | 12 (limit) | 38.6 |
| | | Turned, LoH | 5 | 5/5 | 4 | 4.3 |
| E2, block 3 | Does LoH keep the hand when nothing changes? | Turned, frozen | 5 | 0/5 | 12 (limit) | 34.0 |
| | | Turned, LoH | 5 | 5/5 | 3 | 2.5 |
| E2, block 4 | Switch back after two turned blocks; no harm | Normal, frozen | 5 | 5/5 | 5 | 3.1 |
| | | Normal, LoH | 5 | 5/5 | 5 | 2.2 |
| **E2 so far** | | **Turned: frozen / LoH** | 15 + 15 | **0/15 / 15/15** | | |
| | | **Normal: frozen / LoH** | 10 + 10 | **10/10 / 10/10** | | |

Fisher exact test, one-sided: E1 normal against turned, p = 5×10⁻⁶; E2 turned so far, frozen 0/15 against LoH 15/15, p = 6×10⁻⁹. (The rules P1-real and P2-real of TEST_DESIGN.md are read only when all 90 episodes are done.)

## Table 2. E2, block 0 (turned), by goal

| Goal | Start, cm | Frozen: result, final cm, first-move angle error | LoH: result (moves), final cm, first-move angle error |
|---|---|---|---|
| 0 | 19.0 | fail, 37.3, 90° | success (6), 4.7, 90° (library empty) |
| 1 | 12.2 | fail, 24.5, 147° | success (2), 3.1, 12° |
| 2 | 18.7 | fail, 42.0, 169° | success (4), 2.7, 63° |
| 3 | 18.2 | fail, 35.1, 127° | success (5), 3.8, 33° |
| 4 | 14.5 | fail, 15.4, 98° | success (3), 2.5, 19° |

Frozen and LoH alternate inside the block, on the same goal and the same scene.

## Table 3. E2, block 1 (normal), by goal

| Goal | Frozen: result (moves), final cm | LoH: result (moves), final cm |
|---|---|---|
| 0 | success (3), 3.7 | success (5), 2.7 |
| 1 | success (2), 2.8 | success (2), 2.8 |
| 2 | success (5), 2.4 | success (4), 4.5 |
| 3 | success (5), 4.6 | success (6), 2.1 |
| 4 | success (3), 2.8 | success (3), 2.3 |

Return to the normal controller: LoH started block 1 with the turned hand, read one move, and changed to a new hand (13 degrees). It stored the normal hand as library entry 1 and used it at the start of the later episodes.

## Table 4. E2, block 2 (turned), by goal

| Goal | Frozen: result, final cm, first-move angle error | LoH: result (moves), final cm, first-move angle error |
|---|---|---|
| 0 | fail, 39.1, 90° | success (5), 4.3, 85° |
| 1 | fail, 23.3, 125° | success (2), 2.7, 4° |
| 2 | fail, 38.6, 165° | success (4), 4.3, 88° |
| 3 | fail, 40.1, 133° | success (4), 3.5, 25° |
| 4 | fail, 24.9, 116° | success (2), 4.7, 1° |

Recall: LoH started block 2 with the normal hand. After 2 moves it chose the stored turned hand (library entry 0, 113 degrees), and it kept it for the rest of the block.

## Table 5. E2, block 3 (turned), by goal

| Goal | Frozen: result (moves), final cm, first-move angle error | LoH: result (moves), final cm, first-move angle error |
|---|---|---|
| 0 | fail (12), 39.1, 90° | success (3), 4.0, 17° |
| 1 | fail (12), 22.7, 126° | success (2), 2.4, 10° |
| 2 | fail (12), 34.0, 170° | success (4), 2.5, 59° |
| 3 | fail (12), 46.6, 133° | success (4), 1.1, 27° |
| 4 | fail (3), joint-limit reflex, 17.4 | success (2), 4.7, 0° |

Keep: block 3 is the first turned block after a turned block. LoH used the stored turned hand (library entry 0, 117 to 119 degrees) from the first move of every episode. No wrong first move, no switch.

Frozen goal 4 was stopped twice by the robot's joint-limit reflex (the planner pulled the hand back towards the base). Under the rule of 11 Dec (LOG.md), such a stop is a fail of that arm and is not run again. The two stopped attempts stay in the record.

## Table 6. E2, block 4 (normal), by goal

| Goal | Frozen: result (moves), final cm | LoH: result (moves), final cm |
|---|---|---|
| 0 | success (5), 4.3 | success (5), 3.1 |
| 1 | success (3), 3.8 | success (2), 3.2 |
| 2 | success (5), 3.1 | success (5), 1.7 |
| 3 | success (6), 2.6 | success (6), 2.2 |
| 4 | success (3), 2.5 | success (3), 1.0 |

Switch back after two turned blocks: LoH started block 4 with the turned hand, read one move, and changed to a normal hand (13 degrees) in the first episode. It used library entry 1 (normal) at the start of the later episodes.

## Sensor and library

- E0-A: θ (95th percentile of the command error, normal moves) 0.373; gain 0.62; the hand angle changes by 87.6 degrees with the turned controller; axis ratio of the full map 1.94 (accepted as a known limit, one scalar gain).
- One sensor read on the laptop GPU: 31 s. One LoH move: about 105 s; one frozen move: about 78 s.
- E2 pilot and block 0: LoH read a turn of 90.6 degrees after one move. From episode 3, it chose the stored hand at the start of each episode (library entry 0, no change). Stored hand: angle about 114 degrees (the 90 degree turn and the frame angle of about 16 degrees of E0-A), gain about 1.4.

## Limits (state these in the paper)

- E2 is at 50 of 90 episodes (blocks 0-4: turned, normal, turned, turned, normal).
- One scene, one block, 5 fixed goals, one camera position. The goals repeat in each block.
- θ and the gain come from E0-A at position A; E2 runs at A2. θ check in block 1: 19 of 20 readings below θ (95%): pass.
- E1 has 1 aborted attempt (joint-limit reflex), run again by the rule then in force. The attempt stays in the record.
- Rule change of 11 Dec: a joint-limit reflex caused by the planner is a fail of that arm (both arms), not run again. Used once (E2 episode 38, frozen). LoH has had no joint-limit stop.

## Still to do

| Step | Status |
|---|---|
| E2, blocks 5 to 8 | 40 episodes, about 6.5 h |
| E3, pick and place, frozen against LoH | Draft design in [E3_DESIGN.md](E3_DESIGN.md), to be approved |
