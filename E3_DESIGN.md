# E3 design (draft, 10 Dec 2026): pick and place, frozen against LoH

Status: **proposal**. Nothing in this file is fixed until the user approves it. Then copy the rules into TEST_DESIGN.md and LOG.md, before any E3 run.

## 1. Question

Does the hand that LoH learnt in E2 (reach) also correct the frozen planner in a different task, pick and place, with the same turned controller?

E2 shows the fix on reach. E3 tests whether the fix carries over to a task with contact, a gripper and an object in motion. This is the task of V-JEPA 2 Figure 10.

## 2. Task

- **Objects:** a green block (to pick) and a yellow block (the base). Only these two blocks are on the table. The blue block is removed.
- **Start:** the arm at home, the gripper open, the green block on its tape mark, the yellow block on its tape mark. Fix the yellow block to the table (Blu Tack), so that it cannot slide.
- **Success:** at the end, the green block rests on top of the yellow block, and the gripper is open and away from it.
- **When:** after all 90 E2 episodes. The new blocks change the scene of the E2 goal images.

## 3. Cameras

| Camera | Use | Why |
|---|---|---|
| ZED (tripod, A2) | Model input (planner and LoH sensor), as in E1 and E2 | V-JEPA 2-AC was trained on one exterior camera only (DROID left exterior image) |
| Wrist RealSense | **Record only:** video, a check of the grasp, the demo | The model never saw a wrist view. A wrist input would change the method, and a result would then not say anything about the frozen model of the paper |

A wrist input to the model is a different study. Do not mix it into E3.

## 4. Sub-goal images

Record them once with `pick_place.py` (scripted, teach and repeat), with the real blocks, at the E3 scene:

| Image | What it shows |
|---|---|
| G1, grasp | The gripper closed on the green block, at grasp height |
| G2, carry | The green block held, 5–8 cm above the yellow block |
| G3, placed | The green block on the yellow block, the gripper open, 5 cm above it |

Also save the start image and the hand pose of each sub-goal (to measure the distance, not as a model input).

## 5. One episode

The planner is the E2 planner: CEM, 800 samples, 10 iterations, horizon 1, each xyz value at most 5 cm, and the gripper sampled as in the official planner. The controller turns x and y by +90 degrees; z and the gripper pass through (LOH.md).

| Stage | Goal image | Ends when | Budget |
|---|---|---|---|
| S1 reach and grasp | G1 | The hand is within 3 cm of the G1 pose and the gripper reports an object | 12 moves |
| S2 carry | G2 | The hand is within 4 cm of the G2 pose with the object held | 8 moves |
| S3 place | G3 | The gripper opens above the yellow block | 4 moves |

- A stage that runs out of moves ends the episode as a failure at that stage.
- **The paper's method (V-JEPA 2, Appendix B.2; read on 10 Dec from a summary of the HTML, verify in the PDF):** three images (the object grasped, the object near the goal, the object placed) and a **fixed schedule**: sub-goal 1 for 4 time-steps, sub-goal 2 for 10, the final goal for 4 (18 moves). No switch on a condition. The paper does not say how the gripper is commanded (the official code samples it in CEM: MODELS.md). Real-arm results (Table 3, from the summary): pick and place, cup 80/80%, box 80/50% (10 trials each, two labs); grasp, box 30/20%.
- **Choice for the user:** (a) the paper's fixed schedule 4/10/4. It is closer to the paper and uses no pose information, but 4 moves of at most 5 cm may be too few to reach the green block from home (E2 goals needed 2–6 moves). Then the start pose must be nearer the green block (at most about 15 cm). (b) The stage switch on a condition of the table above. It is more robust, but it uses the taught sub-goal poses (the same for both arms, as the success distance of E2). Proposal: (a), with the start pose about 10 cm above and beside the green block.
- **Gripper:** if the planned gripper change is above +0.5, close; below −0.5, open; else keep. The gripper state in the model state is the Robotiq position (0 open to 1 closed).
- **Safety:** force guard on every move down (as `guarded_move`, 3.5 N, as in `pick_place.py`). Lower z floor: the fingertips may reach the table. The same safety box in x and y as E2.
- **LoH:** the E2 library is loaded at the start of E3 (the same arm and the same controller). The sensor does not read a move in which the gripper changes (E0 has no such moves). These moves are logged as "not read".

## 6. Grasp: model or script (decide in the pilot, by a rule fixed now)

The paper reports a box grasp of only 20–30%. If the frozen planner cannot grasp even with the normal controller, E3 has no headroom: both arms fail and the test says nothing about LoH.

- **Mode A (full model):** as in section 5.
- **Mode B (assisted grasp):** the model plans S1 to above the green block (within 3 cm in x and y, at any height). Then a script makes the grasp: force-guarded move down, close, lift 5 cm. S2 and S3 are as in mode A. The controller change acts only in x and y, so mode B still tests the hand.
- **Rule:** headroom check with the frozen planner and the normal controller, 5 episodes in mode A. 3 of 5 or more full successes: use mode A for E3. Fewer: use mode B, and repeat the headroom check in mode B (3 of 5 or more). If mode B also fails the check, stop E3 and report the result.

## 7. Schedule

| Step | What | Episodes | Arm moves |
|---|---|---|---|
| E3-0 | Tape marks, teach the spots, record G1–G3, test the scripted reset | 0 | Yes (scripted) |
| E3-pilot | Frozen, normal, `--step`. Not counted | 1 | Yes |
| E3-head | Headroom: frozen, normal (section 6) | 5 | Yes |
| E3-turned | Turned. Frozen and LoH in alternation, same start | 10 pairs = 20 | Yes |
| E3-normal | Normal. LoH only (no harm on this task) | 5 | Yes |

Time: about 20–40 min for each episode (12–24 moves of 78–105 s). E3 is about 12–16 h, 3–4 sessions.

**Reset between episodes:** the user puts the green block back on its tape mark. A ZED check (colour masks, as for the blue block in E2) confirms both blocks within 5 px before the next episode.

## 8. Measures and rules

- **P3 (main):** on the 10 turned pairs, LoH full successes minus frozen full successes is 3 or more, and the Fisher exact test (one-sided) is p < 0.05.
- **Reported, no bar:** the success of each stage (S1 reach, grasp, S2 carry, S3 place); the moves and the time for each stage; the final distance of the green block to the yellow block (from the ZED image); the hand that LoH chooses at the first plan (the E2 turned hand or a new one); the "not read" moves; E3-normal.
- Report all episodes, also the failed and aborted ones. An aborted episode (stop, cable, error) is run again.

## 9. Code to write (no arm until the design is approved)

- `robot/e3_episode.py`: stages, gripper commands, grasp check from the Robotiq status, mode A and B, the E2 LoH glue, the same records as E2 (and `stage` in each step).
- `robot/e3_scene_check.py`: positions of the green and yellow blocks against the start image.
- Test with `--mock` and `--dry-run` first.

## 10. Open items for the user

1. Approve the task, success, budgets and P3.
2. Mode rule A or B (section 6).
3. 90 degrees again (recommended: the E2 hand can be recalled), or a new angle (a new hand, no recall).
4. Check the block sizes: the Robotiq 2F opens to 85 mm.
5. Fixed schedule 4/10/4 as the paper (proposal), or a switch on a condition (section 5). Verify Appendix B.2 and Table 3 in the PDF first.
