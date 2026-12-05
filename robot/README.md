# Robot scripts: steps L, Goals, E0-A and E1

These scripts do the steps L, Goals, E0-A and E1 of [TEST_DESIGN.md](../TEST_DESIGN.md). The arm moves only through the tested `guarded_move` program. L, Goals and E0-A load no model and move in x and y only, at the home height. E1 uses the frozen V-JEPA 2-AC planner and moves in x, y and z (see "Step E1" below).

| Script | Step | Arm moves | Output |
|---|---|---|---|
| [../libfranka_extras/read_pose.cpp](../libfranka_extras/read_pose.cpp) | All | No | The pose (`O_T_EE`), the 7 joint angles and the robot mode |
| [brl.py](brl.py) | All | (Library) | The arm, the ZED 2 camera, the files, and stand-ins for `--mock` |
| [l_check.py](l_check.py) | L | 5 moves of 3 cm, back to the start | PASS or FAIL, and one ZED image |
| [goals_capture.py](goals_capture.py) | Goals | To 5 goals 10–20 cm from home, back to home after each | `goals.json`, `img/home.png`, `img/goal_K.png` |
| [e0_capture.py](e0_capture.py) | E0-A | 120 normal and 30 turned moves of 3–5 cm, inside ±10 cm of home | `moves.jsonl`, `meta.json`, `img/` (the E0 format of TEST_DESIGN.md) |
| [plan_check.py](plan_check.py) | Before E1 | No | The first planned action for each goal, against the true direction |
| [vjepa_planner.py](vjepa_planner.py) | E1, E2 | (Library) | The frozen V-JEPA 2-AC planner (the model code of `plan_check.py`), and a stand-in for `--mock` |
| [e1_episode.py](e1_episode.py) | E1 | Planned moves of at most 5 cm in each of x, y and z, inside a box around home | `episodes.jsonl`, `steps.jsonl`, `meta.json`, `img/` |
| [pick_place.py](pick_place.py) | Demos (E3) | Teach and repeat | None |

Each script has two test modes:

- `--dry-run`: it prints the plan. No robot, no camera, no files.
- `--mock --yes`: stand-ins for the arm and the camera. It writes the files. No robot.

A real run always shows what the arm will do and asks you to type `yes`.

## Before the session (one time)

1. Update the ethics record of the project before E0.
2. Ask a BRL technician to be present for the first motion of the session.
3. Build `read_pose`. The libfranka examples already have the load patch, so add the program by hand:
   1. From the repository folder: `cp libfranka_extras/read_pose.cpp ~/franka/libfranka/examples/`
   2. In `~/franka/libfranka/examples/CMakeLists.txt`, add `read_pose` to the list of examples (the list that has `guarded_move`).
   3. `cd ~/franka/libfranka/build && cmake .. && cmake --build . -j"$(nproc)"`
   4. Test (no motion): `~/franka/libfranka/build/examples/read_pose 172.16.0.3`. It prints the lines `POSE`, `Q` and `MODE`.
   If `read_pose` is not available, `brl.py` reads the pose from `echo_robot_state`.

## Settings

```
cd <repository folder>/robot
PY=~/venvs/vjepa/bin/python       # the Python with the ZED API (pyzed)
export BRL_ROBOT_IP=172.16.0.3    # only if the robot IP is different
```

## Order at the arm

Before each command that moves the arm: the workspace is clear, and a hand is on the user stop.

1. **Checks with no motion.** The agent can run these.
   1. `$PY -c "import pyzed.sl, numpy; from PIL import Image; print('ok')"` prints `ok`.
      - If `pyzed` is missing: `$PY /usr/local/zed/get_python_api.py` (the ZED SDK script; it installs pyzed into this Python).
      - If `PIL` is missing: `$PY -m pip install pillow`.
   2. Close ZED Explorer and every other program that uses the ZED. Only one program can open the camera.
   3. `~/franka/libfranka/build/examples/read_pose 172.16.0.3` prints `POSE`, `Q` and `MODE`.
2. **Gripper open.** The scripts record the gripper as open (0). Keep it open for every step.
   1. `python3 ../libfranka_extras/robotiq_gripper.py status`
   2. If it is not activated: `python3 ../libfranka_extras/robotiq_gripper.py activate` (the fingers open and close fully, one time). Keep fingers away from the gripper.
   3. `python3 ../libfranka_extras/robotiq_gripper.py open`
   4. If it says "permission denied" on `/dev/ttyUSB0`: log out and in again (the `dialout` group).
3. **Camera position A.** The ZED 2 tripod stays at the front left of the robot. Mark the three tripod feet with tape. Do not move the tripod after this point. Goals, E0-A, E1 and E2 all use position A, also in later sessions.
4. **Home pose.**
   1. Press the user stop (the lights go white). Hold the guiding buttons on the wrist and move the hand by hand.
   2. Put the hand above the centre of the safe area, pointing straight down, at least 10 cm above the blocks.
   3. Release the user stop (the lights go blue). Code can now move the arm.
   4. Run `read_pose`. Check: x about 0.40–0.55 m, y about 0, z about 0.22–0.35 m (the Desk tool point). Copy the `Q` line (the home joint angles) into LOG.md.
   5. The safe area: ±20 cm in x and y around home, at the home height. Nothing may be in it.
   The scripts use the current pose as home.
5. **L check.**
   1. `$PY l_check.py --dry-run`
   2. `$PY l_check.py`
   3. Rule to continue: 5 of 5 moves arrive within 1 cm.
   4. Look at `~/e0/l_check.png`. The hand must be in the image.
6. **Goals.**
   1. `$PY goals_capture.py --out ~/goals/A --dry-run`
   2. Check that each goal is safe above the table.
   3. `$PY goals_capture.py --out ~/goals/A`
   4. Look at `~/goals/A/img/goal_0.png` to `goal_4.png`. The hand must be in each image and not hidden. If not: move the tripod, mark the feet again, and run Goals again into a new folder.
7. **E0-A** (about 15–25 minutes of moves). Do not move the arm by hand between Goals and E0-A: E0-A uses the current pose as home.
   1. `$PY e0_capture.py --out ~/e0/A_2026-12-07 --dry-run`
   2. `$PY e0_capture.py --out ~/e0/A_2026-12-07 --n-normal 5 --n-turned 0` (5 real moves first)
   3. Look at the 5 lines of the log and at `img/`. Each move must arrive within 1.5 cm.
   4. `$PY e0_capture.py --out ~/e0/A_2026-12-07 --resume` (the remaining moves, 150 in all)
8. **Plan time at 400 samples** (optional, no motion; the agent can run it). `$PY ../model_tests/time_plan.py`. It times 100, 400 and 800 samples (horizon 1). Copy the times into LOG.md.
9. **End of the session.**
   1. Leave the hand at home. Then lock the joints in Desk: the brakes keep the home pose for the next session.
   2. Shut down as in [CHECKLIST.md](../CHECKLIST.md). Do not move the tripod.
10. **Copy the data off the laptop.** `tar -cf ~/brl_2026-12-07.tar -C ~ e0 goals`. Copy the file to a USB stick or a cloud drive, for the offline analysis on the project laptop. Do not add the data to this repository: it is public, and the analysis is not in it.
11. Add an entry to [LOG.md](../LOG.md): the home `Q` line, the results of each step, and the next step.

## Step E1 (frozen planner, normal and turned controller)

Planner setting: 800 samples, 10 steps, horizon 1 (the default; TEST_DESIGN.md, "Planner setting"). One plan takes about 72 s.

1. **Before the first episode.**
   1. The scene is as in `~/goals/A/img/home.png` (the blue cube at its place, no other objects). If the scene cannot be put back, run Goals again at the same home into `~/goals/A2`, and use that folder. Do this before any counted episode.
   2. The hand is at home, with the home orientation. The script stops if the hand is turned more than 5 degrees from the home orientation of the goal images (hand guiding for the demos can turn it). To put the arm back at the home joints (`Q` line of LOG.md, 7 Dec 2026):
      - Build `move_to_q` one time, as `read_pose` (copy `../libfranka_extras/move_to_q.cpp` to `~/franka/libfranka/examples/`, add `move_to_q` to the list in `CMakeLists.txt`, build).
      - It moves the arm at once, with no question: the workspace is clear, a hand is on the user stop. It refuses if a joint must turn more than 1.2 rad (then guide the arm nearer by hand first).
      - `~/franka/libfranka/build/examples/move_to_q 172.16.0.3 -0.156989076 -0.256077443 0.117460803 -2.57610296 0.0604421747 2.32928336 -0.116243319`
      - Then `read_pose`: the hand is at x 0.427, y −0.015, z 0.248 m.
   3. The ZED cable is directly in a laptop USB port. No other program uses the ZED or the GPU.
2. **Dry run** (no robot, no model): `$PY e1_episode.py --goals ~/goals/A --out ~/e1/A --e1 --dry-run`
3. **Pilot** (one episode, not counted): `$PY e1_episode.py --goals ~/goals/A --out ~/e1/pilot --k 0 --controller normal --step`
   - At each step the script prints the planned command and the move that it will send, then waits for Enter. Type `q` to stop: the arm stays where it is.
   - Watch the first moves. If the hand goes away from the goal again and again, stop and tell the agent.
4. **E1-ctrl** (counted): `$PY e1_episode.py --goals ~/goals/A --out ~/e1/A --e1`
   - 10 episodes with the normal controller, then 10 with the turned controller (goals 0 to 4, two times each). About 2.5–5 h.
   - After a stop or Ctrl+C, run the same command again. It moves the hand home first (it asks) and goes on. An aborted episode is run again; every attempt stays in `episodes.jsonl`.
   - At the end it prints the count of reached goals for each controller. Rule of E1 (TEST_DESIGN.md): normal 7 of 10 or more, and normal minus turned 15 points or more.
5. Copy `~/e1` off the laptop with the other data. Add the results to LOG.md.

The safety limits of `e1_episode.py` (not part of the planner): each xyz value at most 5 cm; the hand stays inside x and y ±22 cm of home and z from home −8 cm (never below 0.15 m) to home +10 cm; a move that would leave this box is cut at the edge (the record marks it); a move down uses the force guard (6 N), and a contact ends the episode as a failure.

## When a script stops

- `e0_capture.py` stops if a move misses by more than 1.5 cm, or if the hand height changes by more than 1 cm. The data before the stop is saved. After a stop or Ctrl+C, the arm stays where it is: there is no automatic move.
- Check the arm and Desk. Then run the same command again with `--resume`. The home pose comes from `meta.json`.
- If the hand is far from home, move it back to home before `--resume`.
- If a script says `guarded_move failed` and the lights are white: release the user stop (blue lights), then run the command again (`--resume` for E0-A).
- If Desk shows a reflex error: confirm it in Desk. `guarded_move` also tries an automatic error recovery at its start.
