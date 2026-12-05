# Robot scripts: steps L, Goals and E0-A

These scripts do the steps L, Goals and E0-A of [TEST_DESIGN.md](../TEST_DESIGN.md). They load no model. The arm moves only through the tested `guarded_move` program, in x and y only, at the home height.

| Script | Step | Arm moves | Output |
|---|---|---|---|
| [../libfranka_extras/read_pose.cpp](../libfranka_extras/read_pose.cpp) | All | No | The pose (`O_T_EE`), the 7 joint angles and the robot mode |
| [brl.py](brl.py) | All | (Library) | The arm, the ZED 2 camera, the files, and stand-ins for `--mock` |
| [l_check.py](l_check.py) | L | 5 moves of 3 cm, back to the start | PASS or FAIL, and one ZED image |
| [goals_capture.py](goals_capture.py) | Goals | To 5 goals 10–20 cm from home, back to home after each | `goals.json`, `img/home.png`, `img/goal_K.png` |
| [e0_capture.py](e0_capture.py) | E0-A | 120 normal and 30 turned moves of 3–5 cm, inside ±10 cm of home | `moves.jsonl`, `meta.json`, `img/` (the E0 format of TEST_DESIGN.md) |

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
   3. `cd ~/franka/libfranka/build && cmake --build . -j"$(nproc)"`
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

1. **Home pose.** Put the hand above the centre of the safe area, at least 10 cm above the blocks. The scripts use the current pose as home. The safe area: ±20 cm in x and y around home, at the home height.
2. **L check.**
   1. `$PY l_check.py --dry-run`
   2. `$PY l_check.py`
   3. Rule to continue: 5 of 5 moves arrive within 1 cm.
3. **Goals.**
   1. `$PY goals_capture.py --out ~/goals/A --dry-run`
   2. Check that each goal is safe above the table.
   3. `$PY goals_capture.py --out ~/goals/A`
4. **E0-A** (about 15–25 minutes of moves).
   1. `$PY e0_capture.py --out ~/e0/A_2026-12-07 --dry-run`
   2. `$PY e0_capture.py --out ~/e0/A_2026-12-07 --n-normal 5 --n-turned 0` (5 real moves first)
   3. Look at the 5 lines of the log and at `img/`. Each move must arrive within 1.5 cm.
   4. `$PY e0_capture.py --out ~/e0/A_2026-12-07 --resume` (the remaining moves, 150 in all)
5. **After E0-A.** Copy the folder `~/e0/A_2026-12-07` to the project laptop for the offline analysis. The analysis is not in this repository.
6. Add an entry to [LOG.md](../LOG.md).

## When a script stops

- `e0_capture.py` stops if a move misses by more than 1.5 cm, or if the hand height changes by more than 1 cm. The data before the stop is saved. After a stop or Ctrl+C, the arm stays where it is: there is no automatic move.
- Check the arm and Desk. Then run the same command again with `--resume`. The home pose comes from `meta.json`.
- If the hand is far from home, move it back to home before `--resume`.
