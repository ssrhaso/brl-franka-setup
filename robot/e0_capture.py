#!/usr/bin/env python3
"""E0 capture (TEST_DESIGN.md, step E0-A): random x and y moves, an image and the pose before and after each move.

No model and no planning. The arm moves only through guarded_move (straight lines, it stays at the end).

What it does:
  1. Reads the start pose: this is "home". All moves stay inside a box of +-BOX around home (x and y; z does not
     change).
  2. Move i: draws a command of 3-5 cm in a random direction (the planner side). With the normal controller the arm
     moves by the command. With the turned controller (change 1) the arm moves by the command turned by +90 degrees
     about the base z axis: our code applies the turn, and the record keeps the command BEFORE the turn.
  3. Before and after each move: the pose (O_T_EE, column-major) and the ZED 2 left image, with the arm still.
     The after image of move i is also the before image of move i+1 (the arm did not move in between).
  4. Stops at once if a move arrives more than --tol away from where it was sent, or if z changes by more than 1 cm.
  5. After the last move (and only then), moves back to home in steps of 8 cm or less. After a stop or Ctrl+C the
     arm stays where it is.

Output folder (the format that the E0 analysis reads): moves.jsonl (one line for each move, written at once),
img/NNNN_*.png (RGB, 1280 x 720), meta.json.

Order of use (each needs the user at the arm: workspace clear, a hand on the user stop):
  python3 e0_capture.py --out ~/e0/test --dry-run                  # the plan only: no robot, no camera
  python3 e0_capture.py --out ~/e0/test --mock --yes               # stand-ins: checks the files (no robot)
  python3 e0_capture.py --out ~/e0/A_2026-12-07 --n-normal 5 --n-turned 0     # 5 real moves first: check them
  python3 e0_capture.py --out ~/e0/A_2026-12-07 --resume                       # then the rest (120 + 30 in all)
Use the Python of the ZED API (~/venvs/vjepa/bin/python).
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

import brl


def draw_command(rng, pos_rel, applied_of, box, smin, smax, tries=200):
    """A random command (planner side) whose applied move keeps the hand inside the box. pos_rel: current x, y
    relative to home (m)."""
    for _ in range(tries):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        size = rng.uniform(smin, smax)
        cmd = size * np.array([math.cos(ang), math.sin(ang)])
        if np.all(np.abs(pos_rel + applied_of(cmd)) <= box):
            return cmd
    # no direction fits (should not happen with box >= 2 x smax): go toward home, size smin
    to_home = -pos_rel / max(np.linalg.norm(pos_rel), 1e-9) * smin
    inv = np.linalg.inv(applied_of(np.eye(2)))         # the command whose applied move goes home
    return inv @ to_home


def go_home(arm, home, max_step=0.08):
    for _ in range(10):
        d = home[:2] - brl.position(arm.pose())[:2]
        n = np.linalg.norm(d)
        if n < 0.005:
            return n
        s = d if n <= max_step else d / n * max_step
        arm.move_xy(float(s[0]), float(s[1]))
        time.sleep(0.3)
    return float(np.linalg.norm(home[:2] - brl.position(arm.pose())[:2]))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", required=True, help="output folder, for example ~/e0/A_2026-12-07")
    ap.add_argument("--n-normal", type=int, default=120)
    ap.add_argument("--n-turned", type=int, default=30)
    ap.add_argument("--turn", type=float, default=90.0, help="turn of change 1 in degrees (TEST_DESIGN: +90)")
    ap.add_argument("--size-min", type=float, default=0.03)
    ap.add_argument("--size-max", type=float, default=0.05)
    ap.add_argument("--box", type=float, default=0.10, help="half width of the x and y box around home (m)")
    ap.add_argument("--speed", type=float, default=3.0, help="cm/s (guarded_move allows 5 at most)")
    ap.add_argument("--settle", type=float, default=0.7, help="seconds of rest before the after image")
    ap.add_argument("--tol", type=float, default=0.015, help="stop if a move misses by more than this (m)")
    ap.add_argument("--gripper", type=float, default=0.0, help="gripper state to record (0 open, 1 closed)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--resume", action="store_true", help="continue a folder (home from its meta.json)")
    ap.add_argument("--no-home", action="store_true", help="do not move back to home at the end")
    ap.add_argument("--dry-run", action="store_true", help="print the plan; no robot, no camera, no files")
    ap.add_argument("--mock", action="store_true", help="stand-ins for the arm and the camera (no robot)")
    ap.add_argument("--yes", action="store_true", help="skip the prompt (only with --mock)")
    a = ap.parse_args(argv)
    if a.yes and not a.mock:
        raise SystemExit("--yes is for --mock only: a real run always asks first")
    if a.box < 2 * a.size_max:
        raise SystemExit("--box must be at least twice --size-max")

    out = Path(a.out).expanduser()
    rows = brl.read_jsonl(out / "moves.jsonl")
    if rows and not a.resume and not a.dry_run:
        raise SystemExit(f"{out} has {len(rows)} moves already: use --resume or a new folder")
    plan = ["normal"] * a.n_normal + ["turned"] * a.n_turned
    if len(rows) >= len(plan):
        raise SystemExit(f"{out} has {len(rows)} of {len(plan)} moves: nothing to do")
    R = brl.rot(a.turn)

    def applied_of(cmd, ctrl="turned"):
        return (R @ cmd) if ctrl == "turned" else cmd

    if a.dry_run:
        rng = np.random.default_rng(a.seed)
        pos = np.zeros(2)
        print(f"Plan: {a.n_normal} normal and {a.n_turned} turned moves of {100 * a.size_min:.0f}-"
              f"{100 * a.size_max:.0f} cm, box +-{100 * a.box:.0f} cm around home, speed {a.speed} cm/s.")
        far = 0.0
        for i, ctrl in enumerate(plan):
            cmd = draw_command(rng, pos, lambda c, k=ctrl: applied_of(c, k), a.box, a.size_min, a.size_max)
            app = applied_of(cmd, ctrl)
            pos = pos + app
            far = max(far, float(np.abs(pos).max()))
            if i < 8 or i >= len(plan) - 3:
                print(f"  {i:3d} {ctrl:6s} command ({100 * cmd[0]:+5.1f}, {100 * cmd[1]:+5.1f}) cm -> arm moves "
                      f"({100 * app[0]:+5.1f}, {100 * app[1]:+5.1f}) cm, at ({100 * pos[0]:+5.1f}, {100 * pos[1]:+5.1f})")
            elif i == 8:
                print("  ...")
        print(f"Largest distance from home on one axis: {100 * far:.1f} cm (box {100 * a.box:.0f} cm). "
              f"Estimated time: {len(plan) * 6 / 60:.0f}-{len(plan) * 9 / 60:.0f} min. No motion, no files.")
        return 0

    arm, mock_cam = brl.make(a.mock, a.speed, seed=a.seed)
    (out / "img").mkdir(parents=True, exist_ok=True)
    meta_path = out / "meta.json"
    if rows:
        meta = json.loads(meta_path.read_text())
        home = np.asarray(meta["home"], np.float64)
    else:
        home = brl.position(arm.pose())
        meta = dict(created=time.strftime("%Y-%m-%d %H:%M:%S"), home=home.tolist(), args=vars(a),
                    turn_deg=a.turn, note="command = planner side, before the turn; applied = what the arm got")
    start = len(rows)
    brl.confirm(f"E0 capture into {out}: moves {start} to {len(plan) - 1} ({plan[start]} first), "
                f"{100 * a.size_min:.0f}-{100 * a.size_max:.0f} cm in x and y only, box +-{100 * a.box:.0f} cm "
                f"around home {np.round(home, 3).tolist()}, {a.speed} cm/s." + (" MOCK: nothing moves." if a.mock else ""),
                assume_yes=a.yes)
    cam = brl.open_camera(mock_cam)
    meta["camera_serial"] = getattr(cam, "serial", 0)
    meta_path.write_text(json.dumps(meta, indent=1))
    rng = np.random.default_rng(a.seed + 1000 * start)
    prev_after = None
    try:
        for i in range(start, len(plan)):
            ctrl = plan[i]
            p0 = arm.pose()
            pos0 = brl.position(p0)
            if abs(pos0[2] - home[2]) > 0.01:
                raise SystemExit(f"move {i}: the hand is {100 * (pos0[2] - home[2]):+.1f} cm from the home height")
            if prev_after is None:
                time.sleep(a.settle)
                img_b = f"{i:04d}_before.png"
                brl.save_png(cam.grab(), out / "img" / img_b)
            else:
                img_b = prev_after
            t0 = time.time()
            cmd = draw_command(rng, pos0[:2] - home[:2], lambda c, k=ctrl: applied_of(c, k), a.box, a.size_min,
                               a.size_max)
            app = applied_of(cmd, ctrl)
            res = arm.move_xy(float(app[0]), float(app[1]))
            time.sleep(a.settle)
            p1 = arm.pose()
            t1 = time.time()
            img_a = f"{i:04d}_after.png"
            brl.save_png(cam.grab(), out / "img" / img_a)
            pos1 = brl.position(p1)
            miss = float(np.linalg.norm((pos1 - pos0)[:2] - app))
            dz = float(pos1[2] - pos0[2])
            brl.append_jsonl(out / "moves.jsonl", dict(
                i=i, controller=ctrl, command=[float(cmd[0]), float(cmd[1]), 0.0],
                applied_sent=[float(app[0]), float(app[1]), 0.0], O_T_EE_before=list(map(float, p0)),
                O_T_EE_after=list(map(float, p1)), gripper=a.gripper, t_before=t0, t_after=t1, img_before=img_b,
                img_after=img_a, miss_m=miss, dz_m=dz, moved_cm=res["moved_cm"]))
            prev_after = img_a
            brl.log(f"move {i:3d} {ctrl:6s} sent ({100 * app[0]:+5.1f}, {100 * app[1]:+5.1f}) cm, miss "
                    f"{100 * miss:.2f} cm, dz {100 * dz:+.2f} cm")
            if miss > a.tol or abs(dz) > 0.01:
                raise SystemExit(f"move {i}: miss {100 * miss:.1f} cm or dz {100 * dz:+.1f} cm is too large. "
                                 f"Stopped. The data so far is saved; check the arm, then --resume.")
    finally:
        cam.close()          # after a stop or Ctrl+C the arm stays where it is: no automatic move
    if not a.no_home:
        left = go_home(arm, home)
        brl.log(f"back at home within {100 * left:.1f} cm")
    rows = brl.read_jsonl(out / "moves.jsonl")
    misses = np.array([r["miss_m"] for r in rows])
    brl.log(f"done: {len(rows)} moves in {out}; miss median {100 * np.median(misses):.2f} cm, "
            f"max {100 * misses.max():.2f} cm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
