#!/usr/bin/env python3
"""Goals (TEST_DESIGN.md, step Goals): 5 goal positions 10-20 cm from home, a ZED image and the pose at each.

From home, the arm moves to goal k in steps of 8 cm or less (x and y only), rests, saves the image and the pose,
and moves back to home. The goals are fixed by --seed and written to goals.json before any motion, so that every
session and every arm uses the same goals.

Output: goals.json (offsets and the measured poses), img/goal_K.png, img/home.png.

  python3 goals_capture.py --out ~/goals/A --dry-run       # the goals only; no robot
  python3 goals_capture.py --out ~/goals/A --mock --yes    # stand-ins (no robot)
  python3 goals_capture.py --out ~/goals/A                 # the real capture (asks first)
"""
from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np

import brl


def make_goals(seed, n=5, rmin=0.10, rmax=0.20, box=0.20, min_sep=0.06):
    """n offsets (x, y) from home, 10-20 cm away, inside the box, at least min_sep apart."""
    rng = np.random.default_rng(seed)
    goals = []
    while len(goals) < n:
        ang = rng.uniform(0, 2 * math.pi)
        r = rng.uniform(rmin, rmax)
        g = r * np.array([math.cos(ang), math.sin(ang)])
        if np.all(np.abs(g) <= box) and all(np.linalg.norm(g - h) >= min_sep for h in goals):
            goals.append(g)
    return [g.tolist() for g in goals]


def walk(arm, delta, max_step=0.08):
    d = np.asarray(delta, np.float64)
    n = int(math.ceil(np.linalg.norm(d) / max_step))
    for _ in range(max(n, 1)):
        arm.move_xy(float(d[0] / max(n, 1)), float(d[1] / max(n, 1)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--box", type=float, default=0.20, help="x and y limit of a goal around home (m)")
    ap.add_argument("--speed", type=float, default=3.0)
    ap.add_argument("--settle", type=float, default=1.0)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--yes", action="store_true", help="skip the prompt (only with --mock)")
    a = ap.parse_args(argv)
    if a.yes and not a.mock:
        raise SystemExit("--yes is for --mock only")
    goals = make_goals(a.seed, a.n, box=a.box)
    for k, g in enumerate(goals):
        print(f"goal {k}: ({100 * g[0]:+5.1f}, {100 * g[1]:+5.1f}) cm from home, {100 * np.linalg.norm(g):.1f} cm away")
    if a.dry_run:
        print("No motion, no files. Check that every goal is safe above the table before a real run.")
        return 0
    out = Path(a.out).expanduser()
    (out / "img").mkdir(parents=True, exist_ok=True)
    arm, mock_cam = brl.make(a.mock, a.speed)
    p_home = arm.pose()
    home = brl.position(p_home)
    record = dict(created=time.strftime("%Y-%m-%d %H:%M:%S"), seed=a.seed, home=home.tolist(),
                  O_T_EE_home=list(map(float, p_home)), goals=[dict(k=k, offset=g) for k, g in enumerate(goals)])
    (out / "goals.json").write_text(json.dumps(record, indent=1))
    brl.confirm(f"Goals: {a.n} goals 10-20 cm from home {np.round(home, 3).tolist()} in x and y, steps of 8 cm "
                f"or less at {a.speed} cm/s; back to home after each." + (" MOCK: nothing moves." if a.mock else ""),
                assume_yes=a.yes)
    cam = brl.open_camera(mock_cam)
    try:
        time.sleep(a.settle)
        brl.save_png(cam.grab(), out / "img" / "home.png")
        for k, g in enumerate(goals):
            walk(arm, g)
            time.sleep(a.settle)
            p = arm.pose()
            brl.save_png(cam.grab(), out / "img" / f"goal_{k}.png")
            pos = brl.position(p)
            record["goals"][k].update(O_T_EE=list(map(float, p)), position=pos.tolist(),
                                      miss_m=float(np.linalg.norm(pos[:2] - home[:2] - np.asarray(g))))
            (out / "goals.json").write_text(json.dumps(record, indent=1))
            brl.log(f"goal {k}: at {np.round(pos, 3).tolist()}, miss {100 * record['goals'][k]['miss_m']:.2f} cm")
            walk(arm, home[:2] - brl.position(arm.pose())[:2])
            time.sleep(0.3)
    finally:
        cam.close()
    print(f"Done: {a.n} goals in {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
