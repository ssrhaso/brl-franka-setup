#!/usr/bin/env python3
"""L check (TEST_DESIGN.md, step L): 5 commanded moves of 3 cm arrive within 1 cm. Also tests the pose reading and
one ZED image.

The arm moves +x, -x, +y, -y and a diagonal (3 cm each, x and y only). It ends 2.1 cm from the start in x and y
(the diagonal): move it back with `guarded_move <IP> -2.12 -2.12 0 2 0` before Goals. The first
motion of the session: a BRL technician present, a hand on the user stop.

  python3 l_check.py --dry-run          # the moves only; no robot
  python3 l_check.py --mock --yes       # stand-ins (no robot)
  python3 l_check.py                    # the real check (asks first)
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np

import brl

MOVES = [(0.03, 0.0), (-0.03, 0.0), (0.0, 0.03), (0.0, -0.03), (0.0212, 0.0212)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--tol", type=float, default=0.01)
    ap.add_argument("--image", default="~/e0/l_check.png", help="where to save one ZED image")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--yes", action="store_true", help="skip the prompt (only with --mock)")
    a = ap.parse_args(argv)
    if a.yes and not a.mock:
        raise SystemExit("--yes is for --mock only")
    if a.dry_run:
        for dx, dy in MOVES:
            print(f"move ({100 * dx:+.1f}, {100 * dy:+.1f}) cm at {a.speed} cm/s")
        print("The last move is a diagonal of 3 cm; the hand ends 2.1 cm from the start in x and y. No motion.")
        return 0
    arm, mock_cam = brl.make(a.mock, a.speed)
    p = brl.position(arm.pose())
    print(f"Pose read: hand at {np.round(p, 4).tolist()} m (base frame)")
    brl.confirm(f"L check: 5 moves of 3 cm in x and y at {a.speed} cm/s, from {np.round(p, 3).tolist()}."
                + (" MOCK: nothing moves." if a.mock else ""), assume_yes=a.yes)
    worst = 0.0
    for k, (dx, dy) in enumerate(MOVES):
        p0 = brl.position(arm.pose())
        arm.move_xy(dx, dy)
        time.sleep(0.5)
        p1 = brl.position(arm.pose())
        miss = float(np.linalg.norm((p1 - p0)[:2] - np.array([dx, dy])))
        dz = float(p1[2] - p0[2])
        worst = max(worst, miss)
        brl.log(f"move {k}: sent ({100 * dx:+.1f}, {100 * dy:+.1f}) cm, got ({100 * (p1 - p0)[0]:+.2f}, "
                f"{100 * (p1 - p0)[1]:+.2f}) cm, miss {100 * miss:.2f} cm, dz {100 * dz:+.2f} cm")
        if miss > a.tol or abs(dz) > a.tol:
            print(f"FAIL: move {k} misses by {100 * miss:.1f} cm (dz {100 * dz:+.1f} cm). Stopped.")
            return 1
    cam = brl.open_camera(mock_cam)
    path = Path(a.image).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    brl.save_png(cam.grab(), path)
    cam.close()
    print(f"PASS: 5 of 5 moves within {100 * a.tol:.0f} cm (worst {100 * worst:.2f} cm). ZED image: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
