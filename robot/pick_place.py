#!/usr/bin/env python3
"""Teach and repeat: pick an object at a taught spot and place it at another taught spot.

Teach (no motion): guide the hand by hand above a spot, then
  python3 pick_place.py teach pick        # saves the current hand pose as the pick spot
  python3 pick_place.py teach place       # saves the current hand pose as the place spot
Run (moves the arm, asks first):
  python3 pick_place.py run [--dry-run]

Run sequence (from the current pose; all moves through guarded_move, x and y in steps of 8 cm or less):
  1. Open the gripper. Move up to the travel height.
  2. Move in x and y to above the pick spot.
  3. Move down slowly until the fingertips touch (force guard), then up 1 cm. Close the gripper.
  4. Move up to the travel height. Move in x and y to above the place spot.
  5. Move down to the taught place height. Open the gripper. Move up to the travel height.
  6. Move in x and y back to the start pose.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import brl

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "libfranka_extras"))
from robotiq_gripper import Gripper  # noqa: E402

SPOTS = Path.home() / "pick_place_spots.json"
MAX_XY_STEP = 0.08          # m, each guarded_move call in x and y
MIN_TRAVEL_Z = 0.20         # m, Desk tool point; the fingertips are about 6 cm lower


FORCE_N = 3.5               # contact force for the guarded moves (guarded_move default: 6 N)
SLOW = 0.8                  # cm/s for the last part of each guarded descent


def zmove(arm: brl.RealArm, dz_m: float, speed: float, guard: bool) -> tuple[float, bool]:
    cmd = [str(arm.move_bin), arm.ip, "0", "0", f"{100 * dz_m:.3f}", f"{speed:g}", "1" if guard else "0"]
    if guard:
        cmd.append(f"{FORCE_N:g}")
    out = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    m = re.search(r"RESULT moved_cm=([\d.eE+-]+) contact=(\d)( error=1)?", out.stdout)
    if out.returncode != 0 or not m or m.group(3):
        raise RuntimeError(f"guarded_move failed: {out.stdout.strip()} {out.stderr.strip()}")
    return float(m.group(1)) / 100, m.group(2) == "1"


def xy_to(arm: brl.RealArm, target_xy) -> None:
    for _ in range(12):
        d = np.asarray(target_xy) - brl.position(arm.pose())[:2]
        n = float(np.linalg.norm(d))
        if n < 0.003:
            return
        s = d if n <= MAX_XY_STEP else d / n * MAX_XY_STEP
        arm.move_xy(float(s[0]), float(s[1]))
    raise RuntimeError("could not reach the x and y target")


def z_to(arm: brl.RealArm, z: float, speed: float = 3.0) -> None:
    dz = z - brl.position(arm.pose())[2]
    if abs(dz) > 0.003:
        zmove(arm, dz, speed, guard=False)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    t = sub.add_parser("teach")
    t.add_argument("spot", choices=["pick", "place"])
    r = sub.add_parser("run")
    r.add_argument("--dry-run", action="store_true")
    r.add_argument("--travel", type=float, default=None, help="travel height of the Desk tool point (m)")
    r.add_argument("--place-drop", type=float, default=0.02, help="release this far above the taught place height (m)")
    r.add_argument("--pick-probe", action="store_true",
                   help="find the top of the object with closed fingers first (object on top of a narrow support)")
    r.add_argument("--grasp-depth", type=float, default=0.012, help="with --pick-probe: grasp this far below the top (m)")
    r.add_argument("--place-guard", action="store_true",
                   help="at the place spot, move down until the held object touches (stacking), then release")
    a = ap.parse_args(argv)

    arm = brl.RealArm()
    spots = json.loads(SPOTS.read_text()) if SPOTS.exists() else {}

    if a.cmd == "teach":
        p = brl.position(arm.pose())
        spots[a.spot] = p.tolist()
        SPOTS.write_text(json.dumps(spots, indent=1))
        print(f"{a.spot} spot saved: {np.round(p, 3).tolist()} m (no motion)")
        return 0

    if "pick" not in spots or "place" not in spots:
        raise SystemExit("Teach both spots first: teach pick, teach place")
    start = brl.position(arm.pose())
    pick, place = np.asarray(spots["pick"]), np.asarray(spots["place"])
    travel = a.travel if a.travel else max(MIN_TRAVEL_Z, start[2], pick[2], place[2]) + 0.02
    plan = [
        "keep the gripper as it is (the probe closes it)" if a.pick_probe else "open the gripper",
        f"move up to the travel height z = {travel:.3f} m",
        f"move in x and y to above the pick spot ({pick[0]:.3f}, {pick[1]:.3f})",
        (f"close the gripper and move down slowly until it touches the top of the object; move up 4 cm, open, "
         f"move down to {100 * a.grasp_depth:.1f} cm below the top" if a.pick_probe else
         f"move down slowly until the fingertips touch (at most {100 * (travel - 0.05):.0f} cm), then up 1 cm"),
        "close the gripper",
        f"move up to z = {travel:.3f} m, then to above the place spot ({place[0]:.3f}, {place[1]:.3f})",
        (f"move down slowly until the held object touches (force guard), open the gripper, move up to z = {travel:.3f} m"
         if a.place_guard else
         f"move down to z = {place[2] + a.place_drop:.3f} m, open the gripper, move up to z = {travel:.3f} m"),
        f"move back to above the start ({start[0]:.3f}, {start[1]:.3f})",
    ]
    print("Plan:")
    for k, s in enumerate(plan, 1):
        print(f"  {k}. {s}")
    if a.dry_run:
        print("Dry run: nothing moved.")
        return 0
    g = Gripper()
    if not g.status()["activated"]:
        raise SystemExit("The gripper is not activated: robotiq_gripper.py activate")
    brl.confirm("Pick and place, as above.")

    if not a.pick_probe:
        g.goto(0)
    z_to(arm, travel)
    xy_to(arm, pick[:2])
    if a.pick_probe:
        # The object is on top of something narrow: the open fingers would pass beside it. Touch its top with the
        # fingers closed, go up, open, go down to just below the top, then close.
        g.goto(255)
        moved, contact = zmove(arm, -(travel - 0.05), SLOW, guard=True)
        if not contact:
            raise SystemExit(f"Probe: no contact after {100 * moved:.1f} cm. Stopped above the pick spot.")
        z_top = brl.position(arm.pose())[2]
        brl.log(f"probe: top of the object at tool z {z_top:.3f} m")
        zmove(arm, 0.04, 2.0, guard=False)
        g.goto(0)
        z_to(arm, z_top - a.grasp_depth, speed=1.5)
    else:
        moved, contact = zmove(arm, -(travel - 0.05), SLOW, guard=True)
        if not contact:
            raise SystemExit(f"No contact after {100 * moved:.1f} cm. Stopped above the pick spot.")
        brl.log(f"contact after {100 * moved:.1f} cm")
        zmove(arm, 0.01, 2.0, guard=False)
    s = g.goto(255)
    held = s["object"] == "object held"
    brl.log(f"gripper: {s['object']} (position {s['position']})")
    z_to(arm, travel)
    if not held:
        print("Nothing in the gripper: no place. Going back to the start.")
    else:
        xy_to(arm, place[:2])
        if a.place_guard:
            moved, contact = zmove(arm, -(travel - 0.06), SLOW, guard=True)  # down until the object touches
            if not contact:
                raise SystemExit(f"No contact at the place spot after {100 * moved:.1f} cm. Stopped, object held.")
            brl.log(f"place contact after {100 * moved:.1f} cm")
            zmove(arm, 0.003, 1.0, guard=False)                               # ease off 3 mm
        else:
            z_to(arm, place[2] + a.place_drop, speed=2.0)
        g.goto(0)
        brl.log("released")
        z_to(arm, travel)
    xy_to(arm, start[:2])
    brl.log("done" + (": object placed" if held else ""))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
