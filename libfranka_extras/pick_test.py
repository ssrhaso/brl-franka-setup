#!/usr/bin/env python3
"""First pick test for the BRL Panda with the Robotiq gripper.

Start condition: the open gripper is above the block, the hand points straight down,
FCI is active, the user stop is released (blue lights).

Sequence:
  1. Open the gripper.
  2. Move down slowly (2 cm/s) until the fingertips touch the table (force guard), 28 cm at most.
  3. Move up 1 cm.
  4. Close the gripper (low force). Check that it holds an object.
  5. Move up 10 cm and hold for 3 s.
  6. Move down 9.5 cm and open the gripper (puts the block back).
  7. Move up 10 cm.

Use: python3 ~/franka/pick_test.py
"""
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from robotiq_gripper import Gripper  # noqa: E402

ROBOT_IP = "172.16.0.3"
MOVE = str(Path.home() / "franka/libfranka/build/examples/guarded_move")


def move(dz_cm: float, speed: float, guard: bool) -> tuple[float, bool]:
    """Move the hand in z. Return (distance moved in cm, contact found)."""
    out = subprocess.run([MOVE, ROBOT_IP, "0", "0", str(dz_cm), str(speed), "1" if guard else "0"],
                         capture_output=True, text=True)
    print(out.stdout.strip())
    m = re.search(r"RESULT moved_cm=([\d.eE+-]+) contact=(\d)", out.stdout)
    if out.returncode != 0 or not m:
        print(out.stderr.strip())
        raise SystemExit("The move failed. Stopping here. The gripper state did not change.")
    return float(m.group(1)), m.group(2) == "1"


def main() -> None:
    g = Gripper()
    if not g.status()["activated"]:
        raise SystemExit("The gripper is not activated. Run: python3 ~/franka/robotiq_gripper.py activate")

    print(__doc__)
    input("Workspace clear? Hand on the user stop? Press Enter to start (Ctrl+C to cancel)... ")

    print("\n1. Open the gripper")
    g.goto(0)

    print("\n2. Move down until the fingertips touch the table")
    moved, contact = move(-28, 2, guard=True)
    if not contact:
        raise SystemExit(f"No contact after {moved:.1f} cm. Stopping. Check the height of the hand.")
    print(f"   Contact after {moved:.1f} cm")

    print("\n3. Move up 1 cm")
    move(1, 2, guard=False)

    print("\n4. Close the gripper")
    s = g.goto(255)
    print("   ", s)
    held = s["object"] == "object held"
    if not held:
        print("   The gripper closed fully: no block between the fingers.")

    print("\n5. Move up 10 cm")
    move(10, 4, guard=False)
    time.sleep(3)
    s = g.status()
    print("   Block still held:", s["object"] == "object held", "| finger position", s["position"])

    print("\n6. Move down and release")
    move(-9.5, 3, guard=False)
    g.goto(0)

    print("\n7. Move up 10 cm")
    move(10, 4, guard=False)
    print("\nDone." + (" The pick worked." if held else " No block was picked."))


if __name__ == "__main__":
    main()
