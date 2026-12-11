#!/usr/bin/env python3
"""Compare the live ZED image with a reference image (default: ~/goals/A2/img/home.png). No robot, no motion.

Reports the camera shift (ORB features and a similarity fit; median shift of the matched points above the table
edge, in px) and the position of each coloured block in both images (HSV mask in the table area). Rules of E2:
camera shift under 5 px, block within 5 px. Brightness is not a check: the ZED uses auto exposure.

  ~/venvs/vjepa/bin/python scene_check.py
  ~/venvs/vjepa/bin/python scene_check.py --ref ~/goals/A2/img/home.png --save /tmp/now.png
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import brl  # noqa: E402

# Hue ranges (OpenCV 0-179), saturation floor; search area of the table (y0, y1, x0, x1) in the 1280 x 720 image.
COLOURS = {"blue": (100, 130, 120), "green": (40, 85, 80), "yellow": (18, 35, 100)}
TABLE = (420, 640, 300, 1000)


def blocks(bgr: np.ndarray) -> dict:
    y0, y1, x0, x1 = TABLE
    hsv = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    out = {}
    for name, (h0, h1, s0) in COLOURS.items():
        m = ((hsv[..., 0] >= h0) & (hsv[..., 0] <= h1) & (hsv[..., 1] >= s0) & (hsv[..., 2] >= 50)).astype(np.uint8)
        n, lab, st, cen = cv2.connectedComponentsWithStats(m)
        if n < 2:
            continue
        i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        if st[i, cv2.CC_STAT_AREA] >= 100:
            out[name] = (cen[i][0] + x0, cen[i][1] + y0, int(st[i, cv2.CC_STAT_AREA]))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ref", default=str(Path.home() / "goals/A2/img/home.png"))
    ap.add_argument("--save", default=None, help="also save the live image here")
    a = ap.parse_args(argv)

    cam = brl.ZedCamera()
    rgb = cam.grab()
    cam.close()
    now = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ref = cv2.imread(str(Path(a.ref).expanduser()))
    if a.save:
        cv2.imwrite(a.save, now)

    g0, g1 = cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY), cv2.cvtColor(now, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB_create(4000)
    k0, d0 = orb.detectAndCompute(g0, None)
    k1, d1 = orb.detectAndCompute(g1, None)
    m = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d0, d1)
    p = np.float32([k0[x.queryIdx].pt for x in m])
    q = np.float32([k1[x.trainIdx].pt for x in m])
    H, inl = cv2.estimateAffinePartial2D(p, q, ransacReprojThreshold=3)
    ok = inl[:, 0] == 1
    sel = ok & (p[:, 1] < 560)
    shift = np.median((q - p)[sel], 0)
    rot = np.degrees(np.arctan2(H[1, 0], H[0, 0]))
    cam_ok = float(np.hypot(*shift)) < 5
    print(f"camera shift (x right, y down): {shift[0]:+.1f} {shift[1]:+.1f} px, rotation {rot:+.2f} deg, "
          f"{int(ok.sum())} matched points: {'OK' if cam_ok else 'MOVED'}")

    b0, b1 = blocks(ref), blocks(now)
    all_ok = cam_ok
    for name in sorted(set(b0) | set(b1)):
        if name not in b1:
            print(f"{name:6s} block: in the reference, not found now"); all_ok = False; continue
        if name not in b0:
            print(f"{name:6s} block: found now at ({b1[name][0]:.0f}, {b1[name][1]:.0f}), not in the reference"); all_ok = False; continue
        # the expected place now = reference place moved by the camera shift
        dx, dy = b1[name][0] - b0[name][0] - shift[0], b1[name][1] - b0[name][1] - shift[1]
        good = np.hypot(dx, dy) < 5
        all_ok &= good
        hint = []
        if abs(dx) >= 3:
            hint.append("towards the robot base" if dx < 0 else "away from the robot base")
        if abs(dy) >= 3:
            hint.append("away from the camera" if dy > 0 else "towards the camera")
        print(f"{name:6s} block: off by {dx:+.1f} px in x, {dy:+.1f} px in y: "
              + ("OK" if good else "MOVE it " + " and ".join(hint) + " (fix the camera first)"))
    print("SCENE OK" if all_ok else "SCENE NOT OK")
    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
