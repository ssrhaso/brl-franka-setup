#!/usr/bin/env python3
"""Live camera alignment aid: the ZED image blended with the reference image, and the camera shift in large text.
No robot, no motion. Close with q or Esc in the window (or Ctrl+C).

  ~/venvs/vjepa/bin/python scene_live.py [--ref ~/goals/A2/img/home.png]
"""
from __future__ import annotations
import argparse, sys
from pathlib import Path
import cv2, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import brl  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", default=str(Path.home() / "goals/A2/img/home.png"))
    a = ap.parse_args(argv)
    ref = cv2.imread(str(Path(a.ref).expanduser()))
    g0 = cv2.cvtColor(ref, cv2.COLOR_BGR2GRAY)
    orb = cv2.ORB_create(3000)
    k0, d0 = orb.detectAndCompute(g0, None)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    cam = brl.ZedCamera()
    cv2.namedWindow("align", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("align", 1280, 720)
    try:
        while True:
            now = cv2.cvtColor(cam.grab(), cv2.COLOR_RGB2BGR)
            k1, d1 = orb.detectAndCompute(cv2.cvtColor(now, cv2.COLOR_BGR2GRAY), None)
            txt, col = "no match", (0, 0, 255)
            if d1 is not None:
                m = bf.match(d0, d1)
                p = np.float32([k0[x.queryIdx].pt for x in m]); q = np.float32([k1[x.trainIdx].pt for x in m])
                H, inl = cv2.estimateAffinePartial2D(p, q, ransacReprojThreshold=3)
                if H is not None:
                    ok = (inl[:, 0] == 1) & (p[:, 1] < 560)
                    dx, dy = np.median((q - p)[ok], 0)
                    rot = np.degrees(np.arctan2(H[1, 0], H[0, 0]))
                    good = np.hypot(dx, dy) < 5
                    col = (0, 200, 0) if good else (0, 0, 255)
                    lr = "" if abs(dx) < 3 else ("turn camera RIGHT" if dx > 0 else "turn camera LEFT")
                    ud = "" if abs(dy) < 3 else ("tilt camera DOWN" if dy > 0 else "tilt camera UP")
                    txt = f"x {dx:+.0f} px  y {dy:+.0f} px  rot {rot:+.1f}  " + ("OK - STOP" if good else f"{lr} {ud}")
            view = cv2.addWeighted(now, 0.5, ref, 0.5, 0)
            cv2.rectangle(view, (0, 0), (1280, 70), (255, 255, 255), -1)
            cv2.putText(view, txt, (15, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, col, 3, cv2.LINE_AA)
            cv2.imshow("align", view)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
