#!/usr/bin/env python3
"""Record the wrist camera (RealSense D435i colour, through V4L2) to video, for demos only.

The model and LoH do not use the wrist camera. This program does not connect to the robot and does not touch the
ZED, so it can run beside e2_episode.py in a second terminal. It writes MP4 segments of SEG_MIN minutes and, for
each segment, a CSV with the Unix time of each frame (to match the frames to steps.jsonl and episodes.jsonl).

  python3 wrist_record.py                       # ~/wrist/<date>/, until Ctrl+C
  python3 wrist_record.py --device /dev/video10 --fps 15 --minutes 0   # 0: no time limit
  python3 wrist_record.py --test                # grab one frame to ~/wrist/test.jpg and stop
"""
from __future__ import annotations

import argparse
import csv
import time
from pathlib import Path

import cv2


def open_cam(dev: str, w: int, h: int, fps: int):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, fps)
    if not cap.isOpened():
        raise SystemExit(f"cannot open {dev}")
    for _ in range(10):                                   # let auto exposure settle
        cap.read()
    return cap


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--device", default="/dev/video10")
    ap.add_argument("--out", default=str(Path.home() / "wrist"))
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--seg-min", type=float, default=10.0, help="minutes in each MP4 file")
    ap.add_argument("--minutes", type=float, default=0.0, help="stop after this many minutes (0: until Ctrl+C)")
    ap.add_argument("--test", action="store_true")
    a = ap.parse_args(argv)

    cap = open_cam(a.device, a.width, a.height, a.fps)
    root = Path(a.out).expanduser()
    if a.test:
        ok, im = cap.read()
        root.mkdir(parents=True, exist_ok=True)
        if not ok:
            raise SystemExit("no frame")
        cv2.imwrite(str(root / "test.jpg"), im)
        print(f"{root / 'test.jpg'}: {im.shape[1]}x{im.shape[0]}, mean {im.mean():.0f}")
        return 0

    out = root / time.strftime("%Y-%m-%d")
    out.mkdir(parents=True, exist_ok=True)
    four = cv2.VideoWriter_fourcc(*"mp4v")
    t_end = time.time() + 60 * a.minutes if a.minutes > 0 else float("inf")
    n_all, writer, log, f = 0, None, None, None
    seg_end = 0.0
    try:
        while time.time() < t_end:
            ok, im = cap.read()
            t = time.time()
            if not ok:
                print("frame lost; reopening the camera")
                cap.release()
                time.sleep(1)
                cap = open_cam(a.device, a.width, a.height, a.fps)
                continue
            if t >= seg_end:
                if writer:
                    writer.release()
                    f.close()
                name = time.strftime("wrist_%H%M%S", time.localtime(t))
                h, w = im.shape[:2]
                writer = cv2.VideoWriter(str(out / f"{name}.mp4"), four, a.fps, (w, h))
                f = open(out / f"{name}.csv", "w", newline="")
                log = csv.writer(f)
                log.writerow(["frame", "unix_time"])
                seg_end, k = t + 60 * a.seg_min, 0
                print(f"{out / name}.mp4")
            stamp = time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t % 1 * 10)}"
            cv2.putText(im, stamp, (8, im.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
            writer.write(im)
            log.writerow([k, f"{t:.3f}"])
            k += 1
            n_all += 1
    except KeyboardInterrupt:
        pass
    finally:
        if writer:
            writer.release()
            f.close()
        cap.release()
        print(f"stopped: {n_all} frames in {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
