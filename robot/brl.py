"""Shared helpers for the robot scripts of TEST_DESIGN.md (L check, E0 capture, goals).

The arm moves only through the tested program guarded_move (straight line, it stays at the end, x and y steps of
10 cm at most, 5 cm/s at most). The pose comes from read_pose (no motion), or from echo_robot_state if read_pose is
not built. The ZED 2 left image comes from the ZED Python API (pyzed), with the camera kept open.

--mock replaces the arm and the camera with stand-ins (no robot, no camera, no libfranka, no pyzed). Use it to test
a script before the session. A mock run never moves anything.
"""
from __future__ import annotations

import json
import math
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

ROBOT_IP = os.environ.get("BRL_ROBOT_IP", "172.16.0.3")
EXAMPLES = Path(os.environ.get("BRL_EXAMPLES", Path.home() / "franka/libfranka/build/examples"))
STEP_LIMIT_CM = 10.0          # guarded_move refuses x or y steps above 10 cm
SPEED_LIMIT = 5.0             # guarded_move refuses speeds above 5 cm/s
WIDTH, HEIGHT = 1280, 720     # ZED 2 left image, HD720


def rot(deg: float) -> np.ndarray:
    t = math.radians(deg)
    return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])


def position(pose16) -> np.ndarray:
    """Translation of a column-major O_T_EE (indices 12, 13, 14), in metres."""
    p = np.asarray(pose16, np.float64)
    if p.shape != (16,) or abs(p[15] - 1.0) > 1e-6 or abs(p[3]) > 1e-6:
        raise ValueError("O_T_EE is not a column-major homogeneous matrix")
    return p[12:15].copy()


def confirm(text: str, assume_yes: bool = False) -> None:
    print(text)
    if assume_yes:
        return
    ans = input("Workspace clear? Hand on the user stop? Type yes to start (anything else stops): ")
    if ans.strip().lower() != "yes":
        raise SystemExit("Not confirmed. Nothing moved.")


# ------------------------------------------------------------------------------------------------------- the arm
class RealArm:
    """The Panda through guarded_move and read_pose (or echo_robot_state)."""

    def __init__(self, ip: str = ROBOT_IP, speed_cm_s: float = 3.0):
        if not 0 < speed_cm_s <= SPEED_LIMIT:
            raise ValueError(f"speed {speed_cm_s} cm/s: allowed (0, {SPEED_LIMIT}]")
        self.ip, self.speed = ip, float(speed_cm_s)
        self.move_bin = EXAMPLES / "guarded_move"
        if not self.move_bin.exists():
            raise FileNotFoundError(f"{self.move_bin} not found (set BRL_EXAMPLES)")
        self.read_bin = EXAMPLES / "read_pose"
        self.echo_bin = EXAMPLES / "echo_robot_state"

    def pose(self) -> list[float]:
        """O_T_EE, 16 values, column-major (no motion)."""
        if self.read_bin.exists():
            out = subprocess.run([str(self.read_bin), self.ip], capture_output=True, text=True, timeout=20)
            m = re.search(r"^POSE((?:\s+\S+){16})\s*$", out.stdout, re.M)
            if out.returncode != 0 or not m:
                raise RuntimeError(f"read_pose failed: {out.stdout.strip()} {out.stderr.strip()}")
            return [float(v) for v in m.group(1).split()]
        out = subprocess.run([str(self.echo_bin), self.ip], capture_output=True, text=True, timeout=30)
        hits = re.findall(r'"O_T_EE":\s*\[([^\]]*)\]', out.stdout)
        if not hits:
            raise RuntimeError(f"no O_T_EE in the output of echo_robot_state: {out.stderr.strip()[:300]}")
        vals = [float(v) for v in hits[-1].split(",")]
        if len(vals) != 16:
            raise RuntimeError(f"O_T_EE has {len(vals)} values")
        return vals

    def move_xy(self, dx_m: float, dy_m: float) -> dict:
        """One straight move in the base x and y (no z). Returns the RESULT line of guarded_move."""
        dx, dy = 100.0 * dx_m, 100.0 * dy_m
        if max(abs(dx), abs(dy)) > STEP_LIMIT_CM:
            raise ValueError(f"step ({dx:.1f}, {dy:.1f}) cm is above the {STEP_LIMIT_CM} cm limit")
        out = subprocess.run([str(self.move_bin), self.ip, f"{dx:.3f}", f"{dy:.3f}", "0", f"{self.speed:g}", "0"],
                             capture_output=True, text=True, timeout=60)
        m = re.search(r"RESULT moved_cm=([\d.eE+-]+) contact=(\d)( error=1)?", out.stdout)
        if out.returncode != 0 or not m or m.group(3):
            raise RuntimeError(f"guarded_move failed: {out.stdout.strip()} {out.stderr.strip()}")
        return dict(moved_cm=float(m.group(1)), contact=m.group(2) == "1")

    def move_xyz(self, dx_m: float, dy_m: float, dz_m: float, guard: bool = False) -> dict:
        """One straight move in the base x, y and z. guard: stop at a 6 N force change (use it when z goes down).
        A move below 0.2 mm is skipped (guarded_move refuses it)."""
        d = 100.0 * np.array([dx_m, dy_m, dz_m])
        if max(abs(d[0]), abs(d[1])) > STEP_LIMIT_CM or abs(d[2]) > 30.0:
            raise ValueError(f"step {np.round(d, 1).tolist()} cm is above the limits")
        if np.linalg.norm(d) < 0.02:
            return dict(moved_cm=0.0, contact=False, skipped=True)
        out = subprocess.run([str(self.move_bin), self.ip, f"{d[0]:.3f}", f"{d[1]:.3f}", f"{d[2]:.3f}",
                              f"{self.speed:g}", "1" if guard else "0"], capture_output=True, text=True, timeout=60)
        m = re.search(r"RESULT moved_cm=([\d.eE+-]+) contact=(\d)( error=1)?", out.stdout)
        if out.returncode != 0 or not m or m.group(3):
            raise RuntimeError(f"guarded_move failed: {out.stdout.strip()} {out.stderr.strip()}")
        return dict(moved_cm=float(m.group(1)), contact=m.group(2) == "1", skipped=False)


class MockArm:
    """Stand-in with the same interface. It moves a number, never a robot. The hand points down."""

    def __init__(self, start=(0.45, 0.0, 0.30), noise_m: float = 0.001, seed: int = 0):
        self.p = np.asarray(start, np.float64)
        self.noise = noise_m
        self.rng = np.random.default_rng(seed)

    R = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], np.float64)   # hand points down; set it to a real home

    def pose(self) -> list[float]:
        t = np.eye(4)
        t[:3, :3] = self.R
        t[:3, 3] = self.p
        return t.T.reshape(-1).tolist()

    def move_xy(self, dx_m: float, dy_m: float) -> dict:
        if max(abs(dx_m), abs(dy_m)) * 100 > STEP_LIMIT_CM:
            raise ValueError("step above the limit")
        d = np.array([dx_m, dy_m, 0.0]) + np.r_[self.noise * self.rng.standard_normal(2), 0.0]
        self.p = self.p + d
        return dict(moved_cm=float(np.linalg.norm(d[:2]) * 100), contact=False)

    def move_xyz(self, dx_m: float, dy_m: float, dz_m: float, guard: bool = False) -> dict:
        if max(abs(dx_m), abs(dy_m)) * 100 > STEP_LIMIT_CM or abs(dz_m) > 0.30:
            raise ValueError("step above the limit")
        if np.linalg.norm([dx_m, dy_m, dz_m]) < 2e-4:
            return dict(moved_cm=0.0, contact=False, skipped=True)
        d = np.array([dx_m, dy_m, dz_m]) + self.noise * self.rng.standard_normal(3)
        self.p = self.p + d
        return dict(moved_cm=float(np.linalg.norm(d) * 100), contact=False, skipped=False)


# ---------------------------------------------------------------------------------------------------- the camera
class ZedCamera:
    """ZED 2 left image, HD720, RGB uint8 [720, 1280, 3]. The camera stays open; close() at the end."""

    def __init__(self, flush: int = 5):
        import pyzed.sl as sl
        self.sl, self.flush = sl, int(flush)
        self.cam = sl.Camera()
        init = sl.InitParameters()
        init.camera_resolution = sl.RESOLUTION.HD720
        init.camera_fps = 30
        init.depth_mode = sl.DEPTH_MODE.NONE
        # Connect the ZED cable DIRECTLY to a laptop USB port. Through a USB hub or adapter, about half of the
        # frames were corrupted (blocks of older frames, shifted sideways). Found on 7 Dec 2026.
        # The same rectification in every session: use the factory calibration only (no self-calibration at open).
        init.camera_disable_self_calib = True
        err = self.cam.open(init)
        if err == sl.ERROR_CODE.POTENTIAL_CALIBRATION_ISSUE:   # a warning: the camera is open
            print("ZED warning at open: POTENTIAL CALIBRATION ISSUE (factory calibration is used)")
        elif err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f"ZED open failed: {err}")
        self.mat, self.rt = sl.Mat(), sl.RuntimeParameters()
        info = self.cam.get_camera_information()
        self.serial = int(getattr(info, "serial_number", 0))

    def grab(self) -> np.ndarray:
        sl = self.sl
        for _ in range(self.flush):                      # drop buffered frames: the image is from after the move
            self.cam.grab(self.rt)
        if self.cam.grab(self.rt) != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError("ZED grab failed")
        self.cam.retrieve_image(self.mat, sl.VIEW.LEFT)
        bgra = self.mat.get_data()
        rgb = np.ascontiguousarray(bgra[:, :, [2, 1, 0]])
        if rgb.shape != (HEIGHT, WIDTH, 3):
            raise RuntimeError(f"ZED image {rgb.shape}, expected {(HEIGHT, WIDTH, 3)}")
        return rgb

    def close(self):
        self.cam.close()


class MockCamera:
    """Stand-in: a grey image with a square at a place that follows the mock arm (for format tests only)."""

    serial = 0

    def __init__(self, arm: MockArm | None = None):
        self.arm = arm

    def grab(self) -> np.ndarray:
        img = np.full((HEIGHT, WIDTH, 3), 90, np.uint8)
        if self.arm is not None:
            u = int(WIDTH / 2 + 2000 * self.arm.p[1])
            v = int(HEIGHT / 2 + 2000 * (self.arm.p[0] - 0.45))
            img[max(0, v - 20):max(0, v + 20), max(0, u - 20):max(0, u + 20)] = 230
        return img

    def close(self):
        pass


def save_png(img: np.ndarray, path: Path) -> None:
    try:
        from PIL import Image
        Image.fromarray(img).save(path)
    except ImportError:
        import cv2
        cv2.imwrite(str(path), img[:, :, ::-1])


def make(mock: bool, speed: float, seed: int = 0):
    if mock:
        arm = MockArm(seed=seed)
        return arm, MockCamera(arm)
    return RealArm(speed_cm_s=speed), None


def open_camera(mock_cam):
    return mock_cam if mock_cam is not None else ZedCamera()


def append_jsonl(path: Path, row: dict) -> None:
    with open(path, "a", encoding="utf-8") as f:
        f.write(json.dumps(row) + "\n")
        f.flush()
        os.fsync(f.fileno())


def read_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    with open(path, encoding="utf-8") as f:
        return [json.loads(x) for x in f if x.strip()]


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)
    sys.stdout.flush()
