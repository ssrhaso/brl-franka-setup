"""The LoH arm on the robot (E2): the `loh` library with the V-JEPA 2-AC sensor, as in the RoboCasa glue.

Model of this file: class `LoH` of loh_ref/method.py (the glue of the paper's RoboCasa test), with the answers to
the open points in loh/README_ROBOT.md ("Proposed answers"):

  1. Glue. loh.Library(loh.Prior(s2), clip=False). Before each plan: read the last move, write gate, add the
     reading, lib.decide(data, start=seg0), plan through (M, b, d). At the end of an episode: lib.end_episode.
  2. Block. One move of the arm is one block. cmd = the command (x, y) repeated 5 times, prev = the previous
     command repeated 5 times (zeros at the start of an episode), eff = 5 x the reading (x, y) / g,
     cov = B C B^T / g^2 with C the Laplace covariance in box units and B = diag(5 x 0.05).
  3. Scale. Actions in metres. Box units = the action / 0.05 m. s2 from E0-A (not Prior.for_actions).
  4. Sensor. VJepaAC.invert and VJepaAC.step_error with the E0-A settings (x, y, z free; rotation and gripper fixed
     at the applied action; history 1; Adam 40 steps, lr 0.004; clamp 0.075 m; 9 starts; L1 error). Write gate:
     err_a < theta, or err_a < 3 theta and err_a < 0.25 err_c. Covariance: as cov_v of loh_ref/sensor.py on the
     squared-error residual over x, y and z, s_z = theta_sq / D, D = 256 x 1408; the (x, y) block is kept.
     The covariance runs in fp32 (8 Dec check: bf16 loses the 0.5 mm differences).
  5. Clip. No clip in the fits. In planning each mapped x and y value is clipped at 0.05 m (vjepa_planner.map_actions).
  6. Gain. One scalar gain g (the frame angle of the model stays in the readings).
  7. Memory. One load of the weights: the sensor uses the planner's predictor and the planner's tokens.

The last move of an episode has no next plan, so it is never read (as in RoboCasa).

calib: dict(theta, theta_sq, gain, s2) from calib/e0a.json (the E0-A analysis). MockSensor replaces the V-JEPA sensor
for --mock runs (it reads the true move from the poses, with noise).
"""
from __future__ import annotations

import math
import pickle
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))     # the loh package of this repository
import loh                                                             # noqa: E402

BLOCK = 5
BOX = 0.05                       # m: the planner box of each xyz value (box units = action / BOX)
TURNS = (0.0, 45.0, -45.0, 90.0, -90.0, 180.0)
FD_STEP = 1e-2                   # central differences in box units (loh_ref/sensor.py)
INV = dict(iters=40, lr=0.004, bound=0.075)      # the E0-A inversion (loh/README_ROBOT.md)


def starts_xyz(cmd_xy) -> list:
    """The 9 starts [1, 3] (m): the command (x, y) turned by 0, +-45, +-90, 180 degrees, mirrored in x, mirrored and
    turned by 180 degrees, and zero. z starts at 0."""
    x, y = float(cmd_xy[0]), float(cmd_xy[1])
    out = []
    for t in TURNS:
        c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
        out.append((c * x - s * y, s * x + c * y))
    out += [(-x, y), (x, -y), (0.0, 0.0)]
    return [np.array([[a, b, 0.0]], np.float32) for a, b in out]


class VJepaSensor:
    """Reads one executed move with the frozen V-JEPA 2-AC predictor of the planner (no second load)."""

    def __init__(self, planner, theta: float, theta_sq: float):
        import torch
        from vjepa_adapter import VJepaAC, TOKENS, DIM
        ac = VJepaAC.__new__(VJepaAC)                        # proposal 7: share the planner's weights
        ac.torch, ac.device, ac.amp, ac.predictor = torch, torch.device(planner.dev), torch.bfloat16, planner.predictor
        # As VJepaAC (and the E0-A analysis): the weights take no gradient. Without this, each inversion also computes
        # and keeps a gradient for all 305M predictor weights (about 1.2 GB more GPU memory, and slower). The
        # readings do not change: the gradient on the action is the same.
        planner.predictor.requires_grad_(False)
        self.ac, self.torch = ac, torch
        self.theta, self.s_z = float(theta), float(theta_sq) / (TOKENS * DIM)

    def read(self, z0, state0, action_applied, z1) -> dict:
        """z0, z1: tokens [1, 1, 256, 1408] before and after the move; state0 [7]: the state before; action_applied [7]:
        the command x, y, z with the applied rotation and gripper. Returns the reading (x, y, z in m), err_a, err_c,
        the covariance of (x, y) in box units, and the start index."""
        torch, ac = self.torch, self.ac
        z = z0.reshape(1, 256, -1).float()
        zn = z1.reshape(1, 256, -1).float()
        st = ac.tensor(np.asarray(state0, np.float64)[None])
        base = np.asarray(action_applied, np.float64)[None]
        starts = starts_xyz(base[0, :2])
        a_best, err_a = ac.invert(z, st, zn, base, starts, **INV)
        err_c = float(ac.step_error(z, ac.tensor(base), st, zn)[0])
        C = self.cov_box(z, st, zn, a_best[0])
        return dict(xyz=a_best[0, :3].astype(np.float64), err_a=float(err_a[0]), err_c=err_c, cov_box=C[:2, :2])

    def cov_box(self, z, st, zn, a_best) -> np.ndarray:
        """Cov(v) [3, 3] of the free x, y, z in box units: Laplace on the squared-error residual (cov_v of
        loh_ref/sensor.py), central differences with step 0.01 in box units."""
        torch, ac = self.torch, self.ac
        v = a_best[:3] / BOX
        rows = []
        for sign in (+1.0, -1.0):
            for i in range(3):
                vv = v.copy()
                vv[i] += sign * FD_STEP
                a = np.r_[vv * BOX, a_best[3:]]
                rows.append(a)
        acts = ac.tensor(np.asarray(rows))
        # fp32, not bf16: a step of 0.01 box units is 0.5 mm, and under bf16 autocast its effect is lost in rounding.
        # Check on 12 E0-A moves (8 Dec, LOG.md): with bf16, tr C was 6-17 times too small and the axis ratio 1.4-2.7
        # (fp32: 6-27). The inversion itself stays in bf16, as in the E0-A analysis.
        ac.amp = None
        try:
            with torch.no_grad():
                p = ac.predict(z.repeat(6, 1, 1)[:, None], acts[:, None], st.repeat(6, 1)[:, None])[:, 0]
                r = ((p - zn).flatten(1) / math.sqrt(zn[0].numel())).double()
        finally:
            ac.amp = torch.bfloat16
        J = (r[:3] - r[3:]) / (2 * FD_STEP)                          # [3, D]
        H = (J @ J.T).cpu().numpy() + self.s_z * np.eye(3)
        return self.s_z * np.linalg.inv(H)


class MockSensor:
    """--mock: reads the true move of the (mock) arm from the poses, with noise. No model."""

    def __init__(self, theta: float = 1.0, noise: float = 0.002, seed: int = 0):
        self.theta, self.noise, self.rng = float(theta), float(noise), np.random.default_rng(seed)

    def read(self, z0, state0, action_applied, z1) -> dict:
        true = np.asarray(z1, np.float64)[:3] - np.asarray(z0, np.float64)[:3]   # mock tokens are the positions
        xyz = true + self.noise * self.rng.standard_normal(3)
        return dict(xyz=xyz, err_a=0.1 * self.theta, err_c=5.0 * self.theta,
                    cov_box=np.eye(2) * (self.noise / BOX) ** 2)


class RobotLoH:
    """One object for all episodes of a run: the library persists (save and load between sessions)."""

    def __init__(self, sensor, calib: dict):
        self.sensor = sensor
        self.theta, self.gain, self.s2 = float(calib["theta"]), float(calib["gain"]), float(calib["s2"])
        self.lib = loh.Library(loh.Prior(self.s2), clip=False)
        self.episodes = 0
        self.n_written = self.n_rejected = 0
        self._reset()

    def _reset(self):
        self.data = dict(cmd=[], prev=[], eff=[], cov=[])
        self.cuts, self.seg0 = [], 0
        self.pending = None
        self.prev_xy = np.zeros(2)
        self.choice = None
        self.log = []

    # ------------------------------------------------------------------------------------------------ episodes
    def start_episode(self):
        self._reset()
        self.lib.start_episode()
        return self.select()

    def after_move(self, z0, state0, command_xyz, action_applied):
        """Keep the move for the sensor. It is read before the next plan, with the tokens of that plan."""
        self.pending = (z0, np.asarray(state0, np.float64), np.asarray(command_xyz, np.float64)[:3],
                        np.asarray(action_applied, np.float64), self.prev_xy.copy())
        self.prev_xy = np.asarray(command_xyz, np.float64)[:2].copy()

    def before_plan(self, z1):
        """Read the last move (z1: the tokens of this plan), then choose the map. Returns (M, b, d)."""
        if self.pending is not None:
            self.read(*self.pending, z1)
            self.pending = None
        return self.select()

    def end_episode(self) -> dict:
        out = self.lib.end_episode(self.arrays(), self.episodes, self.cuts)
        self.episodes += 1
        return dict(lib_end=_plain(out), n_entries=len(self.lib.entries), n_written=self.n_written,
                    n_rejected=self.n_rejected, cuts=list(self.cuts))

    # ------------------------------------------------------------------------------------------------ readings
    def read(self, z0, state0, cmd, applied, prev_xy, z1):
        r = self.sensor.read(z0, state0, applied, z1)
        thr = self.theta
        ok = r["err_a"] < thr or (r["err_a"] < 3.0 * thr and r["err_a"] < 0.25 * r["err_c"])
        eff = BLOCK * r["xyz"][:2] / self.gain
        row = dict(err_a=r["err_a"], err_c=r["err_c"], written=bool(ok), reading=r["xyz"].tolist(),
                   eff=eff.tolist(), cmd=cmd[:2].tolist())
        self.log.append(row)
        if not ok:
            self.n_rejected += 1
            return row
        B = np.diag([BLOCK * BOX, BLOCK * BOX])
        self.data["cmd"].append(np.repeat(cmd[None, :2], BLOCK, 0))
        self.data["prev"].append(np.repeat(prev_xy[None, :2], BLOCK, 0))
        self.data["eff"].append(eff)
        self.data["cov"].append(B @ r["cov_box"] @ B.T / self.gain ** 2)
        self.n_written += 1
        return row

    def arrays(self) -> dict | None:
        return {k: np.asarray(v, np.float64) for k, v in self.data.items()} if self.data["eff"] else None

    def select(self):
        res = self.lib.decide(self.arrays(), start=self.seg0)
        if res.get("change"):
            self.cuts.append(int(res["cut"]))
            self.seg0 = int(res["cut"])
        M, b, d = np.asarray(res["M"], np.float64).reshape(2, 2), np.asarray(res["b"], np.float64).reshape(2), int(res["d"])
        src = res["best"][0]
        self.choice = dict(src=str(src), cls=res["best"][1], d=d, n=int(res.get("n", 0)), change=bool(res.get("change")),
                           p=round(float(res["post"].get(src, 0.0)), 3), M=np.round(M, 3).tolist(),
                           b=np.round(b, 4).tolist(), angle_gain=[round(x, 2) if isinstance(x, float) else x
                                                                   for x in loh.maps.angle_gain(M)])
        return M, b, d

    # ------------------------------------------------------------------------------------------------ persistence
    def save(self, path):
        with open(path, "wb") as f:
            pickle.dump(dict(library=self.lib, episodes=self.episodes, theta=self.theta, gain=self.gain, s2=self.s2), f)

    def load(self, path):
        with open(path, "rb") as f:
            st = pickle.load(f)
        if (st["theta"], st["gain"], st["s2"]) != (self.theta, self.gain, self.s2):
            raise ValueError("the saved library was made with other calibration values")
        self.lib, self.episodes = st["library"], st["episodes"]


def _plain(x):
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, np.ndarray):
        return x.tolist()
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.floating,)):
        return float(x)
    if isinstance(x, np.bool_):
        return bool(x)
    return x
