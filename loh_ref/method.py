"""The arms of Part 2: how the jepa-wms agent plans and what it learns.

patch.py wraps GC_Agent.set_goal (an episode starts) and GC_Agent.plan (one block). The controller of the arm
(LOH_ARM) does the rest:

  frozen   the released planner, unchanged (the hand of the episode acts in the env)
  oracle   the planner with the true hand of the episode (map and delay) in its rollout: the upper reference
  calib    the frozen planner on hand N; the sensor reads every block. Writes calib.json: threshold (95th percentile
           of the error of the command), sensor gain, angle and R^2 (inverted against executed block sums), s2 (mean
           squared norm of the block sum of the commands: the prior scale of the map fits)
  loh      the method of the paper (library_floor): sensor, write gate, Laplace reliability, Bayesian selection over
           5 map classes x 6 delays, a library with a sticky prior, the change test inside an episode, the gain floor
  onemem   loh that keeps only the entry of the last episode (the library ablation of the paper)
  nomem    loh with the library emptied after each episode (identification from zero in each episode)
  probe    calib with commands of fixed sizes in random directions instead of the planner's (x, y): the gain against
           the size of the command (class Probe)
  oracle_frame  the true hand composed with the calibrated frame of the camera (LOH_CAMCALIB at the yaw of the
           episode; yaw 0 without a camera move): the model sees rot(turn) M c. A ceiling that also knows the
           model's own frame error (method design 117; review R4, W4).
  camcalib the planner told the frame of the current camera (camera runs): its rollout turns each command by the
           angle of the calibration map of that camera yaw (LOH_CAMCALIB: {"turn": {"+40": degrees, ...}}). The gain is
           left out, as the sensor of loh divides it out. The reference that knows the camera.

Block model (as in the paper): one model action is repeated for 5 env steps (repeat_actskip). The written transition
of a block is cmd [5, 2] (the raw (x, y) command of each step), prev [5, 2] (the block before; zeros at the start),
eff [2] (5 x the inverted (x, y) / sensor gain) and cov [2, 2] (Laplace, raw block-sum units / gain^2). In planning,
each candidate action becomes the block mean of what the hand would apply on (x, y):
((5 - d) clip(M c + b / 5) + d clip(M c_prev + b / 5)) / 5, with the clip at the controller limit ACT_BOUND.
The last block of an episode has no next plan, so the sensor never reads it. All other blocks are complete:
jepa-wms runs every block to its end (done_at_succ false), so the sensor also reads the blocks after a success.
(memwm skipped the block of a success, because its episodes stopped inside that block.)
"""
from __future__ import annotations

import atexit
import json
import math
import os
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import torch

from . import camera
from .hands import ACT_BOUND, _rot
from .sensor import Sensor
from .state import STATE, VENDOR

BLOCK = 5


def _vendor():
    if VENDOR not in sys.path:
        sys.path.insert(0, VENDOR)


def _jsonable(x):
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if torch.is_tensor(x):
        x = x.detach().cpu().numpy()
    if isinstance(x, np.ndarray):
        return _jsonable(x.tolist())
    if isinstance(x, np.bool_):
        return bool(x)
    if isinstance(x, np.integer):
        return int(x)
    if isinstance(x, np.floating):
        return float(x)
    return x


def _cfg(cfg, path: str, default):
    cur = cfg
    for k in path.split("."):
        try:
            cur = cur[k]
        except Exception:
            cur = getattr(cur, k, None)
        if cur is None:
            return default
    return cur


def angle_gain(G) -> tuple[float, float]:
    """(angle in degrees, gain) of the rotation-and-gain part of a 2 x 2 map (memwm.v2.bayes_map.map_angle_gain)."""
    p, q = 0.5 * (G[0, 0] + G[1, 1]), 0.5 * (G[1, 0] - G[0, 1])
    return math.degrees(math.atan2(q, p)), math.hypot(p, q)


class Controller:
    arm = "frozen"

    def __init__(self, agent):
        self.agent = agent
        d = os.environ.get("LOH_LOG_DIR")
        self.log_dir = Path(d) if d else None
        self.map = None                  # (M [2, 2], b [2], d) in the planner's rollout, or None (the model as it is)
        self.ready = False
        self.pending = None              # (z, command, previous command) of the block in execution
        self.ep_log = None
        self.cur: dict = {}
        self.done = False
        atexit.register(self.finish)

    # ------------------------------------------------------------------------------------------------- set-up
    def setup(self, agent):
        """Read the planner's units and put the map into the planner's rollout (planner.unroll)."""
        dev = torch.device(getattr(agent, "device", "cpu"))
        A = int(agent.model.action_dim)
        zeros, ones = torch.zeros(1, A), torch.ones(1, A)
        pre = agent.preprocessor
        mean = pre.denormalize_actions(zeros) if pre is not None else zeros
        std = pre.denormalize_actions(ones) - mean if pre is not None else ones
        self.device = dev
        self.a_mean, self.a_std = mean[0].float().to(dev), std[0].float().to(dev)
        box = torch.ones(A)
        norms, dims = _cfg(agent.cfg, "planner.max_norms", None), _cfg(agent.cfg, "planner.max_norm_dims", None)
        if norms is not None and dims is not None:
            for n, ds in zip(norms, dims):
                for i in ds:
                    box[int(i)] = float(n)
        self.box = box.to(dev)
        self.alpha = float(_cfg(agent.cfg, "planner.planning_objective.alpha", 0.0) or 0.0)
        self.unroll = agent.planner.unroll

        def unroll(z_init, act_suffix=None, *args, **kwargs):
            if self.map is not None and act_suffix is not None:
                act_suffix = self.map_actions(act_suffix)
            return self.unroll(z_init, act_suffix, *args, **kwargs)

        agent.planner.unroll = unroll
        self.prev_xy = torch.zeros(2, device=dev)
        self.ready = True

    def set_map(self, M, b, d: int):
        M, b = np.asarray(M, np.float64).reshape(2, 2), np.asarray(b, np.float64).reshape(2)
        if int(d) == 0 and np.array_equal(M, np.eye(2)) and not b.any():
            self.map = None                                       # the identity: the planner as it is
        else:
            self.map = (torch.as_tensor(M, dtype=torch.float32, device=self.device),
                        torch.as_tensor(b, dtype=torch.float32, device=self.device), int(d))

    def map_actions(self, acts):
        """Model actions [T, B, A] -> the block means of what the hand (M, b, d) applies (module docstring)."""
        M, b, d = self.map
        raw = acts * self.a_std + self.a_mean
        c = raw[..., :2]
        M, b = M.to(c.dtype), b.to(c.dtype)
        cur = (c @ M.T + b / BLOCK).clamp(-ACT_BOUND, ACT_BOUND)
        if d:
            prev = torch.cat([self.prev_xy.to(c.dtype).expand(1, *c.shape[1:-1], 2), c[:-1]], 0)
            old = (prev @ M.T + b / BLOCK).clamp(-ACT_BOUND, ACT_BOUND)
            cur = ((BLOCK - d) * cur + d * old) / BLOCK
        return (torch.cat([cur, raw[..., 2:]], -1) - self.a_mean) / self.a_std

    # ------------------------------------------------------------------------------------------------- episodes
    def begin_episode(self):
        if not self.ready:
            self.setup(self.agent)
        if self.ep_log is not None:
            self.end_episode()
        hand = STATE.begin_episode()
        self.ep_log = dict(arm=self.arm, episode=STATE.episode, hand=hand.name, t0=time.time(), plans=[])
        self.prev_xy = torch.zeros(2, device=self.device)
        self.pending = None
        self.start_episode()

    def plan(self, plan_fn, agent, z, steps_left=None):
        if self.ep_log is None:                                   # no set_goal: leave the planner alone
            return plan_fn(agent, z, steps_left)
        if self.pending is not None:                              # every complete block is read (module docstring)
            self.observe(*self.pending, z)
            self.pending = None
        self.before_plan()
        a = plan_fn(agent, z, steps_left)
        a0 = a[0].detach().to(self.device).float()
        self.pending = (z, a0, self.prev_xy.clone())
        self.prev_xy = (a0 * self.a_std + self.a_mean)[:2]
        if self.cur:
            self.ep_log["plans"].append(dict(self.cur))
        return a

    def end_episode(self):
        self.learn()
        log = self.ep_log
        log["seconds"] = round(time.time() - log.pop("t0"), 1)
        self.write("agent.jsonl", log)
        self.ep_log = None

    def finish(self):
        if self.done:
            return
        self.done = True
        try:
            if self.ep_log is not None:
                self.end_episode()
            self.final()
        except Exception:                                          # never hide the run's own exit code
            traceback.print_exc()

    def write(self, name: str, obj, mode: str = "a"):
        if self.log_dir is None:
            return
        self.log_dir.mkdir(parents=True, exist_ok=True)
        with open(self.log_dir / name, mode) as f:
            f.write(json.dumps(_jsonable(obj)) + ("\n" if mode == "a" else ""))

    # hooks of the arms
    def start_episode(self):
        pass

    def observe(self, z0, a0, prev0, z1):
        pass

    def before_plan(self):
        pass

    def learn(self):
        pass

    def final(self):
        pass


class Oracle(Controller):
    arm = "oracle"

    def start_episode(self):
        self.set_map(STATE.hand.M, np.zeros(2), STATE.hand.delay)
        self.cur = dict(M=np.round(STATE.hand.M, 3).tolist(), d=STATE.hand.delay)


class CamCalib(Controller):
    arm = "camcalib"

    def setup(self, agent):
        super().setup(agent)
        path = os.environ.get("LOH_CAMCALIB")
        if not path or not Path(path).exists():
            raise FileNotFoundError(f"LOH_CAMCALIB={path}: write it with scripts/summarise_camera.py --write-camcalib")
        self.turn = {k: float(v) for k, v in json.loads(Path(path).read_text())["turn"].items()}

    def start_episode(self):
        yaw = camera.yaw_of_episode(STATE.episode)
        if camera.tag(yaw) not in self.turn:
            raise KeyError(f"no calibration turn for camera yaw {camera.tag(yaw)} in LOH_CAMCALIB")
        turn = self.turn[camera.tag(yaw)]
        self.set_map(_rot(turn), np.zeros(2), 0)
        self.cur = dict(yaw=yaw, turn=turn)


class OracleFrame(Controller):
    arm = "oracle_frame"

    def setup(self, agent):
        super().setup(agent)
        path = os.environ.get("LOH_CAMCALIB")
        if not path or not Path(path).exists():
            raise FileNotFoundError(f"LOH_CAMCALIB={path}: the oracle_frame arm needs the calibrated turns")
        self.turn = {k: float(v) for k, v in json.loads(Path(path).read_text())["turn"].items()}

    def start_episode(self):
        yaw = camera.yaw_of_episode(STATE.episode)
        if camera.tag(yaw) not in self.turn:
            raise KeyError(f"no calibration turn for camera yaw {camera.tag(yaw)} in LOH_CAMCALIB")
        turn = self.turn[camera.tag(yaw)]
        M = _rot(turn) @ STATE.hand.M                 # the hand acts first; the model reads in its own frame
        self.set_map(M, np.zeros(2), STATE.hand.delay)
        self.cur = dict(M=np.round(M, 3).tolist(), d=STATE.hand.delay, yaw=yaw, turn=turn)


class SensorArm(Controller):
    """An arm that reads each executed block with the sensor."""

    def setup(self, agent):
        super().setup(agent)
        if int(getattr(agent.model, "action_skip", BLOCK)) != BLOCK or not _cfg(agent.cfg, "planner.repeat_actskip", False) \
                or int(_cfg(agent.cfg, "planner.num_act_stepped", 1)) != 1:
            raise ValueError("the sensor needs one model action per block of 5 env steps (action_skip 5, "
                             "repeat_actskip true, num_act_stepped 1), as in the released RoboCasa configs")
        self.sensor = Sensor(self.unroll, self.a_mean, self.a_std, self.box, self.alpha)
        self.queue = []

    def observe(self, z0, a0, prev0, z1):
        self.queue.append((z0, a0, prev0, z1))

    def before_plan(self):
        for z0, a0, prev0, z1 in self.queue:
            self.reading(self.sensor.invert(z0, a0, z1), z0, a0, prev0)
        self.queue = []

    def reading(self, r: dict, z0, a0, prev0):
        raise NotImplementedError


class Calib(SensorArm):
    arm = "calib"

    def setup(self, agent):
        super().setup(agent)
        self.rows = []

    def start_episode(self):
        if STATE.hand.name != "N":
            raise ValueError("the calib arm runs on hand N only")

    def reading(self, r, z0, a0, prev0):
        S = (BLOCK * r["raw"][:2]).cpu().numpy()
        P = (BLOCK * self.sensor.raw(a0)[:2]).cpu().numpy()
        row = dict(S=S, P=P, err_a=r["err_a"], err_c=r["err_c"], start=r["start"])
        self.rows.append(row)
        self.ep_log.setdefault("blocks", []).append(row)

    def learn(self):
        self.write_calib()

    def final(self):
        self.write_calib()

    def write_calib(self):
        if len(self.rows) < 4:
            return
        S = np.array([r["S"] for r in self.rows], np.float64)
        P = np.array([r["P"] for r in self.rows], np.float64)
        G = np.linalg.lstsq(P, S, rcond=None)[0].T                  # S ~= P G^T (memwm.library.sensor_cal.fit_gain)
        r2 = 1.0 - float(((S - P @ G.T) ** 2).sum() / ((S - S.mean(0)) ** 2).sum())
        ang, gain = angle_gain(G)
        err_a = np.array([r["err_a"] for r in self.rows])
        err_c = np.array([r["err_c"] for r in self.rows])
        self.write("calib.json", dict(
            threshold=float(np.percentile(err_c, 95)), gain=gain, angle=ang, G=G, r2=r2,
            s2=float(np.mean((P ** 2).sum(1))), n_blocks=len(self.rows), err_a_median=float(np.median(err_a)),
            err_c_median=float(np.median(err_c)), alpha=self.alpha, box=self.box,
            time=time.strftime("%Y-%m-%d %H:%M:%S")), mode="w")


class Probe(Calib):
    """The gain probe (design note of 24 Oct, section 13): the calib arm, but each executed block is a command of a
    fixed size (LOH_PROBE_SIZES, fractions of the planner box, in turn) in a random (x, y) direction, with no z or
    rotation command; the gripper command stays the planner's. The planner still runs, so the scene and the episode
    are those of a normal run. Each calibration row also records its size."""
    arm = "probe"

    def setup(self, agent):
        super().setup(agent)
        self.sizes = [float(x) for x in os.environ.get("LOH_PROBE_SIZES", "0.1,0.2,0.4,0.7,1.0").split(",")]
        self.rng = np.random.default_rng(int(os.environ.get("LOH_PROBE_SEED", "0")))
        self.k, self.size_q = 0, []

    def start_episode(self):
        super().start_episode()
        self.size_q = []                         # the last block of an episode is never read

    def plan(self, plan_fn, agent, z, steps_left=None):
        if self.ep_log is None:
            return plan_fn(agent, z, steps_left)

        def probe_fn(agent_, z_, steps_left_=None):
            a = plan_fn(agent_, z_, steps_left_).clone()
            size = self.sizes[self.k % len(self.sizes)]
            phi = float(self.rng.uniform(0.0, 2.0 * math.pi))
            self.k += 1
            v = torch.tensor([size * math.cos(phi), size * math.sin(phi)], dtype=a.dtype, device=a.device)
            a[0, :2] = v * self.box[:2].to(device=a.device, dtype=a.dtype)          # box units -> model units
            a[0, 2:6] = ((-self.a_mean[2:6]) / self.a_std[2:6]).to(device=a.device, dtype=a.dtype)    # raw 0: no z, no turn
            self.size_q.append(size)
            self.cur = dict(size=size, phi=round(phi, 4))
            return a

        return super().plan(probe_fn, agent, z, steps_left)

    def reading(self, r, z0, a0, prev0):
        super().reading(r, z0, a0, prev0)
        self.rows[-1]["size"] = self.size_q.pop(0) if self.size_q else None


class LoH(SensorArm):
    arm = "loh"

    def setup(self, agent):
        super().setup(agent)
        path = os.environ.get("LOH_CALIB")
        if not path or not Path(path).exists():
            raise FileNotFoundError(f"LOH_CALIB={path}: run the calib arm of this model and task first")
        cal = json.loads(Path(path).read_text())
        self.threshold, self.gain = float(cal["threshold"]), float(cal["gain"])
        _vendor()
        from memwm.library.admissible import AdmEgoLibrary
        from memwm.v2 import bayes_map as BM
        # library_floor of the paper on a task without an actuator clip in the fits (PushT): Library2 with the hard
        # rule (min_resp 0.5), the learned switch rates, the Laplace reliability, no re-assignment, the gain floor.
        self.lib = AdmEgoLibrary(BM.Prior(float(cal["s2"]), noise=0.01, tau_map=1.0), BM.model_list(),
                                 reliable=True, icm=False, prior_identity=0.5, min_resp=0.5, rates=True, risk=False)
        self.s_z = None
        self.n_written = self.n_rejected = 0

    def start_episode(self):
        self.data = dict(cmd=[], prev=[], eff=[], cov=[], mask=[])
        self.cuts, self.seg0 = [], 0
        self.ep_log.update(lib_start=self.lib.start_episode(STATE.episode), blocks=[])
        self.select()

    def reading(self, r, z0, a0, prev0):
        thr = self.threshold
        ok = r["err_a"] < thr or (r["err_a"] < 3.0 * thr and r["err_a"] < 0.25 * r["err_c"])
        eff = BLOCK * r["raw"][:2].cpu().numpy().astype(np.float64) / self.gain
        self.ep_log["blocks"].append(dict(err_a=r["err_a"], err_c=r["err_c"], start=r["start"], written=bool(ok),
                                          eff=np.round(eff, 4)))
        if not ok:
            self.n_rejected += 1
            return
        if self.s_z is None:
            self.s_z = thr / self.sensor.n_latent(r["tgt"])
        C = self.sensor.cov_v(z0, r["v"], r["tgt"], self.s_z)                 # box units
        B = np.diag(BLOCK * (self.box[:2] * self.a_std[:2]).cpu().numpy().astype(np.float64))
        self.data["cmd"].append(np.repeat(self.sensor.raw(a0)[:2].cpu().numpy()[None], BLOCK, 0).astype(np.float64))
        self.data["prev"].append(np.repeat(prev0.cpu().numpy()[None], BLOCK, 0).astype(np.float64))
        self.data["eff"].append(eff)
        self.data["cov"].append(B @ C[:2, :2] @ B.T / self.gain ** 2)
        self.data["mask"].append(np.ones(BLOCK))
        self.n_written += 1

    def arrays(self) -> dict:
        if not self.data["eff"]:
            return dict(cmd=np.zeros((0, BLOCK, 2)), prev=np.zeros((0, BLOCK, 2)), eff=np.zeros((0, 2)),
                        cov=np.zeros((0, 2, 2)), mask=np.zeros((0, BLOCK)))
        return {k: np.asarray(v, np.float64) for k, v in self.data.items()}

    def before_plan(self):
        super().before_plan()
        self.select()

    def select(self):
        """memwm.library.library2.Library2Grounding._select: decide (with the change test), then plan_choice."""
        from memwm.library.core import NEW, as_data, take
        new = self.arrays()
        res = self.lib.decide(new, start=self.seg0)
        if res.get("change"):
            self.cuts.append(int(res["cut"]))
            self.seg0 = int(res["cut"])
        data = as_data(new)
        choice = self.lib.plan_choice(res, take(data, int(res["start"]), len(data["eff"])))
        src, cls, d = choice["best"]
        self.set_map(choice["M"], choice["b"], int(d))
        post = res["post_sources"]
        self.cur = dict(src=str(src), cls=cls, d=int(d), n=int(res.get("n", 0)), change=bool(res.get("change")),
                        p=round(float(post.get(src, 0.0)), 3), p_new=round(float(post.get(NEW, 0.0)), 3),
                        M=np.round(np.asarray(choice["M"], np.float64), 3), b=np.round(np.asarray(choice["b"]), 4))

    def learn(self):
        out = self.lib.end_episode(self.arrays(), STATE.episode, self.cuts)
        self.prune()
        self.ep_log.update(lib_end=out, n_entries=len(self.lib.entries), n_written=self.n_written,
                           n_rejected=self.n_rejected, cuts=list(self.cuts))

    def prune(self):
        pass

    def final(self):
        self.write("library.json", self.lib.snapshot(), mode="w")


class OneMem(LoH):
    arm = "onemem"

    def prune(self):
        keep = self.lib.entry(self.lib.last) if self.lib.last is not None else None
        if keep is None:
            return
        for e in list(self.lib.entries):
            if e is not keep:
                self.lib._remove(e)


class NoMem(LoH):
    arm = "nomem"

    def prune(self):
        for e in list(self.lib.entries):
            self.lib._remove(e)


ARMS = {c.arm: c for c in (Controller, Oracle, Calib, LoH, OneMem, NoMem, CamCalib, Probe, OracleFrame)}


def controller(agent) -> Controller:
    """The controller of an agent (created at its first use, from LOH_ARM)."""
    ctl = agent.__dict__.get("_loh")
    if ctl is None:
        arm = os.environ.get("LOH_ARM", "frozen")
        if arm not in ARMS:
            raise ValueError(f"LOH_ARM={arm}: one of {sorted(ARMS)}")
        ctl = agent.__dict__["_loh"] = ARMS[arm](agent)
    return ctl
