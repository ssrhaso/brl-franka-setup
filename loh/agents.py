"""Agents: the frozen planner, Library of Hands (LoH) and the true-hand oracle.

Every agent plans with the same frozen world model and the same CEM (loh.planning). They differ only in the actions
that the model receives for a candidate plan:

    Frozen     the commands as they are
    LoH        the commands through the map of the hand that the library chose (delay, then M, then b / 5 per step)
    TrueHand   the commands through the true hand of the episode (privileged: an upper bound)

Where the actuator clips (clip=True), the model receives the clipped actions, as the robot does.
"""
from __future__ import annotations

import numpy as np
import torch

from .hands import Hand
from .library import Constants, Library
from .maps import BLOCK, Prior
from .sensor import Sensor, to_norm, to_raw

HISTORY = 3                      # the predicted latents that the rollout keeps as the history of the predictor


class Frozen:
    """The frozen planner. model: action_encoder and predict as LeWM; mean, std [r]: the raw action statistics of the
    model's normaliser; threshold: the surprise threshold theta of the task."""
    privileged = False

    def __init__(self, model, mean, std, threshold: float, clip: bool = False, device="cpu"):
        self.model, self.threshold, self.clip, self.device = model, float(threshold), bool(clip), device
        self.mean_np, self.std_np = np.asarray(mean, np.float64), np.asarray(std, np.float64)
        self.mean = torch.as_tensor(np.asarray(mean, np.float32), device=device)
        self.std = torch.as_tensor(np.asarray(std, np.float32), device=device)
        self.adim = BLOCK * self.mean_np.shape[-1]

    # the episode hooks of loh.planning.run_episode
    def start_episode(self):
        pass

    def before_plan(self, z, goal, ctx: dict):
        pass

    def observe(self, z, c, z_next, success: bool):
        pass

    def end_episode(self, success: bool):
        pass

    # the model inside the planner
    def applied(self, raw, ctx: dict):
        """The actions that the robot is believed to apply for the raw candidate blocks raw [S, n, 5, r]."""
        return raw

    def rollout(self, z0, cand, ctx: dict):
        """The predicted latent [S, D] after the last block of each candidate plan cand [S, n, A] (normalised)."""
        S, n = cand.shape[:2]
        applied = self.applied(to_raw(cand, self.mean, self.std), ctx)
        embs, aembs = [z0[None].expand(S, -1)], []
        for k in range(n):
            a = applied[:, k]
            if self.clip:
                a = a.clamp(-1.0, 1.0)
            aembs.append(self.model.action_encoder(to_norm(a, self.mean, self.std)[:, None])[:, 0])
            lo = max(0, len(embs) - HISTORY)
            embs.append(self.model.predict(torch.stack(embs[lo:], 1), torch.stack(aembs[lo:], 1))[:, -1])
        return embs[-1]

    def cost(self, z0, cand, goal, ctx: dict):
        return ((self.rollout(z0, cand, ctx) - goal[None]) ** 2).sum(-1)

    def one_step_error(self, z, c, z_next, ctx: dict) -> float:
        """The agent's own one-block prediction error of an executed block (the surprise rule)."""
        with torch.no_grad():
            return float((self.rollout(z, c[None, None], ctx)[0] - z_next).square().sum())


class TrueHand(Frozen):
    """The oracle: it plans through the true hand of the episode (ctx: hand parameters and latency buffer)."""
    privileged = True

    def applied(self, raw, ctx: dict):
        S, n, _, r = raw.shape
        seq = Hand(ctx["hand"]).map_sequence(raw.reshape(S, n * BLOCK, r), past=ctx["past"])
        return seq.reshape(S, n, BLOCK, r).to(raw.dtype)


class LoH(Frozen):
    """Library of Hands. Before each plan it reads the new blocks with the frozen model (loh.sensor), asks the
    library which hand explains them (loh.library), and plans through the map of that hand. At the end of an
    episode the library learns from the episode.

    gain: the calibrated gain g of the sensor. memory ("library", "one", "none") and floor (0: no floor) give the
    ablations of the paper."""

    def __init__(self, model, mean, std, threshold: float, clip: bool = False, device="cpu", gain: float = 1.0,
                 memory: str = "library", floor: float = 0.2):
        super().__init__(model, mean, std, threshold, clip, device)
        self.sensor = Sensor(model, self.mean, self.std, threshold, clip, gain)
        self.library = Library(Prior.for_actions(self.mean_np, self.std_np), clip, memory, Constants(floor=floor))
        self.episodes = 0
        self._reset()

    def _reset(self):
        self.readings = dict(cmd=[], prev=[], eff=[], cov=[])
        self.queue = []                          # executed blocks that the sensor has not read yet
        self.prev = torch.zeros(BLOCK, 2, dtype=torch.float32, device=self.device)     # the last executed block
        self.cuts, self.seg0 = [], 0             # the switches found inside this episode
        self.choice = None                       # the last result of Library.decide

    def start_episode(self):
        self._reset()
        self.episodes += 1
        self.library.start_episode()
        self._choose()

    def before_plan(self, z, goal, ctx: dict):
        self._read()
        self._choose()

    def observe(self, z, c, z_next, success: bool):
        if not success:
            self.queue.append((z.detach(), c.detach(), z_next.detach(), self.prev.clone()))
        self.prev = to_raw(c, self.mean, self.std).reshape(BLOCK, -1)[:, :2].to(self.prev.dtype).clone()

    def end_episode(self, success: bool):
        self._read()
        self.library.end_episode(self._data(), self.episodes - 1, self.cuts)

    def _data(self) -> dict | None:
        return {k: np.asarray(v) for k, v in self.readings.items()} if self.readings["eff"] else None

    def _read(self):
        """Read the queued blocks and keep the readings that the sensor can explain."""
        if not self.queue:
            return
        z, c, zn = (torch.stack(x) for x in list(zip(*self.queue))[:3])
        prevs = [q[3] for q in self.queue]
        self.queue = []
        eff, cov, ok = self.sensor.read(z, c, zn)
        cmd = to_raw(c.cpu().numpy().astype(np.float64), self.mean_np, self.std_np)[..., :2]
        for i in np.flatnonzero(ok):
            self.readings["cmd"].append(cmd[i])
            self.readings["prev"].append(prevs[i].cpu().numpy().astype(np.float64))
            self.readings["eff"].append(eff[i])
            self.readings["cov"].append(cov[i])

    def _choose(self):
        """The map of the hand to plan with."""
        res = self.library.decide(self._data(), start=self.seg0)
        if res["change"]:
            self.cuts.append(int(res["cut"]))
            self.seg0 = int(res["cut"])
        self.choice = res
        self.M = torch.as_tensor(np.asarray(res["M"], np.float64), dtype=torch.float32, device=self.device)
        self.b = torch.as_tensor(np.asarray(res["b"], np.float64), dtype=torch.float32, device=self.device)
        self.d = int(res["d"])

    def applied(self, raw, ctx: dict):
        """Each block through the chosen hand: the delay window over the previous block, then M, then b / 5."""
        prev = self.prev.to(raw.dtype)[None].expand(raw.shape[0], -1, -1)
        out = []
        for k in range(raw.shape[1]):
            v = raw[:, k]
            if self.d:
                v = torch.cat([prev, v], 1)[:, BLOCK - self.d: 2 * BLOCK - self.d]
            out.append(v @ self.M.T + self.b / BLOCK)
            prev = raw[:, k]
        return torch.stack(out, 1)
