"""The frozen V-JEPA 2-AC planner for the episode scripts (E1, later E2).

The model code is the same as in plan_check.py (tested on the arm on 7 Dec 2026): the official vjepa2 release at
commit 204698b, encoder in bf16, predictor in float32 with bf16 autocast, predictor batches of 100, the official
`cem` with the paper setting (horizon 1, top 10, momentum 0.15, each xyz value clipped to +-0.05 m).

Planner.plan(rgb, pose16, goal) returns the 7-value action of the first step: xyz (m), rotation (Euler xyz, zero
in CEM) and gripper. The state is [x, y, z, Euler xyz, gripper] in the robot base frame, as DROID.

MockPlanner has the same interface and loads no model (for --mock tests on any computer).

xy_map (E2 only, not used in E1): a 2 x 2 matrix. The CEM samples are commands; the predictor gets the command
with its x and y passed through the map (LOH.md, "Plan through the map"). None = the frozen planner.
"""
from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(os.environ.get("VJEPA_REPO", Path.home() / "vjepa/vjepa2"))
CKPT = Path(os.environ.get("VJEPA_CKPT", Path.home() / "vjepa/weights/vjepa2-ac-vitg.pt"))
CHUNK = 100                                    # predictor batch (limits GPU memory)
MEAN = np.array([0.485, 0.456, 0.406])
STD = np.array([0.229, 0.224, 0.225])
MAXNORM = 0.05                                 # each xyz value of a planned action, m (paper)


def state_of(pose16, gripper: float = 0.0, tip_offset: float = 0.0) -> np.ndarray:
    """[x, y, z, Euler xyz, gripper] from O_T_EE (column-major), as DROID cartesian_position.
    tip_offset: move the point this far (m) along the tool z axis (0 = the Desk tool point)."""
    from scipy.spatial.transform import Rotation
    t = np.asarray(pose16, np.float64).reshape(4, 4).T
    p = t[:3, 3] + tip_offset * t[:3, 2]
    eul = Rotation.from_matrix(t[:3, :3]).as_euler("xyz", degrees=False)
    return np.r_[p, eul, gripper]


def preprocess(rgb: np.ndarray):
    """ZED left image (720 x 1280 RGB) -> [3, 256, 256] float: centre crop at full height and a width of
    1.35 x height, resize to 256 x 256, ImageNet mean and std (MODELS.md, "Image in training")."""
    import torch
    from PIL import Image
    h, w, _ = rgb.shape
    cw = min(w, int(round(1.35 * h)))
    x0 = (w - cw) // 2
    img = Image.fromarray(rgb[:, x0:x0 + cw]).resize((256, 256), Image.BICUBIC)
    a = (np.asarray(img, np.float32) / 255.0 - MEAN) / STD
    return torch.from_numpy(a.transpose(2, 0, 1).astype(np.float32))


BLOCK = 5                                      # loh: one move of the arm is one block of 5 control steps


def map_actions(actions, hand, prev_xy):
    """E2 (LoH; loh_ref/method.py, Controller.map_actions): the x and y of each candidate action [B, T, 7] become the
    block mean of what the hand (M, b, d) applies: ((5 - d) clip(M c + b / 5) + d clip(M c_prev + b / 5)) / 5, each
    value clipped at the planner box (0.05 m). c_prev is the action before (prev_xy for the first one). z, rotation
    and gripper do not change."""
    import torch
    M, b, d = hand
    c = actions[..., :2].float()
    Mt = torch.as_tensor(np.asarray(M, np.float32).reshape(2, 2), device=c.device)
    bt = torch.as_tensor(np.asarray(b, np.float32).reshape(2), device=c.device)
    cur = (c @ Mt.T + bt / BLOCK).clamp(-MAXNORM, MAXNORM)
    if int(d):
        p0 = torch.as_tensor(np.asarray(prev_xy, np.float32).reshape(2), device=c.device)
        prev = torch.cat([p0.expand(c.shape[0], 1, 2), c[:, :-1]], 1)
        old = (prev @ Mt.T + bt / BLOCK).clamp(-MAXNORM, MAXNORM)
        cur = ((BLOCK - int(d)) * cur + int(d) * old) / BLOCK
    out = actions.clone()
    out[..., :2] = cur.to(actions.dtype)
    return out


class Planner:
    def __init__(self, samples: int = 800, steps: int = 10, seed: int = 0, tip_offset: float = 0.0,
                 dev: str = "cuda:0"):
        import torch
        import torch.nn.functional as F
        sys.path.insert(0, str(REPO))
        sys.path.insert(0, str(REPO / "notebooks"))
        from src.hub import backbones
        from utils.mpc_utils import cem, compute_new_pose
        self.torch, self.F, self.cem, self.compute_new_pose = torch, F, cem, compute_new_pose
        self.samples, self.steps, self.seed, self.tip_offset, self.dev = samples, steps, seed, tip_offset, dev
        self.xy_map = None
        self.hand = None              # E2 (LoH): (M [2, 2], b [2], d) of the chosen hand, or None (the model as it is)
        self.prev_xy = np.zeros(2)    # E2: the x, y of the last executed command (m), for the delay of the hand
        self.last_z = None            # the tokens of the last plan [1, 1, 256, 1408] (the sensor of LoH reuses them)
        self.last_state = None
        t0 = time.time()
        encoder, predictor = backbones._make_vjepa2_ac_model(pretrained=False)
        sd = torch.load(CKPT, map_location="cpu", weights_only=True)
        encoder.load_state_dict(backbones._clean_backbone_key(sd["encoder"]), strict=False)
        predictor.load_state_dict(backbones._clean_backbone_key(sd["predictor"]), strict=True)
        del sd
        self.encoder = encoder.to(dev, dtype=torch.bfloat16).eval()
        self.predictor = predictor.to(dev).eval()
        self.tpf = (256 // self.encoder.patch_size) ** 2
        self.load_s = time.time() - t0
        self.n_plans = 0

    def _encode(self, rgb):                                 # [720, 1280, 3] -> [1, 1, 256, 1408]
        torch, F = self.torch, self.F
        c = preprocess(rgb)[None, :, None].repeat(1, 1, 2, 1, 1).to(self.dev, dtype=torch.bfloat16)
        h = self.encoder(c)
        return F.layer_norm(h.float(), (h.size(-1),)).to(torch.bfloat16).view(1, 1, self.tpf, -1)

    def goal(self, rgb, position=None) -> dict:
        """Encode a goal image once. position (m) is kept for the record and for MockPlanner."""
        torch = self.torch
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
            z = self._encode(rgb)
        return dict(z=z, position=None if position is None else np.asarray(position, np.float64))

    def _step_predictor(self, reps, actions, poses):
        torch, F = self.torch, self.F
        if self.xy_map is not None:                        # E2: the predictor sees the mapped command
            m = torch.as_tensor(np.asarray(self.xy_map, np.float32), device=actions.device)
            actions = actions.clone()
            actions[..., :2] = (actions[..., :2].float() @ m.T).to(actions.dtype)
        if self.hand is not None:                          # E2 (LoH): the block mean of what the hand applies
            actions = map_actions(actions, self.hand, self.prev_xy)
        B, T, N, D = reps.size()
        reps = reps.flatten(1, 2)
        outs = []
        for i in range(0, B, CHUNK):
            o = self.predictor(reps[i:i + CHUNK], actions[i:i + CHUNK].float(), poses[i:i + CHUNK].float())
            o = o[:, -self.tpf:]
            outs.append(F.layer_norm(o.float(), (o.size(-1),)).to(torch.bfloat16))
        return torch.cat(outs).view(B, 1, N, D), self.compute_new_pose(poses[:, -1:], actions[:, -1:])

    @staticmethod
    def _l1(x, y):
        import torch
        return torch.cat([torch.mean(torch.abs(x[i:i + 50].float() - y[i:i + 50].float()), dim=-1)
                          for i in range(0, x.size(0), 50)])

    def encode(self, rgb):
        """The tokens of an image [1, 1, 256, 1408] (bf16), as plan() computes them."""
        torch = self.torch
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
            return self._encode(rgb).detach()

    def plan(self, rgb, pose16, goal: dict, gripper: float = 0.0, z_now=None):
        """-> (action [7], seconds). The seed of plan n is seed + n (repeatable for a whole session).
        z_now: the tokens of rgb if they are already computed (E2), else plan() encodes rgb."""
        torch = self.torch
        torch.manual_seed(self.seed + self.n_plans)
        self.n_plans += 1
        s = state_of(pose16, gripper, self.tip_offset)
        t0 = time.time()
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
            if z_now is None:
                z_now = self._encode(rgb)
            self.last_z, self.last_state = z_now.detach(), s.copy()
            s_now = torch.tensor(s, dtype=torch.float32, device=self.dev)[None, None]
            act = self.cem(context_frame=z_now, context_pose=s_now, goal_frame=goal["z"],
                           world_model=self._step_predictor, rollout=1, samples=self.samples,
                           cem_steps=self.steps, topk=10, momentum_mean=0.15, momentum_std=0.15, maxnorm=MAXNORM,
                           objective=self._l1)[0][0].float().cpu().numpy()
        return act.astype(np.float64), time.time() - t0


class MockPlanner:
    """No model. It plans toward the goal position, turned by err_deg, with noise, each xyz value clipped to
    0.05 m. For --mock tests only."""

    def __init__(self, samples=800, steps=10, seed=0, tip_offset=0.0, err_deg=20.0, noise=0.005, **_):
        self.samples, self.steps, self.tip_offset = samples, steps, tip_offset
        self.err = math.radians(err_deg)
        self.noise = noise
        self.rng = np.random.default_rng(seed)
        self.xy_map = None
        self.hand = None
        self.prev_xy = np.zeros(2)
        self.load_s = 0.0

    def goal(self, rgb, position=None) -> dict:
        return dict(z=None, position=np.asarray(position, np.float64))

    def encode(self, rgb):
        return None

    def plan(self, rgb, pose16, goal: dict, gripper: float = 0.0, z_now=None):
        p = state_of(pose16, gripper, self.tip_offset)[:3]
        d = goal["position"] - p
        if getattr(self, "hand", None) is not None:          # E2 mock: the command whose mapped move points at the goal
            M = np.asarray(self.hand[0], np.float64).reshape(2, 2)
            if abs(np.linalg.det(M)) > 1e-6:
                d[:2] = np.linalg.solve(M, d[:2])
        c, s = math.cos(self.err), math.sin(self.err)
        d[:2] = np.array([[c, -s], [s, c]]) @ d[:2]
        d = d + self.noise * self.rng.standard_normal(3)
        a = np.zeros(7)
        a[:3] = np.clip(d, -MAXNORM, MAXNORM)
        return a, 0.01
