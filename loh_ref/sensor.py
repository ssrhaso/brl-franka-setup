"""The sensor of the Library of Hands for a jepa-wms world model: the frozen predictor reads the action that it saw.

For one executed block (latent z0 at the plan, command a, latent z1 at the next plan), the inversion finds the action
a* with unroll(z0, a*) closest to z1 (Adam, 100 steps, lr 0.1, from 9 starts: the command turned by 0, +-45, +-90 and
180 degrees, mirrored in x, mirrored and turned by 180 degrees, and zero; the best start wins). It works in "box
units": the action divided by the planner's action box (cfg.planner.max_norms), the role that the normalised action
has in the paper. The distance is the planner's own: the mean squared error of the visual latent, plus alpha times
that of the proprio latent (alpha of the planning objective; 0 in the released RoboCasa configs).

Reliability (Laplace, paper Sec. 3): Cov(v) = s_z (J^T J + s_z I)^-1 with J the Jacobian of the weighted residual
against v at v* (central differences, step 0.01) and s_z = threshold / D (D: the number of latent values).
"""
from __future__ import annotations

import math

import numpy as np
import torch

TURNS = (0.0, 45.0, -45.0, 90.0, -90.0, 180.0)
STEPS, LR, FD_STEP = 100, 0.1, 1e-2


def _parts(z, alpha: float, last: bool) -> dict:
    """{"visual": [B, ...], "proprio": [B, ...]} of a latent (Tensor or TensorDict; time first when last=True, as
    unroll returns it, else batch first with time second, as encode returns it). The time step is the last one."""
    if torch.is_tensor(z):
        return {"visual": z[-1] if last else z[:, -1]}
    out = {"visual": z["visual"][-1] if last else z["visual"][:, -1]}
    if alpha > 0 and "proprio" in z.keys() and z["proprio"] is not None and z["proprio"].numel():
        out["proprio"] = z["proprio"][-1] if last else z["proprio"][:, -1]
    return out


class Sensor:
    def __init__(self, unroll, a_mean, a_std, box, alpha: float = 0.0):
        """unroll: the model's unroll (not the mapped one); a_mean, a_std [A]: model action = (raw - mean) / std;
        box [A]: the planner's box in model units."""
        self.unroll, self.alpha = unroll, float(alpha)
        self.a_mean, self.a_std, self.box = a_mean, a_std, box

    # ------------------------------------------------------------------------------------------------- units
    def raw(self, a):
        return a * self.a_std + self.a_mean

    def norm(self, raw):
        return (raw - self.a_mean) / self.a_std

    def model_of_v(self, v):
        return v * self.box

    def v_of_raw(self, raw):
        return self.norm(raw) / self.box

    # ------------------------------------------------------------------------------------------------- distance
    def predict(self, z0, a):
        """The predicted latent parts [K, ...] after one model action for each row of a [K, A]."""
        return _parts(self.unroll(z0, a[None]), self.alpha, last=True)

    def target(self, z1) -> dict:
        return {k: v.detach() for k, v in _parts(z1, self.alpha, last=False).items()}

    def err(self, pred: dict, tgt: dict):
        e = ((pred["visual"] - tgt["visual"]) ** 2).flatten(1).mean(1)
        if "proprio" in pred:
            e = e + self.alpha * ((pred["proprio"] - tgt["proprio"]) ** 2).flatten(1).mean(1)
        return e

    def residual(self, pred: dict, tgt: dict):
        """The weighted residual [K, D] with err = sum of its squares."""
        r = [(pred["visual"] - tgt["visual"]).flatten(1) / math.sqrt(pred["visual"][0].numel())]
        if "proprio" in pred:
            r.append((pred["proprio"] - tgt["proprio"]).flatten(1) * math.sqrt(self.alpha / pred["proprio"][0].numel()))
        return r[0] if len(r) == 1 else torch.cat(r, 1)

    # ------------------------------------------------------------------------------------------------- inversion
    def starts(self, a):
        """Starts [9, A] in box units for the model action a [A]."""
        raw = self.raw(a)
        xy = raw[:2]
        out = []
        for t in TURNS:
            c, s = math.cos(math.radians(t)), math.sin(math.radians(t))
            out.append(torch.stack([c * xy[0] - s * xy[1], s * xy[0] + c * xy[1]]))
        flip = xy * torch.tensor([-1.0, 1.0], dtype=xy.dtype, device=xy.device)
        out += [flip, -flip, torch.zeros_like(xy)]
        rows = []
        for v in out:
            r = raw.clone()
            r[:2] = v
            rows.append(r)
        return self.v_of_raw(torch.stack(rows))

    def invert(self, z0, a, z1) -> dict:
        """The applied action of one block: v (box units), raw [A], err_a, err_c (the error of the command itself)."""
        tgt = self.target(z1)
        v = self.starts(a).detach().clone().requires_grad_(True)
        opt = torch.optim.Adam([v], lr=LR)
        with torch.enable_grad():
            for _ in range(STEPS):
                loss = self.err(self.predict(z0, self.model_of_v(v)), tgt).sum()
                (g,) = torch.autograd.grad(loss, v)
                v.grad = g
                opt.step()
        with torch.no_grad():
            e = self.err(self.predict(z0, self.model_of_v(v)), tgt)
            best = int(torch.argmin(e))
            err_c = float(self.err(self.predict(z0, a[None]), tgt)[0])
        vb = v.detach()[best]
        return dict(v=vb, raw=self.raw(self.model_of_v(vb)), err_a=float(e[best]), err_c=err_c, start=best,
                    tgt=tgt)

    def cov_v(self, z0, v, tgt, s_z: float) -> np.ndarray:
        """Cov(v) [A, A] of the Laplace posterior around v [A] (module docstring)."""
        A = v.shape[0]
        eye = torch.eye(A, dtype=v.dtype, device=v.device) * FD_STEP
        vv = torch.cat([v[None] + eye, v[None] - eye], 0)
        with torch.no_grad():
            r = self.residual(self.predict(z0, self.model_of_v(vv)), tgt).double()
        J = (r[:A] - r[A:]) / (2 * FD_STEP)                         # [A, D]
        H = (J @ J.T).cpu().numpy() + s_z * np.eye(A)
        return s_z * np.linalg.inv(H)

    @staticmethod
    def n_latent(tgt: dict) -> int:
        return int(sum(t[0].numel() for t in tgt.values()))
