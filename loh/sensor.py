"""The frozen world model as a sensor of its own hand (torch).

After each block, the robot knows the latent state z before the block and z' after it. The applied action is the
action that best explains this change under the frozen predictor f:

    u* = argmin_a || z' - f(z, a) ||^2      (Adam on the action input only, from nine starts; the best one is kept)

A block is read only if u* explains it: err(u*) < theta, or err(u*) < 3 theta and err(u*) < 0.25 err(command). The
reading is the block sum e = B u* / g, where g is the calibrated gain of the sensor.

How far to trust a reading. With a unit Gaussian prior on the normalised action and a latent noise variance
s_z = theta / D, the Laplace approximation at u* gives

    Cov(u*) = s_z (J^T J + s_z I)^-1,     J = d f(z, a) / d a at u*      (central differences),

and Cov(e) = B Cov(u*) B^T / g^2. A block whose action has little visible effect gets a wide covariance.

The world model needs two calls, as LeWM: model.action_encoder(a [S, T, A]) -> [S, T, E] and
model.predict(z [S, T, D], e [S, T, E]) -> [S, T, D]. The weights never change.
"""
from __future__ import annotations

import math

import numpy as np
import torch

from .maps import BLOCK

INIT_TURNS = (0.0, 45.0, -45.0, 90.0, -90.0, 180.0)
STEPS, LR = 100, 0.1             # Adam on the action input
FD_STEP = 1e-2                   # the step of the central differences (normalised action units)


def to_raw(a, mean, std):
    """Normalised blocks [..., 5 r] -> raw control steps [..., 5, r] (torch or numpy)."""
    return a.reshape(*a.shape[:-1], BLOCK, mean.shape[-1]) * std + mean


def to_norm(raw, mean, std):
    """Raw control steps [..., 5, r] -> normalised blocks [..., 5 r] (torch or numpy)."""
    out = (raw - mean) / std
    return out.reshape(*out.shape[:-2], BLOCK * raw.shape[-1])


def _turn(raw, angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return torch.stack([c * raw[..., 0] - s * raw[..., 1], s * raw[..., 0] + c * raw[..., 1]], -1)


def _predict(model, z, a):
    """The one-block prediction f(z, a) [P, D] from latents z [P, D] and normalised actions a [P, A]."""
    return model.predict(z[:, None], model.action_encoder(a[:, None]))[:, -1]


class Sensor:
    """Reads the applied action of executed blocks, and the covariance of each reading."""

    def __init__(self, model, mean, std, threshold: float, clip: bool = False, gain: float = 1.0):
        self.model, self.threshold, self.clip, self.gain = model, float(threshold), bool(clip), float(gain)
        self.mean, self.std = mean, std                       # torch [2], float32
        self.std_np = std.detach().cpu().double().numpy()
        self.mean_np = mean.detach().cpu().double().numpy()

    def invert(self, z, z_next, c):
        """The applied blocks a* [P, A] (normalised), and the errors of a* and of the command [P] (numpy)."""
        P = c.shape[0]
        raw = to_raw(c, self.mean, self.std)
        flip = raw * torch.tensor([-1.0, 1.0], dtype=raw.dtype, device=raw.device)
        starts = [_turn(raw, math.radians(t)) for t in INIT_TURNS] + [flip, _turn(flip, math.pi), torch.zeros_like(raw)]
        K = len(starts)
        a = torch.cat([to_norm(s, self.mean, self.std) for s in starts], 0).detach().clone().requires_grad_(True)
        zz, zn = z.repeat(K, 1), z_next.repeat(K, 1)
        opt = torch.optim.Adam([a], lr=LR)
        with torch.enable_grad():
            for _ in range(STEPS):
                loss = ((_predict(self.model, zz, a) - zn) ** 2).sum()
                opt.zero_grad()
                loss.backward()
                opt.step()
        with torch.no_grad():
            err = ((_predict(self.model, zz, a) - zn) ** 2).sum(-1).view(K, P)
            best = err.argmin(0)
            ar = torch.arange(P, device=a.device)
            a_best, err_a = a.detach().view(K, P, -1)[best, ar], err[best, ar]
            c_in = to_norm(to_raw(c, self.mean, self.std).clamp(-1.0, 1.0), self.mean, self.std) if self.clip else c
            err_c = ((_predict(self.model, z, c_in) - z_next) ** 2).sum(-1)
        return a_best, err_a.cpu().numpy(), err_c.cpu().numpy()

    def jacobian(self, z, a) -> np.ndarray:
        """J [P, D, A]: the derivative of the predicted latent with respect to the normalised action."""
        P, A = a.shape
        eye = torch.eye(A, dtype=a.dtype, device=a.device) * FD_STEP
        ap = (a[:, None, :] + eye[None]).reshape(P * A, A)
        am = (a[:, None, :] - eye[None]).reshape(P * A, A)
        zz = z.repeat_interleave(A, 0)
        with torch.no_grad():
            J = (_predict(self.model, zz, ap) - _predict(self.model, zz, am)) / (2 * FD_STEP)
        return J.reshape(P, A, -1).transpose(1, 2).double().cpu().numpy()

    def block_cov(self, J: np.ndarray) -> np.ndarray:
        """Cov(e) [P, 2, 2] of the raw block sums (before the gain), from the Jacobians J [P, D, A]."""
        P, D, A = J.shape
        s_z = self.threshold / D
        C = s_z * np.linalg.inv(np.einsum("pda,pdb->pab", J, J) + s_z * np.eye(A)[None])
        B = np.zeros((2, A))
        r = A // BLOCK
        B[0, 0::r], B[1, 1::r] = self.std_np[0], self.std_np[1]
        return np.einsum("ia,pab,jb->pij", B, C, B)

    def read(self, z, c, z_next) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Read a batch of executed blocks: z, z_next [P, D], c [P, A] (normalised, as executed).
        Returns (e [P, 2], Cov(e) [P, 2, 2], ok [P]): the readings, their covariances and the blocks to keep."""
        a_star, err_a, err_c = self.invert(z, z_next, c)
        cov = self.block_cov(self.jacobian(z, a_star)) / self.gain ** 2
        u = to_raw(a_star.cpu().numpy().astype(np.float64), self.mean_np, self.std_np)[..., :2] / self.gain
        thr = self.threshold
        ok = (err_a < thr) | ((err_a < 3.0 * thr) & (err_a < 0.25 * err_c))
        return u.sum(1), cov, ok
