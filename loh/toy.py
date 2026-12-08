"""A toy world that runs on a CPU in seconds: a point that moves in a plane, seen by a camera with noise.

The frozen world model is exact for the unchanged hand: it embeds the position in D dimensions and predicts the next
latent from the block sum of the applied actions. A hand changes only the actions, so the model stays right about
the world, which is the main assumption of the method.
"""
from __future__ import annotations

import numpy as np
import torch

from .hands import Hand
from .maps import BLOCK

STEP = 0.02                  # the displacement of one control step per unit of action
NOISE = 0.002                # the std of the camera noise on the position
TOLERANCE = 0.05             # success: the point is this close to the goal
MEAN, STD = np.zeros(2, np.float32), np.ones(2, np.float32)     # the action normaliser of the toy model


class ToyWorldModel:
    """z = E p for a position p; f(z, a) = z + E (STEP x the block sum of the applied actions)."""

    def __init__(self, dim: int = 16, seed: int = 0):
        g = torch.Generator().manual_seed(seed)
        self.E = torch.randn(dim, 2, generator=g) / dim ** 0.5

    def action_encoder(self, a):                      # [S, T, 5 x 2] -> [S, T, 2]
        return STEP * a.reshape(*a.shape[:-1], BLOCK, 2).sum(-2)

    def predict(self, z, e):                          # [S, T, D], [S, T, 2] -> [S, T, D]
        return z + e @ self.E.T

    def encode(self, frame) -> torch.Tensor:
        return torch.as_tensor(np.asarray(frame, np.float32)) @ self.E.T


class ToyEnv:
    """The point in the plane. A frame is the position seen with camera noise."""

    def __init__(self, seed: int = 0):
        self.rng = np.random.default_rng(seed)
        self.hand = Hand()
        self.pos = np.zeros(2)
        self.goal = np.zeros(2)

    def set_hand(self, params: dict):
        self.hand = Hand(params)

    def hand_state(self) -> dict:
        return dict(hand=dict(self.hand.params), past=np.array(self.hand.past(), np.float64))

    def reset(self, task: dict, seed: int) -> np.ndarray:
        self.rng = np.random.default_rng(seed)
        self.hand.reset()
        self.pos, self.goal = np.array(task["start"], np.float64), np.array(task["goal"], np.float64)
        return self.goal.copy()

    def frame(self) -> np.ndarray:
        return self.pos + self.rng.normal(0.0, NOISE, 2)

    def step(self, raw) -> bool:
        self.pos = self.pos + STEP * np.asarray(self.hand.step(np.asarray(raw, np.float64)), np.float64)
        return bool(np.linalg.norm(self.pos - self.goal) < TOLERANCE)


def tasks(n: int, seed: int = 0, distance: float = 0.3) -> list[dict]:
    """n tasks: a start in the unit square and a goal at the given distance."""
    rng = np.random.default_rng(seed)
    out = []
    for i in range(n):
        start = rng.uniform(-0.5, 0.5, 2)
        angle = rng.uniform(-np.pi, np.pi)
        out.append(dict(index=i, start=start, goal=start + distance * np.array([np.cos(angle), np.sin(angle)])))
    return out


def threshold(model: ToyWorldModel, blocks: int = 400, seed: int = 0) -> float:
    """The surprise threshold: the 95th percentile of the frozen one-block error on unchanged random blocks."""
    rng = np.random.default_rng(seed)
    errs = []
    for _ in range(blocks):
        pos = rng.uniform(-0.5, 0.5, 2)
        a = rng.normal(0.0, 1.0, (BLOCK, 2))
        z = model.encode(pos + rng.normal(0.0, NOISE, 2))
        z_next = model.encode(pos + STEP * a.sum(0) + rng.normal(0.0, NOISE, 2))
        e = model.action_encoder(torch.as_tensor(a, dtype=torch.float32).reshape(1, 1, -1))
        errs.append(float(((model.predict(z[None, None], e)[0, -1] - z_next) ** 2).sum()))
    return float(np.percentile(errs, 95))
