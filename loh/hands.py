"""Hands: changes of the map from the command to the applied action, and the schedules of the paper.

A hand acts between the planner and the robot. The world does not change. One control step applies, in this order:

    1. latency_steps   k: the command of k steps earlier (the buffer holds k zero commands after a reset)
    2. flip_x          1: the x value changes sign
    3. action_angle    theta (rad): a = R(theta) c
    4. command_scale   s: a = clip(s c, -1, 1)
    5. deadzone        delta: each value with |a_i| < delta becomes 0
    6. saturation      c: each value is clipped to [-c, c] (0: off)
    7. offset_x/_y     b: a = a + b

With parts 1-4 and 7 only, a_k = M c_(k - d) + b, the model of the paper.

Schedules (140 episodes, S4: 60), hand_for(schedule, seed, index) is a pure function:
    S1  fixed returns: blocks of 5 episodes in the order A, C, A, C, D, A, D, repeated
    S2  random returns: keep the last hand with probability 0.6; else a new random turn with probability 0.1, else one
        of A, C, D, E, N with equal probability
    S3  no returns: a new random turn in every episode
    S4  no change: N in every episode
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

DEFAULTS = {"latency_steps": 0.0, "flip_x": 0.0, "action_angle": 0.0, "command_scale": 1.0, "deadzone": 0.0,
            "saturation": 0.0, "offset_x": 0.0, "offset_y": 0.0}
BOUND = 1.0                      # the action bound; command_scale clips here

HANDS = {
    "N": {},                                                    # no change
    "A": {"action_angle": math.pi / 2},                         # a turn of 90 degrees
    "D": {"action_angle": math.radians(37.0)},                  # a turn of 37 degrees
    "E": {"flip_x": 1.0},                                       # a mirror of x
    "C": {"command_scale": 0.5, "latency_steps": 2.0},          # half gain and a delay of 2 steps
    "O": {"offset_x": 0.3 * 0.208},                             # an offset of 0.3 command std on x
    "Z": {"deadzone": 0.2},                                     # a dead band (outside the model)
    "X": {"saturation": 0.2},                                   # a saturation (outside the model)
}
# The dead band, the saturation and the offset are given for PushT; they scale with the command std of the task.
TASK_SCALE = {"pusht": 1.0, "reacher": 0.577 / 0.208, "tworoom": 0.868 / 0.208}

SCHEDULES = {"S1": 140, "S2": 140, "S3": 140, "S4": 60}
S1_ORDER, S1_BLOCK = ("A", "C", "A", "C", "D", "A", "D"), 5
S2_KEEP, S2_TURN, S2_HANDS = 0.6, 0.1, ("A", "C", "D", "E", "N")
TURN_RANGE_DEG = (-90.0, 90.0)
SCHEDULE_SEED = 20261003
_NUMBER = {"S1": 1, "S2": 2, "S3": 3, "S4": 4}


# ------------------------------------------------------------------------------------------------- one hand
class Hand:
    """The map from the command to the applied action of one episode."""

    def __init__(self, params: dict | None = None):
        p = {k: float((params or {}).get(k, v)) for k, v in DEFAULTS.items()}
        if p["latency_steps"] < 0 or p["latency_steps"] != int(p["latency_steps"]):
            raise ValueError("latency_steps must be a non-negative integer")
        self.params = p
        self.latency = int(p["latency_steps"])
        self.flip = p["flip_x"] == 1.0
        self.angle, self.scale = p["action_angle"], p["command_scale"]
        self.deadzone, self.saturation = p["deadzone"], p["saturation"]
        self.offset = np.array([p["offset_x"], p["offset_y"]])
        c, s = math.cos(self.angle), math.sin(self.angle)
        self.rot = np.array([[c, -s], [s, c]])
        self.identity = p == DEFAULTS
        self.reset()

    def __repr__(self) -> str:
        active = {k: round(v, 4) for k, v in self.params.items() if v != DEFAULTS[k]}
        return f"Hand({active or 'identity'})"

    def reset(self):
        """The start of an episode: the latency buffer holds zero commands."""
        self._queue = deque(np.zeros(2) for _ in range(self.latency))

    def step(self, command) -> np.ndarray:
        """The applied action of one control step (in the dtype of the command)."""
        command = np.asarray(command)
        if self.identity:
            return command
        x = command
        if self.latency:
            self._queue.append(np.array(command, np.float64, copy=True))
            x = self._queue.popleft()
        return self._values_np(np.asarray(x)).astype(command.dtype)

    def past(self) -> np.ndarray:
        """[latency_steps, 2]: the commands in the buffer, oldest first."""
        return np.stack(list(self._queue)) if self.latency else np.zeros((0, 2))

    def _values_np(self, x: np.ndarray) -> np.ndarray:
        y = x.astype(np.float64)
        if self.flip:
            y = y * np.array([-1.0, 1.0])
        if self.angle != 0.0:
            y = self.rot @ y if y.ndim == 1 else y @ self.rot.T
        if self.scale != 1.0:
            y = np.clip(self.scale * y, -BOUND, BOUND)
        if self.deadzone:
            y = np.where(np.abs(y) < self.deadzone, 0.0, y)
        if self.saturation:
            y = np.clip(y, -self.saturation, self.saturation)
        if self.offset.any():
            y = y + self.offset
        return y

    def map_sequence(self, commands, past=None):
        """Torch commands [..., N, 2] -> the applied actions [..., N, 2] (the state of the hand does not change).
        past: the commands still in the buffer (default: the current buffer)."""
        import torch
        if self.identity:
            return commands
        y = commands
        if self.latency:
            hist = torch.as_tensor(self.past() if past is None else np.asarray(past, np.float64),
                                   dtype=y.dtype, device=y.device).expand(*y.shape[:-2], self.latency, 2)
            y = torch.cat([hist, y], -2)[..., :commands.shape[-2], :]
        if self.flip:
            y = y * torch.tensor([-1.0, 1.0], dtype=y.dtype, device=y.device)
        if self.angle != 0.0:
            y = y @ torch.as_tensor(self.rot.T, dtype=y.dtype, device=y.device)
        if self.scale != 1.0:
            y = (self.scale * y).clamp(-BOUND, BOUND)
        if self.deadzone:
            y = torch.where(y.abs() < self.deadzone, torch.zeros_like(y), y)
        if self.saturation:
            y = y.clamp(-self.saturation, self.saturation)
        if self.offset.any():
            y = y + torch.as_tensor(self.offset, dtype=y.dtype, device=y.device)
        return y


def task_params(params: dict, task: str) -> dict:
    """The parameters of a hand on a task: the dead band, the saturation and the offset scale with its command std."""
    out = dict(params)
    for key in ("deadzone", "saturation", "offset_x", "offset_y"):
        if out.get(key):
            out[key] = float(out[key]) * TASK_SCALE[task]
    return out


# ------------------------------------------------------------------------------------------------- schedules
def _key(schedule: str) -> str:
    key = str(schedule).removeprefix("sched_")
    if key not in SCHEDULES:
        raise ValueError(f"unknown schedule {schedule!r}; choose from {sorted(SCHEDULES)}")
    return key


def _draws(key: str, seed: int, index: int) -> tuple[float, float, int, float]:
    """The random numbers of one episode (keep, turn, pick, turn angle in degrees), from their own generator."""
    rng = np.random.default_rng([SCHEDULE_SEED, _NUMBER[key], int(seed), int(index)])
    keep, turn, pick = (float(x) for x in rng.random(3))
    deg = float(rng.uniform(*TURN_RANGE_DEG))
    return keep, turn, min(int(pick * len(S2_HANDS)), len(S2_HANDS) - 1), deg


def hand_sequence(schedule: str, seed: int, n: int) -> list[tuple[str, dict]]:
    """(label, parameters) of the hands of episodes 0 to n - 1. A random turn has the label T<episode>."""
    key, seed = _key(schedule), int(seed)
    named = lambda h: (h, dict(HANDS[h]))                                     # noqa: E731
    turn = lambda i, deg: (f"T{i:03d}", {"action_angle": math.radians(deg)})   # noqa: E731
    if key == "S1":
        return [named(S1_ORDER[(i // S1_BLOCK) % len(S1_ORDER)]) for i in range(n)]
    if key == "S3":
        return [turn(i, _draws(key, seed, i)[3]) for i in range(n)]
    if key == "S4":
        return [named("N") for _ in range(n)]
    out: list[tuple[str, dict]] = []
    for i in range(n):
        keep, p_turn, pick, deg = _draws(key, seed, i)
        if i > 0 and keep < S2_KEEP:
            out.append((out[-1][0], dict(out[-1][1])))
        elif p_turn < S2_TURN:
            out.append(turn(i, deg))
        else:
            out.append(named(S2_HANDS[pick]))
    return out


def hand_for(schedule: str, seed: int, index: int) -> tuple[str, dict]:
    """(label, parameters) of the hand of one episode."""
    return hand_sequence(schedule, seed, int(index) + 1)[int(index)]


def after_returns(labels: list[str], post: int = 2) -> list[int]:
    """The episodes after a return (a switch to a hand that was active earlier in the run): the switch episode and
    the next one if the hand stays."""
    out, seen = [], set(labels[:1])
    for i in range(1, len(labels)):
        if labels[i] != labels[i - 1] and labels[i] in seen:
            j = i
            while j < len(labels) and j < i + post and labels[j] == labels[i]:
                out.append(j)
                j += 1
        seen.add(labels[i])
    return out
