"""LeWM and its three simulated tasks (PushT, Reacher, Two-Room), on stable-worldmodel.

Each episode starts at a random row of a random expert episode, and its goal is the state 25 control steps later in
the same episode. The goal image is the render of the goal state.

TASKS gives the constants of each task: the surprise threshold theta (the 95th percentile of the frozen one-block
error on unchanged episodes), the gain g of the sensor (least squares on 1,200 unchanged blocks with known actions),
the step budget of an episode and the actuator clip.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from .hands import Hand

TASKS = {
    "pusht": dict(threshold=9.018362808227538, gain=0.9399, budget=50, clip=False),
    "reacher": dict(threshold=39.664794921875, gain=0.9565, budget=50, clip=True),
    "tworoom": dict(threshold=58.954965591430664, gain=0.9665, budget=25, clip=True),
}
GOAL_OFFSET = 25                 # control steps from the start to the goal
TWOROOM_RADIUS = 16.0            # Two-Room tasks that start this close to the goal are skipped
ARENA = (20.0, 492.0)            # PushT: the PD target of the pusher stays inside the arena
TASK_SEED, ENV_SEED = 2026, 10_000
# The action normaliser of the released PushT checkpoint (le-wm). Reacher and Two-Room: the statistics of the data.
PUSHT_ACTIONS = (np.array([-0.00800195, 0.00657509], np.float32), np.array([0.2083871, 0.20660111], np.float32))


def task_seed(seed: int) -> int:
    return TASK_SEED + int(seed)


def env_seed(seed: int, index: int) -> int:
    """The seed of episode `index` of a run: the same for every agent."""
    return ENV_SEED + 100_000 * int(seed) + int(index)


# ------------------------------------------------------------------------------------------------- the model
def load_lewm(checkpoint, device: str = "cuda"):
    """The frozen LeWM of a released checkpoint folder (config.json and weights.pt)."""
    import torch
    from stable_worldmodel.wm.lewm import LeWM
    from stable_worldmodel.wm.lewm.module import MLP, Embedder, Predictor
    from transformers import ViTConfig, ViTModel

    checkpoint = Path(checkpoint)
    cfg = json.loads((checkpoint / "config.json").read_text())
    encoder = ViTModel(ViTConfig(hidden_size=192, num_hidden_layers=12, num_attention_heads=3, intermediate_size=768,
                                 image_size=224, patch_size=14), add_pooling_layer=False, use_mask_token=False)
    encoder.config.interpolate_pos_encoding = True
    pc, ac = cfg["predictor"], cfg["action_encoder"]
    predictor = Predictor(**{k: pc[k] for k in ("num_frames", "input_dim", "hidden_dim", "output_dim", "depth",
                                                "heads", "mlp_dim", "dim_head", "dropout", "emb_dropout")})

    def mlp(d):
        return MLP(input_dim=d["input_dim"], hidden_dim=d["hidden_dim"], output_dim=d["output_dim"],
                   norm_fn=torch.nn.BatchNorm1d)

    model = LeWM(encoder=encoder, predictor=predictor, action_encoder=Embedder(input_dim=ac["input_dim"],
                 emb_dim=ac["emb_dim"]), projector=mlp(cfg["projector"]), pred_proj=mlp(cfg["pred_proj"]))
    model.load_state_dict(torch.load(checkpoint / "weights.pt", map_location="cpu", weights_only=False), strict=True)
    return model.eval().to(device).requires_grad_(False)


def encoder(model, device: str = "cuda"):
    """frame [224, 224, 3] uint8 -> latent [D] (ImageNet normalisation, as LeWM)."""
    import torch
    mean = torch.tensor([0.485, 0.456, 0.406], device=device).view(1, 3, 1, 1)
    std = torch.tensor([0.229, 0.224, 0.225], device=device).view(1, 3, 1, 1)

    def encode(frame: np.ndarray):
        x = torch.from_numpy(frame).to(device).permute(2, 0, 1).float()[None] / 255.0
        with torch.no_grad():
            return model.encode({"pixels": ((x - mean) / std)[:, None]})["emb"][0, 0].float()
    return encode


# ------------------------------------------------------------------------------------------------- the data
def _h5(path):
    import h5py
    try:
        import hdf5plugin  # noqa: F401  (compressed columns)
    except ImportError:
        pass
    return h5py.File(path, "r")


def action_stats(task: str, data) -> tuple[np.ndarray, np.ndarray]:
    """The mean and std of the raw actions that the model's normaliser uses."""
    if task == "pusht":
        return PUSHT_ACTIONS
    with _h5(data) as h:
        a = h["action"][:].astype(np.float64)
    a = a[~np.isnan(a).any(axis=1)]
    return a.mean(0).astype(np.float32), a.std(0, ddof=1).astype(np.float32)


def sample_tasks(task: str, data, n: int, seed: int) -> list[dict]:
    """n start and goal states from the expert data: a random row of a random episode and the row 25 steps later."""
    cols = {"pusht": ["state"], "tworoom": ["proprio"], "reacher": ["qpos", "qvel"]}[task]
    out = []
    with _h5(data) as h:
        off, ln = h["ep_offset"][:], h["ep_len"][:]
        rng = np.random.default_rng(seed)
        while len(out) < n:
            e = int(rng.integers(len(off)))
            if ln[e] <= GOAL_OFFSET + 2:
                continue
            s = int(off[e]) + int(rng.integers(0, ln[e] - GOAL_OFFSET - 1))
            start = np.concatenate([np.asarray(h[c][s], np.float64) for c in cols])
            goal = np.asarray(h[cols[0]][s + GOAL_OFFSET], np.float64)
            if not (np.isfinite(start).all() and np.isfinite(goal).all()):
                continue
            if task == "tworoom" and np.linalg.norm(start - goal) < TWOROOM_RADIUS:
                continue
            out.append(dict(index=len(out), start=start, goal=goal))
    return out


# ------------------------------------------------------------------------------------------------- the simulators
class _HandEnv:
    """The common part: a hand between the command and the simulator, and frames as uint8 arrays."""

    def set_hand(self, params: dict):
        self.hand = Hand(params)

    def hand_state(self) -> dict:
        return dict(hand=dict(self.hand.params), past=np.array(self.hand.past(), np.float64))

    def frame(self) -> np.ndarray:
        return np.ascontiguousarray(np.asarray(self.env.render()))


class PushTEnv(_HandEnv):
    """PushT with relative actions and no actuator clip. The PD target of the pusher is kept inside the arena, so a
    turned command cannot drive the pusher through the walls."""

    def __init__(self):
        from stable_worldmodel.envs.pusht.env import PushT

        class ArenaPushT(PushT):
            def __init__(self, owner, **kw):
                self.owner = owner
                super().__init__(**kw)

            def _setup(self):
                super()._setup()
                self.owner.hand.reset()

            def step(self, action):
                applied = np.asarray(self.owner.hand.step(np.asarray(action)), np.float64)
                pos = np.asarray(self.agent.position, np.float64)
                target = np.clip(pos + applied * self.action_scale, *ARENA)
                return super().step((target - pos) / self.action_scale)

        self.hand = Hand()
        self.env = ArenaPushT(self, resolution=224, render_mode="rgb_array", relative=True)

    def reset(self, task: dict, seed: int) -> np.ndarray:
        _, info = self.env.reset(seed=int(seed), options={"state": task["start"], "goal_state": task["goal"]})
        return np.ascontiguousarray(np.asarray(info["goal"]))

    def step(self, raw) -> bool:
        return bool(self.env.step(np.asarray(raw, np.float32))[2])


class _ClipEnv(_HandEnv):
    """A gym environment whose actuator clips each applied value to [-1, 1]."""

    def __init__(self, gym_id: str, **kw):
        import gymnasium as gym
        import stable_worldmodel  # noqa: F401  (registers the environments)
        self.hand = Hand()
        self.env = gym.make(gym_id, render_mode="rgb_array", disable_env_checker=True, **kw)
        self.u = self.env.unwrapped

    def step(self, raw) -> bool:
        applied = np.clip(np.asarray(self.hand.step(np.asarray(raw, np.float32)), np.float64), -1.0, 1.0)
        return bool(self.env.step(applied.astype(getattr(self.env.action_space, "dtype", np.float32)))[2])


class TwoRoomEnv(_ClipEnv):
    def __init__(self):
        super().__init__("swm/TwoRoom-v1")

    def reset(self, task: dict, seed: int) -> np.ndarray:
        import torch
        self.hand.reset()
        self.env.reset(seed=int(seed))
        goal = np.asarray(task["goal"], np.float64)
        self.u.target_position = torch.tensor(goal, dtype=torch.float32)
        self.u._set_state(goal)                       # the goal image: the agent at the goal
        frame = self.frame()
        self.u._set_state(np.asarray(task["start"], np.float64))
        return frame


class ReacherEnv(_ClipEnv):
    def __init__(self):
        super().__init__("swm/ReacherDMControl-v0", task="qpos_match")

    def reset(self, task: dict, seed: int) -> np.ndarray:
        self.hand.reset()
        self.env.reset(seed=int(seed))
        start, goal = np.asarray(task["start"], np.float64), np.asarray(task["goal"], np.float64)
        self.u.set_target_qpos(goal)
        self.u.set_state(goal, np.zeros(2))           # the goal image: the arm at the goal angles
        frame = self.frame()
        self.u.set_state(start[:2], start[2:4])
        return frame


ENVS = {"pusht": PushTEnv, "tworoom": TwoRoomEnv, "reacher": ReacherEnv}
