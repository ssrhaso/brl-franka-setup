#!/usr/bin/env python3
"""Stage 6 test: load V-JEPA 2-AC on the laptop GPU and time one plan. No robot motion.

1. Load the encoder and the action-conditioned predictor from the local checkpoint (float32 weights, bf16 autocast).
2. Sanity check on the example Franka trajectory of the vjepa2 repository: plan one action with
   CEM and compare it with the true action of the trajectory.
3. Time the plan for several CEM settings.

Use: ~/venvs/vjepa/bin/python ~/vjepa/time_plan.py
"""
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

REPO = Path.home() / "vjepa/vjepa2"
CKPT = Path.home() / "vjepa/weights/vjepa2-ac-vitg.pt"
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "notebooks"))

from app.vjepa_droid.transforms import make_transforms  # noqa: E402
from src.hub import backbones  # noqa: E402
from utils.mpc_utils import cem, compute_new_pose, poses_to_diff  # noqa: E402

DEV = "cuda:0"


def l1_chunked(a, b):
    """L1 distance per sample, computed in small batches in float32 (limits GPU memory)."""
    return torch.cat([torch.mean(torch.abs(a[i:i + 50].float() - b[i:i + 50].float()), dim=-1)
                      for i in range(0, a.size(0), 50)])

CHUNK = 100  # predictor batch size (limits GPU memory)


def gpu_mem() -> str:
    return f"{torch.cuda.max_memory_allocated() / 2**30:.1f} GB peak"


def load_model():
    t0 = time.time()
    encoder, predictor = backbones._make_vjepa2_ac_model(pretrained=False)
    sd = torch.load(CKPT, map_location="cpu", weights_only=True)
    print("checkpoint keys:", list(sd.keys()))
    print("encoder:", encoder.load_state_dict(backbones._clean_backbone_key(sd["encoder"]), strict=False))
    print("predictor:", predictor.load_state_dict(backbones._clean_backbone_key(sd["predictor"]), strict=True))
    del sd
    encoder = encoder.to(DEV, dtype=torch.bfloat16).eval()  # half the memory; the encoder accepts bf16
    predictor = predictor.to(DEV).eval()
    print(f"model loaded in {time.time() - t0:.0f} s, GPU {gpu_mem()}")
    return encoder, predictor


def main() -> None:
    torch.manual_seed(0)
    encoder, predictor = load_model()
    crop = 256
    tpf = (crop // encoder.patch_size) ** 2
    transform = make_transforms(random_horizontal_flip=False, random_resize_aspect_ratio=(1.0, 1.0),
                                random_resize_scale=(1.0, 1.0), reprob=0.0, auto_augment=False,
                                motion_shift=False, crop_size=crop)

    def encode(clips):  # clips [B, C, T, H, W]
        B, C, T, H, W = clips.size()
        c = clips.permute(0, 2, 1, 3, 4).flatten(0, 1).unsqueeze(2).repeat(1, 1, 2, 1, 1)
        h = encoder(c.to(DEV, dtype=torch.bfloat16))
        h = h.view(B, T, -1, h.size(-1)).flatten(1, 2)
        return F.layer_norm(h.float(), (h.size(-1),)).to(torch.bfloat16)  # reps kept in bf16 to save memory

    def step_predictor(reps, actions, poses):
        B, T, N, D = reps.size()
        reps = reps.flatten(1, 2)
        outs = []
        chunk = CHUNK if T == 1 else CHUNK // 2
        for i in range(0, B, chunk):
            o = predictor(reps[i:i + chunk], actions[i:i + chunk].float(),
                          poses[i:i + chunk].float())[:, -tpf:]
            outs.append(F.layer_norm(o.float(), (o.size(-1),)).to(torch.bfloat16))
        nxt = torch.cat(outs).view(B, 1, N, D)
        return nxt, compute_new_pose(poses[:, -1:], actions[:, -1:])

    traj = np.load(REPO / "notebooks/franka_example_traj.npz")
    clips = transform(traj["observations"][0]).unsqueeze(0)
    states = torch.tensor(traj["states"]).to(DEV)
    true_action = poses_to_diff(traj["states"][0, 0], traj["states"][0, 1]).numpy()
    print(f"example trajectory: clips {tuple(clips.shape)}, true action xyz (m) = {np.round(true_action[:3], 3)}")

    with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16):
        torch.cuda.synchronize(); t0 = time.time()
        h = encode(clips)
        torch.cuda.synchronize()
        print(f"encode {clips.shape[2]} frames: {time.time() - t0:.2f} s, GPU {gpu_mem()}")
        z_n, z_goal = h[:, :tpf].unsqueeze(1), h[:, -tpf:].unsqueeze(1)
        s_n = states[:, :1]

        settings = [
            ("quick (100 samples, 5 steps, horizon 1)", dict(samples=100, cem_steps=5, rollout=1)),
            ("paper (800 samples, 10 steps, horizon 1)", dict(samples=800, cem_steps=10, rollout=1)),
            ("project (300 samples, 15 steps, horizon 3)", dict(samples=300, cem_steps=15, rollout=3)),
        ]
        for name, kw in settings:
            torch.cuda.reset_peak_memory_stats(); torch.cuda.synchronize(); t0 = time.time()
            try:
                a = cem(context_frame=z_n, context_pose=s_n, goal_frame=z_goal, world_model=step_predictor,
                        topk=10, objective=l1_chunked, momentum_mean=0.15, momentum_std=0.15, maxnorm=0.05, **kw)[0]
            except torch.cuda.OutOfMemoryError:
                print(f"{name}: OUT OF GPU MEMORY"); torch.cuda.empty_cache(); continue
            torch.cuda.synchronize(); dt = time.time() - t0
            a = a.float().cpu().numpy()
            print(f"{name}: {dt:.1f} s, GPU {gpu_mem()}, first action xyz (m) = {np.round(a[0, :3], 3)}, "
                  f"gripper = {a[0, -1]:.2f}")
    print("true action xyz (m) =", np.round(true_action[:3], 3), "(the plans above should point the same way)")


if __name__ == "__main__":
    main()
